"""
experiment_sequencer_node.py
-----------------------------
ROS 2 Humble node that runs the odor experiment sequence.

Loads config files and runs:
  preOdor → [chargeTime → odorPeriod → interStim] x N blocks → postOdor

Sends commands to:
  /alicat/command     — flow setpoints in SCCM
  /ni6501/valve_command — 24-element valve states

Publishes experiment status on:
  /experiment/status  — current phase, block, elapsed time

Config files (all in config_dir):
  experiment_config.json  — timing and odor pairs
  odor_mapping.json       — odor name → valve pins + concentration
  valve_wiring.json       — fixed hardware: safety pin, final valves

Kill with Ctrl+C — safely closes all valves and sets flows to 0.
"""

import json
import pathlib
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# ── constants ──────────────────────────────────────────────────────────────────
N_CHANNELS   = 24
STARTUP_WAIT = 5.0   # seconds to wait for other nodes to be ready


class ExperimentSequencer(Node):

    def __init__(self):
        super().__init__('experiment_sequencer')

        # ── parameters ────────────────────────────────────────────────────────
        self.declare_parameter(
            'config_dir',
            '/home/fponce/work_dir/odor_rig_config_n_data')

        config_dir = pathlib.Path(
            self.get_parameter('config_dir').value)

        # ── load config files ──────────────────────────────────────────────────
        self.exp_cfg    = self._load(config_dir / 'experiment_config.json')
        self.odor_map   = self._load(config_dir / 'odor_mapping.json')
        self.valve_wire = self._load(config_dir / 'valve_wiring.json')

        self.safety_pin   = self.valve_wire['safety_pin']
        self.final_valves = self.valve_wire['final_valves']

        self.get_logger().info(
            f'Loaded configs from {config_dir}')
        self.get_logger().info(
            f'Odors: {list(self.odor_map["odors"].keys())}')
        self.get_logger().info(
            f'Blocks: {len(self.exp_cfg["odor_pairs"])}')

        # ── publishers ────────────────────────────────────────────────────────
        self.pub_valves = self.create_publisher(
            String, '/ni6501/valve_command', 10)
        self.pub_alicat = self.create_publisher(
            String, '/alicat/command', 10)
        self.pub_status = self.create_publisher(
            String, '/experiment/status', 10)

        # ── start experiment after brief startup wait ──────────────────────────
        self.get_logger().info(
            f'Waiting {STARTUP_WAIT}s for other nodes to be ready...')
        self.timer = self.create_timer(STARTUP_WAIT, self._start)

    def _load(self, path):
        """Load a JSON config file."""
        if not path.exists():
            self.get_logger().fatal(f'Config file not found: {path}')
            raise FileNotFoundError(path)
        with open(path) as f:
            return json.load(f)

    # ── valve state builders ───────────────────────────────────────────────────
    def _base_states(self):
        """All pins LOW except safety pin."""
        states = [0] * N_CHANNELS
        states[self.safety_pin] = 1
        return states

    def _air_flush_states(self):
        """Air valves open, all odor valves closed, final valves closed."""
        states = self._base_states()
        air = self.odor_map['odors']['Air']
        states[air['leftValve']]  = 1
        states[air['rightValve']] = 1
        return states

    def _charge_states(self, left_odor, right_odor):
        """Open selected odor valves + air, final valves still CLOSED."""
        states = self._base_states()
        odors  = self.odor_map['odors']
        air    = odors['Air']

        # air always open
        states[air['leftValve']]  = 1
        states[air['rightValve']] = 1

        # open left odor's left valve
        if left_odor != 'Air':
            states[odors[left_odor]['leftValve']] = 1

        # open right odor's right valve
        if right_odor != 'Air':
            states[odors[right_odor]['rightValve']] = 1

        return states

    def _deliver_states(self, left_odor, right_odor):
        """Charge states + final valves OPEN — odor reaches flies."""
        states = self._charge_states(left_odor, right_odor)
        for pin in self.final_valves:
            states[pin] = 1
        return states

    # ── flow rate builders ─────────────────────────────────────────────────────
    def _sccm_to_raw(self, sccm, capacity):
        return int(round(sccm * 64000.0 / capacity))

    def _air_flush_flows(self):
        """Full air flow on A and B, zero on C and D."""
        total = self.odor_map['total_flow_per_side_sccm']
        air_cap  = self.odor_map['air_mfc_capacity_sccm']
        return {
            'A': self._sccm_to_raw(total, air_cap),
            'B': self._sccm_to_raw(total, air_cap),
            'C': 0,
            'D': 0,
        }

    def _odor_flows(self, left_odor, right_odor):
        """Compute A/B/C/D flow rates for given odor pair."""
        total    = self.odor_map['total_flow_per_side_sccm']
        air_cap  = self.odor_map['air_mfc_capacity_sccm']
        odor_cap = self.odor_map['odor_mfc_capacity_sccm']
        odors    = self.odor_map['odors']

        concL = odors[left_odor]['concentration']  if left_odor  != 'Air' else 0.0
        concR = odors[right_odor]['concentration'] if right_odor != 'Air' else 0.0

        airFlowL  = total * (1 - concL)
        odorFlowL = total * concL
        airFlowR  = total * (1 - concR)
        odorFlowR = total * concR

        return {
            'A': self._sccm_to_raw(airFlowL,  air_cap),   # air left
            'B': self._sccm_to_raw(airFlowR,  air_cap),   # air right
            'C': self._sccm_to_raw(odorFlowR, odor_cap),  # odor right
            'D': self._sccm_to_raw(odorFlowL, odor_cap),  # odor left
        }

    # ── send helpers ───────────────────────────────────────────────────────────
    def _send_valves(self, states):
        msg = json.dumps({'valve_states': states})
        self.pub_valves.publish(String(data=msg))

    def _send_flows(self, flows):
        # convert raw back to SCCM for the alicat node
        # (alicat node expects SCCM and does the conversion internally)
        # actually send raw directly via the setpoints field
        # alicat node accepts SCCM — so we need to pass SCCM not raw
        # recalculate in SCCM
        total    = self.odor_map['total_flow_per_side_sccm']
        air_cap  = self.odor_map['air_mfc_capacity_sccm']
        odor_cap = self.odor_map['odor_mfc_capacity_sccm']

        sccm = {
            addr: raw * (air_cap  if addr in ['A','B'] else odor_cap) / 64000.0
            for addr, raw in flows.items()
        }
        msg = json.dumps({'setpoints': sccm})
        self.pub_alicat.publish(String(data=msg))

    def _send_status(self, phase, block=None, elapsed=0.0, total=0.0):
        payload = {
            'phase':   phase,
            'block':   block,
            'elapsed': round(elapsed, 1),
            'total':   round(total,   1),
        }
        self.pub_status.publish(String(data=json.dumps(payload)))
        self.get_logger().info(
            f'[{phase}]' +
            (f' block {block}' if block is not None else '') +
            f'  {elapsed:.0f}/{total:.0f}s')

    # ── blocking wait with status updates ─────────────────────────────────────
    def _wait(self, duration, phase, block=None):
        """Wait for duration seconds, publishing status every second."""
        start = time.monotonic()
        while True:
            elapsed = time.monotonic() - start
            if elapsed >= duration:
                break
            self._send_status(phase, block, elapsed, duration)
            # spin briefly to allow ROS to process callbacks
            rclpy.spin_once(self, timeout_sec=1.0)

    # ── main experiment sequence ───────────────────────────────────────────────
    def _start(self):
        """Called once after startup wait — runs the full experiment."""
        self.timer.cancel()   # only run once

        cfg         = self.exp_cfg
        charge_time = cfg['charge_time_s']
        preodor_s   = cfg['preodor_s']
        odor_s      = cfg['odor_period_s']
        interstim_s = cfg['interstim_s']
        postodor_s  = cfg['postodor_s']
        pairs       = cfg['odor_pairs']

        self.get_logger().info('=== EXPERIMENT STARTING ===')

        # ── preOdor ───────────────────────────────────────────────────────────
        self.get_logger().info(f'preOdor: {preodor_s}s')
        self._send_valves(self._air_flush_states())
        self._send_flows(self._air_flush_flows())
        self._wait(preodor_s, 'preOdor')

        # ── odor blocks ───────────────────────────────────────────────────────
        for block_idx, pair in enumerate(pairs):
            block_num  = block_idx + 1
            left_odor  = pair['left']
            right_odor = pair['right']

            self.get_logger().info(
                f'Block {block_num}: left={left_odor}  right={right_odor}')

            # ── wait until chargeTime before odor period ───────────────────
            pre_charge = odor_s - charge_time
            if pre_charge > 0:
                self._send_valves(self._air_flush_states())
                self._send_flows(self._air_flush_flows())
                self._wait(pre_charge, 'pre_charge', block_num)

            # ── chargeTime — open odor valves, set odor flows ──────────────
            self.get_logger().info(
                f'Block {block_num}: charge ({charge_time}s)')
            self._send_valves(self._charge_states(left_odor, right_odor))
            self._send_flows(self._odor_flows(left_odor, right_odor))
            self._wait(charge_time, 'charge', block_num)

            # ── odor delivery — open final valves ──────────────────────────
            self.get_logger().info(
                f'Block {block_num}: odor delivery ({odor_s}s)')
            self._send_valves(self._deliver_states(left_odor, right_odor))
            self._wait(odor_s, 'odorPeriod', block_num)

            # ── interStim (skip after last block) ──────────────────────────
            if block_idx < len(pairs) - 1:
                self.get_logger().info(
                    f'Block {block_num}: interStim ({interstim_s}s)')
                self._send_valves(self._air_flush_states())
                self._send_flows(self._air_flush_flows())
                self._wait(interstim_s, 'interStim', block_num)

        # ── postOdor ──────────────────────────────────────────────────────────
        self.get_logger().info(f'postOdor: {postodor_s}s')
        self._send_valves(self._air_flush_states())
        self._send_flows(self._air_flush_flows())
        self._wait(postodor_s, 'postOdor')

        self.get_logger().info('=== EXPERIMENT COMPLETE ===')
        self._send_status('complete')

    def destroy_node(self):
        """Safe shutdown — close all valves, zero flows."""
        self.get_logger().info('Shutdown: closing all valves, zeroing flows')
        try:
            states = self._base_states()   # all off except safety
            self._send_valves(states)
            flows = {'A': 0.0, 'B': 0.0, 'C': 0.0, 'D': 0.0}
            self.pub_alicat.publish(
                String(data=json.dumps({'setpoints': flows})))
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ExperimentSequencer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
