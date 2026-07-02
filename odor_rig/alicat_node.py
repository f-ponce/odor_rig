"""
alicat_node.py
--------------
ROS 2 Humble node for Alicat mass flow controllers on a BB9 multi-drop bus.

Setpoints are accepted in SCCM (human-readable) and converted internally
to the raw 0-64000 integer scale the controllers expect:
    raw = int(round(sccm * 64000 / capacity))

Topics:
    /alicat/command  (std_msgs/String, JSON)  — set setpoints in SCCM
    /alicat/readings (std_msgs/String, JSON)  — polled readings from all MFCs

The node is fully generalizable — MFC addresses and capacities are ROS
parameters, not hardcoded.
"""

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from .alicat_driver import AlicatError, MultiAlicat


def sccm_to_raw(sccm, capacity):
    """Convert SCCM to Alicat internal units (0-64000 scale)."""
    return int(round(sccm * 64000.0 / capacity))


def raw_to_sccm(raw, capacity):
    """Convert Alicat internal units back to SCCM."""
    return raw * capacity / 64000.0


class AlicatNode(Node):

    def __init__(self):
        super().__init__('alicat_node')

        # ── parameters ────────────────────────────────────────────────────────
        self.declare_parameter('port',          '/dev/ttyUSB0')
        self.declare_parameter('baudrate',      19200)
        self.declare_parameter('poll_rate',     1.0)    # Hz
        # addresses and capacities must be parallel lists
        # e.g. addresses=['A','B','C','D'], capacities=[5.0, 5.0, 1.0, 1.0]
        self.declare_parameter('addresses',     ['A', 'B', 'C', 'D'])
        self.declare_parameter('capacities',    [5.0, 5.0, 1.0, 1.0])

        port        = self.get_parameter('port').value
        baud        = int(self.get_parameter('baudrate').value)
        poll_rate   = float(self.get_parameter('poll_rate').value)
        addresses   = list(self.get_parameter('addresses').value)
        capacities  = list(self.get_parameter('capacities').value)

        if len(addresses) != len(capacities):
            self.get_logger().fatal(
                'addresses and capacities must be the same length')
            raise ValueError('addresses/capacities length mismatch')

        # map address → capacity for quick lookup
        self.mfc_capacity = dict(zip(addresses, capacities))
        self.addresses    = addresses

        self.get_logger().info(
            f'MFC config: ' +
            ', '.join(f'{a}={c}SCCM' for a, c in self.mfc_capacity.items()))

        # ── driver ────────────────────────────────────────────────────────────
        try:
            self.driver = MultiAlicat(port, baudrate=baud)
        except Exception as exc:
            self.get_logger().fatal(f'could not open {port}: {exc}')
            raise

        self.get_logger().info(
            f'Connected on {port}, polling {addresses} at {poll_rate:.1f} Hz')

        # ── ROS I/O ───────────────────────────────────────────────────────────
        self.pub = self.create_publisher(String, '/alicat/readings', 10)
        self.sub = self.create_subscription(
            String, '/alicat/command', self.on_command, 10)
        self.timer = self.create_timer(1.0 / max(poll_rate, 0.1), self.on_timer)

    # ── poll timer ─────────────────────────────────────────────────────────────
    def on_timer(self):
        readings = []
        for address in self.addresses:
            try:
                r = self.driver.poll(address)
                readings.append({
                    'address':         r.address,
                    'pressure':        round(r.pressure,        3),
                    'temperature':     round(r.temperature,     2),
                    'volumetric_flow': round(r.volumetric_flow, 4),
                    'mass_flow':       round(r.mass_flow,       4),
                    'setpoint_sccm':   round(r.setpoint,        4),
                    'gas':             r.gas,
                    'capacity_sccm':   self.mfc_capacity[address],
                })
            except AlicatError as exc:
                self.get_logger().warn(f'poll {address} failed: {exc}')
                readings.append({
                    'address': address,
                    'error':   str(exc),
                })

        payload = {
            'timestamp': self.get_clock().now().nanoseconds * 1e-9,
            'readings':  readings,
        }
        self.pub.publish(String(data=json.dumps(payload)))

    # ── command callback ────────────────────────────────────────────────────────
    def on_command(self, msg):
        """
        Expected JSON format:
        {
            "setpoints": {
                "A": 1.5,   ← SCCM
                "B": 1.5,
                "C": 0.0,
                "D": 0.0
            }
        }
        """
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f'invalid JSON command: {exc}')
            return

        setpoints = cmd.get('setpoints', {})
        if not setpoints:
            self.get_logger().error('command has no setpoints field')
            return

        for address, sccm in setpoints.items():
            if address not in self.mfc_capacity:
                self.get_logger().warn(
                    f'unknown address {address} — not in configured MFCs')
                continue
            capacity = self.mfc_capacity[address]
            raw      = sccm_to_raw(sccm, capacity)
            try:
                result = self.driver.set_setpoint(address, raw)
                # verify echoed setpoint matches
                echoed_sccm = result.setpoint
                if abs(echoed_sccm - sccm) < 0.05:
                    self.get_logger().info(
                        f'{address}: set to {sccm:.3f} SCCM ✓ '
                        f'(echoed {echoed_sccm:.3f})')
                else:
                    self.get_logger().warn(
                        f'{address}: commanded {sccm:.3f} SCCM '
                        f'but echoed {echoed_sccm:.3f} SCCM')
            except AlicatError as exc:
                self.get_logger().warn(f'set {address} failed: {exc}')

    def destroy_node(self):
        try:
            self.driver.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AlicatNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
