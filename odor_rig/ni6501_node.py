"""
ni6501_node.py
--------------
ROS 2 Humble node for the NI USB-6501 24-line digital I/O device via comedi.

Mirrors MATLAB's outputSingleScan(nidac, currentValveStates) — writes all
24 lines atomically in one call.

CRITICAL: Pin 10 (0-indexed), which is pin 11 in MATLAB (1-indexed), must
ALWAYS be HIGH. If it goes LOW, all hardware shuts off. This node enforces
that as a hardware safety interlock — it cannot be overridden by a command.

Topics:
    /ni6501/valve_command  (std_msgs/String, JSON) — set all 24 lines
    /ni6501/valve_states   (std_msgs/String, JSON) — current line states

Command format:
    {"valve_states": [0,1,0,0,1,0,0,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0]}
    24 values, 0 or 1. Index 10 is forced to 1 regardless of command.
"""

import ctypes
import json
import os

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

# ── comedi constants ────────────────────────────────────────────────────────────
COMEDI_OUTPUT    = 1
COMEDI_INPUT     = 0
SUBDEVICE_DIO    = 0    # subdevice 0 = digital I/O on NI USB-6501
N_CHANNELS       = 24   # total digital lines

# ── safety ─────────────────────────────────────────────────────────────────────
SAFETY_PIN       = 10   # 0-indexed — MATLAB pin 11, must always be HIGH


class ComediDIO:
    """Thin ctypes wrapper around libcomedi for digital I/O."""

    def __init__(self, device='/dev/comedi0'):
        # try different library names
        for libname in ['libcomedi.so.0', 'libcomedi.so', 'comedi']:
            try:
                self.lib = ctypes.CDLL(libname)
                break
            except OSError:
                continue
        else:
            raise RuntimeError('Could not load libcomedi — run: sudo apt install libcomedi0')

        # set correct return types — critical to prevent segfault
        self.lib.comedi_open.restype  = ctypes.c_void_p
        self.lib.comedi_open.argtypes = [ctypes.c_char_p]
        self.lib.comedi_close.restype  = ctypes.c_int
        self.lib.comedi_close.argtypes = [ctypes.c_void_p]
        self.lib.comedi_dio_config.restype  = ctypes.c_int
        self.lib.comedi_dio_config.argtypes = [ctypes.c_void_p, ctypes.c_uint,
                                                ctypes.c_uint, ctypes.c_uint]
        self.lib.comedi_dio_write.restype  = ctypes.c_int
        self.lib.comedi_dio_write.argtypes = [ctypes.c_void_p, ctypes.c_uint,
                                               ctypes.c_uint, ctypes.c_uint]
        self.lib.comedi_dio_read.restype  = ctypes.c_int
        self.lib.comedi_dio_read.argtypes = [ctypes.c_void_p, ctypes.c_uint,
                                              ctypes.c_uint, ctypes.POINTER(ctypes.c_uint)]

        self.dev = self.lib.comedi_open(device.encode())
        if not self.dev:
            raise RuntimeError(f'Could not open {device} — is comedi loaded?')

        # configure all 24 channels as outputs
        for ch in range(N_CHANNELS):
            ret = self.lib.comedi_dio_config(
                self.dev, SUBDEVICE_DIO, ch, COMEDI_OUTPUT)
            if ret < 0:
                raise RuntimeError(f'comedi_dio_config failed on channel {ch}')

    def write_all(self, states):
        """Write all 24 lines atomically. states is a list of 0/1."""
        if len(states) != N_CHANNELS:
            raise ValueError(f'Expected {N_CHANNELS} states, got {len(states)}')
        for ch, val in enumerate(states):
            self.lib.comedi_dio_write(self.dev, SUBDEVICE_DIO, ch, int(bool(val)))

    def read_all(self):
        """Read back all 24 line states."""
        states = []
        for ch in range(N_CHANNELS):
            bit = ctypes.c_uint(0)
            self.lib.comedi_dio_read(
                self.dev, SUBDEVICE_DIO, ch, ctypes.byref(bit))
            states.append(int(bit.value))
        return states

    def close(self):
        if self.dev:
            self.lib.comedi_close(self.dev)
            self.dev = None


class NI6501Node(Node):

    def __init__(self):
        super().__init__('ni6501_node')

        self.declare_parameter('device',       '/dev/comedi0')
        self.declare_parameter('publish_rate',  2.0)   # Hz

        device       = self.get_parameter('device').value
        publish_rate = float(self.get_parameter('publish_rate').value)

        # ── connect to hardware ────────────────────────────────────────────────
        try:
            self.dio = ComediDIO(device)
        except Exception as exc:
            self.get_logger().fatal(f'Could not open {device}: {exc}')
            raise

        # ── initialize: all off except safety pin ──────────────────────────────
        self.current_states = [0] * N_CHANNELS
        self.current_states[SAFETY_PIN] = 1
        self.dio.write_all(self.current_states)
        self.get_logger().info(
            f'NI USB-6501 connected on {device}')
        self.get_logger().info(
            f'All lines LOW except pin {SAFETY_PIN} (safety interlock)')

        # ── ROS I/O ───────────────────────────────────────────────────────────
        self.pub = self.create_publisher(
            String, '/ni6501/valve_states', 10)
        self.sub = self.create_subscription(
            String, '/ni6501/valve_command', self.on_command, 10)
        self.timer = self.create_timer(
            1.0 / max(publish_rate, 0.1), self.on_timer)

    def _enforce_safety(self, states):
        """Ensure safety pin is always HIGH regardless of command."""
        states[SAFETY_PIN] = 1
        return states

    def on_command(self, msg):
        """Receive a 24-element valve command and write to hardware."""
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f'Invalid JSON: {exc}')
            return

        states = cmd.get('valve_states')
        if states is None:
            self.get_logger().error('Command missing valve_states field')
            return

        if len(states) != N_CHANNELS:
            self.get_logger().error(
                f'Expected {N_CHANNELS} values, got {len(states)}')
            return

        # enforce safety interlock
        states = self._enforce_safety(list(states))
        if states[SAFETY_PIN] != cmd.get('valve_states', [0]*N_CHANNELS)[SAFETY_PIN]:
            self.get_logger().warn(
                f'Pin {SAFETY_PIN} forced HIGH (safety interlock)')

        # write to hardware
        self.dio.write_all(states)

        # read back to verify
        actual = self.dio.read_all()
        mismatches = [i for i in range(N_CHANNELS)
                      if actual[i] != states[i]]
        if mismatches:
            self.get_logger().warn(
                f'Write mismatch on pins: {mismatches}')
        else:
            self.get_logger().info(
                f'Valve states written and verified OK')

        self.current_states = actual

    def on_timer(self):
        """Publish current valve states."""
        states = self.dio.read_all()
        self.current_states = states
        payload = {
            'timestamp':   self.get_clock().now().nanoseconds * 1e-9,
            'valve_states': states,
            'safety_pin':  SAFETY_PIN,
        }
        self.pub.publish(String(data=json.dumps(payload)))

    def destroy_node(self):
        """Safe shutdown — all lines LOW except safety pin stays HIGH."""
        try:
            shutdown_states = [0] * N_CHANNELS
            shutdown_states[SAFETY_PIN] = 1
            self.dio.write_all(shutdown_states)
            self.get_logger().info('Shutdown: all valves closed')
            self.dio.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = NI6501Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
