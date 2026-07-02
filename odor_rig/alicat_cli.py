"""
alicat_cli.py
-------------
Quick command-line tool to test the alicat_node ROS 2 node.
No need to write a full node — just publishes commands and echoes readings.

Usage examples:
    # monitor readings
    python3 alicat_cli.py --monitor

    # set A and B to 1.5 SCCM, C and D to 0
    python3 alicat_cli.py --set A:1.5 B:1.5 C:0 D:0

    # set all to zero (safe shutdown)
    python3 alicat_cli.py --set A:0 B:0 C:0 D:0

    # set then monitor
    python3 alicat_cli.py --set A:1.5 B:1.5 C:0.5 D:0.5 --monitor
"""

import argparse
import json
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class AlicatCLI(Node):

    def __init__(self, setpoints=None, monitor=False):
        super().__init__('alicat_cli')
        self.setpoints = setpoints
        self.monitor   = monitor
        self.sent      = False

        self.pub = self.create_publisher(String, '/alicat/command', 10)
        self.sub = self.create_subscription(
            String, '/alicat/readings', self.on_reading, 10)

        # give the publisher time to connect before sending
        self.timer = self.create_timer(1.5, self.on_timer)

    def on_timer(self):
        if self.setpoints and not self.sent:
            cmd = json.dumps({'setpoints': self.setpoints})
            self.pub.publish(String(data=cmd))
            print(f'\nSent command: {self.setpoints}')
            self.sent = True
            # cancel timer — command sent, now wait for reading
            self.timer.cancel()

    def on_reading(self, msg):
        # if we sent a command, only print reading AFTER it was sent
        if self.setpoints and not self.sent:
            return   # skip readings before command is sent

        data = json.loads(msg.data)
        readings = data.get('readings', [])

        print(f"\n── Alicat readings ──────────────────────────────────")
        for r in readings:
            if 'error' in r:
                print(f"  {r['address']}: ERROR — {r['error']}")
            else:
                print(f"  {r['address']}  "
                      f"flow={r['mass_flow']:.4f} SCCM  "
                      f"setpoint={r['setpoint_sccm']:.4f} SCCM  "
                      f"({r['capacity_sccm']:.0f} SCCM MFC)  "
                      f"P={r['pressure']:.2f}  T={r['temperature']:.1f}°C")

        if not self.monitor:
            # print one reading then exit
            raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description='Alicat ROS node CLI tester')
    parser.add_argument('--set', nargs='+', metavar='A:1.5',
                        help='Set setpoints in SCCM, e.g. --set A:1.5 B:1.5 C:0 D:0')
    parser.add_argument('--monitor', action='store_true',
                        help='Keep printing readings until Ctrl+C')
    args = parser.parse_args()

    setpoints = None
    if args.set:
        setpoints = {}
        for item in args.set:
            try:
                addr, val = item.split(':')
                setpoints[addr.strip().upper()] = float(val.strip())
            except ValueError:
                print(f"ERROR: bad format '{item}' — use A:1.5")
                sys.exit(1)

    if not setpoints and not args.monitor:
        parser.print_help()
        sys.exit(0)

    rclpy.init()
    node = AlicatCLI(setpoints=setpoints, monitor=args.monitor)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
