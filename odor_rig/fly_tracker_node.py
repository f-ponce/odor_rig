"""
fly_tracker_node.py
-------------------
ROS 2 Humble node that:
  - Loads tunnel layout from ~/.ros/tunnel_layout.json if it exists
    (written by tunnel_detector_node — works even after that node is killed)
  - Falls back to waiting for /tunnel_detector/tunnels topic if no file found
  - Subscribes to the camera image
  - Detects up to one fly per tunnel using adaptive thresholding
  - Draws live viewer with:
      * Red box   = tunnel, no fly detected
      * Green box = tunnel, fly detected
      * Dot + orientation line on each detected fly
      * HUD (flies, frame, time, fps) top-left
  - Publishes one JSON detection message per frame on
    /fly_tracker/detections  containing all 15 tunnel states

Kill with Ctrl+C.
"""

import json
import pathlib
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

# ── tracking constants ─────────────────────────────────────────────────────────
FLY_AREA_MIN   = 200    # px² — blobs smaller than this are noise/dust, not flies
FLY_AREA_MAX   = 3000   # px² — blobs larger than this are shadows or merged objects
FLY_ASPECT_MAX = 4.0    # max ratio of long/short axis — rejects thin wall fragments
                         # flies are ~2:1 to 3:1; walls are 20:1+; 4.0 separates them
ADAPT_BLOCK    = 41     # neighborhood size (px) for adaptive threshold — must be odd
                         # each pixel is compared to the mean of its NxN neighborhood
ADAPT_C        = 17     # how many gray levels darker than local mean = fly pixel
                         # main tuning knob: raise if false positives, lower if flies missed
LINE_HALF_LEN  = 18     # cosmetic only — half-length in px of orientation line in viewer

# ── display constants ──────────────────────────────────────────────────────────
FONT       = cv2.FONT_HERSHEY_SIMPLEX
FONT_SCALE = 0.7
THICKNESS  = 1
WHITE      = (255, 255, 255)
GREEN      = (0, 255, 0)
RED        = (0, 0, 255)
GRAY       = (160, 160, 160)
YELLOW     = (0, 215, 255)


class FlyTrackerNode(Node):

    def __init__(self):
        super().__init__('fly_tracker')

        self.declare_parameter('image_topic',  '/camera_driver/image_raw')
        self.declare_parameter('tunnel_topic', '/tunnel_detector/tunnels')
        self.declare_parameter('fly_area_min',  FLY_AREA_MIN)
        self.declare_parameter('fly_area_max',  FLY_AREA_MAX)
        self.declare_parameter('adapt_block',   ADAPT_BLOCK)
        self.declare_parameter('adapt_c',       ADAPT_C)

        image_topic       = self.get_parameter('image_topic').value
        tunnel_topic      = self.get_parameter('tunnel_topic').value
        self.fly_area_min = self.get_parameter('fly_area_min').value
        self.fly_area_max = self.get_parameter('fly_area_max').value
        self.adapt_block  = self.get_parameter('adapt_block').value
        self.adapt_c      = self.get_parameter('adapt_c').value

        self.bridge      = CvBridge()
        self.tunnels     = None
        self.frame_count = 0
        self.start_time  = None
        self.frame_times = []

        # try loading tunnel layout from file first
        layout_path = pathlib.Path('/home/fponce/work_dir/odor_rig_config_n_data') / 'tunnel_layout.json'
        if layout_path.exists():
            self.tunnels = json.loads(layout_path.read_text())
            self.get_logger().info(
                f'Loaded tunnel layout from {layout_path} '
                f'({len(self.tunnels)} tunnels)')
        else:
            self.get_logger().info(
                f'No saved layout found — waiting for tunnel topic')

        # match latched QoS of tunnel detector
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.sub_tunnels = self.create_subscription(
            String, tunnel_topic, self.on_tunnels, latched_qos)
        self.sub_image = self.create_subscription(
            Image, image_topic, self.on_image, 10)
        self.pub_detections = self.create_publisher(
            String, '/fly_tracker/detections', 10)

        cv2.namedWindow('Fly Tracker', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Fly Tracker', 1200, 400)
        self.get_logger().info(
            f'Fly tracker started — waiting for tunnel layout on {tunnel_topic}')

    def on_tunnels(self, msg):
        self.tunnels = json.loads(msg.data)
        self.get_logger().info(
            f'Received {len(self.tunnels)} tunnel boundaries — tracking started.')

    def detect_fly(self, gray, tunnel):
        x1 = max(0, tunnel['x1'])
        x2 = min(gray.shape[1], tunnel['x2'])
        y1 = max(0, tunnel.get('y1', 0))
        y2 = min(gray.shape[0], tunnel.get('y2', gray.shape[0]))
        strip = gray[y1:y2, x1:x2]
        if strip.shape[1] < 5 or strip.shape[0] < 5:
            return None

        block = self.adapt_block
        if block >= strip.shape[1]:
            block = max(3, (strip.shape[1] // 2) * 2 - 1)

        thresh = cv2.adaptiveThreshold(
            strip, 255,
            cv2.ADAPTIVE_THRESH_MEAN_C,
            cv2.THRESH_BINARY_INV,
            block, self.adapt_c)

        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN,  kernel)
        thresh = cv2.morphologyEx(thresh, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(
            thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best       = None
        best_area  = 0
        best_angle = None

        for c in contours:
            area = cv2.contourArea(c)
            if area < self.fly_area_min or area > self.fly_area_max:
                continue
            angle = None
            if len(c) >= 5:
                _, (axis1, axis2), angle_cv = cv2.fitEllipse(c)
                # when axis2 > axis1, fitEllipse angle is along the minor axis
                # subtract 90 to get the major axis angle
                if axis2 > axis1:
                    angle_cv = angle_cv - 90.0
                    if angle_cv < 0.0:
                        angle_cv += 180.0
                major = max(axis1, axis2)
                minor = min(axis1, axis2)
                if minor > 0 and (major / minor) > FLY_ASPECT_MAX:
                    continue
                angle = float(angle_cv)
            if area > best_area:
                best_area  = area
                best       = c
                best_angle = angle

        if best is None:
            return None
        M = cv2.moments(best)
        if M['m00'] == 0:
            return None

        cx = M['m10'] / M['m00'] + x1
        cy = M['m01'] / M['m00'] + y1
        return {'cx': float(cx), 'cy': float(cy),
                'area': float(best_area), 'angle': best_angle}

    def on_image(self, msg):
        # ── waiting state ──────────────────────────────────────────────────────
        if self.tunnels is None:
            gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            display = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            cv2.putText(display, 'Waiting for tunnel layout…',
                        (20, 40), FONT, 0.7, WHITE, 1)
            cv2.imshow('Fly Tracker', display)
            cv2.waitKey(1)
            return

        # ── timing ────────────────────────────────────────────────────────────
        now = time.monotonic()
        if self.start_time is None:
            self.start_time = now
        elapsed = now - self.start_time
        self.frame_times.append(now)
        if len(self.frame_times) > 30:
            self.frame_times.pop(0)
        fps = ((len(self.frame_times) - 1) /
               (self.frame_times[-1] - self.frame_times[0])
               if len(self.frame_times) >= 2 else 0.0)

        gray = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        self.frame_count += 1

        # ── detect ────────────────────────────────────────────────────────────
        results    = []
        n_detected = 0

        for tunnel in self.tunnels:
            fly = self.detect_fly(gray, tunnel)
            if fly:
                n_detected += 1
                results.append({
                    'tunnel_id': tunnel['id'],
                    'detected':  True,
                    'cx':        round(fly['cx'],    1),
                    'cy':        round(fly['cy'],    1),
                    'angle':     round(fly['angle'], 2) if fly['angle'] is not None else None,
                    'area':      round(fly['area'],  1),
                })
            else:
                results.append({
                    'tunnel_id': tunnel['id'],
                    'detected':  False,
                    'cx':        None,
                    'cy':        None,
                    'angle':     None,
                    'area':      None,
                })

        # ── publish ───────────────────────────────────────────────────────────
        stamp = msg.header.stamp
        payload = {
            'timestamp': stamp.sec + stamp.nanosec * 1e-9,
            'frame':     self.frame_count,
            'tunnels':   results,
        }
        self.pub_detections.publish(String(data=json.dumps(payload)))

        # ── draw ──────────────────────────────────────────────────────────────
        display = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        h = display.shape[0]

        for tunnel, result in zip(self.tunnels, results):
            x1, x2, tid = tunnel['x1'], tunnel['x2'], tunnel['id']
            y1 = tunnel.get('y1', 0)
            y2 = tunnel.get('y2', h)
            cx_t  = (x1 + x2) // 2
            color = GREEN if result['detected'] else RED

            # tunnel box with y crop
            cv2.rectangle(display, (x1, y1), (x2, y2), color, 1)

            # tunnel ID
            cv2.putText(display, str(tid), (cx_t - 5, y1 - 10),
                        FONT, FONT_SCALE, color, THICKNESS)

            # fly dot + orientation line
            if result['detected']:
                fx, fy = int(result['cx']), int(result['cy'])
                cv2.circle(display, (fx, fy), 5, GREEN, -1)
                cv2.circle(display, (fx, fy), 6, WHITE,  1)
                if result['angle'] is not None:
                    angle_rad = np.deg2rad(result['angle'])
                    dx = int(LINE_HALF_LEN * np.cos(angle_rad))
                    dy = int(LINE_HALF_LEN * np.sin(angle_rad))
                    cv2.line(display,
                             (fx - dx, fy - dy),
                             (fx + dx, fy + dy),
                             YELLOW, 2)

        # ── HUD ───────────────────────────────────────────────────────────────
        for i, line in enumerate([
            f'Flies:  {n_detected}/{len(self.tunnels)}',
            f'Frame:  {self.frame_count}',
            f'Time:   {elapsed:.1f} s',
            f'FPS:    {fps:.1f}',
        ]):
            cv2.putText(display, line, (8, 20 + i * 20),
                        FONT, FONT_SCALE, WHITE, THICKNESS)

        cv2.imshow('Fly Tracker', display)
        cv2.waitKey(1)

    def destroy_node(self):
        cv2.destroyAllWindows()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = FlyTrackerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
