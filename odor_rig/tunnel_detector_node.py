"""
tunnel_detector_node.py
-----------------------
ROS 2 Humble node that:
  1. Grabs the first camera frame
  2. Auto-detects N_TUNNELS tunnel regions from the column-mean profile
  3. Shows a confirmation image with tunnel boxes overlaid
  4. Waits for you to press ENTER to confirm (or Q to abort)
  5. Publishes the tunnel layout as a latched JSON string on
     /tunnel_detector/tunnels  (transient-local QoS so the tracker
     receives it even if it connects later)
  6. Closes the preview window and keeps the publisher alive

Kill with Ctrl+C.
"""

import json
import sys
import pathlib

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from scipy.ndimage import uniform_filter1d
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge

# ── constants ──────────────────────────────────────────────────────────────────
N_TUNNELS        = 15
MIN_TUNNEL_WIDTH = 35    # px — reject narrow gaps
HORIZ_THRESH     = 0.50  # brightness threshold for tunnel interior (0-1)
VERT_THRESH      = 0.70  # vertical profile threshold — matches MATLAB verticalthresh default
LP_SIZE          = 100   # lowpass window — larger = removes more brightness gradient

FONT       = cv2.FONT_HERSHEY_SIMPLEX
FONT_SCALE = 1.0
THICKNESS  = 2
WHITE      = (255, 255, 255)
GREEN      = (0, 255, 0)
RED        = (0, 0, 255)
GRAY       = (160, 160, 160)

layout_path = pathlib.Path('/home/fponce/work_dir/odor_rig_config_n_data') / 'tunnel_layout.json'


def detect_tunnels(gray, n_tunnels=N_TUNNELS, min_width=MIN_TUNNEL_WIDTH):
    """Return list of tunnel dicts sorted by x position.

    Full port of MATLAB findarenas 2D approach including vertical crop:
      1. Median column profile → bandpass → threshold bright columns
      2. Mask full 2D image with bright columns
      3. Row-mean profile on masked image → find vertical tunnel extent
         (MATLAB's vprofile step — crops dark top/bottom bands)
      4. Apply vertical mask, then connectedComponentsWithStats
         → true 2D bounding box per tunnel, handles slant
      5. Filter by size, keep n_tunnels largest by area
    """
    img_h, img_w = gray.shape

    # 1. column profile → bandpass → threshold
    hline      = np.median(gray, axis=0).astype(np.float32)
    hline_norm = hline / 255.0
    hline_lp   = uniform_filter1d(hline_norm, size=min(LP_SIZE, len(hline_norm)//2*2-1))
    hline_hp   = hline_norm - hline_lp
    hline_filt = uniform_filter1d(hline_hp, size=min(100, len(hline_hp)//4*2-1))
    fmin, fmax = hline_filt.min(), hline_filt.max()
    if fmax > fmin:
        hline_filt = (hline_filt - fmin) / (fmax - fmin)
    col_mask = (hline_filt > HORIZ_THRESH).astype(np.uint8)

    # 2. mask full 2D image with bright columns
    masked = (gray * col_mask[np.newaxis, :]).astype(np.uint8)

    # 3. row-mean profile → find vertical tunnel extent
    # Port of MATLAB: highpass(vprofile, 0.00001) which finds the
    # sharp rise at top and fall at bottom of the tunnel interior
    row_mean   = np.mean(masked, axis=1).astype(np.float32)
    vprofile   = row_mean / (row_mean.max() + 1e-6)

    # extremely wide lowpass to get DC trend (MATLAB cutoff=0.00001)
    lp_size    = min(img_h - 2, 699)
    if lp_size % 2 == 0:
        lp_size -= 1
    vprofile_lp   = uniform_filter1d(vprofile, size=lp_size)
    vprofile_hp   = vprofile - vprofile_lp
    vprofile_cent = vprofile_hp - vprofile_hp.min()
    vprofile_cent = vprofile_cent / (vprofile_cent.max() + 1e-6)

    # threshold at VERT_THRESH, fill between first and last bright row
    bright_idx = np.where(vprofile_cent > VERT_THRESH)[0]
    if len(bright_idx) >= 2:
        y1_crop = int(bright_idx[0])
        y2_crop = int(bright_idx[-1])
    else:
        y1_crop, y2_crop = 0, img_h

    # 4. apply vertical mask
    masked[:y1_crop, :] = 0
    masked[y2_crop:,  :] = 0

    _, binary = cv2.threshold(masked, 30, 255, cv2.THRESH_BINARY)
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(binary)

    tunnels = []
    for i in range(1, num_labels):
        x1     = int(stats[i, cv2.CC_STAT_LEFT])
        y1     = int(stats[i, cv2.CC_STAT_TOP])
        tw     = int(stats[i, cv2.CC_STAT_WIDTH])
        th     = int(stats[i, cv2.CC_STAT_HEIGHT])
        area   = int(stats[i, cv2.CC_STAT_AREA])
        x2     = x1 + tw
        y2     = y1 + th
        if tw >= min_width and th > img_h * 0.3:
            tunnels.append({
                'x1': max(0, x1), 'x2': min(img_w, x2),
                'y1': max(0, y1), 'y2': min(img_h, y2),
                'width': tw, 'area': area,
            })

    # keep n_tunnels largest by area, re-sort by x, assign IDs
    tunnels = sorted(tunnels, key=lambda t: t['area'], reverse=True)
    tunnels = tunnels[:n_tunnels]
    tunnels = sorted(tunnels, key=lambda t: t['x1'])
    for i, t in enumerate(tunnels):
        t['id'] = i
        del t['area']
    return tunnels


def draw_confirmation(gray, tunnels):
    """Draw tunnel boxes on a colour copy of the frame for confirmation."""
    display = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
    h = display.shape[0]

    for t in tunnels:
        x1, x2, tid = t['x1'], t['x2'], t['id']
        y1 = t.get('y1', 0)
        y2 = t.get('y2', h)
        cx = (x1 + x2) // 2

        # box around tunnel interior (with y crop)
        cv2.rectangle(display, (x1, y1), (x2, y2), GREEN, 2)

        # tunnel ID centred at top of box
        label = str(tid)
        cv2.putText(display, label, (cx - 5, y1 + 35),
                    FONT, FONT_SCALE, WHITE, THICKNESS)

    # instruction banner at bottom
    msg = f'Detected {len(tunnels)}/{N_TUNNELS} tunnels   ' \
          f'ENTER = confirm   Q = abort'
    cv2.putText(display, msg, (10, h - 10),
                FONT, FONT_SCALE, WHITE, 1)
    return display


class TunnelDetectorNode(Node):

    def __init__(self):
        super().__init__('tunnel_detector')

        self.declare_parameter('image_topic', '/camera_driver/image_raw')
        self.declare_parameter('n_tunnels',    N_TUNNELS)

        image_topic    = self.get_parameter('image_topic').value
        self.n_tunnels = self.get_parameter('n_tunnels').value

        self.bridge   = CvBridge()
        self.done     = False   # set True once tunnels published

        # latched publisher — transient local so late subscribers get the msg
        latched_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub = self.create_publisher(
            String, '/tunnel_detector/tunnels', latched_qos)

        self.sub = self.create_subscription(
            Image, image_topic, self.on_image, 10)

        cv2.namedWindow('Tunnel Detector', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('Tunnel Detector', 1600, 500)
        self.get_logger().info(
            f'Tunnel detector started — waiting for first frame on {image_topic}')

    def on_image(self, msg):
        if self.done:
            return   # already published, ignore further frames

        gray    = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
        tunnels = detect_tunnels(gray, n_tunnels=self.n_tunnels)

        found = len(tunnels)
        self.get_logger().info(f'Detected {found} tunnels.')
        if found < self.n_tunnels:
            self.get_logger().warn(
                f'Only {found}/{self.n_tunnels} tunnels found — '
                f'check lighting or MIN_TUNNEL_WIDTH')

        # show confirmation image
        preview = draw_confirmation(gray, tunnels)
        cv2.imshow('Tunnel Detector', preview)

        self.get_logger().info(
            'Preview open — press ENTER in the image window to confirm, '
            'Q to abort.')

        while True:
            key = cv2.waitKey(50) & 0xFF
            if key == 13 or key == ord('\r') or key == ord('\n'):
                # confirmed
                break
            elif key == ord('q') or key == ord('Q'):
                self.get_logger().error('Aborted by user.')
                cv2.destroyAllWindows()
                raise SystemExit(1)

        # publish latched tunnel layout including y crop
        payload = [{'id': t['id'],
                    'x1': t['x1'], 'x2': t['x2'],
                    'y1': t.get('y1', 0), 'y2': t.get('y2', gray.shape[0])}
                   for t in tunnels]
        self.pub.publish(String(data=json.dumps(payload)))
        self.get_logger().info(
            f'Published {len(tunnels)} tunnel boundaries on '
            f'/tunnel_detector/tunnels')

        # save to disk so tracker can load it even after this node dies
        layout_path.parent.mkdir(parents=True, exist_ok=True)
        layout_path.write_text(json.dumps(payload, indent=2))
        self.get_logger().info(f'Layout saved to {layout_path}')

        cv2.destroyAllWindows()
        self.done = True
        self.get_logger().info(
            'Tunnel layout published and saved. '
            'You can now start fly_tracker_node.py')


def main(args=None):
    rclpy.init(args=args)
    node = TunnelDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
