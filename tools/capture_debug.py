#!/usr/bin/env python3
"""Save one /ft/debug/image or Image topic frame closest to a target stamp.

Usage:
  python3 tools/capture_debug.py --topic /ft/debug/image --stamp 123.456 \
      --output /tmp/frame.png --tolerance 0.05 --timeout 15
"""
import argparse
import time
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--topic', required=True)
    ap.add_argument('--stamp', type=float, required=True)
    ap.add_argument('--output', required=True)
    ap.add_argument('--tolerance', type=float, default=0.05)
    ap.add_argument('--timeout', type=float, default=20.0)
    args = ap.parse_args()

    bridge = CvBridge()
    best = [None]  # (abs_diff, stamp, cv_image)
    start = time.time()

    def cb(msg):
        diff = abs(msg.header.stamp.to_sec() - args.stamp)
        if diff > args.tolerance:
            return
        if best[0] is None or diff < best[0][0]:
            best[0] = (diff, msg.header.stamp.to_sec(),
                       bridge.imgmsg_to_cv2(msg, 'bgr8'))

    rospy.init_node('capture_debug', anonymous=True)
    rospy.Subscriber(args.topic, Image, cb, queue_size=10)
    while not rospy.is_shutdown() and time.time() - start < args.timeout:
        if best[0] is not None:
            # give the other topic a short chance to deliver the same frame
            time.sleep(0.05)
            break
        time.sleep(0.02)

    if best[0] is None:
        raise SystemExit('no frame within %.3f s of %.6f on %s' %
                         (args.tolerance, args.stamp, args.topic))
    diff, stamp, img = best[0]
    cv2.imwrite(args.output, img)
    print('saved %s stamp=%.6f diff=%.6f' % (args.output, stamp, diff))


if __name__ == '__main__':
    main()
