#!/usr/bin/env python3
"""Quick /ft/target statistics for PDF item 9 validation."""
import argparse
import math
import time
import rospy
from ft_tracker.msg import Target
from visualization_msgs.msg import Marker


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--duration', type=float, default=20.0)
    ap.add_argument('--csv')
    args = ap.parse_args()

    stats = {'n': 0, 'active': 0, 'tracking': 0, 'markers': 0,
             'ids': [], 'bad': 0, 'omega': [], 'err_l': [], 'err_r': [],
             'pred_faces': set(), 'aim_faces': set(), 'states': set(),
             'visibility': [], 'visibility_rate': []}
    rows = []

    def cb(m):
        stats['n'] += 1
        if m.has_target:
            stats['active'] += 1
        if m.tracking:
            stats['tracking'] += 1
        if m.id not in stats['ids']:
            stats['ids'].append(m.id)
        vals = [m.car_center.x, m.car_center.y, m.car_center.z,
                m.phase, m.omega, m.position_predict.x,
                m.position_predict.y, m.position_predict.z]
        if any(not math.isfinite(v) for v in vals):
            stats['bad'] += 1
        if m.has_target:
            stats['omega'].append(m.omega)
            stats['pred_faces'].add(m.predicted_face_id)
            stats['aim_faces'].add(m.aim_face_id)
            stats['states'].add(m.rotation_state)
            stats['visibility'].append(m.aim_visibility)
            stats['visibility_rate'].append(m.visibility_rate)
            stats['err_l'].append(m.linear_error)
            stats['err_r'].append(m.rotation_error)
        if args.csv:
            rows.append([m.header.stamp.to_sec(), m.id, m.has_target,
                         m.tracking, m.car_center.x, m.car_center.y,
                         m.car_center.z, m.phase, m.omega,
                         m.position_predict.x, m.position_predict.y,
                         m.position_predict.z, m.predicted_face_id,
                         m.aim_face_id, m.aim_visibility, m.visibility_rate,
                         m.rotation_state, m.linear_error, m.rotation_error])

    def marker_cb(_):
        stats['markers'] += 1

    rospy.init_node('check_target', anonymous=True)
    rospy.Subscriber('/ft/target', Target, cb, queue_size=100)
    rospy.Subscriber('/ft/target/marker', Marker, marker_cb, queue_size=100)
    time.sleep(args.duration)

    def avg(xs):
        return sum(xs) / len(xs) if xs else float('nan')
    print('target messages:', stats['n'])
    print('has_target:', stats['active'], 'tracking:', stats['tracking'])
    print('ids:', stats['ids'])
    print('omega rad/s: min %.3f max %.3f avg %.3f' %
          (min(stats['omega']) if stats['omega'] else float('nan'),
           max(stats['omega']) if stats['omega'] else float('nan'),
           avg(stats['omega'])))
    print('predicted faces seen:', sorted(stats['pred_faces']))
    print('aim faces seen:', sorted(stats['aim_faces']))
    print('rotation states seen:', sorted(stats['states']))
    print('aim visibility avg: %.3f' % avg(stats['visibility']))
    print('visibility rate avg: %.3f 1/s' % avg(stats['visibility_rate']))
    print('linear error avg: %.4f m' % avg(stats['err_l']))
    print('rotation error avg: %.4f m' % avg(stats['err_r']))
    print('marker messages:', stats['markers'])
    print('non-finite samples:', stats['bad'])

    if args.csv:
        import csv
        with open(args.csv, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['stamp', 'id', 'has_target', 'tracking',
                        'cx', 'cy', 'cz', 'phase', 'omega',
                        'px', 'py', 'pz', 'pred_face', 'aim_face',
                        'aim_visibility', 'visibility_rate', 'rotation_state',
                        'linear_error', 'rotation_error'])
            w.writerows(rows)


if __name__ == '__main__':
    main()
