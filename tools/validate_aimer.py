#!/usr/bin/env python3
"""Offline check of an Aimer /ft/target CSV.

Generate the CSV with:
  python3 tools/check_target.py --duration 30 --csv /tmp/target.csv

The script reports whether the recording contains a real face change
(aim_face_id changes while the target id stays constant), plus rotation state
and prediction errors.  It does not create ground truth by itself.
"""
import argparse
import csv
import math
import sys


def f(row, key, default=0.0):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return default


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', required=True)
    ap.add_argument('--omega-min', type=float, default=0.10,
                    help='abs(omega) considered a real rotation')
    args = ap.parse_args()

    with open(args.csv, newline='') as fh:
        rows = list(csv.DictReader(fh))
    active = [r for r in rows if str(r.get('has_target', '')).lower() == 'true']
    print('rows:', len(rows), 'active:', len(active))
    if not active:
        raise SystemExit('no has_target=true rows')

    ids = sorted({r.get('id') for r in active})
    face_changes = []
    id_changes = []
    prev = None
    for r in active:
        face = r.get('aim_face', r.get('pred_face', '0'))
        rid = r.get('id')
        if prev is not None:
            if face != prev.get('aim_face', prev.get('pred_face', '0')):
                face_changes.append((prev, r))
            if rid != prev.get('id'):
                id_changes.append((prev, r))
        prev = r

    max_abs_omega = max(abs(f(r, 'omega')) for r in active)
    states = sorted({int(f(r, 'rotation_state')) for r in active})
    vis = [f(r, 'aim_visibility') for r in active]
    le = [f(r, 'linear_error') for r in active]
    re = [f(r, 'rotation_error') for r in active]
    stable_face_changes = sum(
        1 for a, b in face_changes if a.get('id') == b.get('id'))

    print('ids:', ids)
    print('id changes:', len(id_changes))
    print('aim_face changes:', len(face_changes),
          '(same-id:', stable_face_changes, ')')
    print('max |omega|: %.3f rad/s' % max_abs_omega)
    print('rotation states:', states)
    print('aim visibility avg: %.3f' % (sum(vis) / len(vis)))
    print('linear error avg: %.4f m' % (sum(le) / len(le)))
    print('rotation error avg: %.4f m' % (sum(re) / len(re)))

    print('\n--- checks ---')
    if max_abs_omega < args.omega_min:
        print('WARN: no significant rotation in this recording '
              '(max|omega| < %.2f)' % args.omega_min)
    else:
        print('OK: non-trivial omega present')
    if not face_changes:
        print('WARN: no aim_face change: this is not a face-switch validation')
    else:
        print('OK: face changes detected')
    if stable_face_changes:
        print('OK: at least one face change kept the same target id')
    else:
        print('WARN: no face change with stable id')
    if states and any(s in (1, 2) for s in states):
        print('OK: coming/leaving state observed')
    else:
        print('WARN: no coming/leaving state observed')
    if any(not math.isfinite(x) for x in le + re + vis):
        print('FAIL: non-finite values')
        return 1
    print('PASS: no non-finite values')
    return 0


if __name__ == '__main__':
    sys.exit(main())
