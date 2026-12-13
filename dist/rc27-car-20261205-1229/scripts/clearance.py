#!/usr/bin/env python3
"""极坐标净空图：每个方位最近障碍有多远。比散点图好读。"""
import argparse
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from livox_ros_driver2.msg import CustomMsg

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


class Grab(Node):
    def __init__(self, target):
        super().__init__('polar_probe')
        self.target = target
        self.frames = []
        self.create_subscription(CustomMsg, '/livox/lidar', self.cb, 10)

    def cb(self, msg):
        if len(self.frames) >= self.target:
            return
        s = self.frames
        s.append(np.array([[p.x, p.y, p.z] for p in msg.points], dtype=np.float32))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--frames', type=int, default=60)
    ap.add_argument('--bins', type=int, default=72)
    ap.add_argument('--self-radius', type=float, default=0.60)
    ap.add_argument('--band-lo', type=float, default=0.10)
    ap.add_argument('--band-hi', type=float, default=1.20)
    ap.add_argument('--rmax', type=float, default=6.0)
    ap.add_argument('--out', default='/tmp/clearance_polar.png')
    args = ap.parse_args()

    rclpy.init()
    n = Grab(args.frames)
    while len(n.frames) < args.frames and rclpy.ok():
        rclpy.spin_once(n, timeout_sec=1.0)
    pts = np.vstack(n.frames).astype(np.float64)
    rclpy.shutdown()
    if np.abs(pts).max() > 100:
        pts *= 0.001

    z = pts[:, 2]
    h, e = np.histogram(z, bins=200)
    floor = (e[h.argmax()] + e[h.argmax() + 1]) / 2.0
    dz = z - floor
    body = pts[(dz > args.band_lo) & (dz < args.band_hi)]
    r = np.hypot(body[:, 0], body[:, 1])
    body = body[r > args.self_radius]
    r = r[r > args.self_radius]

    az = (np.degrees(np.arctan2(body[:, 1], body[:, 0])) + 360.0) % 360.0
    step = 360.0 / args.bins
    clear = np.full(args.bins, np.nan)
    for b in range(args.bins):
        m = (az // step).astype(int) % args.bins == b
        if m.sum() >= 3:                      # 至少 3 点才算有回波
            clear[b] = min(r[m].min(), args.rmax)

    th = np.radians(np.arange(args.bins) * step + step / 2)
    fig = plt.figure(figsize=(10, 10))
    ax = fig.add_subplot(111, projection='polar')
    ax.set_theta_zero_location('E')           # 0° 指向 +x
    ax.set_theta_direction(1)                 # 逆时针
    ax.set_rlim(0, args.rmax)
    ax.set_rticks([1, 2, 3, 4, 5, 6])
    ax.set_rlabel_position(112)
    ax.grid(alpha=0.35)

    ok = np.isfinite(clear)
    colors = ['#d1242f' if d < 1.0 else '#bf8700' if d < 2.0 else '#2ea043'
              for d in clear[ok]]
    ax.bar(th[ok], clear[ok], width=np.radians(step) * 0.95,
           color=colors, alpha=0.85, edgecolor='none')
    # 无回波方位画个短灰条表示空白
    ax.bar(th[~ok], np.full((~ok).sum(), args.rmax * 0.98),
           width=np.radians(step) * 0.95, color='#eaeef2', alpha=0.6, edgecolor='none')

    # 自车
    ax.bar([0], [0.42], width=np.radians(360), color='#d94f2b', alpha=0.9, zorder=3)
    ax.annotate('+x', xy=(np.radians(0), args.rmax * 0.98), fontsize=13,
                ha='center', va='center', color='k', weight='bold')

    for lab, a in [('FRONT', 0), ('L-F', 45), ('LEFT', 90), ('L-B', 135),
                   ('BACK', 180), ('R-B', 225), ('RIGHT', 270), ('R-F', 315)]:
        ax.text(np.radians(a), args.rmax * 1.10, f'{lab}\n{a}°',
                fontsize=10, ha='center', va='center')

    f = clear[ok]
    ax.set_title(f'Clearance vs bearing  (band {args.band_lo:.1f}-{args.band_hi:.1f} m, '
                 f'self {args.self_radius:.2f} m removed)\n'
                 f'nearest {f.min():.2f} m   median {np.median(f):.2f} m   '
                 f'farthest {min(f.max(), args.rmax):.2f} m',
                 fontsize=12, pad=30)
    fig.tight_layout()
    fig.savefig(args.out, dpi=125, bbox_inches='tight')
    print(f'已保存 {args.out}')

    print('\nBearing  Clearance  Verdict')
    print('-' * 34)
    for b in range(0, args.bins, 2):
        a = b * step + step / 2
        d = clear[b]
        tag = 'DANGER' if (np.isfinite(d) and d < 1.0) else \
              'tight' if (np.isfinite(d) and d < 2.0) else \
              'open' if np.isfinite(d) else 'no-echo'
        print(f'{a:>4.0f}°  {("—" if not np.isfinite(d) else "%.2f m" % d):>7}   {tag}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
