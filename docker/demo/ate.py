#!/usr/bin/env python
# ATE of TUM trajectories against the RTK ground truth (sensor_msgs/NavSatFix in the Groundtruth bag).
# GNSS lat/lon/alt -> local ENU (metres); estimate positions are associated by timestamp
# (linear interpolation of the 100 Hz ground truth) and aligned with Umeyama (SE3, or Sim3 for mono).
# Usage: ate.py gt.bag  name:file.txt:se3|sim3 [...]
from __future__ import print_function
import sys, math
import numpy as np
import rosbag


def load_gt(path):
    t, lla = [], []
    for _, m, _ in rosbag.Bag(path).read_messages(topics=['/gnss_inertial/navsatfix']):
        t.append(m.header.stamp.to_sec()); lla.append((m.latitude, m.longitude, m.altitude))
    t = np.array(t); lla = np.array(lla)
    lat0, lon0, h0 = lla[0]
    R = 6378137.0
    e = np.radians(lla[:, 1] - lon0) * R * math.cos(math.radians(lat0))
    n = np.radians(lla[:, 0] - lat0) * R
    u = lla[:, 2] - h0
    return t, np.stack([e, n, u], 1)


def umeyama(src, dst, scale):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    xs, xd = src - mu_s, dst - mu_d
    C = xd.T.dot(xs) / len(src)
    U, D, Vt = np.linalg.svd(C)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    Rm = U.dot(S).dot(Vt)
    s = np.trace(np.diag(D).dot(S)) / xs.var(0).sum() if scale else 1.0
    tr = mu_d - s * Rm.dot(mu_s)
    return s, Rm, tr


def main():
    tg, pg = load_gt(sys.argv[1])
    print('[ate] ground truth: %d fixes, %.1f s' % (len(tg), tg[-1] - tg[0]))
    for spec in sys.argv[2:]:
        name, path, mode = spec.split(':')
        try:
            est = np.loadtxt(path, ndmin=2)
        except Exception as ex:
            print('[ate] %-22s no trajectory (%s)' % (name, ex)); continue
        if len(est) < 3:
            print('[ate] %-22s too few poses (%d)' % (name, len(est))); continue
        te, pe = est[:, 0], est[:, 1:4]
        ok = (te >= tg[0]) & (te <= tg[-1])
        te, pe = te[ok], pe[ok]
        if len(te) < 3:
            print('[ate] %-22s timestamps do not overlap ground truth' % name); continue
        pgi = np.stack([np.interp(te, tg, pg[:, k]) for k in range(3)], 1)
        s, Rm, tr = umeyama(pe, pgi, mode == 'sim3')
        al = s * pe.dot(Rm.T) + tr
        err = np.linalg.norm(al - pgi, axis=1)
        length = np.sum(np.linalg.norm(np.diff(pgi, axis=0), axis=1))
        print('[ate] %-22s poses=%4d span=%.1fs gt_length=%.1fm align=%s scale=%.3f ATE_RMSE=%.3fm mean=%.3fm max=%.3fm (%.2f%% of length)'
              % (name, len(te), te[-1] - te[0], length, mode, s, np.sqrt((err ** 2).mean()), err.mean(), err.max(),
                 100 * np.sqrt((err ** 2).mean()) / max(length, 1e-9)))
        np.savetxt(path.replace('.txt', '_aligned_vs_gt.txt'), np.column_stack([te, al, pgi]), fmt='%.6f',
                   header='t est_aligned_xyz gt_enu_xyz')


if __name__ == '__main__':
    main()
