#!/usr/bin/env python3
"""Evaluate a replayed_*.bag written by aaucns_rio(_fg)_replay_node.

Reads the estimator output (/pose, geometry_msgs/PoseWithCovarianceStamped)
and the ground truth that the replay node copies through
(/twins_cns4/vrpn_client/raw_pose, geometry_msgs/PoseStamped), associates them
by timestamp, aligns the estimate to the ground truth with a rigid SE(3)
Umeyama fit (like `evo_ape -a`), and prints ATE RMSE, final position error
and trajectory length. Writes the estimate and GT as TUM text files.

usage: eval_traj.py <replayed.bag> <label> <out_dir>
"""
import sys
import numpy as np
import rosbag

bag_path, label, out_dir = sys.argv[1], sys.argv[2], sys.argv[3]
EST, GT = "/pose", "/twins_cns4/vrpn_client/raw_pose"

est, gt = [], []
with rosbag.Bag(bag_path) as bag:
    for topic, m, _ in bag.read_messages(topics=[EST, GT]):
        if topic == EST:
            p, q = m.pose.pose.position, m.pose.pose.orientation
        else:
            p, q = m.pose.position, m.pose.orientation
        row = (m.header.stamp.to_sec(), p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        (est if topic == EST else gt).append(row)

est = np.array(sorted(est)); gt = np.array(sorted(gt))
for name, arr in (("est", est), ("gt", gt)):
    np.savetxt("%s/%s_%s_tum.txt" % (out_dir, label, name), arr, fmt="%.9f")
print("[eval] %s: %d estimated poses, %d ground-truth poses" % (label, len(est), len(gt)))
if len(est) < 10 or len(gt) < 10:
    print("[eval] %s: too few poses" % label); print("[eval] %s ATE_RMSE nan" % label); sys.exit(0)
if not np.all(np.isfinite(est[:, 1:4])):
    print("[eval] %s: non-finite estimate" % label); print("[eval] %s ATE_RMSE nan" % label); sys.exit(0)

# Associate each estimate with the nearest GT sample (max 20 ms apart).
idx = np.clip(np.searchsorted(gt[:, 0], est[:, 0]), 1, len(gt) - 1)
left_closer = (est[:, 0] - gt[idx - 1, 0]) < (gt[idx, 0] - est[:, 0])
idx = np.where(left_closer, idx - 1, idx)
ok = np.abs(gt[idx, 0] - est[:, 0]) < 0.02
P, Q = est[ok, 1:4], gt[idx[ok], 1:4]
print("[eval] %s: %d associated pairs over %.1f s" % (label, len(P), est[ok, 0][-1] - est[ok, 0][0]))

# Rigid Umeyama alignment (no scale).
mp, mq = P.mean(0), Q.mean(0)
U, _, Vt = np.linalg.svd((Q - mq).T @ (P - mp))
S = np.eye(3); S[2, 2] = np.sign(np.linalg.det(U @ Vt))
R = U @ S @ Vt; t = mq - R @ mp
Pa = (R @ P.T).T + t
err = np.linalg.norm(Pa - Q, axis=1)
t0, t1 = est[ok, 0][0], est[ok, 0][-1]
G = gt[(gt[:, 0] >= t0) & (gt[:, 0] <= t1), 1:4][::10]  # full GT, 10x subsampled
gt_len = np.sum(np.linalg.norm(np.diff(G, axis=0), axis=1))
print("[eval] %s: GT path length %.2f m" % (label, gt_len))
print("[eval] %s: ATE (SE3-aligned) RMSE %.3f m, mean %.3f m, max %.3f m"
      % (label, np.sqrt(np.mean(err ** 2)), err.mean(), err.max()))
print("[eval] %s: final position error %.3f m (%.2f %% of path)"
      % (label, err[-1], 100.0 * err[-1] / max(gt_len, 1e-9)))
print("[eval] %s ATE_RMSE %.4f" % (label, np.sqrt(np.mean(err ** 2))))
