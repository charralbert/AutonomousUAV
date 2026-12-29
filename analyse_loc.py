
#!/usr/bin/env python3
"""python3 analyse_loc.py BAG [BAG ...]"""
import sys
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message


def load(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    d = {'/ekf/odom': [], '/ground_truth': []}

    while r.has_next():
        topic, raw, _ = r.read_next()
        if topic in d:
            m = deserialize_message(raw, Odometry)
            p, q, s = m.pose.pose.position, m.pose.pose.orientation, m.header.stamp
            d[topic].append((s.sec + s.nanosec*1e-9,
                             p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    if min(map(len, d.values())) < 100:
        sys.exit(f'{bag}: too few messages ' +
                 str({k: len(v) for k, v in d.items()}))

    out = []
    for v in d.values():
        a = np.array(v)
        out.append(a[np.unique(a[:, 0], return_index=True)[1]])
    return out


def yaw(q):
    x, y, z, w = q.T
    return np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))


def errors(est, gt):
    est = est[(est[:, 0] >= gt[0, 0]) & (est[:, 0] <= gt[-1, 0])]
    t = est[:, 0]

    q = gt[:, 4:].copy()
    q *= np.cumprod(np.r_[1, np.where((q[1:]*q[:-1]).sum(1) < 0, -1, 1)])[:, None]

    g = np.c_[[np.interp(t, gt[:, 0], c)
               for c in np.c_[gt[:, 1:4], q].T]].T

    gp = g[:, :3]
    gq = g[:, 3:] / np.linalg.norm(g[:, 3:], axis=1, keepdims=True)

    k = t < t[0] + 0.5

    a = np.mean(yaw(gq[k])) - np.mean(yaw(est[k, 4:]))
    c, s = np.cos(a), np.sin(a)

    p = est[:, 1:4].copy()
    p[:, :2] = p[:, :2] @ np.array([[c, s], [-s, c]])
    p[:, :2] += (gp[k, :2] - p[k, :2]).mean(0)

    x, y, z, w = est[:, 4:].T
    ch, sh = np.cos(a/2), np.sin(a/2)
    eq = np.c_[ch*x - sh*y, ch*y + sh*x,
               ch*z + sh*w, ch*w - sh*z]

    ang = np.degrees(
        2*np.arccos(np.clip(np.abs((eq*gq).sum(1)), 0, 1))
    )
    print("Mean aligned Y error:", np.mean(p[:, 1] - gp[:, 1]))
    print("Mean aligned X error:", np.mean(p[:, 0] - gp[:, 0]))
    print("Mean aligned Z error:", np.mean(p[:, 2] - gp[:, 2]))
    return t, p, gp, p - gp, ang


fig, ax = plt.subplots(3, 1, sharex=True, figsize=(10, 10))

for bag in sys.argv[1:] or sys.exit(__doc__):
    t, est, gt, e, ang = errors(*load(bag))
    pos = np.linalg.norm(e, axis=1)

    print(f'{bag}:')
    print(f'  X RMSE: {100*np.sqrt(np.mean(e[:,0]**2)):.2f} cm')
    print(f'  Y RMSE: {100*np.sqrt(np.mean(e[:,1]**2)):.2f} cm')
    print(f'  Z RMSE: {100*np.sqrt(np.mean(e[:,2]**2)):.2f} cm')

    ax[0].plot(t-t[0], 100*e[:,0], label='X error')
    ax[0].plot(t-t[0], 100*e[:,1], label='Y error')
    ax[0].plot(t-t[0], 100*e[:,2], label='Z error')

    ax[1].plot(t-t[0], gt[:,1], label='Ground truth Y')
    ax[1].plot(t-t[0], est[:,1], label='EKF Y')

    ax[2].plot(t-t[0], 100*pos, label='3D position error')
    ax[2].axhline(5, color='r', ls='--')
    ax[2].set_ylabel('Position error (cm)')

ax[0].axhline(0, color='k', ls=':')
ax[0].set_ylabel('Position error (cm)')
ax[0].legend()

ax[1].set_ylabel('Y position (m)')
ax[1].legend()

ax[2].set_xlabel('Time (s)')
ax[2].legend()

fig.tight_layout()
fig.savefig('s1_loc.png', dpi=150)
print('Saved plots to s1_loc.png')
