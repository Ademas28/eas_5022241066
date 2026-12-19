#!/usr/bin/env python3
"""
pose_analysis.py  (Soal 5, analisis offline rosbag misi)

Pemakaian:
  rosrun eas_5022241066 pose_analysis.py --bag bags/mission.bag \
      --map maps/map.yaml --points config/patrol_points.yaml --out results/analysis

Keluaran (di --out):
  yaw_comparison.csv / .md     : qz, qw, yaw manual vs tf.transformations.euler_from_quaternion (/odom)
  odom_vs_amcl.csv / .md       : pose /odom vs /amcl_pose pada waktu yang sama
  trajectory_on_map.png        : lintasan /odom dan /amcl_pose + panah arah theta di atas peta
  pose_difference.png          : selisih posisi/yaw odom-amcl, kovarians AMCL, offset TF map->odom
  analysis_summary.yaml        : statistik ringkas
"""
import argparse
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rosbag  # noqa: E402
import yaml  # noqa: E402
from tf.transformations import euler_from_quaternion  # noqa: E402


def yaw_manual(x, y, z, w):
    """Yaw dari quaternion (rotasi Z-Y-X / roll-pitch-yaw):
       theta = atan2( 2(w z + x y), 1 - 2(y^2 + z^2) )
       Untuk robot planar (x = y = 0):  theta = atan2(2 w z, 1 - 2 z^2) = 2 atan2(z, w)."""
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def load_map(map_yaml):
    info = yaml.safe_load(open(map_yaml))
    img_path = info["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(map_yaml), img_path)
    img = plt.imread(img_path)
    if img.ndim == 3:
        img = img[..., 0]
    res = info["resolution"]
    ox, oy = info["origin"][0], info["origin"][1]
    h, w = img.shape
    return img, [ox, ox + w * res, oy, oy + h * res]


def read_bag(path):
    odom, amcl, tf_mo, gt = [], [], [], []
    with rosbag.Bag(path) as bag:
        for topic, msg, t in bag.read_messages(topics=["/odom", "/amcl_pose", "/tf", "/gazebo/model_states"]):
            if topic == "/odom":
                p, q = msg.pose.pose.position, msg.pose.pose.orientation
                odom.append((msg.header.stamp.to_sec(), p.x, p.y, q.x, q.y, q.z, q.w))
            elif topic == "/amcl_pose":
                p, q, c = msg.pose.pose.position, msg.pose.pose.orientation, msg.pose.covariance
                amcl.append((msg.header.stamp.to_sec(), p.x, p.y, q.x, q.y, q.z, q.w, c[0], c[7], c[35]))
            elif topic == "/tf":
                for tr in msg.transforms:
                    if tr.header.frame_id.strip("/") == "map" and tr.child_frame_id.strip("/") == "odom":
                        r, q = tr.transform.translation, tr.transform.rotation
                        tf_mo.append((tr.header.stamp.to_sec(), r.x, r.y, yaw_manual(q.x, q.y, q.z, q.w)))
            elif topic == "/gazebo/model_states":
                # ~1 kHz -> ambil sampel tiap 0.05 s
                if gt and t.to_sec() - gt[-1][0] < 0.05:
                    continue
                if "turtlebot3" in msg.name:
                    i = msg.name.index("turtlebot3")
                    p, q = msg.pose[i].position, msg.pose[i].orientation
                    gt.append((t.to_sec(), p.x, p.y, yaw_manual(q.x, q.y, q.z, q.w)))
    return (np.array(odom), np.array(amcl), np.array(tf_mo), np.array(gt))


def md_table(header, rows):
    s = "| " + " | ".join(header) + " |\n|" + "---|" * len(header) + "\n"
    for r in rows:
        s += "| " + " | ".join(r) + " |\n"
    return s


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--bag", required=True)
    ap.add_argument("--map", required=True)
    ap.add_argument("--points", default=None)
    ap.add_argument("--out", default="analysis")
    ap.add_argument("--samples", type=int, default=6)
    ap.add_argument("--title", default="")
    ap.add_argument("--arrow_every", type=float, default=4.0, help="jarak waktu antar panah [s]")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    odom, amcl, tf_mo, gt = read_bag(a.bag)
    print("odom=%d amcl=%d tf(map->odom)=%d ground_truth=%d" % (len(odom), len(amcl), len(tf_mo), len(gt)))
    t0 = odom[0, 0]
    odom_raw = odom.copy()

    # /odom dinyatakan pada frame odom. Agar dapat digambar di atas peta, pose odom
    # dipetakan ke frame map memakai transformasi map->odom AWAL (dari pose awal AMCL)
    # yang DIBUAT TETAP. Selisih yang muncul sesudahnya = drift odometri + koreksi AMCL.
    align = [0.0, 0.0, 0.0]
    if len(tf_mo):
        align = [float(v) for v in tf_mo[0, 1:4]]
    ca, sa = math.cos(align[2]), math.sin(align[2])
    ox, oy = odom[:, 1].copy(), odom[:, 2].copy()
    odom[:, 1] = align[0] + ca * ox - sa * oy
    odom[:, 2] = align[1] + sa * ox + ca * oy
    qa = [0.0, 0.0, math.sin(align[2] / 2), math.cos(align[2] / 2)]
    for r in odom:  # q_map = q_align * q_odom (rotasi sumbu z)
        z1, w1 = qa[2], qa[3]
        z2, w2 = r[5], r[6]
        r[5], r[6] = w1 * z2 + z1 * w2, w1 * w2 - z1 * z2

    # ---------------------------------------------------- 5a: yaw manual vs tf
    # Ambil sampel saat robot sedang menghadap ke berbagai arah (rentang yaw berbeda).
    yaws = np.array([yaw_manual(*r[3:7]) for r in odom_raw])
    idx = []
    for target in np.linspace(-np.pi * 5 / 6, np.pi * 5 / 6, a.samples):
        cand = np.where(abs(wrap(yaws - target)) < 0.2)[0]
        cand = cand[cand > len(odom) * 0.03]
        if len(cand):
            idx.append(int(cand[len(cand) // 2]))
    idx = sorted(set(idx))
    rows, csv_rows, diffs = [], [], []
    for i in idx:
        t, x, y, qx, qy, qz, qw = odom_raw[i]
        th_m = yaw_manual(qx, qy, qz, qw)
        th_tf = euler_from_quaternion([qx, qy, qz, qw])[2]
        d = abs(th_m - th_tf)
        diffs.append(d)
        rows.append(["%.2f" % (t - t0), "%.5f" % qz, "%.5f" % qw, "%.5f" % th_m, "%.5f" % th_tf,
                     "%.1e" % d, "%.2f" % math.degrees(th_m)])
        csv_rows.append(",".join(r for r in rows[-1]))
    hdr = ["Waktu (s)", "qz", "qw", "θ manual (rad)", "θ tf (rad)", "Selisih", "θ (deg)"]
    open(os.path.join(a.out, "yaw_comparison.md"), "w").write(md_table(hdr, rows))
    open(os.path.join(a.out, "yaw_comparison.csv"), "w").write(
        "t,qz,qw,yaw_manual,yaw_tf,abs_diff,yaw_deg\n" + "\n".join(csv_rows) + "\n")

    # ------------------------------------------- tabel /odom vs /amcl_pose
    rows2, csv2 = [], []
    aidx = np.linspace(len(amcl) * 0.05, len(amcl) * 0.95, a.samples).astype(int)
    for i in aidx:
        ta, xa, ya, qxa, qya, qza, qwa = amcl[i][:7]
        j = np.argmin(abs(odom[:, 0] - ta))
        to, xo, yo, qxo, qyo, qzo, qwo = odom[j]
        tha, tho = yaw_manual(qxa, qya, qza, qwa), yaw_manual(qxo, qyo, qzo, qwo)
        dpos = math.hypot(xa - xo, ya - yo)
        dth = wrap(tha - tho)
        r = ["%.2f" % (ta - t0), "%.3f" % xo, "%.3f" % yo, "%.4f" % tho, "%.3f" % xa, "%.3f" % ya,
             "%.4f" % tha, "%.3f" % dpos, "%.4f" % dth]
        rows2.append(r)
        csv2.append(",".join(r))
    hdr2 = ["Waktu (s)", "x odom*", "y odom", "θ odom", "x amcl", "y amcl", "θ amcl", "Δpos (m)", "Δθ (rad)"]
    open(os.path.join(a.out, "odom_vs_amcl.md"), "w").write(md_table(hdr2, rows2))
    open(os.path.join(a.out, "odom_vs_amcl.csv"), "w").write(
        "t,x_odom,y_odom,yaw_odom,x_amcl,y_amcl,yaw_amcl,dpos,dyaw\n" + "\n".join(csv2) + "\n")

    # ------------------------------------------------- 5b: plot lintasan
    img, ext = load_map(a.map)
    fig, ax = plt.subplots(figsize=(13, 9.5))
    ax.imshow(img, cmap="gray", origin="upper", extent=ext, vmin=0, vmax=1)
    ax.plot(odom[:, 1], odom[:, 2], "-", color="tab:orange", lw=2.0, label="/odom (dipetakan ke map dgn TF map->odom awal)")
    ax.plot(amcl[:, 1], amcl[:, 2], "-", color="tab:blue", lw=1.6, label="/amcl_pose (frame map)")

    def arrows(arr, color, every):
        last = -1e9
        X, Y, U, V = [], [], [], []
        for row in arr:
            if row[0] - last >= every:
                last = row[0]
                th = yaw_manual(*row[3:7])
                X.append(row[1]); Y.append(row[2]); U.append(math.cos(th)); V.append(math.sin(th))
        ax.quiver(X, Y, U, V, color=color, scale=28, width=0.0028, alpha=0.9)
    arrows(odom, "tab:orange", a.arrow_every)
    arrows(amcl, "tab:blue", a.arrow_every)
    ax.plot(odom[0, 1], odom[0, 2], "g*", ms=18, label="start / home")
    if a.points:
        pts = yaml.safe_load(open(a.points)).get("patrol_points", [])
        for p in pts:
            ax.plot(p["x"], p["y"], "rs", ms=10)
            ax.annotate("%s\n(%s)" % (p["name"], p.get("room", "")), (p["x"], p["y"]), xytext=(6, 6),
                        textcoords="offset points", fontsize=9, color="darkred", weight="bold")
        ax.plot([], [], "rs", label="titik patroli")
    xs = np.concatenate([odom[:, 1], amcl[:, 1]])
    ys = np.concatenate([odom[:, 2], amcl[:, 2]])
    ax.set_xlim(xs.min() - 1.5, xs.max() + 1.5)
    ax.set_ylim(ys.min() - 1.5, ys.max() + 1.5)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title("Lintasan robot: /odom vs /amcl_pose di atas peta gmapping (panah = arah θ) " + a.title)
    ax.legend(loc="upper right"); ax.grid(alpha=0.3); ax.set_aspect("equal")
    fig.tight_layout(); fig.savefig(os.path.join(a.out, "trajectory_on_map.png"), dpi=130)

    # ------------------------------------------------ selisih sepanjang waktu
    oi = np.array([np.argmin(abs(odom[:, 0] - t)) for t in amcl[:, 0]])
    dpos = np.hypot(amcl[:, 1] - odom[oi, 1], amcl[:, 2] - odom[oi, 2])
    yaw_a = np.array([yaw_manual(*r[3:7]) for r in amcl])
    yaw_o = np.array([yaw_manual(*r[3:7]) for r in odom[oi]])
    dyaw = wrap(yaw_a - yaw_o)
    n = 4 if len(gt) else 3
    fig, axs = plt.subplots(n, 1, figsize=(12, 3 * n), sharex=True)
    axs[0].plot(amcl[:, 0] - t0, dpos, "b.-"); axs[0].set_ylabel("|p_amcl - p_odom| [m]"); axs[0].grid(alpha=.3)
    axs[0].set_title("Selisih pose /amcl_pose terhadap /odom " + a.title)
    axs[1].plot(amcl[:, 0] - t0, np.degrees(dyaw), "r.-"); axs[1].set_ylabel("Δθ [deg]"); axs[1].grid(alpha=.3)
    if len(tf_mo):
        axs[2].plot(tf_mo[:, 0] - t0, tf_mo[:, 1], label="x"); axs[2].plot(tf_mo[:, 0] - t0, tf_mo[:, 2], label="y")
        axs[2].plot(tf_mo[:, 0] - t0, tf_mo[:, 3], label="yaw [rad]")
        axs[2].set_ylabel("TF map→odom"); axs[2].legend(); axs[2].grid(alpha=.3)
    stats_gt = {}
    if len(gt):
        gi_o = np.array([np.argmin(abs(gt[:, 0] - t)) for t in odom[::10, 0]])
        gi_a = np.array([np.argmin(abs(gt[:, 0] - t)) for t in amcl[:, 0]])
        e_o = np.hypot(odom[::10, 1] - gt[gi_o, 1], odom[::10, 2] - gt[gi_o, 2])
        e_a = np.hypot(amcl[:, 1] - gt[gi_a, 1], amcl[:, 2] - gt[gi_a, 2])
        axs[3].plot(odom[::10, 0] - t0, e_o, color="tab:orange", label="error /odom vs ground truth")
        axs[3].plot(amcl[:, 0] - t0, e_a, "b.-", label="error /amcl_pose vs ground truth")
        axs[3].set_ylabel("error posisi [m]"); axs[3].legend(); axs[3].grid(alpha=.3)
        gi_r = np.array([np.argmin(abs(gt[:, 0] - t)) for t in odom_raw[::10, 0]])
        e_r = np.hypot(odom_raw[::10, 1] - gt[gi_r, 1], odom_raw[::10, 2] - gt[gi_r, 2])
        stats_gt = {"odom_gt_err_mean": float(e_o.mean()), "odom_gt_err_max": float(e_o.max()),
                    "odom_raw_frame_vs_world_gt_err_mean": float(e_r.mean()),
                    "odom_raw_frame_vs_world_gt_err_max": float(e_r.max()),
                    "amcl_gt_err_mean": float(e_a.mean()), "amcl_gt_err_max": float(e_a.max())}
    axs[-1].set_xlabel("waktu sejak awal rosbag [s]")
    fig.tight_layout(); fig.savefig(os.path.join(a.out, "pose_difference.png"), dpi=120)

    length = float(np.sum(np.hypot(np.diff(odom[:, 1]), np.diff(odom[:, 2]))))
    summary = {"odom_to_map_alignment_used": align, "duration_s": float(odom[-1, 0] - t0), "path_length_odom_m": length,
               "n_odom": int(len(odom)), "n_amcl": int(len(amcl)),
               "yaw_manual_vs_tf_max_abs_diff": float(max(diffs)),
               "dpos_mean_m": float(dpos.mean()), "dpos_max_m": float(dpos.max()),
               "dpos_final_m": float(dpos[-1]),
               "dyaw_mean_abs_deg": float(np.degrees(abs(dyaw)).mean()),
               "dyaw_max_abs_deg": float(np.degrees(abs(dyaw)).max()),
               "amcl_cov_xx_mean": float(amcl[:, 7].mean()), "amcl_cov_yy_mean": float(amcl[:, 8].mean()),
               "amcl_cov_yaw_mean": float(amcl[:, 9].mean())}
    if len(tf_mo):
        summary.update({"map_to_odom_final": [float(v) for v in tf_mo[-1, 1:]],
                        "map_to_odom_max_translation_m": float(np.hypot(tf_mo[:, 1], tf_mo[:, 2]).max())})
    summary.update(stats_gt)
    yaml.safe_dump(summary, open(os.path.join(a.out, "analysis_summary.yaml"), "w"), default_flow_style=False)
    print(yaml.safe_dump(summary, default_flow_style=False))
    print(open(os.path.join(a.out, "yaw_comparison.md")).read())
    print(open(os.path.join(a.out, "odom_vs_amcl.md")).read())


if __name__ == "__main__":
    main()
