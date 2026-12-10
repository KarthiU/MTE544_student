import os
import argparse

import numpy as np
import matplotlib.pyplot as plt

import rclpy
from mapUtilities import mapManipulator
from utilities import FileReader, normalize_angles


# Plots for the evaluation:
#   python3 plot_eval.py              eval.csv (from eval_logger.py)
#   python3 plot_eval.py --pid        also the PID logs linear.csv and angular.csv
#   python3 plot_eval.py --save       write PNGs instead of opening windows
#
# Figure 1: the trajectories of the ground truth, the wheel odometry and the localization on the map
# Figure 2: the position and heading errors of the wheel odometry and the localization over time



def load(filename):
    headers, rows = FileReader(filename).read_file()
    data=np.array(rows)
    return {h: data[:, i] for i, h in enumerate(headers)}


# The wheel odometry starts at the spawn pose. To compare it fairly with the ground truth, the
# trajectory is moved so that its first sample sits exactly on the first ground truth sample:
# the rest is drift.
def align(x, y, th, x0, y0, th0):
    dth=th0 - th[0]
    c, s = np.cos(dth), np.sin(dth)
    dx, dy = x - x[0], y - y[0]
    return x0 + c * dx - s * dy, y0 + s * dx + c * dy, normalize_angles(th + dth)



def plot_errors(filenames, save, labels=None, goal=None, title="Trajectories", no_map=False, trajectories_only=False):

    if isinstance(filenames, str):
        filenames=[filenames]
    datasets=[load(filename) for filename in filenames]

    # trajectories on the map
    if not no_map:
        rclpy.init()                        # mapManipulator is a ROS node
        m_utilites=mapManipulator("arena.yaml")
        allObstacles=np.array(m_utilites.getAllObstacles())
        rclpy.try_shutdown()
    fig1, ax = plt.subplots(figsize=(11, 6.5))
    if not no_map:
        ax.plot(allObstacles[:, 0], allObstacles[:, 1], ".", color="0.4", ms=2)

    # errors over time
    if not trajectories_only:
        fig2, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 6))

    for i, (filename, d) in enumerate(zip(filenames, datasets)):
        t=d["stamp"] - d["stamp"][0]
        ox, oy, oth = align(d["odom_x"], d["odom_y"], d["odom_th"], d["gt_x"][0], d["gt_y"][0], d["gt_th"][0])

        e_odom=np.hypot(ox - d["gt_x"], oy - d["gt_y"])
        e_loc=np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])
        eth_odom=np.abs(normalize_angles(oth - d["gt_th"]))
        eth_loc=np.abs(normalize_angles(d["loc_th"] - d["gt_th"]))

        label=labels[i] if labels else os.path.basename(os.path.dirname(os.path.abspath(filename)))
        prefix=label + ": " if labels or len(filenames) > 1 else ""
        print(f"{prefix}{len(t)} samples over {t[-1]:.1f} s")
        print(f"  localization position error: mean {e_loc.mean():.3f} m, max {e_loc.max():.3f} m, final {e_loc[-1]:.3f} m")
        print(f"  odometry     position error: mean {e_odom.mean():.3f} m, max {e_odom.max():.3f} m, final {e_odom[-1]:.3f} m")
        print(f"  localization heading error : mean {eth_loc.mean():.3f} rad, max {eth_loc.max():.3f} rad")
        print(f"  odometry     heading error : mean {eth_odom.mean():.3f} rad, max {eth_odom.max():.3f} rad")

        # Keep the original colours for the first CSV; use different colours for additional runs.
        if i == 0:
            gt_color, odom_color, loc_color = "k", "C3", "C0"
        else:
            colors=plt.get_cmap("tab20").colors
            indices=[8, 2, 4, 10, 12, 18, 14, 16, 1, 3, 5, 7, 9, 11, 13, 15, 17, 19]
            gt_color, odom_color, loc_color = [colors[indices[(3 * (i - 1) + j) % len(indices)]] for j in range(3)]

        ax.plot(d["gt_x"], d["gt_y"], color=gt_color, ls="-", lw=2, label=prefix + "ground truth")
        ax.plot(ox, oy, color=odom_color, ls="--", lw=1.5, label=prefix + "wheel odometry")
        ax.plot(d["loc_x"], d["loc_y"], color=loc_color, ls="-", lw=1.2, label=prefix + "localization")
        ax.plot(d["gt_x"][0], d["gt_y"][0], "go", label=prefix + "start")
        ax.plot(d["gt_x"][-1], d["gt_y"][-1], "rx", ms=10, label=prefix + "end")
        if not trajectories_only:
            ax1.plot(t, e_odom, color=odom_color, label=prefix + "wheel odometry")
            ax1.plot(t, e_loc, color=loc_color, label=prefix + "localization")
            ax2.plot(t, eth_odom, color=odom_color, label=prefix + "wheel odometry")
            ax2.plot(t, eth_loc, color=loc_color, label=prefix + "localization")

    if goal is not None:
        ax.plot(goal[0], goal[1], "m*", ms=14, label="planned goal", zorder=5)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title)
    if no_map:
        coordinates=np.concatenate([line.get_xdata() for line in ax.lines] + [line.get_ydata() for line in ax.lines])
        limit=max(5.0, float(np.ceil(np.max(np.abs(coordinates)))))
        ax.set_xlim(-limit, limit)
        ax.set_ylim(-limit, limit)
    ax.legend(loc="center left", bbox_to_anchor=(1.02, 0.5))
    fig1.tight_layout(pad=2)

    if not trajectories_only:
        ax1.set_ylabel("position error [m]")
        ax1.legend()
        ax1.grid(True)
        ax2.set_ylabel("|heading error| [rad]")
        ax2.set_xlabel("time [s]")
        ax2.grid(True)
        fig2.tight_layout()

    if save:
        fig1.savefig("trajectories.png", dpi=120)
        print("saved trajectories.png")
        if not trajectories_only:
            fig2.savefig("errors.png", dpi=120)
            print("saved errors.png")



def plot_pid(save):

    files=[f for f in ("linear.csv", "angular.csv") if os.path.exists(f)]
    if not files:
        print("no PID logs found")
        return

    fig, axes = plt.subplots(len(files), 1, sharex=True, figsize=(8, 2.6 * len(files)))
    axes=np.atleast_1d(axes)
    t0=min(load(f)["stamp"][0] for f in files)

    for ax, f in zip(axes, files):
        d=load(f)
        t=(d["stamp"] - t0) / 1e9               # the PID logs stamps in nanoseconds
        for key in ("e", "e_dot", "e_int"):
            ax.plot(t, d[key], label=key)
        ax.set_title(f)
        ax.grid(True)
        ax.legend(loc="upper right")

    axes[-1].set_xlabel("time [s]")
    fig.tight_layout()
    if save:
        fig.savefig("pid.png", dpi=120)
        print("saved pid.png")



if __name__=="__main__":
    argParser=argparse.ArgumentParser(description="plots for the evaluation")
    argParser.add_argument("files", nargs="*", default=["eval.csv"])
    argParser.add_argument("--labels", nargs="+", help="one legend label per CSV")
    argParser.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"), help="planned goal in map coordinates [m]")
    argParser.add_argument("--title", default="Trajectories")
    argParser.add_argument("--no-map", action="store_true", help="omit the map for open-world trials")
    argParser.add_argument("--trajectories-only", action="store_true", help="only open the trajectory figure")
    argParser.add_argument("--pid", action="store_true", help="also plot linear.csv and angular.csv")
    argParser.add_argument("--save", action="store_true", help="save PNGs instead of showing windows")
    args=argParser.parse_args()

    if args.labels is not None and len(args.labels) != len(args.files):
        argParser.error("--labels requires one label per CSV")
    if args.pid and len(args.files) > 1:
        argParser.error("--pid is supported for a single evaluation CSV only")
    if args.save:
        plt.switch_backend("Agg")
    plot_errors(args.files, args.save, args.labels, args.goal, args.title, args.no_map, args.trajectories_only)
    if args.pid:
        plot_pid(args.save)
    if not args.save:
        plt.show()
