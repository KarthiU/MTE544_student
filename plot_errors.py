import os
import csv
import argparse
import numpy as np
import matplotlib.pyplot as plt
from utilities import FileReader


def plot_errors(filenames="robotPose.csv", labels=None, save=False, navigation=False, title=None):

    if isinstance(filenames, str):
        filenames=[filenames]

    for i, filename in enumerate(filenames):
        headers, values=FileReader(filename).read_file()
        data=np.array(values)
        d={h: data[:, j] for j, h in enumerate(headers)}
        label=labels[i] if labels else os.path.basename(os.path.dirname(filename)) or os.path.basename(filename)
        first_stamp=d["stamp"][0]

        if "gt_x" in d and "loc_x" in d:
            # When requested, restrict evaluation data to the controller logging interval
            if navigation:
                folder=os.path.dirname(filename)
                pid_file=os.path.join(folder, "linear.csv")
                if not os.path.exists(pid_file):
                    pid_file=os.path.join(folder, "angular.csv")
                with open(pid_file, newline="") as file:
                    stamps=[float(row["stamp"]) / 1e9 for row in csv.DictReader(file, skipinitialspace=True)]
                first_stamp=stamps[0]
                keep=(d["stamp"] >= first_stamp - 1e-9) & (d["stamp"] <= stamps[-1] + 1e-9)
                d={h: column[keep] for h, column in d.items()}
                if len(d["stamp"]) == 0:
                    raise ValueError("No evaluation samples in the navigation interval")

            time_list=d["stamp"] - first_stamp
            # Same localization error as plot_eval.py; do not align it to ground truth.
            error=np.hypot(d["loc_x"] - d["gt_x"], d["loc_y"] - d["gt_y"])
            plt.plot(time_list, error, label=label)
            plt.ylabel("Position error [m]")
            print(f"{label}: mean {error.mean():.4f} m, max {error.max():.4f} m, final {error[-1]:.4f} m")
        else:
            # Keep the original robotPose.csv / PID column plots.
            if navigation:
                raise ValueError("--navigation requires an evaluation CSV")
            time_list=(d["stamp"] - first_stamp) / 1e9
            for header in headers:
                if header != "stamp":
                    name=label + ": " + header if len(filenames) > 1 else header
                    plt.plot(time_list, d[header], label=name)

    plt.xlabel("Elapsed navigation simulation time [s]" if navigation else "Elapsed simulation time [s]")
    if title:
        plt.title(title)
    plt.legend()
    plt.grid()
    plt.tight_layout()
    if save:
        plt.savefig("position_errors.png", dpi=120)
        print("saved position_errors.png")


if __name__=="__main__":
    argParser=argparse.ArgumentParser(description="Plot logged values or compare localization position errors")
    argParser.add_argument("files", nargs="*", default=["robotPose.csv"])
    argParser.add_argument("--labels", nargs="+", help="one legend label per CSV")
    argParser.add_argument("--title")
    argParser.add_argument("--navigation", action="store_true", help="use sibling PID logs for the navigation interval")
    argParser.add_argument("--save", action="store_true", help="save a PNG instead of showing a window")
    args=argParser.parse_args()

    if args.labels is not None and len(args.labels) != len(args.files):
        argParser.error("--labels requires one label per CSV")
    if args.save:
        plt.switch_backend("Agg")
    plot_errors(args.files, args.labels, args.save, args.navigation, args.title)
    if not args.save:
        plt.show()
