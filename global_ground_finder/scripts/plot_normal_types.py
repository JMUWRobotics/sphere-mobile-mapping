#!/usr/bin/env python3
"""Plot all four normal types from a published_normals CSV (one subplot per type)."""

import argparse
import os

import matplotlib.pyplot as plt
import pandas as pd


DEFAULT_TYPES = ["raw", "scored", "smoothed_raw", "smoothed_scored"]


def parse_args():
    parser = argparse.ArgumentParser(
        description="Plot nx, ny, nz for each normal type in a 2x2 subplot figure.",
    )
    parser.add_argument("csv_path", help="Path to published_normals CSV")
    parser.add_argument(
        "--output",
        "-o",
        default=None,
        help="Output image path (default: <csv_basename>_normal_types.png)",
    )
    parser.add_argument(
        "--absolute-time",
        action="store_true",
        help="Use absolute timestamps on x-axis (default is relative time from first sample)",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    df = pd.read_csv(args.csv_path)

    required = ["timestamp", "normal_type", "nx", "ny", "nz"]
    missing = [col for col in required if col not in df.columns]
    if missing:
        raise ValueError(f"Missing required columns: {missing}")

    if len(df) == 0:
        raise ValueError("CSV contains no rows")

    # Ensure numeric columns are parsed as numbers.
    for col in ["timestamp", "nx", "ny", "nz"]:
        df[col] = pd.to_numeric(df[col], errors="coerce")

    df = df.dropna(subset=["timestamp", "normal_type", "nx", "ny", "nz"]).copy()
    if len(df) == 0:
        raise ValueError("No valid rows after dropping NaN values")

    t0 = df["timestamp"].min()
    if args.absolute_time:
        df["time_plot"] = df["timestamp"]
        x_label = "timestamp [s]"
    else:
        df["time_plot"] = df["timestamp"] - t0
        x_label = "time since start [s]"

    present_types = set(df["normal_type"].astype(str).unique())
    missing_types = [t for t in DEFAULT_TYPES if t not in present_types]
    if missing_types:
        print(f"Warning: missing normal types in CSV: {missing_types}")

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex=True, sharey=True)
    axes = axes.flatten()

    colors = {"nx": "tab:red", "ny": "tab:green", "nz": "tab:blue"}

    for idx, normal_type in enumerate(DEFAULT_TYPES):
        ax = axes[idx]
        part = df[df["normal_type"] == normal_type]

        if part.empty:
            ax.text(0.5, 0.5, f"No data for {normal_type}", ha="center", va="center", transform=ax.transAxes)
            ax.set_title(normal_type)
            ax.grid(True, alpha=0.3)
            continue

        x = part["time_plot"].to_numpy()
        ax.plot(x, part["nx"].to_numpy(), color=colors["nx"], linewidth=0.9, label="nx")
        ax.plot(x, part["ny"].to_numpy(), color=colors["ny"], linewidth=0.9, label="ny")
        ax.plot(x, part["nz"].to_numpy(), color=colors["nz"], linewidth=0.9, label="nz")

        ax.set_title(normal_type)
        ax.grid(True, alpha=0.3)
        ax.set_ylim(-1.1, 1.1)

    handles, labels = axes[0].get_legend_handles_labels()
    if handles:
        fig.legend(handles, labels, loc="upper center", ncol=3, frameon=False)

    fig.suptitle("Normal vectors per type", fontsize=13)
    if hasattr(fig, "supxlabel"):
        fig.supxlabel(x_label)
        fig.supylabel("component value")
    else:
        fig.text(0.5, 0.01, x_label, ha="center")
        fig.text(0.01, 0.5, "component value", va="center", rotation="vertical")
    plt.tight_layout(rect=[0, 0.03, 1, 0.94])

    if args.output:
        out_path = args.output
    else:
        base = os.path.splitext(args.csv_path)[0]
        out_path = f"{base}_normal_types.png"

    fig.savefig(out_path, dpi=160, bbox_inches="tight")
    print(f"Saved plot: {out_path}")

    plt.show()


if __name__ == "__main__":
    main()
