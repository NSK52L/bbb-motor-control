#!/usr/bin/env python3
"""Generate the two retained diagnostic plots for every experiment CSV.

Run from any working directory:
    python tools/plot_log.py

Optional single-file mode:
    python tools/plot_log.py path/to/run.csv [path/to/output.png]

The default mode finds the project root from this script's location and writes
one PNG next to each CSV in results/. Required packages: pandas, matplotlib.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys

import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

PROJECT_ROOT = Path(__file__).resolve().parents[1]
EXPERIMENTS_DIR = PROJECT_ROOT / "results"
REQUIRED = {
    "t_ms", "pwm_reference", "pwm_command", "measured_pwm",
    "jitter_us", "pipeline_us",
}


def generate_plot(csv_path: Path, output_path: Path | None = None) -> Path:
    data = pd.read_csv(csv_path)
    missing = REQUIRED.difference(data.columns)
    if missing:
        raise ValueError(f"{csv_path.name}: missing columns: {', '.join(sorted(missing))}")

    data = data.loc[data["t_ms"] >= 0].copy()
    if data.empty:
        raise ValueError(f"{csv_path.name}: no non-negative time samples")

    time_s = data["t_ms"] / 1000.0
    output_path = output_path or csv_path.with_suffix(".png")
    output_path.parent.mkdir(parents=True, exist_ok=True)

    # Two plots only: control signals and timing diagnostics.
    # The former third plot is intentionally omitted.
    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    axes[0].plot(time_s, data["pwm_reference"] / 1e6,
                 label="PWM reference", linewidth=1.5)
    axes[0].plot(time_s, data["pwm_command"] / 1e6,
                 label="PWM command", linewidth=1.5)
    measured = data["measured_pwm"].where(data["measured_pwm"] >= 0)
    if measured.notna().any():
        axes[0].plot(time_s, measured / 1e6, ":",
                     label="Equivalent measured PWM", linewidth=1.5)
    axes[0].set_title(f"{csv_path.stem} — control signals")
    axes[0].set_ylabel("Equivalent duty (ms)")
    axes[0].grid(True, alpha=0.25)
    axes[0].legend(loc="best")

    axes[1].plot(time_s, data["jitter_us"],
                 label="Tick jitter", linewidth=1.1)
    axes[1].plot(time_s, data["pipeline_us"],
                 label="Pipeline latency", linewidth=1.1)
    axes[1].set_title("Execution timing diagnostics")
    axes[1].set_xlabel("Time (s)")
    axes[1].set_ylabel("Time (µs)")
    axes[1].grid(True, alpha=0.25)
    axes[1].legend(loc="best")

    fig.suptitle("BeagleBone Black — motor-control experiment", fontsize=14)
    fig.tight_layout()
    fig.savefig(output_path, dpi=180, bbox_inches="tight")
    plt.close(fig)
    print(f"Created: {output_path.relative_to(PROJECT_ROOT)} ({len(data)} samples)")
    return output_path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", help="Optional single CSV file")
    parser.add_argument("output", nargs="?", help="Optional PNG output path")
    args = parser.parse_args()

    if args.csv:
        csv_path = Path(args.csv).expanduser().resolve()
        out = Path(args.output).expanduser().resolve() if args.output else None
        generate_plot(csv_path, out)
        return 0

    csv_files = sorted(EXPERIMENTS_DIR.rglob("*.csv"))
    if not csv_files:
        print(f"No CSV files found under {EXPERIMENTS_DIR}", file=sys.stderr)
        return 1

    failures = []
    for csv_path in csv_files:
        try:
            generate_plot(csv_path)
        except Exception as exc:
            failures.append((csv_path, exc))
            print(f"ERROR: {csv_path}: {exc}", file=sys.stderr)

    print(f"\nFinished: {len(csv_files) - len(failures)}/{len(csv_files)} plots generated.")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
