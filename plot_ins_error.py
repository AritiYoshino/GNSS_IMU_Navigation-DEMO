#!/usr/bin/env python3
"""Evaluate a pure-INS trajectory against Awesome GINS truth data.

Input files are whitespace-separated numeric text with no header:
  ins_result.txt: t lat_deg lon_deg h vN vE vD roll_deg pitch_deg yaw_deg
  truth.txt:      week sow lat lon h vN vE vD roll pitch yaw
"""
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)
G0 = 9.80665


def load_table(path, columns, name):
    path = Path(path)
    if not path.is_file():
        raise FileNotFoundError(
            f"{name} file not found: {path.resolve()}\n"
            "Run navsim with --mode ins first, then pass the generated "
            "<output-dir>/ins_result.txt path."
        )
    data = np.loadtxt(path, ndmin=2)
    if data.shape[1] < columns:
        raise ValueError(f"{name} needs at least {columns} columns; got {data.shape[1]}")
    if len(data) < 2:
        raise ValueError(f"{name} needs at least two rows")
    if not np.all(np.diff(data[:, 0 if name == 'INS' else 1]) > 0):
        raise ValueError(f"{name} time must be strictly increasing")
    return data


def interp_columns(t, source_t, values, angular=False):
    if angular:
        values = np.unwrap(np.deg2rad(values))
        return np.rad2deg(np.interp(t, source_t, values))
    return np.interp(t, source_t, values)


def first_exceedance(t, value, threshold):
    indices = np.flatnonzero(value > threshold)
    return "N/A" if len(indices) == 0 else f"{t[indices[0]]:.1f} s"


def plot(t, values, labels, ylabel, title, output_dir=None, stem=None):
    plt.figure()
    for y, label in zip(values, labels):
        plt.plot(t, y, label=label)
    plt.xlabel("Time / s")
    plt.ylabel(ylabel)
    plt.title(title)
    plt.grid(True)
    plt.legend()
    plt.tight_layout()
    if output_dir:
        plt.savefig(Path(output_dir) / f"{stem}.png", dpi=160)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("ins", nargs="?", default="ins_result.txt")
    parser.add_argument("truth", nargs="?", default="truth.txt")
    parser.add_argument("--save-dir", help="also save five PNG figures here")
    parser.add_argument("--no-show", action="store_true", help="do not open plot windows")
    args = parser.parse_args()
    if args.save_dir:
        Path(args.save_dir).mkdir(parents=True, exist_ok=True)

    ins = load_table(args.ins, 10, "INS")
    truth = load_table(args.truth, 11, "truth")
    t_abs = ins[:, 0]
    time = t_abs - t_abs[0]
    truth_t = truth[:, 1]  # truth column 2 is GNSS seconds-of-week.
    if t_abs[0] < truth_t[0] or t_abs[-1] > truth_t[-1]:
        raise ValueError("INS time range lies outside truth time range; cannot interpolate safely")

    tr = np.column_stack([
        interp_columns(t_abs, truth_t, truth[:, col], angular=(col == 10))
        for col in range(2, 11)
    ])
    lat_truth = np.deg2rad(tr[:, 0])
    dlat = np.deg2rad(ins[:, 1] - tr[:, 0])
    dlon = np.deg2rad(ins[:, 2] - tr[:, 1])
    s = np.sin(lat_truth)
    w = 1.0 - E2 * s * s
    rm = A * (1.0 - E2) / w ** 1.5
    rn = A / np.sqrt(w)
    d_n = dlat * (rm + tr[:, 2])
    d_e = dlon * (rn + tr[:, 2]) * np.cos(lat_truth)
    d_d = -(ins[:, 3] - tr[:, 2])
    d_v = ins[:, 4:7] - tr[:, 3:6]
    d_att = (ins[:, 7:10] - tr[:, 6:9] + 180.0) % 360.0 - 180.0
    horizontal = np.hypot(d_n, d_e)
    gravity_leakage = G0 * np.hypot(np.deg2rad(d_att[:, 0]),
                                    np.deg2rad(d_att[:, 1]))

    plot(time, [d_n, d_e, d_d], ["North", "East", "Down"],
         "Position Error / m", "NED Position Error", args.save_dir, "position_error")
    plot(time, [d_v[:, 0], d_v[:, 1], d_v[:, 2]], ["vN", "vE", "vD"],
         "Velocity Error / m/s", "NED Velocity Error", args.save_dir, "velocity_error")
    plot(time, [d_att[:, 0], d_att[:, 1], d_att[:, 2]], ["Roll", "Pitch", "Yaw"],
         "Attitude Error / deg", "Attitude Error", args.save_dir, "attitude_error")
    plot(time, [horizontal / 1000.0], ["Horizontal"],
         "Horizontal Position Error / km", "Horizontal Position Error", args.save_dir,
         "horizontal_error")
    plot(time, [gravity_leakage], ["Estimated leakage"],
         "Estimated Horizontal Gravity Leakage / m/s²",
         "Estimated Horizontal Gravity Leakage", args.save_dir, "gravity_leakage")

    print(f"Duration: {time[-1]:.1f} s")
    print(f"Final North Error: {d_n[-1]:.3f} m")
    print(f"Final East Error: {d_e[-1]:.3f} m")
    print(f"Final Down Error: {d_d[-1]:.3f} m")
    print(f"Final Horizontal Error: {horizontal[-1] / 1000.0:.3f} km")
    print(f"Final Velocity Error: {np.linalg.norm(d_v[-1]):.6f} m/s")
    print(f"Final Roll Error: {d_att[-1, 0]:.6f} deg")
    print(f"Final Pitch Error: {d_att[-1, 1]:.6f} deg")
    print(f"Final Yaw Error: {d_att[-1, 2]:.6f} deg")
    print(f"Maximum Roll Error: {np.max(np.abs(d_att[:, 0])):.6f} deg")
    print(f"Maximum Pitch Error: {np.max(np.abs(d_att[:, 1])):.6f} deg")
    print(f"Maximum Horizontal Error: {np.max(horizontal) / 1000.0:.3f} km")
    print(f"Maximum estimated gravity leakage: {np.max(gravity_leakage):.6f} m/s²")
    print(f"Final estimated gravity leakage: {gravity_leakage[-1]:.6f} m/s²")
    for threshold in (1e3, 10e3, 100e3, 500e3):
        print(f"First horizontal error > {threshold / 1000:g} km: "
              f"{first_exceedance(time, horizontal, threshold)}")

    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
