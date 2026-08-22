#!/usr/bin/env python3
"""Offline truth-assisted constant-bias calibration for one IMU.

This is an *oracle research tool*: truth is used only while finding one fixed
initial gyro/accelerometer bias.  The final navsim run remains --mode ins and
does not consume truth after initialization.
"""
import argparse
import json
import os
import re
import subprocess
from pathlib import Path

import numpy as np

DEG_PER_RAD = 180.0 / np.pi


def execute(command):
    env = os.environ.copy()
    # navsim built by build.bat uses the MSYS2 UCRT runtime.  Make the script
    # usable from a normal or Anaconda PowerShell as well as an MSYS shell.
    msys_bin = Path(r"C:\msys64\ucrt64\bin")
    if msys_bin.is_dir():
        env["PATH"] = str(msys_bin) + os.pathsep + env.get("PATH", "")
    result = subprocess.run(command, text=True, capture_output=True, env=env)
    print(result.stdout, end="")
    if result.returncode:
        raise RuntimeError(
            "navsim failed\n"
            f"exit code: {result.returncode}\n"
            f"command: {' '.join(command)}\n"
            f"stdout:\n{result.stdout}\n"
            f"stderr:\n{result.stderr}"
        )
    return result.stdout


def set_target_bias(config, imu_name, bg_rad_s=None, ba_ms2=None, estimator=None):
    config = json.loads(json.dumps(config))
    config.setdefault("engine", {})
    if estimator:
        config["engine"]["bias_estimator"] = estimator
    for imu in config["imus"]:
        if imu["name"] == imu_name:
            # Preserve the caller's ordinary alignment choice.  This tool
            # calibrates bias only; it must not secretly improve attitude,
            # position, or velocity initialization with truth.
            if bg_rad_s is not None:
                imu["initial_gyro_bias_deg_s"] = (np.asarray(bg_rad_s) * DEG_PER_RAD).tolist()
                imu["initial_accel_bias_ms2"] = np.asarray(ba_ms2).tolist()
            return config
    raise ValueError(f"IMU not found in config: {imu_name}")


def write_config(path, config):
    path.write_text(json.dumps(config, indent=2), encoding="utf-8")


def loss_from_error(path, duration_s):
    data = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    t = data[:, 0] - data[0, 0]
    data = data[t <= duration_s]
    if len(data) < 3:
        raise RuntimeError("calibration interval has fewer than three output epochs")
    horizontal = data[:, 10]
    velocity = np.linalg.norm(data[:, 4:7], axis=1)
    attitude = np.linalg.norm(data[:, 7:10], axis=1)
    # Dimensionless, trajectory-wide objective; these are deliberately scales,
    # not measurement updates.  Position is capped to stop the last few epochs
    # from dominating the constant-bias fit.
    residual = np.column_stack((np.minimum(horizontal, 5000.0) / 100.0,
                                velocity / 1.0, attitude / 1.0))
    return float(np.mean(residual * residual))


def parsed_static_bias(stdout):
    match = re.search(r"bg \[deg/h\]:\s*([^;]+); ba \[mGal\]:\s*(.+)", stdout)
    if not match:
        raise RuntimeError("could not read static bias diagnostic from navsim output")
    bg = np.fromstring(match.group(1), sep=" ") / (DEG_PER_RAD * 3600.0)
    ba = np.fromstring(match.group(2), sep=" ") * 1e-5
    if len(bg) != 3 or len(ba) != 3:
        raise RuntimeError("static bias diagnostic has an unexpected format")
    return np.r_[bg, ba]


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--imu", required=True)
    ap.add_argument("--config", default="config/imus.json")
    ap.add_argument("--navsim", default="out/mingw-release/bin/navsim.exe")
    ap.add_argument("--out", default="out/oracle_bias")
    ap.add_argument("--calibration-duration", type=float, default=60.0)
    ap.add_argument("--maxiter", type=int, default=80)
    args = ap.parse_args()

    from scipy.optimize import minimize

    navsim = Path(args.navsim).resolve()
    if not navsim.is_file():
        raise FileNotFoundError(f"navsim executable not found: {navsim}")
    base = json.loads(Path(args.config).read_text(encoding="utf-8"))
    out = Path(args.out).resolve()
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f"output directory is not empty: {out}; choose a new --out path")
    out.mkdir(parents=True, exist_ok=True)
    work = out / "work"
    work.mkdir()

    # First run gets the robust-static estimate used as optimizer initial point.
    initial_cfg = set_target_bias(base, args.imu, estimator="robust")
    initial_path = work / "robust.json"
    write_config(initial_path, initial_cfg)
    stdout = execute([str(navsim), "--config", str(initial_path), "--imu", args.imu,
                      "--mode", "ins", "--duration", str(args.calibration_duration),
                      "--out", str(out / "robust_static")])
    x0 = parsed_static_bias(stdout)
    print("Robust-static initial guess [rad/s, m/s^2]:", x0)

    cache = {}
    def objective(x):
        key = tuple(np.round(x, 10))
        if key in cache:
            return cache[key]
        cfg = set_target_bias(base, args.imu, x[:3], x[3:])
        cfg_path = work / "candidate.json"
        run_out = work / ("eval_%03d" % len(cache))
        write_config(cfg_path, cfg)
        execute([str(navsim), "--config", str(cfg_path), "--imu", args.imu,
                 "--mode", "ins", "--duration", str(args.calibration_duration),
                 "--out", str(run_out)])
        value = loss_from_error(run_out / f"{args.imu}_ins_error.csv",
                                args.calibration_duration)
        cache[key] = value
        print(f"oracle evaluation {len(cache)}: loss={value:.6g}")
        return value

    # Conservative physical search bounds: ±0.02 rad/s and ±1 m/s².
    bounds = [(-0.02, 0.02)] * 3 + [(-1.0, 1.0)] * 3
    result = minimize(objective, x0, method="Powell", bounds=bounds,
                      options={"maxiter": args.maxiter, "disp": True})
    optimum = result.x
    final_cfg = set_target_bias(base, args.imu, optimum[:3], optimum[3:])
    write_config(out / "oracle_calibrated_config.json", final_cfg)
    execute([str(navsim), "--config", str(out / "oracle_calibrated_config.json"),
             "--imu", args.imu, "--mode", "ins", "--out", str(out / "oracle_constant")])
    report = {"imu": args.imu, "calibration_duration_s": args.calibration_duration,
              "objective": float(result.fun), "evaluations": len(cache),
              "bg_rad_s": optimum[:3].tolist(),
              "bg_deg_hr": (optimum[:3] * DEG_PER_RAD * 3600.0).tolist(),
              "ba_ms2": optimum[3:].tolist(), "ba_mgal": (optimum[3:] * 1e5).tolist()}
    (out / "oracle_bias_result.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
