"""GNSS/INS 可视化平台后端。

纯 Python 标准库实现，零第三方依赖：
  - 托管 webapp/frontend 静态页面
  - 提供摘要 / 轨迹 / 误差 / GNSS 数据接口
  - POST /api/run 触发 C++ 解算程序

启动：
    python webapp/backend/server.py [--port 8000]
"""

import argparse
import csv
import json
import os
import subprocess
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

REPO = Path(__file__).resolve().parents[2]
FRONTEND = Path(__file__).resolve().parents[1] / "frontend"


def locate_navsim():
    """Find the executable produced by the supported CMake build layouts."""
    configured = os.environ.get("NAVSIM_PATH")
    candidates = [
        Path(configured) if configured else None,
        REPO / "out" / "mingw-release" / "bin" / "navsim.exe",
        REPO / "out" / "mingw-debug" / "bin" / "navsim.exe",
        REPO / "build" / "navsim.exe",  # legacy layout
    ]
    for candidate in candidates:
        if candidate and candidate.exists():
            return candidate
    # Keep the normal release path in diagnostics when the project is unbuilt.
    return REPO / "out" / "mingw-release" / "bin" / "navsim.exe"


NAVSIM = locate_navsim()

# 两套数据集：i2NAV 的 Awesome GINS（4 款 MEMS）与 KF-GINS（Leador-A15）。
# 每套数据集有独立的配置文件、GNSS 定位文件、结果目录和 IMU 元信息。
DATASETS = {
    "i2nav": {
        "label": "i2NAV · Awesome GINS（4 款 MEMS）",
        "config": "config/imus.json",
        "gnss": "data/GNSS RTK/GNSS_RTK.pos/GNSS_RTK.pos",
        "truth": "data/ICM20602/ICM20602/ICM20602/truth.nav",
        "results": "results/i2nav",
        "duration_s": 1617,
        "imu_info": {
            "ICM20602": {"grade": "消费级", "vendor": "InvenSense", "bias": "10.0 deg/hr"},
            "ADIS16460": {"grade": "工业级", "vendor": "Analog Devices", "bias": "8.0 deg/hr"},
            "ADIS16465": {"grade": "工业级", "vendor": "Analog Devices", "bias": "2.0 deg/hr"},
            "i300": {"grade": "工业级", "vendor": "Honeywell", "bias": "3.0 deg/hr"},
        },
    },
    "kf_data": {
        "label": "KF-GINS · Leador-A15",
        "config": "config/kf_data.json",
        "gnss": "data/KF_data/GNSS-RTK.txt",
        "truth": "data/KF_data/truth.nav",
        "results": "results/kf_data",
        "duration_s": 3414,
        "imu_info": {
            "Leador-A15": {"grade": "导航级 MEMS", "vendor": "Leador", "bias": "0.027 deg/hr"},
        },
    },
    "chongqing_data": {
        "label": "重庆山区 / AlgoT1-3",
        "config": "config/chongqing_data.json",
        "gnss": "data/ChongQingData/20240417_143143_gga.txt",
        "truth": "",
        "results": "results/chongqing_data",
        "duration_s": 4713,
        "imu_info": {
            "AlgoT1-3": {"grade": "车规级 MEMS", "vendor": "AlgoT1-3", "bias": "30 deg/hr"},
        },
    },
}
DEFAULT_DATASET = "kf_data"


def dataset(name):
    return DATASETS.get(name, DATASETS[DEFAULT_DATASET])


def ds_results(name):
    return REPO / dataset(name)["results"]


def ds_gnss(name):
    return REPO / dataset(name)["gnss"]


def json_response(handler, obj, status=200):
    body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
    handler.send_response(status)
    handler.send_header("Content-Type", "application/json; charset=utf-8")
    handler.send_header("Content-Length", str(len(body)))
    handler.send_header("Cache-Control", "no-store")
    handler.end_headers()
    handler.wfile.write(body)


def read_csv_rows(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def parse_error_csv(imu, mode, results_dir):
    path = results_dir / f"{imu}_{mode}_error.csv"
    if not path.exists():
        return None
    out = {"t": [], "dN": [], "dE": [], "dD": [], "dVn": [], "dVe": [],
           "dVd": [], "dRoll": [], "dPitch": [], "dYaw": [], "hor": [], "d3": []}
    for row in read_csv_rows(path):
        out["t"].append(float(row["t_sow"]))
        out["dN"].append(float(row["dN_m"]))
        out["dE"].append(float(row["dE_m"]))
        out["dD"].append(float(row["dD_m"]))
        out["dVn"].append(float(row["dVn_ms"]))
        out["dVe"].append(float(row["dVe_ms"]))
        out["dVd"].append(float(row["dVd_ms"]))
        out["dRoll"].append(float(row["dRoll_deg"]))
        out["dPitch"].append(float(row["dPitch_deg"]))
        out["dYaw"].append(float(row["dYaw_deg"]))
        out["hor"].append(float(row["hor_m"]))
        out["d3"].append(float(row["3d_m"]))
    return out


def parse_trajectory_csv(imu, mode, results_dir):
    path = results_dir / f"{imu}_{mode}.csv"
    if not path.exists():
        return None
    out = {"t": [], "lat": [], "lon": [], "h": [], "vn": [], "ve": [],
           "vd": [], "roll": [], "pitch": [], "yaw": []}
    for row in read_csv_rows(path):
        out["t"].append(float(row["t_sow"]))
        out["lat"].append(float(row["lat_deg"]))
        out["lon"].append(float(row["lon_deg"]))
        out["h"].append(float(row["h_m"]))
        out["vn"].append(float(row["vn_ms"]))
        out["ve"].append(float(row["ve_ms"]))
        out["vd"].append(float(row["vd_ms"]))
        out["roll"].append(float(row["roll_deg"]))
        out["pitch"].append(float(row["pitch_deg"]))
        out["yaw"].append(float(row["yaw_deg"]))
    return out


def parse_gnss(gnss_path):
    out = {"t": [], "lat": [], "lon": [], "h": [], "stdN": [], "stdE": [], "stdU": []}
    if gnss_path.suffix.lower() == ".txt" and "gga" in gnss_path.name.lower():
        offset = 259230.143
        with open(gnss_path, encoding="utf-8") as f:
            for line in f:
                p = line.strip().split(",")
                if len(p) < 10 or not p[0].endswith("GGA") or p[6] == "0":
                    continue
                utc = p[1]
                tod = int(utc[:2]) * 3600 + int(utc[2:4]) * 60 + float(utc[4:])
                lat_raw, lon_raw = float(p[2]), float(p[4])
                lat = int(lat_raw / 100) + (lat_raw % 100) / 60
                lon = int(lon_raw / 100) + (lon_raw % 100) / 60
                out["t"].append(tod + offset)
                out["lat"].append(-lat if p[3] == "S" else lat)
                out["lon"].append(-lon if p[5] == "W" else lon)
                out["h"].append(float(p[9]) + float(p[11] or 0))
                out["stdN"].append(0.5); out["stdE"].append(0.5); out["stdU"].append(1.0)
        return out
    with open(gnss_path, newline="", encoding="utf-8") as f:
        for row in csv.reader(f, delimiter=" ", skipinitialspace=True):
            row = [c for c in row if c != ""]
            if len(row) < 7:
                continue
            out["t"].append(float(row[0]))
            out["lat"].append(float(row[1]))
            out["lon"].append(float(row[2]))
            out["h"].append(float(row[3]))
            out["stdN"].append(float(row[4]))
            out["stdE"].append(float(row[5]))
            out["stdU"].append(float(row[6]))
    return out


def parse_truth(truth_path):
    """解析真值导航文件 truth.nav。

    每行至少 11 列：
      GNSS周  周内秒  纬度(deg)  经度(deg)  高度(m)  vN  vE  vD  roll  pitch  yaw
    第 1 列 GNSS 周在本数据集中为占位符，实际使用第 2~11 列。
    """
    out = {"t": [], "lat": [], "lon": [], "h": [], "vn": [], "ve": [],
           "vd": [], "roll": [], "pitch": [], "yaw": []}
    if not truth_path.exists():
        return out
    with open(truth_path, newline="", encoding="utf-8") as f:
        for row in csv.reader(f, delimiter=" ", skipinitialspace=True):
            row = [c for c in row if c != ""]
            if len(row) < 11:
                continue
            out["t"].append(float(row[1]))
            out["lat"].append(float(row[2]))
            out["lon"].append(float(row[3]))
            out["h"].append(float(row[4]))
            out["vn"].append(float(row[5]))
            out["ve"].append(float(row[6]))
            out["vd"].append(float(row[7]))
            out["roll"].append(float(row[8]))
            out["pitch"].append(float(row[9]))
            out["yaw"].append(float(row[10]))
    return out


def load_summary(results_dir, imu_info):
    path = results_dir / "summary.json"
    if not path.exists():
        return []
    rows = json.loads(path.read_text(encoding="utf-8"))
    for row in rows:
        row.update(imu_info.get(row.get("imu", ""), {}))
    return rows


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(FRONTEND), **kwargs)

    def log_message(self, fmt, *args):  # 安静一点
        sys.stderr.write("[webapp] " + fmt % args + "\n")

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path.startswith("/api/"):
            self.handle_api_get(parsed)
            return
        super().do_GET()

    def do_POST(self):
        parsed = urlparse(self.path)
        if parsed.path == "/api/run":
            self.handle_run()
            return
        self.send_error(404)

    def handle_api_get(self, parsed):
        route = parsed.path
        query = parse_qs(parsed.query)
        name = query.get("dataset", [DEFAULT_DATASET])[0]
        info = dataset(name)
        results_dir = ds_results(name)
        imu_info = info["imu_info"]

        if route == "/api/datasets":
            return json_response(self, {
                "default": DEFAULT_DATASET,
                "datasets": [{"id": k, "label": v["label"]} for k, v in DATASETS.items()],
            })
        if route == "/api/summary":
            return json_response(self, load_summary(results_dir, imu_info))
        if route == "/api/experiments":
            imus = sorted(imu_info.keys())
            return json_response(self, {"imus": imus, "imu_info": imu_info})
        if route == "/api/trajectories":
            path = results_dir / "trajectories.geojson"
            if path.exists():
                return json_response(self, json.loads(path.read_text(encoding="utf-8")))
            return json_response(self, {"type": "FeatureCollection", "features": []})
        if route == "/api/trajectory":
            data = parse_trajectory_csv(query.get("imu", [""])[0],
                                        query.get("mode", [""])[0], results_dir)
            return json_response(self, data if data else {})
        if route == "/api/errors":
            data = parse_error_csv(query.get("imu", [""])[0],
                                   query.get("mode", [""])[0], results_dir)
            return json_response(self, data if data else {})
        if route == "/api/gnss":
            return json_response(self, parse_gnss(ds_gnss(name)))
        if route == "/api/truth":
            truth = REPO / info["truth"] if info["truth"] else ds_gnss(name)
            return json_response(self, parse_truth(truth))
        if route == "/api/status":
            return json_response(self, {
                "dataset": name,
                "results": results_dir.exists(),
                "navsim": NAVSIM.exists(),
                "duration_s": info["duration_s"],
            })
        self.send_error(404)

    def handle_run(self):
        length = int(self.headers.get("Content-Length", 0))
        payload = json.loads(self.rfile.read(length) or b"{}")
        name = payload.get("dataset", DEFAULT_DATASET)
        info = dataset(name)
        imu_info = info["imu_info"]
        imu = payload.get("imu", "all")
        mode = payload.get("mode", "both")
        try:
            gnss_interval_s = float(payload.get("gnss_interval_s", 1.0))
        except (TypeError, ValueError):
            return json_response(self, {"ok": False, "error": "invalid gnss_interval_s"}, 400)
        if imu not in imu_info and imu != "all":
            return json_response(self, {"ok": False, "error": "unknown imu"}, 400)
        if mode not in ("ins", "ekf", "both"):
            return json_response(self, {"ok": False, "error": "unknown mode"}, 400)
        if not 0.0 < gnss_interval_s <= 3600.0:
            return json_response(self, {"ok": False, "error": "gnss_interval_s must be in (0, 3600]"}, 400)

        env = dict(os.environ)
        env["PATH"] = "C:\\msys64\\ucrt64\\bin;" + env.get("PATH", "")
        try:
            proc = subprocess.run(
                [str(NAVSIM), "--config", info["config"],
                 "--out", info["results"], "--imu", imu, "--mode", mode,
                 "--gnss-interval", str(gnss_interval_s)],
                cwd=str(REPO), env=env, capture_output=True, text=True,
                timeout=600, encoding="utf-8", errors="replace")
            return json_response(self, {
                "ok": proc.returncode == 0,
                "code": proc.returncode,
                "stdout": proc.stdout[-2000:],
                "stderr": proc.stderr[-2000:],
            })
        except subprocess.TimeoutExpired:
            return json_response(self, {"ok": False, "error": "timeout"}, 504)
        except OSError as exc:
            return json_response(self, {"ok": False, "error": str(exc)}, 500)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--host", default="127.0.0.1")
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"webapp backend serving at http://{args.host}:{args.port}")
    print(f"  frontend : {FRONTEND}")
    print("  datasets : " + ", ".join(
        f"{k} -> {v['results']}" for k, v in DATASETS.items()))
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
