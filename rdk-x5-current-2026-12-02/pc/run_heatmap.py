"""Plot one completed robot run using its terminal CSV path or a local CSV."""

import csv
import hashlib
import math
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import sys
import tempfile


PACKAGE_DIR = Path(__file__).resolve().parent.parent
ROOT = PACKAGE_DIR / "run_heatmaps"
MAP_TOOLS = PACKAGE_DIR / "matlab"
FILENAME = re.compile(r"temperature_points_(\d{8}T\d{12}Z_[0-9a-fA-F]{8})\.csv")
PNG = "temperature_humidity_dewpoint_discomfort.png"
DI_CSV = "station_discomfort_index.csv"
GEOMETRY_STAMP = "plot_inputs.sha256"


def generate(source):
    source = source.strip().removeprefix("Temperature CSV:").strip().strip('"')
    name = Path(source).name
    match = FILENAME.fullmatch(name)
    if not match:
        raise ValueError("请粘贴本轮 Temperature CSV 的完整路径。")
    run_id = match.group(1)
    ROOT.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(dir=ROOT) as temporary:
        stage = Path(temporary)
        raw = stage / name
        if source.startswith("/home/sunrise/"):
            parent = PurePosixPath(source).parent
            if not re.fullmatch(r"/home/sunrise/RBE201TC/releases/[A-Za-z0-9_-]+", str(parent)):
                raise ValueError("请使用小车终端输出的 releases 目录下的 CSV 路径。")
            subprocess.run(["scp", "-o", "ConnectTimeout=8", "-o", "StrictHostKeyChecking=yes",
                            "sunrise@172.20.10.2:" + source, str(raw)], check=True)
        else:
            shutil.copyfile(source, raw)

        with raw.open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        if not rows or any(row["RunID"] != run_id for row in rows):
            raise ValueError("CSV 是空的，或表内 RunID 与所选文件名不一致。")
        points = [int(row["Detection point"]) for row in rows]
        if len(set(points)) != len(points) or not set(points) <= set(range(1, 35)):
            raise ValueError("采样点重复或超出 P01–P34，请检查原始文件。")
        def valid(row):
            if row["Status"].strip() != "success":
                return False
            try:
                return math.isfinite(float(row["Temperature_°C"])) and 0 < float(row["Humidity_%RH"]) <= 100
            except (TypeError, ValueError):
                return False
        count = sum(map(valid, rows))
        if not count:
            raise ValueError("这轮没有有效读数。")
        out = ROOT / run_id
        geometry = MAP_TOOLS / "room_geometry.mat"
        plot_inputs = (geometry, MAP_TOOLS / "plot_hand_push_maps.m", Path(__file__))
        def input_hash():
            digest = hashlib.sha256()
            for path in plot_inputs:
                digest.update(hashlib.sha256(path.read_bytes()).digest())
            return digest.hexdigest()
        geometry_hash = input_hash()
        stamp = out / GEOMETRY_STAMP
        if (all((out / f).is_file() for f in (PNG, DI_CSV, name, GEOMETRY_STAMP))
                and stamp.read_text(encoding="ascii").strip() == geometry_hash
                and (out / name).read_bytes() == raw.read_bytes()):
            print(f"{count}/34 个有效点。已有四合一成图：{out / PNG}")
            return
        with (stage / "checkpoint_mapping.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["StationID", "Detection point"])
            writer.writerows((f"P{point:02d}", point) for point in points)
        env = dict(os.environ, RDK_MAP_DIR=str(stage), RDK_MAP_CSV=str(raw), RDK_MAP_TOOLS=str(MAP_TOOLS))
        command = ("addpath(getenv('RDK_MAP_TOOLS')); d=getenv('RDK_MAP_DIR'); "
                   "set(groot,'DefaultFigureVisible','off'); "
                   "plot_hand_push_maps(getenv('RDK_MAP_CSV'),fullfile(d,'checkpoint_mapping.csv'),d,true)")
        subprocess.run(["matlab", "-batch", command], env=env, check=True)
        if not all((stage / f).is_file() for f in (PNG, DI_CSV)):
            raise RuntimeError("MATLAB 未生成完整的热力图和逐点 DI 结果。")
        if input_hash() != geometry_hash:
            raise RuntimeError("绘图期间底图或脚本已变更，请重新运行。")
        out.mkdir(exist_ok=True)
        stamp.unlink(missing_ok=True)
        for file in stage.iterdir():
            file.replace(out / file.name)
        staged_stamp = stage / GEOMETRY_STAMP
        staged_stamp.write_text(geometry_hash + "\n", encoding="ascii")
        staged_stamp.replace(stamp)
        print(f"{count}/34 个有效点。四合一成图：{out / PNG}")


if __name__ == "__main__":
    try:
        generate(sys.argv[1] if len(sys.argv) == 2 else input("粘贴本轮 Temperature CSV 路径，按回车："))
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.CalledProcessError) as exc:
        sys.exit(f"绘图未完成：{exc}")
