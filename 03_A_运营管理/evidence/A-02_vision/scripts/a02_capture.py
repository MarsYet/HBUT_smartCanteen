"""A-02 双路 NDI 帧与真值同步采集脚本（可复现）。

用法（先启动 18140 数据服务带 --ndi-preview，Unity 处于 AutoOperations 营业中）：
    D:\classDesign\Python312\python.exe evidence\A\A-02_vision\scripts\a02_capture.py --rounds 3 --gap 6

行为：
1. 复用 data_service.ndi_preview.run 接收 Unity 两路 NDI（outside/inside），写 Validation/ndi-analytics/live.*.raw-preview.json；
2. 每轮等待两路帧号更新后，快照 raw-preview、解出 PNG，并同步记录 /api/v2/status 与 Unity RunArchive 事件流；
3. 事件流快照作为人工复算真值（入店累计、在座人数、桌位使用次数），供 A-02 误差统计使用。
"""
from __future__ import annotations

import argparse
import base64
import json
import shutil
import sys
import threading
import time
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]          # ...\HBUT-RESTAURANT
TK = ROOT / "TeachingKit"
OUT_DIR = Path(__file__).resolve().parents[1]       # evidence\A\A-02_vision
SNAPSHOT = ROOT / "Validation" / "ndi-analytics" / "live"
RUN_ARCHIVE = Path.home() / "AppData/LocalLow/DefaultCompany/HBUT-RESTAURANT/RunArchive"
API = "http://127.0.0.1:18140"

sys.path.insert(0, str(TK))
from data_service import ndi_preview as NP  # noqa: E402


def _get(path: str, timeout: float = 8.0):
    try:
        with urllib.request.urlopen(API + path, timeout=timeout) as resp:
            return json.loads(resp.read().decode("utf-8"))
    except Exception as exc:  # noqa: BLE001
        return {"_error": str(exc)}


def _load(sensor: str):
    try:
        return json.loads(NP.raw_path(SNAPSHOT, sensor).read_text(encoding="utf-8"))
    except Exception:  # noqa: BLE001
        return None


def _events_path(run_id: str) -> Path:
    return RUN_ARCHIVE / run_id / "day-000.events.jsonl"


def _event_snapshot(run_id: str, minute: float) -> dict:
    path = _events_path(run_id)
    rows = []
    if path.exists():
        for line in path.read_text(encoding="utf-8").splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                ev = json.loads(line)
            except json.JSONDecodeError:
                continue
            if minute is None or ev.get("minute", 0) <= minute + 1e-6:
                rows.append(ev)
    entered = sum(1 for e in rows if e.get("type") == "guest_arrived" and e.get("decision") == "entered")
    counted = sum(1 for e in rows if e.get("type") == "guest_arrived")
    seated = sum(1 for e in rows if e.get("type") == "guest_seated")
    left = sum(1 for e in rows if e.get("type") in ("guest_left", "guest_departed"))
    tables = {}
    for e in rows:
        if e.get("type") == "guest_seated" and e.get("table_id"):
            tables[e["table_id"]] = tables.get(e["table_id"], 0) + 1
    return {
        "total_events_upto_minute": len(rows),
        "guest_arrived_all": counted,
        "guest_arrived_entered": entered,
        "guest_seated": seated,
        "guest_left": left,
        "in_seat_net": seated - left,
        "table_use": tables,
        "table_use_total": sum(tables.values()),
        "tables_used": len(tables),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--rounds", type=int, default=3)
    ap.add_argument("--gap", type=float, default=6.0)
    ap.add_argument("--wait", type=float, default=45.0)
    ap.add_argument("--prefix", default="run2", help="输出文件名前缀，避免多轮采集互相覆盖")
    args = ap.parse_args()

    OUT_DIR.mkdir(parents=True, exist_ok=True)
    SNAPSHOT.parent.mkdir(parents=True, exist_ok=True)

    stop = threading.Event()
    worker = threading.Thread(target=NP.run, args=(stop, SNAPSHOT), daemon=True)
    worker.start()

    prev = {}
    records = []
    for index in range(args.rounds):
        deadline = time.time() + args.wait
        current = {}
        while time.time() < deadline:
            current = {s: _load(s) for s in ("outside", "inside")}
            ready = all(current.get(s) and current[s].get("frame") != prev.get(s) for s in ("outside", "inside"))
            if ready:
                break
            time.sleep(1.5)
        if not all(current.get(s) for s in ("outside", "inside")):
            print(f"[round {index}] 两路 NDI 帧未就绪，跳过", flush=True)
            continue

        status = _get("/api/v2/status")
        run_id = status.get("run_id") or current["inside"].get("session_id")
        minute = status.get("minute")
        record = {
            "round": index,
            "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "run_id": run_id,
            "status": status,
            "events_truth": _event_snapshot(run_id, minute),
            "streams": {},
        }
        for sensor in ("outside", "inside"):
            packet = current[sensor]
            stem = f"{args.prefix}_t{index}_{sensor}"
            raw_copy = OUT_DIR / f"{stem}.raw-preview.json"
            shutil.copyfile(NP.raw_path(SNAPSHOT, sensor), raw_copy)
            png_path = OUT_DIR / f"{stem}.png"
            png_path.write_bytes(base64.b64decode(packet["png_base64"]))
            record["streams"][sensor] = {
                "frame": packet.get("frame"),
                "session_id": packet.get("session_id"),
                "simulation_hour": packet.get("simulation_hour"),
                "simulation_seconds": packet.get("simulation_seconds"),
                "png": png_path.name,
                "raw_preview": raw_copy.name,
                "seat_count": len(packet.get("seats") or []),
                "seat_layout_revision": packet.get("seat_layout_revision"),
            }
            prev[sensor] = packet.get("frame")
        events_src = _events_path(run_id)
        if events_src.exists():
            shutil.copyfile(events_src, OUT_DIR / f"{args.prefix}_t{index}.events.jsonl")
        records.append(record)
        print(f"[round {index}] hour={record['streams']['inside']['simulation_hour']} "
              f"entered={record['events_truth']['guest_arrived_entered']} "
              f"in_seat={record['events_truth']['in_seat_net']}", flush=True)
        if index + 1 < args.rounds:
            time.sleep(args.gap)

    stop.set()
    time.sleep(1.5)
    (OUT_DIR / f"capture_manifest_{args.prefix}.json").write_text(
        json.dumps({"rounds": records, "snapshot": str(SNAPSHOT), "api": API}, ensure_ascii=False, indent=2),
        encoding="utf-8")
    print("manifest:", OUT_DIR / f"capture_manifest_{args.prefix}.json", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
