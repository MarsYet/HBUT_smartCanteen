"""A-02 原始分辨率（不降采样）双路 NDI 抓帧。

课程 dashboards 用的 ndi_preview._png 会按 (width+511)//512 降采样，inside 1600x1200 被压到 400x300，
小尺寸顾客/椅子在降采样后难以辨认，直接影响 AI 视觉计数精度。
本脚本复用 data_service.ndi_preview 的接收逻辑，仅替换 PNG 编码为 step=1（原始分辨率），用于 A-02 识别精度对比。

用法（18140 不必带 --ndi-preview，Unity 营业中即可）：
    D:\classDesign\Python312\python.exe evidence\A\A-02_vision\scripts\a02_capture_hires.py --step 1
"""
from __future__ import annotations

import argparse
import base64
import json
import struct
import sys
import threading
import time
import zlib
from ctypes import string_at
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]
TK = ROOT / "TeachingKit"
OUT = Path(__file__).resolve().parents[1] / "hires"

sys.path.insert(0, str(TK))
from data_service import ndi_preview as NP  # noqa: E402


def png_hi(video, step: int = 1) -> bytes:
    width = (video.width + step - 1) // step
    height = (video.height + step - 1) // step
    rows = bytearray()
    for y in range(0, video.height, step):
        source = string_at(video.data + y * video.stride, video.width * 4)
        rgb = bytearray(width * 3)
        for channel, offset in enumerate((2, 1, 0)):
            rgb[channel::3] = source[offset::4 * step]
        rows.extend(b"\0" + rgb)

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(rows, 3)) + chunk(b"IEND", b"")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--step", type=int, default=1)
    ap.add_argument("--tag", default="hires")
    ap.add_argument("--wait", type=float, default=90.0)
    args = ap.parse_args()

    OUT.mkdir(parents=True, exist_ok=True)
    snapshot = OUT / "live"
    snapshot.parent.mkdir(parents=True, exist_ok=True)

    NP._png = lambda video: png_hi(video, args.step)  # noqa: SLF001

    stop = threading.Event()
    threading.Thread(target=NP.run, args=(stop, snapshot), daemon=True).start()

    deadline = time.time() + args.wait
    packets = {}
    while time.time() < deadline:
        packets = {}
        for sensor in ("outside", "inside"):
            try:
                packets[sensor] = json.loads(NP.raw_path(snapshot, sensor).read_text(encoding="utf-8"))
            except Exception:  # noqa: BLE001
                pass
        if len(packets) == 2:
            break
        time.sleep(1.5)

    if len(packets) != 2:
        print("两路高分辨率帧未就绪", flush=True)
        stop.set()
        return 2

    meta = {}
    for sensor, packet in packets.items():
        png = OUT / f"{args.tag}_{sensor}.png"
        png.write_bytes(base64.b64decode(packet["png_base64"]))
        meta[sensor] = {"frame": packet.get("frame"), "session_id": packet.get("session_id"),
                        "simulation_hour": packet.get("simulation_hour"),
                        "size_bytes": png.stat().st_size, "png": png.name,
                        "raw_preview": NP.raw_path(snapshot, sensor).name}
    stop.set()
    time.sleep(1.0)
    (OUT / f"{args.tag}_manifest.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(meta, ensure_ascii=False), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
