"""A 线 AX-02：两路 NDI 采集器（自研接收端，不依赖数据服务重启）。

用法：
  python ndi_capture.py --out <目录> --seconds 600 --every-sim 20
每路按模拟时间间隔抽帧，保存 PNG 原图 + meta.json（含 Unity 元数据 XML 解析后的字段）。
"""
import argparse
import ctypes as C
import glob
import json
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from PIL import Image

DLL_GLOB = r"C:\Users\hp\WorkBuddy\spaces\2026_12_03_13-56-11\edam\HBUT-RESTAURANT\Library\PackageCache\jp.keijiro.klak.ndi*\Plugin\Windows\Processing.NDI.Lib.x64.dll"
SENSORS = {"inside": "Inside Stream", "outside": "Outside Stream"}


class Source(C.Structure):
    _fields_ = [("p_ndi_name", C.c_char_p), ("p_url_address", C.c_char_p)]


class FindSettings(C.Structure):
    _fields_ = [("show_local_sources", C.c_bool), ("p_groups", C.c_char_p), ("p_extra_ips", C.c_char_p)]


class RecvCreate(C.Structure):
    _fields_ = [
        ("p_ndi_recv_name", C.c_char_p),
        ("source_to_connect_to", Source),
        ("color_format", C.c_int),
        ("bandwidth", C.c_int),
        ("allow_video_fields", C.c_bool),
    ]


class VideoFrame(C.Structure):
    _fields_ = [
        ("xres", C.c_int),
        ("yres", C.c_int),
        ("FourCC", C.c_int),
        ("frame_rate_N", C.c_int),
        ("frame_rate_D", C.c_int),
        ("picture_aspect_ratio", C.c_float),
        ("frame_format_type", C.c_int),
        ("timecode", C.c_int64),
        ("p_data", C.c_void_p),
        ("line_stride_in_bytes", C.c_int),
        ("p_metadata", C.c_char_p),
        ("timestamp", C.c_int64),
    ]


class AudioFrame(C.Structure):
    _fields_ = [
        ("sample_rate", C.c_int), ("no_channels", C.c_int), ("no_samples", C.c_int),
        ("timecode", C.c_int64), ("FourCC", C.c_int), ("channel_stride_in_bytes", C.c_int),
        ("p_data", C.c_void_p), ("timestamp", C.c_int64),
    ]


class MetaFrame(C.Structure):
    _fields_ = [("length", C.c_int), ("timecode", C.c_int64), ("p_data", C.c_char_p)]


COLOR_BGRX_BGRA = 100
BANDWIDTH_HIGHEST = 0
FRAME_TYPE_VIDEO = 1
FRAME_TYPE_NONE = 0


def load_lib():
    dll = glob.glob(DLL_GLOB)[0]
    lib = C.CDLL(dll)

    def bind(name, restype, *args):
        f = getattr(lib, "NDIlib_" + name)
        f.restype = restype
        f.argtypes = list(args)
        return f

    api = {
        "initialize": bind("initialize", C.c_bool),
        "find_create": bind("find_create_v2", C.c_void_p, C.POINTER(FindSettings)),
        "find_get": bind("find_get_current_sources", C.POINTER(Source), C.c_void_p, C.POINTER(C.c_uint32)),
        "recv_create": bind("recv_create_v3", C.c_void_p, C.POINTER(RecvCreate)),
        "recv_capture": bind("recv_capture_v3", C.c_int, C.c_void_p,
                             C.POINTER(VideoFrame), C.POINTER(AudioFrame), C.POINTER(MetaFrame), C.c_uint32),
        "recv_free_video": bind("recv_free_video_v2", None, C.c_void_p, C.POINTER(VideoFrame)),
        "recv_destroy": bind("recv_destroy", None, C.c_void_p),
        "find_destroy": bind("find_destroy", None, C.c_void_p),
    }
    api["initialize"]()
    return lib, api


def list_sources(api, wait_s=6.0):
    settings = FindSettings(True, None, None)
    finder = api["find_create"](C.byref(settings))
    deadline = time.time() + wait_s
    found = {}
    while time.time() < deadline:
        n = C.c_uint32(0)
        arr = api["find_get"](finder, C.byref(n))
        for k in range(n.value):
            s = arr[k]
            name = (s.p_ndi_name or b"").decode("utf-8", "ignore")
            found[name] = s
        if len(found) >= len(SENSORS):
            break
        time.sleep(0.5)
    return finder, found


def parse_meta(xml_text):
    out = {}
    if not xml_text:
        return out
    try:
        root = ET.fromstring(xml_text)
    except Exception:
        return {"raw": xml_text[:500]}
    for child in root:
        tag, text = child.tag, (child.text or "").strip()
        if len(child):
            out[tag] = {c.tag: c.text for c in child}
        else:
            try:
                out[tag] = int(text)
            except ValueError:
                try:
                    out[tag] = float(text)
                except ValueError:
                    out[tag] = text
    return out


def save_frame(frame, path, sensor, meta):
    w, h, stride = frame.xres, frame.yres, frame.line_stride_in_bytes
    buf = C.string_at(frame.p_data, stride * h)
    arr = np.frombuffer(buf, dtype=np.uint8, count=stride * h).reshape(h, stride)
    arr = arr[:, : w * 4].reshape(h, w, 4)
    mode = "BGRA" if frame.FourCC == 0x41524742 else "BGRX"
    Image.frombytes("RGBA", (w, h), arr.tobytes(), "raw", mode).convert("RGB").save(path, "PNG")
    return {"sensor": sensor, "width": w, "height": h, "fourcc": mode, "file": path.name}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--seconds", type=float, default=300)
    ap.add_argument("--every-sim", type=float, default=20.0)
    ap.add_argument("--max-frames", type=int, default=200)
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    lib, api = load_lib()
    finder, sources = list_sources(api)
    log = {"started_at": time.strftime("%Y-%m-%d %H:%M:%S"), "found_sources": sorted(sources), "captures": []}
    if not sources:
        log["error"] = "no NDI source found"
        (out / "capture_log.json").write_text(json.dumps(log, ensure_ascii=False, indent=2), encoding="utf-8")
        print("no sources")
        return

    handles = {}
    for sensor, sub in SENSORS.items():
        match = next((s for name, s in sources.items() if sub in name), None)
        if not match:
            continue
        rc = RecvCreate(b"HBUT A-line capture", match, COLOR_BGRX_BGRA, BANDWIDTH_HIGHEST, False)
        handles[sensor] = api["recv_create"](C.byref(rc))
        print("connected", sensor, "->", (match.p_ndi_name or b"").decode("utf-8", "ignore"), flush=True)

    last_sim = {}
    deadline = time.time() + args.seconds
    frames_total = 0
    while time.time() < deadline and frames_total < args.max_frames:
        got = False
        for sensor, h in handles.items():
            video, audio, meta = VideoFrame(), AudioFrame(), MetaFrame()
            t = api["recv_capture"](h, C.byref(video), C.byref(audio), C.byref(meta), 100)
            if t != FRAME_TYPE_VIDEO:
                continue
            got = True
            try:
                xml_text = None
                if video.p_metadata:
                    xml_text = C.string_at(video.p_metadata).decode("utf-8", "ignore")
                fields = parse_meta(xml_text)
                sim = fields.get("simulation_seconds")
                sim = float(sim) if isinstance(sim, (int, float)) else None
                prev = last_sim.get(sensor)
                due = prev is None or (sim is not None and sim - prev >= args.every_sim)
                if due:
                    idx = len([c for c in log["captures"] if c["sensor"] == sensor])
                    fname = f"{sensor}_%03d_d{fields.get('simulation_hour', 0)}_f{fields.get('frame', 0)}.png"
                    info = save_frame(video, out / (fname % idx), sensor, fields)
                    info.update({
                        "frame": fields.get("frame"),
                        "session_id": fields.get("session_id"),
                        "simulation_seconds": sim,
                        "simulation_hour": fields.get("simulation_hour"),
                        "metrics": fields.get("metrics") or {k: v for k, v in fields.items()
                                                             if k in ("entered", "passed", "seated", "empty_seats",
                                                                      "tables_completed", "occupancy")},
                        "meta_keys": sorted(fields.keys()),
                        "captured_at": time.strftime("%Y-%m-%d %H:%M:%S"),
                    })
                    log["captures"].append(info)
                    frames_total += 1
                    if sim is not None:
                        last_sim[sensor] = sim
                    print("saved", info["file"], "sim", sim, flush=True)
            finally:
                api["recv_free_video"](h, C.byref(video))
        if not got:
            time.sleep(0.2)

    for h in handles.values():
        api["recv_destroy"](h)
    api["find_destroy"](finder)
    log["finished_at"] = time.strftime("%Y-%m-%d %H:%M:%S")
    log["total_frames"] = len(log["captures"])
    (out / "capture_log.json").write_text(json.dumps(log, ensure_ascii=False, indent=2), encoding="utf-8")
    print("done frames:", log["total_frames"], flush=True)


if __name__ == "__main__":
    main()
