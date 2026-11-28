"""Rehearse and encode the seven-chapter OpenGL showcase with Chinese subtitles."""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
import re
import shutil
import subprocess
import time
from pathlib import Path

NO_WINDOW = subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0
EVENT_PREFIX = "STORY_EVENT "


def read_ppm(pipe):
    signature = pipe.readline()
    if not signature:
        return None
    if signature != b"P6\n":
        raise RuntimeError(f"Invalid PPM signature: {signature[:80]!r}")
    dims = pipe.readline().split()
    if len(dims) != 2:
        raise RuntimeError("Invalid PPM dimensions")
    width, height = map(int, dims)
    if not 0 < width <= 3600 or not 0 < height <= 2200 or pipe.readline() != b"255\n":
        raise RuntimeError("Unsupported PPM dimensions or sample depth")
    remaining = width * height * 3
    chunks = []
    while remaining:
        chunk = pipe.read(remaining)
        if not chunk:
            raise RuntimeError("Truncated PPM frame")
        chunks.append(chunk)
        remaining -= len(chunk)
    payload = b"".join(chunks)
    return width, height, payload


def parse_events(path: Path) -> list[dict]:
    return [json.loads(line[len(EVENT_PREFIX):])
            for line in path.read_text(encoding="utf-8", errors="replace").splitlines()
            if line.startswith(EVENT_PREFIX)]


def resolve_timeline(plan: dict, events: list[dict]) -> dict:
    times = {event["event"]: event["time"] for event in events if event["event"] != "resize"}

    def resolve(value):
        if isinstance(value, (int, float)):
            return float(value)
        match = re.fullmatch(r"([a-z_]+)([+-]\d+(?:\.\d+)?)?", value)
        if not match or match[1] not in times:
            raise ValueError(f"Unresolved storyboard anchor: {value!r}")
        return times[match[1]] + float(match[2] or 0)

    result = {key: plan[key] for key in ("title", "duration", "fps", "seed")}
    for key in ("chapters", "cues"):
        previous = 0.0
        rows = []
        for start, end, text in plan[key]:
            start, end = round(resolve(start), 3), round(resolve(end), 3)
            if abs(start - previous) > 0.001 or end <= start:
                raise ValueError(f"Non-contiguous or empty {key} interval: {start}, {end}, {text}")
            if key == "cues" and len(text.splitlines()) > 2:
                raise ValueError(f"Subtitle exceeds two lines: {text}")
            rows.append([start, end, text])
            previous = end
        if abs(previous - plan["duration"]) > 0.001:
            raise ValueError(f"Incomplete {key}: ends at {previous}")
        result[key] = rows
    result["events"] = events
    return result


def timestamp(seconds: float, *, ass: bool = False) -> str:
    rate = 100 if ass else 1000
    ticks = round(seconds * rate)
    whole, fraction = divmod(ticks, rate)
    minutes, second = divmod(whole, 60)
    hour, minute = divmod(minutes, 60)
    return (f"{hour}:{minute:02d}:{second:02d}.{fraction:02d}" if ass else
            f"{hour:02d}:{minute:02d}:{second:02d},{fraction:03d}")


def write_subtitles(timeline: dict, work: Path) -> None:
    srt = "\n".join(f"{i}\n{timestamp(start)} --> {timestamp(end)}\n{text}\n"
                    for i, (start, end, text) in enumerate(timeline["cues"], 1))
    (work / "showcase.srt").write_text(srt, encoding="utf-8")
    header = """[Script Info]
Title: Forest Patrol - Complete Showcase
ScriptType: v4.00+
PlayResX: 1920
PlayResY: 1080
WrapStyle: 2
ScaledBorderAndShadow: yes

[V4+ Styles]
Format: Name, Fontname, Fontsize, PrimaryColour, SecondaryColour, OutlineColour, BackColour, Bold, Italic, Underline, StrikeOut, ScaleX, ScaleY, Spacing, Angle, BorderStyle, Outline, Shadow, Alignment, MarginL, MarginR, MarginV, Encoding
Style: Subtitle,Microsoft YaHei,32,&H00FFFFFF,&H00FFFFFF,&H800D1511,&H800D1511,0,0,0,0,100,100,0,0,3,8,0,2,65,65,30,1
Style: Chapter,Microsoft YaHei,30,&H00D0F2DF,&H00FFFFFF,&H800D1511,&H800D1511,-1,0,0,0,100,100,0,0,3,8,0,8,80,80,25,1

[Events]
Format: Layer, Start, End, Style, Name, MarginL, MarginR, MarginV, Effect, Text
"""
    lines = [header]
    for key, style in (("chapters", "Chapter"), ("cues", "Subtitle")):
        for start, end, text in timeline[key]:
            if any(char in text for char in "{}\\"):
                raise ValueError("Subtitle text cannot contain ASS control characters")
            escaped = text.replace("\n", r"\N")
            lines.append(f"Dialogue: 0,{timestamp(start, ass=True)},{timestamp(end, ass=True)},"
                         f"{style},,0,0,0,,{escaped}\n")
    (work / "showcase.ass").write_text("".join(lines), encoding="utf-8-sig")
    (work / "resolved-storyboard.json").write_text(
        json.dumps(timeline, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def digest(path: Path) -> str:
    with path.open("rb") as file:
        return hashlib.file_digest(file, "sha256").hexdigest()


def source_state(root: Path) -> dict:
    def git(*args):
        return subprocess.check_output(["git", *args], cwd=root, text=True,
                                       encoding="utf-8", creationflags=NO_WINDOW).strip()
    relevant = ["main.cpp", "render.cpp", "render.hpp", "make_long_demo.py", "CMakeLists.txt",
                "motion.cpp", "controllers.cpp", "video/storyboard.json"]
    return {"commit": git("rev-parse", "HEAD"),
            "tracked_changes": git("diff", "--name-only", "HEAD", "--", "forest_lab").splitlines(),
            "source_sha256": {name: digest(root / "forest_lab" / name) for name in relevant}}


def probe_video(ffprobe: str, path: Path, frames: int) -> dict:
    probe = json.loads(subprocess.check_output(
        [ffprobe, "-v", "error", "-count_frames", "-show_streams", "-show_format", "-of", "json", str(path)],
        text=True, encoding="utf-8", creationflags=NO_WINDOW))
    streams = probe["streams"]
    if len(streams) != 1 or streams[0]["codec_type"] != "video":
        raise RuntimeError("Expected exactly one silent video stream")
    stream = streams[0]
    if (stream["codec_name"], stream["width"], stream["height"], stream["r_frame_rate"],
            int(stream["nb_read_frames"])) != ("h264", 1920, 1080, "30/1", frames):
        raise RuntimeError(f"Unexpected encoded video properties: {stream}")
    if abs(float(probe["format"]["duration"]) - 300) > 0.04:
        raise RuntimeError("Encoded duration is not five minutes")
    return probe


def encode(args, plan: dict, timeline: dict, ffmpeg: str, ffprobe: str, work: Path) -> None:
    width, height = map(int, args.size.lower().split("x"))
    frame_target = plan["duration"] * plan["fps"]
    partial = args.output.with_name(args.output.stem + ".partial.mp4")
    if args.output.exists() or partial.exists():
        raise FileExistsError(f"Refusing to overwrite existing footage: {args.output} or {partial}")
    root = Path(__file__).resolve().parent.parent
    provenance = {"created_utc": datetime.now(timezone.utc).isoformat(),
                  "source": source_state(root), "executable_sha256": digest(args.executable),
                  "storyboard_sha256": digest(args.plan), "seed": plan["seed"],
                  "capture_size": [width, height], "output_size": [1920, 1080],
                  "capture_method": "Scripted native OpenGL frames with real controllers and GLFW window resizes",
                  "audio": "none", "events": timeline["events"],
                  "batman_credit": {
                      "title": "Low poly batman from THE BATMAN",
                      "authors": ["CVRxEarth", "Immfs.1998"],
                      "source": "https://sketchfab.com/3d-models/low-poly-batman-from-the-batman-120c2cf9ebe44150a312e7fd793883b8",
                      "license": "CC BY 4.0", "license_url": "https://creativecommons.org/licenses/by/4.0/",
                      "modifications": "Reduced to 5822 triangles, material conversion and animation adaptation"},
                  "assets_sha256": {p.name: digest(p) for p in sorted((args.executable.parent / "assets").iterdir())
                                    if p.is_file() and p.suffix in (".obj", ".mtl", ".rig")}}
    ffmpeg_cmd = [ffmpeg, "-hide_banner", "-loglevel", "warning", "-n",
                  "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
                  "-r", str(plan["fps"]), "-i", "-", "-vf", "scale=1920:1080:flags=lanczos,ass=showcase.ass",
                  "-an", "-c:v", "libx264", "-preset", "veryfast", "-crf", "18",
                  "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(partial)]
    frames = 0
    started = time.monotonic()
    producer = encoder = None
    with (work / "recording.log").open("wb") as recording_log, (work / "encoding.log").open("wb") as encoding_log:
        try:
            producer = subprocess.Popen([str(args.executable), "--showcase-long", "--size", args.size,
                                         "--rabbit-seed", str(plan["seed"])], stdout=subprocess.PIPE,
                                        stderr=recording_log, creationflags=NO_WINDOW)
            encoder = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                       stderr=encoding_log, cwd=work, creationflags=NO_WINDOW)
            assert producer.stdout is not None and encoder.stdin is not None
            while True:
                frame = read_ppm(producer.stdout)
                if frame is None:
                    break
                fw, fh, payload = frame
                if (fw, fh) != (width, height):
                    raise RuntimeError(f"Unexpected recording canvas: {(fw, fh)}")
                encoder.stdin.write(payload)
                frames += 1
                if frames % 300 == 0:
                    print(f"Frames {frames}/{frame_target}; video {frames / plan['fps']:.0f}s; "
                          f"elapsed {time.monotonic() - started:.0f}s", flush=True)
            encoder.stdin.close()
            producer_rc, encoder_rc = producer.wait(), encoder.wait()
            if producer_rc or encoder_rc:
                raise RuntimeError(f"Recording failed: OpenGL={producer_rc}, ffmpeg={encoder_rc}. See {work}")
            if frames != frame_target:
                raise RuntimeError(f"Expected {frame_target} frames; received {frames}")
        finally:
            for process in (producer, encoder):
                if process is not None and process.poll() is None:
                    process.kill()
                    process.wait()
    if parse_events(work / "recording.log") != timeline["events"]:
        raise RuntimeError("Recording events differ from rehearsal; subtitle synchronization rejected")
    probe = probe_video(ffprobe, partial, frame_target)
    (work / "ffprobe.json").write_text(json.dumps(probe, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    provenance.update({"frames": frames, "duration_seconds": 300, "fps": 30,
                       "video_sha256": digest(partial), "elapsed_seconds": round(time.monotonic() - started, 2)})
    asset_hashes = {p.name: digest(p) for p in sorted((args.executable.parent / "assets").iterdir())
                    if p.is_file() and p.suffix in (".obj", ".mtl", ".rig")}
    if (digest(args.executable) != provenance["executable_sha256"]
            or source_state(root) != provenance["source"] or asset_hashes != provenance["assets_sha256"]):
        raise RuntimeError("Source or executable changed during recording; delivery rejected")
    os.replace(partial, args.output)
    shutil.copy2(work / "showcase.srt", args.output.with_suffix(".srt"))
    args.output.with_suffix(".json").write_text(json.dumps(provenance, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"Saved {frames} verified OpenGL frames: {args.output}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--size", default="1920x1080")
    parser.add_argument("--ffmpeg", type=Path)
    parser.add_argument("--ffprobe", type=Path)
    parser.add_argument("--plan", type=Path, default=Path(__file__).resolve().parent / "video/storyboard.json")
    parser.add_argument("--work-dir", type=Path)
    parser.add_argument("--prepare-only", action="store_true", help="Rehearse and write subtitles without encoding")
    args = parser.parse_args()
    args.executable, args.output, args.plan = args.executable.resolve(), args.output.resolve(), args.plan.resolve()
    try:
        width, height = map(int, args.size.lower().split("x"))
    except ValueError:
        parser.error("--size must be WIDTHxHEIGHT")
    if not 320 <= width <= 3600 or not 240 <= height <= 2200 or width * 9 != height * 16:
        parser.error("--size must be a supported 16:9 canvas; default is 1920x1080")
    ffmpeg = str(args.ffmpeg.resolve()) if args.ffmpeg else shutil.which("ffmpeg")
    ffprobe = str(args.ffprobe.resolve()) if args.ffprobe else shutil.which("ffprobe")
    if not args.prepare_only and (not ffmpeg or not ffprobe):
        parser.error("ffmpeg and ffprobe must be on PATH or supplied explicitly")
    plan = json.loads(args.plan.read_text(encoding="utf-8"))
    if (plan["duration"], plan["fps"]) != (300, 30):
        raise ValueError("The native storyboard is fixed at 300 seconds and 30 fps")
    work = (args.work_dir or args.output.parent / "video-work").resolve()
    work.mkdir(parents=True, exist_ok=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with (work / "audit.log").open("wb") as log:
        subprocess.run([str(args.executable), "--showcase-audit", "--size", args.size,
                        "--rabbit-seed", str(plan["seed"])], stdout=log, stderr=log,
                       check=True, creationflags=NO_WINDOW)
    timeline = resolve_timeline(plan, parse_events(work / "audit.log"))
    write_subtitles(timeline, work)
    print(f"Rehearsal passed; {len(timeline['cues'])} subtitles aligned to actual story events", flush=True)
    if not args.prepare_only:
        encode(args, plan, timeline, ffmpeg, ffprobe, work)


if __name__ == "__main__":
    main()
