"""Encode the hidden OpenGL long showcase into a real H.264 video."""
from __future__ import annotations

import argparse
import subprocess
from pathlib import Path


def read_ppm(pipe):
    if pipe.readline() != b"P6\n":
        return None
    dims = pipe.readline().split()
    if len(dims) != 2:
        raise RuntimeError("invalid PPM dimensions")
    width, height = map(int, dims)
    if pipe.readline() != b"255\n":
        raise RuntimeError("unsupported PPM sample depth")
    payload = pipe.read(width * height * 3)
    if len(payload) != width * height * 3:
        raise RuntimeError("truncated PPM frame")
    return width, height, payload


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--size", default="960x540")
    parser.add_argument("--ffmpeg", required=True, type=Path)
    args = parser.parse_args()
    width, height = map(int, args.size.lower().split("x"))
    args.output.parent.mkdir(parents=True, exist_ok=True)

    ffmpeg_cmd = [
        str(args.ffmpeg), "-y",
        "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{width}x{height}",
        "-r", "30", "-i", "-",
        "-vf", "scale=1920:1080:flags=lanczos",
        "-c:v", "libx264", "-preset", "veryfast", "-crf", "18",
        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(args.output),
    ]
    producer = subprocess.Popen(
        [str(args.executable.resolve()), "--showcase-long", "--size", args.size],
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    encoder = subprocess.Popen(ffmpeg_cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)
    frames = 0
    try:
        assert producer.stdout is not None
        assert encoder.stdin is not None
        while True:
            frame = read_ppm(producer.stdout)
            if frame is None:
                break
            fw, fh, payload = frame
            if (fw, fh) != (width, height):
                raise RuntimeError(f"unexpected frame size {(fw, fh)}")
            encoder.stdin.write(payload)
            frames += 1
        encoder.stdin.close()
        producer_rc = producer.wait()
        encoder_rc = encoder.wait()
        if producer_rc != 0:
            detail = producer.stderr.read().decode("utf-8", errors="replace") if producer.stderr else ""
            raise RuntimeError(f"OpenGL showcase failed ({producer_rc}): {detail[-1000:]}")
        if encoder_rc != 0:
            raise RuntimeError(f"ffmpeg failed with code {encoder_rc}")
        if frames != 9000:
            raise RuntimeError(f"expected 9000 frames, received {frames}")
    finally:
        if producer.poll() is None:
            producer.kill()
        if encoder.poll() is None:
            encoder.kill()
    print(f"saved {frames} real OpenGL frames to {args.output}")


if __name__ == "__main__":
    main()
