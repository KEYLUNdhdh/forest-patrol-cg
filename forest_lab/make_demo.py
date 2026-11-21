"""Encode the executable's deterministic showcase. Requires numpy + opencv-python."""
import argparse
from pathlib import Path
import subprocess

import cv2
import numpy as np


def read_frame(pipe):
    header = pipe.readline()
    if not header:
        return None
    if header != b"P6\n":
        raise RuntimeError(f"unexpected PPM header: {header[:60]!r}")
    w, h = map(int, pipe.readline().split())
    if pipe.readline() != b"255\n":
        raise RuntimeError("unsupported PPM sample width")
    data = pipe.read(w * h * 3)
    if len(data) != w * h * 3:
        raise RuntimeError("incomplete frame")
    return np.frombuffer(data, dtype=np.uint8).reshape(h, w, 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("executable", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--size", default="960x600")
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    partial = args.output.with_suffix(".partial.mp4")
    writer = None
    count = 0
    try:
        with subprocess.Popen(
            [str(args.executable.resolve()), "--showcase", "--size", args.size],
            stdout=subprocess.PIPE,
        ) as proc:
            try:
                while (frame := read_frame(proc.stdout)) is not None:
                    if writer is None:
                        height, width = frame.shape[:2]
                        if width % 2 or height % 2:
                            raise RuntimeError("video size must have even width and height")
                        writer = cv2.VideoWriter(str(partial), cv2.VideoWriter_fourcc(*"mp4v"),
                                                 24, (width, height))
                        if not writer.isOpened():
                            raise RuntimeError("could not initialize MP4 encoder")
                    writer.write(cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                    count += 1
                if proc.wait() or count != 27 * 24:
                    raise RuntimeError(f"showcase did not complete: {count} frames")
            except BaseException:
                if proc.poll() is None:
                    proc.kill()
                raise
        writer.release()
        writer = None
        partial.replace(args.output)
        print(f"Saved {count} frames at 24 fps to {args.output}")
    finally:
        if writer is not None:
            writer.release()
        partial.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
