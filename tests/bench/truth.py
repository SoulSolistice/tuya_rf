"""Finds the code in a recording without either receiver, for receiver_bench --play.

Reads .cu8 files (250 kS/s), cuts the envelope at half its height, splits it into
frames at the long gaps and keeps the frame that comes most often. The median of its
repeats goes to FILE.truth. A recording without at least three equal frames is skipped.

    python tests/bench/truth.py FILE.cu8...
"""

from collections import defaultdict
import sys

import numpy as np

SAMPLE_US = 4
FRAME_GAP_US = 4500
END_GAP_US = 20000


def timings(path):
    raw = np.fromfile(path, dtype=np.uint8).astype(np.float32) - 127.4
    envelope = np.hypot(raw[0::2], raw[1::2])
    envelope = np.convolve(envelope, np.ones(12) / 12, mode="same")
    low, high = np.percentile(envelope, 20), np.percentile(envelope, 95)
    level = envelope > (low + high) / 2
    edges = np.flatnonzero(np.diff(level.astype(np.int8)))
    lengths = np.diff(edges) * SAMPLE_US
    return [int(us) if level[at + 1] else -int(us) for at, us in zip(edges, lengths, strict=False)]


def frames(items):
    frame = None
    for item in items:
        if item <= -FRAME_GAP_US:
            if frame:
                yield frame
            frame = [] if item > -END_GAP_US else None
        elif frame is not None:
            frame.append(item)


def shape(frame):
    """Long and short pulses as a string, so equal codes compare equal."""
    middle = (min(map(abs, frame)) + max(map(abs, frame))) / 2
    return "".join("L" if abs(item) > middle else "s" for item in frame)


def main():
    for path in sys.argv[1:]:
        groups = defaultdict(list)
        for frame in frames(timings(path)):
            if len(frame) >= 15:
                groups[shape(frame)].append(frame)
        best = max(groups.values(), key=len, default=[])
        if len(best) < 3:
            print(f"{path}: no code found ({len(best)} equal frames)")
            continue
        code = [round(float(np.median(column))) for column in zip(*best, strict=True)]
        with open(path + ".truth", "w", encoding="ascii") as out:
            out.write(" ".join(map(str, code)) + "\n")
        widths = sorted({abs(item) // 100 * 100 for item in code})
        print(f"{path}: {len(best)} equal frames, {len(code)} timings, widths about {widths}")


if __name__ == "__main__":
    main()
