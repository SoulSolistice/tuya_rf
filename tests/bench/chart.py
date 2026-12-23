"""Draws docs/receiver-bench.svg from the first table of the bench.

bash tests/bench/run.sh | python tests/bench/chart.py
"""

from pathlib import Path
import re
import sys

WIDTH, HEIGHT = 440, 380
LEFT, RIGHT, TOP, BOTTOM = 56, 16, 126, 56
WEAK, STRONG = 6, 16
SERIES = (("new receiver", "#257de0"), ("old receiver", "#f47230"))
FONT = "system-ui, -apple-system, Segoe UI, Helvetica, Arial, sans-serif"
INK, SOFT, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"


def rows(text):
    """(signal in dB, received before, received after) of the first table."""
    table = text.split("over noise", 1)[1].split("\n\n", 1)[0]
    found = re.findall(r"([\d.]+) dB \|\s+([\d.]+) %\s+([\d.]+) %", table)
    return [tuple(map(float, row)) for row in found if WEAK <= float(row[0]) <= STRONG]


def x(level):
    return LEFT + (level - WEAK) / (STRONG - WEAK) * (WIDTH - LEFT - RIGHT)


def y(percent):
    return TOP + (100 - percent) / 100 * (HEIGHT - TOP - BOTTOM)


def text(at_x, at_y, content, color=SOFT, size=13, anchor="start", weight="400"):
    return (
        f'<text x="{at_x:.0f}" y="{at_y:.0f}" fill="{color}" font-size="{size}" '
        f'text-anchor="{anchor}" font-weight="{weight}">{content}</text>'
    )


def main():
    data = sorted(rows(sys.stdin.read()))
    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {WIDTH} {HEIGHT}" role="img" font-family="{FONT}">',
        "<title>Button presses received at falling signal levels, old and new receiver</title>",
        f'<rect width="{WIDTH}" height="{HEIGHT}" fill="#ffffff"/>',
        text(16, 28, "Button presses received", INK, 18, weight="600"),
        text(16, 48, "Simulated radio, noise fitted to a real module,"),
        text(16, 66, "400 presses at each level"),
    ]
    for i, (name, color) in enumerate(SERIES):
        at = 16 + i * 130
        out.append(f'<circle cx="{at + 5}" cy="88" r="5" fill="{color}"/>')
        out.append(text(at + 16, 92, name))
    for percent in (0, 25, 50, 75, 100):
        color = AXIS if percent == 0 else GRID
        out.append(f'<path d="M{LEFT} {y(percent):.1f}H{WIDTH - RIGHT}" stroke="{color}"/>')
        out.append(text(LEFT - 10, y(percent) + 4, f"{percent} %", anchor="end"))
    out += [text(x(level), HEIGHT - BOTTOM + 22, level, anchor="middle") for level in range(WEAK, STRONG + 1, 2)]
    out.append(text((LEFT + WIDTH - RIGHT) / 2, HEIGHT - 14, "signal over noise, dB", anchor="middle"))
    for column, (_, color) in ((1, SERIES[1]), (2, SERIES[0])):
        points = " ".join(f"{x(row[0]):.1f},{y(row[column]):.1f}" for row in data)
        out.append(
            f'<polyline points="{points}" fill="none" stroke="{color}" stroke-width="2" '
            'stroke-linejoin="round" stroke-linecap="round"/>'
        )
        for row in data:
            out.append(
                f'<circle cx="{x(row[0]):.1f}" cy="{y(row[column]):.1f}" r="4.5" fill="{color}" '
                'stroke="#ffffff" stroke-width="2"/>'
            )
    # One label a series, where the two are furthest apart.
    level, before, after = max(data, key=lambda row: row[2] - row[1])
    out.append(text(x(level), y(after) - 12, f"{after:.0f} %", INK, anchor="middle", weight="600"))
    out.append(text(x(level), y(before) - 12, f"{before:.0f} %", INK, anchor="middle", weight="600"))
    out.append("</svg>")
    Path("docs/receiver-bench.svg").write_text("\n".join(out) + "\n", encoding="utf-8", newline="\n")


if __name__ == "__main__":
    main()
