"""PROTOTYPE, throwaway: renders model.scad into walkaround.mp4. Run: uv run --with pillow video.py"""

from concurrent.futures import ThreadPoolExecutor
import os
import pathlib
import subprocess
import sys

from PIL import Image, ImageDraw, ImageFont

HERE = pathlib.Path(__file__).parent
TMP = pathlib.Path(sys.argv[1])
FPS = 24
FONT = ImageFont.truetype(
    subprocess.check_output(["fc-match", "-f", "%{file}", "Noto Sans:bold"], text=True),
    25,
)
frames = []


def mix(a, b, t):
    t = t * t * (3 - 2 * t)
    return [x + (y - x) * t for x, y in zip(a, b, strict=True)]


def scene(caption, seconds, cam_a, cam_b=None, ortho=False, still=False, **d):
    n = int(seconds * FPS)
    for i in range(1 if still else n):
        t = i / max(n - 1, 1)
        cam = mix(cam_a, cam_b or cam_a, t)
        defs = {
            k: (mix([v[0]], [v[1]], t)[0] if isinstance(v, tuple) else v)
            for k, v in d.items()
        }
        frames.append((caption, n if still else 1, cam, ortho, defs))


ROW = [0, 0, -4.2, 90, 0, 0, 60]
scene(
    "The hive board lies flat across two top bars. Its cable hangs in the gap between them.",
    9,
    [0, 10, -2, 58, 0, -35, 150],
    [0, 10, -2, 58, 0, 215, 150],
)
scene(
    "A printed cap covers the board, then the queen excluder sits on the box above it.",
    6,
    [0, 10, 0, 74, 0, -145, 150],
    [0, 10, 0, 80, 0, -90, 150],
    cap_lift=(22, 0),
    excluder_lift=(40, 0),
)
scene(
    "Cut through the middle: 3.5 mm of board, parts and cap, 2.9 mm clear of the excluder.",
    7,
    [6, 0, -2, 90, 0, 0, 95],
    ortho=True,
    still=True,
    cut_y=18,
    dims="height",
    cap_lift=0,
    excluder_lift=0,
)
scene(
    "Take the bars away and look underneath: the tie, cable and wires must all fit in the gap.",
    9,
    [0, 10, 0, 80, 0, -30, 110],
    [0, 10, -1, 140, 0, 40, 95],
    bars=False,
)
scene(
    "Now cut across the cable, back to the cable tie.",
    4,
    [0, 3, -2, 72, 0, -22, 120],
    [0, 3, -4, 84, 0, -6, 75],
    cut_y=(-29, 3),
)
scene(
    "Cat5e, 5.5 mm: with the tie down each side it is 7.7 mm wide, so it fits an 8 mm gap.",
    7,
    ROW,
    ortho=True,
    still=True,
    cut_y=3,
    dims="tie",
)
scene(
    "Cat6, 6.2 mm: the cable fits, but its tie doesn't. Red is 0.2 mm into the wood each side.",
    8,
    ROW,
    ortho=True,
    still=True,
    cut_y=3,
    dims="tie",
    jacket=6.2,
)
scene(
    "Where the gap is 10 mm, Cat6 fits. The gap varies from 8 to 10 mm between hives.",
    6,
    ROW,
    ortho=True,
    still=True,
    cut_y=3,
    dims="tie",
    jacket=6.2,
    gap=10,
)
scene(
    "The pads. One normal row: the wires sit on the bars and lift the board 1 mm.",
    7,
    ROW,
    ortho=True,
    still=True,
    cut_y=8.5,
    dims="row",
    one_row=True,
)
scene(
    "Two staggered rows: the wires stay inside the gap and the board lies flat.",
    7,
    ROW,
    ortho=True,
    still=True,
    cut_y=8.5,
    dims="row",
)


def render(job):
    i, (caption, _, cam, ortho, defs) = job
    raw = TMP / f"raw{i:04}.png"
    args = [
        "openscad",
        "--imgsize=2560,1440",
        "--colorscheme=Tomorrow",
        "--projection=" + ("ortho" if ortho else "p"),
        "--camera=" + ",".join(f"{c:.3f}" for c in cam),
        "-o",
        str(raw),
    ]
    for k, v in defs.items():
        args += ["-D", f"{k}=" + (f'"{v}"' if isinstance(v, str) else str(v).lower())]
    r = subprocess.run(
        [*args, str(HERE / "model.scad")], capture_output=True, text=True, check=True
    )
    if "WARNING" in r.stderr or "ERROR" in r.stderr:
        raise RuntimeError(r.stderr)
    im = Image.open(raw).convert("RGB").resize((1280, 720), Image.LANCZOS)
    dr = ImageDraw.Draw(im)
    dr.rectangle([0, 664, 1280, 720], fill="#1d2733")
    if dr.textlength(caption, FONT) > 1250:
        raise ValueError(f"caption too long: {caption}")
    dr.text((640, 692), caption, font=FONT, fill="white", anchor="mm")
    im.save(TMP / f"f{i:04}.png")
    raw.unlink()


with ThreadPoolExecutor(os.cpu_count() // 2) as pool:
    list(pool.map(render, enumerate(frames)))
lines = [
    f"file '{TMP}/f{i:04}.png'\nduration {n / FPS:.5f}\n"
    for i, (_, n, *_) in enumerate(frames)
]
(TMP / "list.txt").write_text(
    "".join(lines) + f"file '{TMP}/f{len(frames) - 1:04}.png'\n"
)
subprocess.run(
    [
        "ffmpeg",
        "-loglevel",
        "error",
        "-y",
        "-f",
        "concat",
        "-safe",
        "0",
        "-i",
        str(TMP / "list.txt"),
        "-vf",
        f"fps={FPS},format=yuv420p",
        "-c:v",
        "libx264",
        "-crf",
        "20",
        "-movflags",
        "+faststart",
        str(HERE / "walkaround.mp4"),
    ],
    check=True,
)
print(len(frames), "frames rendered")
