#!/usr/bin/env python3
"""GUI screenshots -> an animated GIF for docs/media (the viewers save ~4 PNG screenshots per second).

    scripts/make_gif.sh FRAMES_DIR OUT.gif [--fps 5] [--width 640] [--every 1] [--max-frames 400]

Frames are the *.png files in FRAMES_DIR in NAME order (gz names screenshots by time). --every N keeps every Nth frame,
--width scales (aspect kept), --fps is the playback rate: screenshots at ~1.7-4 per second played at 5 fps look 1.3-3x
faster than real time, so say so in the caption. Loops forever. Exit 2 if there are no frames.
"""
import argparse
import sys
from pathlib import Path


def frame_files(d) -> list:
    return sorted(p for p in Path(d).iterdir() if p.suffix.lower() == ".png" and p.is_file())


def make_gif(frames_dir, out, fps=5.0, width=640, every=1, max_frames=400) -> int:
    from PIL import Image
    files = frame_files(frames_dir)[::max(1, every)][:max_frames]
    if not files:
        raise FileNotFoundError(f"no .png frames in {frames_dir}")
    imgs = []
    for f in files:
        im = Image.open(f).convert("RGB")
        if width and im.width != width:
            im = im.resize((width, max(1, round(im.height * width / im.width))), Image.LANCZOS)
        imgs.append(im.quantize(colors=256, method=Image.Quantize.MEDIANCUT))
    Path(out).parent.mkdir(parents=True, exist_ok=True)
    imgs[0].save(out, save_all=True, append_images=imgs[1:], duration=round(1000 / fps), loop=0, optimize=True,
                 disposal=1)
    return len(imgs)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("frames_dir")
    ap.add_argument("out")
    ap.add_argument("--fps", type=float, default=5.0)
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--every", type=int, default=1)
    ap.add_argument("--max-frames", type=int, default=400)
    a = ap.parse_args(argv)
    try:
        n = make_gif(a.frames_dir, a.out, a.fps, a.width, a.every, a.max_frames)
    except (FileNotFoundError, NotADirectoryError) as e:
        print(f"make_gif: {e}")
        return 2
    print(f"{a.out}: {n} frames at {a.fps:g} fps, {Path(a.out).stat().st_size // 1024} KB")
    return 0


if __name__ == "__main__":
    sys.exit(main())
