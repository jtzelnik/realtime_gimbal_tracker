#!/usr/bin/env python3
# sample_frames.py - copy a random subset of frames into a new folder for hand labelling.
# Usage:  python3 sample_frames.py SRC_DIR DST_DIR N

import random                          # random.sample picks frames without repeats
import shutil                          # shutil.copy2 copies a file (keeps its timestamp)
import sys                             # sys.argv holds the command-line arguments
from pathlib import Path               # Path: file paths with handy methods (.glob, .mkdir, /)

src = Path(sys.argv[1]).expanduser()   # folder with all frames; expanduser turns ~ into /home/jacob
dst = Path(sys.argv[2]).expanduser()   # new folder for the sample
n = int(sys.argv[3])                   # how many frames to pick

frames = sorted(src.glob("*.jpg"))     # every .jpg in src, sorted so the seed gives the same pick each run
random.seed(0)                         # fixed seed: rerunning picks the same frames (no accidental reshuffle)
pick = random.sample(frames, min(n, len(frames)))   # n distinct random frames (or all, if fewer exist)

dst.mkdir(parents=True, exist_ok=True) # create dst (and parents); no error if it already exists
for f in pick:                         # for each picked frame...
    shutil.copy2(f, dst / f.name)      # ...copy it into dst under the same file name

print(f"Copied {len(pick)} of {len(frames)} frames to {dst}")   # summary line
