#!/usr/bin/env python3
"""Decompress all observation files of uav-gnss-dataset in one go.

    python tools/extract.py

Writes rover.obs and base.obs next to every rover.obs.gz and base.obs.gz
(about 2.5 GB in total). The .gz files are kept. Files that are already
decompressed are skipped; --force writes them again.
Needs only the Python standard library.
"""
import argparse
import gzip
import os
import shutil
import sys


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--root", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                    help="dataset folder (default: the folder that contains tools/)")
    ap.add_argument("--force", action="store_true", help="decompress again even if the .obs file exists")
    args = ap.parse_args()

    found = 0
    for dp, dn, fn in os.walk(args.root):
        dn[:] = sorted(d for d in dn if not d.startswith("."))
        for name in sorted(fn):
            if not name.endswith(".obs.gz"):
                continue
            found += 1
            src = os.path.join(dp, name)
            dst = src[:-3]
            rel = os.path.relpath(dst, args.root).replace("\\", "/")
            if os.path.exists(dst) and not args.force:
                print("exists   ", rel)
                continue
            tmp = dst + ".part"
            with gzip.open(src, "rb") as fi, open(tmp, "wb") as fo:
                shutil.copyfileobj(fi, fo, 1 << 20)
            os.replace(tmp, dst)
            print("extracted", rel, "(%.0f MB)" % (os.path.getsize(dst) / 1e6))
    if not found:
        print("no .obs.gz files under", args.root)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
