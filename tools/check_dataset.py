#!/usr/bin/env python3
"""Check the integrity and the internal consistency of uav-gnss-dataset.

    python tools/check_dataset.py [repository root]

For every flight it verifies that the rover and base observations, the
reference trajectory and the IMU data cover exactly the same interval without
gaps, that the reference is a fixed solution throughout and was computed from
the base position of basepos.txt, and that the files match SHA256SUMS. It also
lists the satellites without broadcast ephemeris.
Needs only the Python standard library.
"""
import collections
import datetime as dt
import gzip
import hashlib
import math
import os
import sys

FLIGHTS = {  # in-flight intervals, GPS time
    "steady_01": ("2026-03-13 04:31:53", "2026-03-13 04:59:39"),
    "steady_02": ("2026-03-13 05:07:50", "2026-03-13 05:37:52"),
    "steady_03": ("2026-03-13 05:45:56", "2026-03-13 06:13:44"),
    "steady_04": ("2026-10-28 04:56:21", "2026-10-28 05:11:05"),
    "steady_05": ("2026-10-28 05:32:54", "2026-10-28 05:42:26"),
    "dynamic_01": ("2026-10-28 05:56:54", "2026-10-28 06:17:12"),
    "dynamic_02": ("2026-10-28 06:31:03", "2026-10-28 06:56:23"),
}
GPS_EPOCH = dt.datetime(1980, 1, 6)
SIZE_LIMIT = 100 * 1000 * 1000   # largest file GitHub accepts
failures = []


def check(ok, what):
    if not ok:
        failures.append(what)
        print("  FAIL:", what)
    return ok


def ptime(s):
    return dt.datetime.strptime(s, "%Y-%m-%d %H:%M:%S")


def read_obs(path):
    """Epoch times [s since the GPS epoch, 0.1 s units], satellites per epoch and header."""
    ticks, flags, nsat = [], collections.Counter(), []
    sats = collections.Counter()
    header, in_header = [], True
    with gzip.open(path, "rt", encoding="ascii") as f:
        for line in f:
            if in_header:
                header.append(line.rstrip("\n"))
                in_header = "END OF HEADER" not in line
            elif line[0] == ">":
                y, mo, d, h, mi = (int(v) for v in line[2:18].split())
                sec = float(line[18:29])
                t = (dt.datetime(y, mo, d, h, mi) - GPS_EPOCH).total_seconds() + sec
                ticks.append(t * 10)
                flags[int(line[29:32])] += 1
                nsat.append(int(line[32:35]))
            else:
                sats[line[:3]] += 1
    return ticks, flags, nsat, sats, header


def read_nav_sats(path):
    sats, in_header = set(), True
    with open(path, encoding="ascii") as f:
        for line in f:
            if in_header:
                in_header = "END OF HEADER" not in line
            elif line[0].isalpha():
                sats.add(line[:3])
    return sats


def read_pos(path):
    """Epoch times, solution quality counts and the base position of the header (lat, lon, height)."""
    ticks, q, ref = [], collections.Counter(), None
    with open(path, encoding="ascii") as f:
        for line in f:
            if line.startswith("% ref pos"):
                ref = [float(v) for v in line.split(":", 1)[1].split()]
            if line.startswith("%") or not line.strip():
                continue
            t = dt.datetime.strptime(line[:23], "%Y/%m/%d %H:%M:%S.%f")
            ticks.append((t - GPS_EPOCH).total_seconds() * 10)
            q[int(line.split()[5])] += 1
    return ticks, q, ref


def read_imu(path):
    ticks, bad = [], 0
    with open(path, encoding="ascii") as f:
        next(f)
        for line in f:
            c = line.split(",")
            ticks.append((int(c[1]) * 604800 + float(c[0])) * 100)
            bad += len(c) != 8 or any(not math.isfinite(float(v)) for v in c[2:])
    return ticks, bad


def regular(ticks, t0, t1, rate, name):
    """True if the samples run from t0 to t1 at the given rate [Hz] without gaps."""
    n = round((t1 - t0).total_seconds() * rate) + 1
    first = round((t0 - GPS_EPOCH).total_seconds() * rate)
    ok = len(ticks) == n and all(abs(t - (first + i)) < 1e-3 for i, t in enumerate(ticks))
    return check(ok, "%s: expected %d samples at %g Hz from %s to %s" % (name, n, rate, t0, t1))


def llh2xyz(lat, lon, h):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    la, lo = math.radians(lat), math.radians(lon)
    n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return ((n + h) * math.cos(la) * math.cos(lo),
            (n + h) * math.cos(la) * math.sin(lo),
            (n * (1 - e2) + h) * math.sin(la))


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    table = []
    for flight, (start, end) in FLIGHTS.items():
        d = os.path.join(root, flight)
        t0, t1 = ptime(start), ptime(end)
        print(flight)

        with open(os.path.join(d, "basepos.txt")) as f:
            base_llh = [float(v) for v in f.read().split()]
        base_xyz = llh2xyz(*base_llh)

        stats = {}
        for name in ("rover", "base"):
            ticks, flags, nsat, sats, header = read_obs(os.path.join(d, name + ".obs.gz"))
            regular(ticks, t0, t1, 10, name + ".obs.gz")
            check(set(flags) == {0}, name + ".obs.gz: epoch flags other than 0: %s" % dict(flags))
            stats[name] = (nsat, sats, header)
            systems = collections.Counter(s[0] for s in sats)
            print("  %-5s %d epochs, %d-%d satellites (mean %.1f), %s" % (
                name, len(ticks), min(nsat), max(nsat), sum(nsat) / len(nsat),
                " ".join("%s%d" % kv for kv in sorted(systems.items()))))

        approx = next(l for l in stats["base"][2] if l[60:79] == "APPROX POSITION XYZ")
        dist = math.dist(base_xyz, [float(v) for v in approx[:42].split()])
        check(dist < 1e-3, "base.obs.gz: header position differs from basepos.txt by %.3f m" % dist)

        ticks, q, ref = read_pos(os.path.join(d, "reference.pos"))
        regular(ticks, t0, t1, 10, "reference.pos")
        check(set(q) == {1}, "reference.pos: solutions that are not fixed: %s" % dict(q))
        check(ref is not None and math.dist(llh2xyz(*ref), base_xyz) < 1e-3,
              "reference.pos: base position of the header (%s) differs from basepos.txt" % ref)
        print("  reference %d epochs, fixed %.2f %%" % (len(ticks), 100 * q[1] / max(len(ticks), 1)))

        imu = os.path.join(d, "rover_imu.csv")
        if os.path.exists(imu):
            ticks, bad = read_imu(imu)
            regular(ticks, t0, t1, 100, "rover_imu.csv")
            check(bad == 0, "rover_imu.csv: %d malformed rows" % bad)
            print("  imu   %d samples" % len(ticks))

        nav = read_nav_sats(os.path.join(d, "base.nav"))
        nsat, sats, _ = stats["rover"]
        missing = ["%s (%.0f %%)" % (s, 100 * n / len(nsat)) for s, n in sorted(sats.items()) if s not in nav]
        print("  rover satellites without broadcast ephemeris (share of epochs tracked):",
              ", ".join(missing) or "none")

        for name in sorted(os.listdir(d)):
            if os.path.exists(os.path.join(d, name + ".gz")):
                continue    # decompressed by tools/extract.py, not part of the repository
            size = os.path.getsize(os.path.join(d, name))
            check(size < SIZE_LIMIT, "%s: %d bytes exceeds the GitHub file limit" % (name, size))
        table.append("| %s | %s | %s | %d | %d | %.1f | %s |" % (
            flight, start[11:], end[11:], round((t1 - t0).total_seconds()),
            len(nsat), sum(nsat) / len(nsat), "yes" if os.path.exists(imu) else "no"))

    sums = os.path.join(root, "SHA256SUMS")
    with open(sums) as f:
        listed = dict(reversed(line.rstrip("\n").split("  ", 1)) for line in f if line.strip())
    for rel, digest in listed.items():
        check(sha256(os.path.join(root, rel)) == digest, "SHA256SUMS: mismatch for " + rel)
    present = {os.path.relpath(os.path.join(dp, n), root).replace("\\", "/")
               for top in set(FLIGHTS) | {"bags"}
               for dp, _, fn in os.walk(os.path.join(root, top)) for n in fn
               if not os.path.exists(os.path.join(dp, n + ".gz"))}
    check(present == set(listed), "SHA256SUMS: file list differs: %s" % sorted(present ^ set(listed)))
    print("SHA256SUMS: %d files" % len(listed))

    print("\n| Flight | Start (GPST) | End (GPST) | Duration [s] | Epochs | Mean rover satellites | IMU |")
    print("|---|---|---|---|---|---|---|")
    print("\n".join(table))
    print("\n%s" % ("ALL CHECKS PASSED" if not failures else "%d CHECK(S) FAILED" % len(failures)))
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
