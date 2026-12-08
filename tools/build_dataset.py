#!/usr/bin/env python3
"""Build the published files of uav-gnss-dataset from the raw recordings.

The raw recordings (Septentrio SBF logs, the RTK reference solutions and the
IMU text export) are not part of the repository. This script documents how
every published file was derived from them. It only reads from --src.

    python tools/build_dataset.py --src <raw data root> --work <scratch dir>
    python tools/build_dataset.py --src ... --work ... --only steady_04 steady_05

sbf2rin writes the conversion time to the RINEX header, so a flight that is
built again gets different .obs.gz files; --only leaves the other flights alone.
The IMU text export is "bin2asc -f <rover>.sbf -m ExtSensorMeas1" (RxTools).

Requires sbf2rin (Septentrio RxTools) and Python 3.8+.
"""
import argparse
import datetime as dt
import gzip
import hashlib
import math
import os
import shutil
import subprocess
import sys

SBF2RIN_DEFAULT = r"C:\Program Files\Septentrio\RxTools\bin\sbf2rin.exe"
OBS_OPTS = ["-R304", "-D", "-s"]   # RINEX 3.04 with Doppler and C/N0
NAV_OPTS = ["-R304", "-nP"]        # mixed-constellation navigation file

# Antenna models written to the RINEX headers (the receivers did not record them).
ROVER_ANTENNA = "HC990XF"          # Calian (Tallysman) 33-HC990XF-35
BASE_ANTENNA = "HX-CSX601A"        # Harxon

# Raw recording sessions (folders under --src) and the published flight folder
# each flight is written to. In-flight intervals in GPS time, inclusive at both ends.
DATASET = {
    "20260313_uav": {
        "date": "2026-03-13",
        "base_sbf": "base/base.sbf",
        "base_pos": "base/base_pos.txt",
        "flights": {
            "steady_01": {"sbf": "flight1/flight1.sbf", "ref": "flight1/ref_rtk.pos",
                          "start": "04:31:53", "end": "04:59:39"},
            "steady_02": {"sbf": "flight2/flight2.sbf", "ref": "flight2/ref_rtk.pos",
                          "start": "05:07:50", "end": "05:37:52"},
            "steady_03": {"sbf": "flight3/flight3.sbf", "ref": "flight3/ref_rtk.pos",
                          "start": "05:45:56", "end": "06:13:44"},
        },
    },
    "20261028_uav_steady": {
        # low-speed flights of the day of the dynamic flights: same base station log
        "date": "2026-10-28",
        "base_sbf": "base/base.sbf",
        "base_pos": "base/base_pos.txt",
        "flights": {
            "steady_04": {"sbf": "flight1/rover.sbf", "ref": "flight1/ref_rtk.pos",
                          "imu": "flight1/rover.sbf_SBF_ExtSensorMeas1.txt",
                          "start": "04:56:21", "end": "05:11:05"},
            "steady_05": {"sbf": "flight2/rover.sbf", "ref": "flight2/ref_rtk.pos",
                          "imu": "flight2/rover.sbf_SBF_ExtSensorMeas1.txt",
                          "start": "05:32:54", "end": "05:42:26"},
        },
    },
    "20261028_uav": {
        "date": "2026-10-28",
        "base_sbf": "base/base.sbf",
        "base_pos": "base/base_pos.txt",
        "flights": {
            "dynamic_01": {"sbf": "flight1/rover.sbf", "ref": "flight1/ref_rtk.pos",
                           "imu": "flight1/rover.sbf_SBF_ExtSensorMeas1.txt",
                           "start": "05:56:54", "end": "06:17:12"},
            "dynamic_02": {"sbf": "flight2/rover.sbf", "ref": "flight2/ref_rtk.pos",
                           "imu": "flight2/rover.sbf_SBF_ExtSensorMeas1.txt",
                           "start": "06:31:03", "end": "06:56:23"},
        },
    },
}

GPS_EPOCH = dt.datetime(1980, 1, 6)


def gps_week_tow(date, hms):
    t = dt.datetime.strptime(date + " " + hms, "%Y-%m-%d %H:%M:%S")
    sec = (t - GPS_EPOCH).total_seconds()
    week = int(sec // 604800)
    return week, sec - week * 604800


def llh2xyz(lat, lon, h):
    a, f = 6378137.0, 1 / 298.257223563
    e2 = f * (2 - f)
    la, lo = math.radians(lat), math.radians(lon)
    n = a / math.sqrt(1 - e2 * math.sin(la) ** 2)
    return ((n + h) * math.cos(la) * math.cos(lo),
            (n + h) * math.cos(la) * math.sin(lo),
            (n * (1 - e2) + h) * math.sin(la))


def write_bytes(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(data)


def write_gz(path, data):
    """gzip without file name and time stamp, so the bytes depend on the data only."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        with gzip.GzipFile(filename="", mode="wb", fileobj=f, mtime=0, compresslevel=9) as g:
            g.write(data)


def stage(src_root, rel, work):
    """Copy a raw file to the work directory (sbf2rin wants a plain local path)."""
    os.makedirs(work, exist_ok=True)
    dst = os.path.join(work, rel.replace("/", "_"))
    src = os.path.join(src_root, rel)
    if not (os.path.exists(dst) and os.path.getsize(dst) == os.path.getsize(src)):
        shutil.copyfile(src, dst)
    return dst


def sbf2rin(exe, work, sbf, out_name, opts):
    out = os.path.join(work, out_name)
    if os.path.exists(out):
        os.remove(out)
    cmd = [exe, "-f", os.path.basename(sbf), "-o", out_name] + opts
    subprocess.run(cmd, cwd=work, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    with open(out, "rb") as f:
        data = f.read().replace(b"\r\n", b"\n")
    os.remove(out)
    return data


def header_line(text, label):
    return (text[:60].ljust(60) + label).ljust(80).encode("ascii") + b"\n"


def set_base_position(obs, xyz):
    """Replace the receiver's single-point APPROX POSITION XYZ by the surveyed position."""
    lines = obs.split(b"\n")
    for i, line in enumerate(lines):
        if line[60:79] == b"APPROX POSITION XYZ":
            lines[i] = header_line("%14.4f%14.4f%14.4f" % xyz, "APPROX POSITION XYZ").rstrip(b"\n")
            lines.insert(i, header_line("APPROX POSITION XYZ: SURVEYED BASE POSITION (basepos.txt)",
                                        "COMMENT").rstrip(b"\n"))
            return b"\n".join(lines)
        if b"END OF HEADER" in line:
            break
    raise RuntimeError("APPROX POSITION XYZ not found")


def set_antenna(obs, ant_type):
    """Write the antenna model to the type field of ANT # / TYPE."""
    lines = obs.split(b"\n")
    for i, line in enumerate(lines):
        if line[60:72] == b"ANT # / TYPE":
            lines[i] = line[:20] + ant_type.ljust(20).encode("ascii") + line[40:]
            return b"\n".join(lines)
        if b"END OF HEADER" in line:
            break
    raise RuntimeError("ANT # / TYPE not found")


def obs_epochs(obs):
    return [l for l in obs.split(b"\n") if l[:1] == b">"]


def nav_records(nav):
    """Split a RINEX 3 navigation file into (header lines, list of records)."""
    lines = nav.split(b"\n")
    end = next(i for i, l in enumerate(lines) if b"END OF HEADER" in l)
    recs, cur = [], None
    for line in lines[end + 1:]:
        if not line.strip():
            continue
        if line[:1].isalpha():
            cur = [line]
            recs.append(cur)
        else:
            cur.append(line)
    return lines[:end + 1], recs


def nav_key(rec):
    sat = rec[0][:3]
    toc = rec[0][4:23]
    if sat[:1] in b"RS":
        return (sat, toc)
    issue = rec[1][4:23]                                  # IODE / IODnav / AODE
    source = rec[5][23:42] if sat[:1] == b"E" else b""    # Galileo I/NAV or F/NAV
    return (sat, toc, issue, source)


def merge_nav(navs):
    """Union of the navigation records of several receivers; the first file wins."""
    header, _ = nav_records(navs[0])
    seen, out = set(), []
    for nav in navs:
        for rec in nav_records(nav)[1]:
            k = nav_key(rec)
            if k not in seen:
                seen.add(k)
                out.append(rec)
    out.sort(key=lambda r: (r[0][4:23], r[0][:3]))
    comment = header_line("MERGED FROM THE BASE AND ROVER RECEIVER NAVIGATION DATA", "COMMENT").rstrip(b"\n")
    header = header[:2] + [comment] + header[2:]
    return b"\n".join(header + [l for r in out for l in r]) + b"\n"


def build_reference(path, date, start, end, expected):
    """Trim the RTK solution to the flight and put the time tags on the 0.1 s grid.

    RTKLIB tags a solution with the receiver time minus the estimated clock bias,
    which occasionally prints as xx.x99 or xx.x01; the nominal epoch is restored.
    """
    t0 = dt.datetime.strptime(date + " " + start, "%Y-%m-%d %H:%M:%S")
    t1 = dt.datetime.strptime(date + " " + end, "%Y-%m-%d %H:%M:%S")
    head, rows = [], []
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.rstrip("\r\n")
            if line.startswith("%"):
                if line.startswith("% inp file"):
                    name = line.split(":", 1)[1].strip().replace("\\", "/").rsplit("/", 1)[-1]
                    if not any(h.startswith("% inp file") for h in head):
                        name = "rover.obs"    # the first input is the rover file, published under this name
                    line = "% inp file  : " + name
                head.append(line)
                continue
            if not line.strip():
                continue
            t = dt.datetime.strptime(line[:23], "%Y/%m/%d %H:%M:%S.%f")
            ds = round((t - t0).total_seconds() * 10)
            if 0 <= ds <= round((t1 - t0).total_seconds() * 10):
                tag = t0 + dt.timedelta(milliseconds=100 * ds)
                rows.append(tag.strftime("%Y/%m/%d %H:%M:%S.%f")[:23] + line[23:])
    if len(rows) != expected or len(set(r[:23] for r in rows)) != expected:
        raise RuntimeError("%s: %d rows in the flight, expected %d" % (path, len(rows), expected))
    if any(r.split()[5] != "1" for r in rows):
        raise RuntimeError("%s: non-fixed solution inside the flight" % path)
    note = ["%% dataset   : trimmed to the flight %s %s - %s GPST," % (date.replace("-", "/"), start, end),
            "%             time tags set to the nominal 0.1 s epochs"]
    return ("\n".join(head[:1] + note + head[1:] + rows) + "\n").encode("ascii")


def build_imu(path, week, tow0, tow1):
    """Join the ACC and RATE records of the SBF ExtSensorMeas text export by time."""
    acc, rate = {}, {}
    with open(path, encoding="ascii", errors="replace") as f:
        for line in f:
            c = line.rstrip("\r\n").split(",")
            if len(c) < 18 or int(c[1]) != week:
                continue
            k = round(float(c[0]) * 100)
            if c[5] == "ACC":
                acc[k] = c[12:15]
            elif c[5] == "RATE":
                rate[k] = c[15:18]
    out = ["tow_s,gps_week,acc_x,acc_y,acc_z,angular_rate_x,angular_rate_y,angular_rate_z"]
    for k in range(round(tow0 * 100), round(tow1 * 100) + 1):
        if k not in acc or k not in rate:
            raise RuntimeError("%s: IMU sample missing at tow %.2f" % (path, k / 100))
        out.append("%.2f,%d,%s,%s" % (k / 100, week, ",".join(acc[k]), ",".join(rate[k])))
    return ("\n".join(out) + "\n").encode("ascii")


def sha256sums(root):
    out = []
    flights = sorted(fl for cfg in DATASET.values() for fl in cfg["flights"])
    for top in flights + ["bags"]:  # bags/: the ROS 2 bags, made afterwards from these files
        for dp, _, fn in os.walk(os.path.join(root, top)):
            for name in fn:
                p = os.path.join(dp, name)
                if os.path.exists(p + ".gz"):
                    continue    # decompressed by tools/extract.py, not part of the repository
                h = hashlib.sha256()
                with open(p, "rb") as f:
                    for chunk in iter(lambda: f.read(1 << 20), b""):
                        h.update(chunk)
                out.append("%s  %s" % (h.hexdigest(), os.path.relpath(p, root).replace("\\", "/")))
    write_bytes(os.path.join(root, "SHA256SUMS"), ("\n".join(sorted(out, key=lambda s: s[66:])) + "\n").encode())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", required=True, help="raw data root (contains the folders named in DATASET)")
    ap.add_argument("--work", required=True, help="scratch directory on a local disk")
    ap.add_argument("--out", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap.add_argument("--sbf2rin", default=SBF2RIN_DEFAULT)
    ap.add_argument("--only", nargs="+", metavar="FLIGHT", help="build only these flights, e.g. steady_04 steady_05")
    args = ap.parse_args()
    os.makedirs(args.work, exist_ok=True)
    known = [fl for cfg in DATASET.values() for fl in cfg["flights"]]
    for fl in args.only or []:
        if fl not in known:
            ap.error("unknown flight %s (known: %s)" % (fl, ", ".join(known)))

    for day, cfg in DATASET.items():
        selected = [fl for fl in cfg["flights"] if not args.only or fl in args.only]
        if not selected:
            continue
        src = os.path.join(args.src, day)
        with open(os.path.join(src, cfg["base_pos"])) as f:
            llh = tuple(float(v) for v in f.read().split())
        xyz = llh2xyz(*llh)

        work = os.path.join(args.work, day)
        base_sbf = stage(src, cfg["base_sbf"], work)
        rover_sbf = {fl: stage(src, c["sbf"], work) for fl, c in cfg["flights"].items()}

        print(day, "navigation", flush=True)
        nav = merge_nav([sbf2rin(args.sbf2rin, work, s, "tmp.nav", NAV_OPTS)
                         for s in [base_sbf] + list(rover_sbf.values())])

        for fl in selected:
            c = cfg["flights"][fl]
            out = os.path.join(args.out, fl)
            write_bytes(os.path.join(out, "basepos.txt"), ("%.9f %.9f %.4f\n" % llh).encode())
            window = ["-b", "%s_%s" % (cfg["date"], c["start"]), "-e", "%s_%s" % (cfg["date"], c["end"])]
            week, tow0 = gps_week_tow(cfg["date"], c["start"])
            _, tow1 = gps_week_tow(cfg["date"], c["end"])
            n = round((tow1 - tow0) * 10) + 1
            print(day, fl, "%d epochs" % n, flush=True)

            rover = set_antenna(sbf2rin(args.sbf2rin, work, rover_sbf[fl], "tmp.obs", OBS_OPTS + window),
                                ROVER_ANTENNA)
            base = set_base_position(sbf2rin(args.sbf2rin, work, base_sbf, "tmp.obs", OBS_OPTS + window), xyz)
            base = set_antenna(base, BASE_ANTENNA)
            for name, obs in (("rover", rover), ("base", base)):
                if len(obs_epochs(obs)) != n:
                    raise RuntimeError("%s %s %s: %d epochs, expected %d" % (day, fl, name, len(obs_epochs(obs)), n))
                write_gz(os.path.join(out, name + ".obs.gz"), obs)
            write_bytes(os.path.join(out, "base.nav"), nav)
            write_bytes(os.path.join(out, "reference.pos"),
                        build_reference(os.path.join(src, c["ref"]), cfg["date"], c["start"], c["end"], n))
            if "imu" in c:
                write_bytes(os.path.join(out, "rover_imu.csv"),
                            build_imu(os.path.join(src, c["imu"]), week, tow0, tow1))

    sha256sums(args.out)
    print("done")


if __name__ == "__main__":
    sys.exit(main())
