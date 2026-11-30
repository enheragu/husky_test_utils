#!/usr/bin/env python3
"""Per-capture health summary for multispectral_acquire (ros1) datasets.
Usage: python3 analyze_capture.py <capture_dir> [<capture_dir> ...]
"""
import os, sys, re, statistics as st
from datetime import datetime
import yaml
try:
    Loader = yaml.CSafeLoader
except AttributeError:
    Loader = yaml.SafeLoader

SENSORS = ["visible", "lwir", "lidar_pointcloud", "lidar_range", "lidar_reflec", "lidar_signal",
           "lidar_nearir", "dht22", "gnss", "odom", "imu_um7", "imu_ouster"]
LIDAR_PRODUCTS = ["lidar_pointcloud", "lidar_range", "lidar_reflec", "lidar_signal", "lidar_nearir"]
UNIX_NS_MIN = 1.5e18  # anything below this is not Unix-epoch ns


def load(path):
    try:
        with open(path) as f:
            return yaml.load(f, Loader=Loader)
    except Exception:
        return None


def idxs(d):
    out = set()
    if not os.path.isdir(d):
        return out
    for n in os.listdir(d):
        m = re.match(r"^(\d+)\.yaml$", n)
        if m:
            out.add(int(m.group(1)))
    return out


def gaps(present, full):
    miss = sorted(full - present)
    runs, cur = [], []
    for i in miss:
        if cur and i == cur[-1] + 1:
            cur.append(i)
        else:
            if cur:
                runs.append(cur)
            cur = [i]
    if cur:
        runs.append(cur)
    return miss, runs


def stamp_ns(y, key="header"):
    if not y:
        return None
    if key == "header":
        h = y.get("header") or {}
        return h.get("stamp")
    return y.get(key)


def timetag_ns(tt):
    if not tt or not isinstance(tt, str):
        return None
    tok = tt.split()[0]
    try:
        dt = datetime.strptime(tok, "%y-%m-%d_%H-%M-%S_%f")
        return int(dt.timestamp() * 1e9)
    except Exception:
        return None


def pct(a, b):
    return 100.0 * a / b if b else 0.0


def fmt_stats(v, scale=1.0, unit=""):
    if not v:
        return "n/a"
    v = [x * scale for x in v]
    return "min %.2f%s med %.2f%s max %.2f%s (n=%d)" % (min(v), unit, st.median(v), unit, max(v), unit, len(v))


def analyze(cap):
    name = os.path.basename(cap.rstrip("/"))
    print("=" * 100)
    print("CAPTURE", name)
    sets = {s: idxs(os.path.join(cap, s)) for s in SENSORS}
    allidx = set().union(*sets.values())
    if not allidx:
        print("  no frames")
        return
    full = set(range(min(allidx), max(allidx) + 1))
    print("  frame index range %d..%d (%d slots)" % (min(full), max(full), len(full)))
    for s in SENSORS:
        miss, runs = gaps(sets[s], full)
        longest = max((len(r) for r in runs), default=0)
        print("  %-17s present %5d  missing %5d (%5.1f%%)  gap-runs %4d  longest-run %d" % (
            s, len(sets[s]), len(miss), pct(len(miss), len(full)), len(runs), longest))

    # sample every frame (they're small) except pointcloud yaml: sample every 5th
    vis_stamp, vis_cam, vis_tt, vis_exp, vis_gain = {}, {}, {}, [], []
    for i in sorted(sets["visible"]):
        y = load(os.path.join(cap, "visible", "%07d.yaml" % i))
        if not y:
            continue
        vis_stamp[i] = stamp_ns(y)
        vis_cam[i] = y.get("camera_timestamp")
        vis_tt[i] = timetag_ns(y.get("timetag"))
        if y.get("exposure_time") is not None:
            vis_exp.append(y["exposure_time"])     # ns
        if y.get("gain") is not None:
            vis_gain.append(y["gain"])             # raw GainSelector All (acA1600-60gc 0..95), -1 unknown
    lw_cam, lw_tt, lw_namemis = {}, {}, 0
    for i in sorted(sets["lwir"]):
        y = load(os.path.join(cap, "lwir", "%07d.yaml" % i))
        if not y:
            continue
        lw_cam[i] = y.get("camera_timestamp")
        lw_tt[i] = timetag_ns(y.get("timetag"))
        if str(y.get("img_name")) != "%07d" % i:
            lw_namemis += 1

    def clock_kind(vals):
        vals = [v for v in vals if v]
        if not vals:
            return "n/a"
        u = sum(1 for v in vals if v > UNIX_NS_MIN)
        return "unix-epoch" if u == len(vals) else ("camera-uptime" if u == 0 else "MIXED %d/%d unix" % (u, len(vals)))

    print("  visible camera_timestamp clock: %s | exposure ms %s" % (clock_kind(vis_cam.values()), fmt_stats(vis_exp, 1e-6)))
    gain_known = [g for g in vis_gain if g >= 0]
    print("  visible gain raw %s | unknown (-1) %d/%d" % (fmt_stats(gain_known), len(vis_gain) - len(gain_known), len(vis_gain)))
    print("  lwir    camera_timestamp clock: %s | img_name!=file %d" % (clock_kind(lw_cam.values()), lw_namemis))
    # visible vs lwir timetag delta (ms)
    d = [(lw_tt[i] - vis_tt[i]) / 1e6 for i in lw_tt if i in vis_tt and lw_tt[i] and vis_tt[i]]
    print("  lwir-visible timetag delta ms: %s" % fmt_stats(d))
    # inter-frame period visible
    vs = [vis_stamp[i] for i in sorted(vis_stamp) if vis_stamp[i]]
    per = [(b - a) / 1e9 for a, b in zip(vs, vs[1:])]
    print("  visible period s: %s" % fmt_stats(per))
    if vs:
        print("  visible first/last stamp: %s -> %s" % (
            datetime.fromtimestamp(vs[0] / 1e9) if vs[0] > UNIX_NS_MIN else vs[0],
            datetime.fromtimestamp(vs[-1] / 1e9) if vs[-1] > UNIX_NS_MIN else vs[-1]))

    # lidar
    lid_ts, lid_w = [], []
    for i in sorted(sets["lidar_pointcloud"])[::5]:
        y = load(os.path.join(cap, "lidar_pointcloud", "%07d.yaml" % i))
        if y:
            lid_ts.append(y.get("timestamp"))
            lid_w.append(y.get("width"))
    print("  lidar timestamp clock: %s | widths %s" % (clock_kind(lid_ts), sorted(set(lid_w))[:6]))

    # dht22
    t, h, dd, stale = [], [], [], 0
    prev = None
    for i in sorted(sets["dht22"]):
        y = load(os.path.join(cap, "dht22", "%07d.yaml" % i))
        if not y:
            continue
        t.append(y.get("temperature"))
        h.append(y.get("humidity"))
        s = stamp_ns(y)
        if s and vis_stamp.get(i):
            dd.append((s - vis_stamp[i]) / 1e6)
        if prev is not None and s == prev:
            stale += 1
        prev = s
    tv = [x for x in t if isinstance(x, (int, float)) and x == x]
    hv = [x for x in h if isinstance(x, (int, float)) and x == x]
    print("  dht22 temp %s | hum %s | NaN/None %d | repeated-stamp %d" % (
        fmt_stats(tv, unit="C"), fmt_stats(hv, unit="%"), len(t) - len(tv), stale))
    print("  dht22-visible stamp delta ms: %s" % fmt_stats(dd))

    # gnss
    stat, nan, gd, cov = {}, 0, [], []
    prev, stale = None, 0
    for i in sorted(sets["gnss"]):
        y = load(os.path.join(cap, "gnss", "%07d.yaml" % i))
        if not y:
            continue
        sv = (y.get("status") or {}).get("status")
        stat[sv] = stat.get(sv, 0) + 1
        lat = y.get("latitude")
        if not isinstance(lat, (int, float)) or lat != lat:
            nan += 1
        else:
            c = y.get("position_covariance") or [None]
            if isinstance(c[0], (int, float)) and c[0] == c[0]:
                cov.append(c[0] ** 0.5)
        s = stamp_ns(y)
        if s and vis_stamp.get(i):
            gd.append((s - vis_stamp[i]) / 1e6)
        if prev is not None and s == prev:
            stale += 1
        prev = s
    ng = sum(stat.values())
    # "no position": a frame without fix has fix_valid: false and no latitude key (NaN in older captures)
    print("  gnss status counts %s | no position %d/%d (%.1f%%) | repeated-stamp %d | sigma_x m %s" % (
        dict(sorted(stat.items(), key=lambda kv: str(kv[0]))), nan, ng, pct(nan, ng), stale, fmt_stats(cov)))
    print("  gnss-visible stamp delta ms: %s" % fmt_stats(gd))

    # odom
    od, xs, ys = [], [], []
    for i in sorted(sets["odom"]):
        y = load(os.path.join(cap, "odom", "%07d.yaml" % i))
        if not y:
            continue
        p = ((y.get("pose") or {}).get("pose") or {}).get("position") or {}
        xs.append(p.get("x", 0)); ys.append(p.get("y", 0))
        s = stamp_ns(y)
        if s and vis_stamp.get(i):
            od.append((s - vis_stamp[i]) / 1e6)
    if xs:
        path = sum(((xs[k+1]-xs[k])**2 + (ys[k+1]-ys[k])**2) ** 0.5 for k in range(len(xs)-1))
        print("  odom path length %.1f m | bbox x[%.1f,%.1f] y[%.1f,%.1f]" % (path, min(xs), max(xs), min(ys), max(ys)))
    print("  odom-visible stamp delta ms: %s" % fmt_stats(od))

    # sync provenance (captures with a 'sync' block): delta to the master mid-exposure target,
    # time source and, for the LiDAR, whether the 5 products of a frame share one scan
    has_sync = False
    for sname in SENSORS:
        if sname == "visible" or not sets[sname]:
            continue
        deltas, arrival, n = [], 0, 0
        for i in sorted(sets[sname])[::2 if sname.startswith("lidar") else 1]:
            y = load(os.path.join(cap, sname, "%07d.yaml" % i))
            sy = (y or {}).get("sync") if isinstance(y, dict) else None
            if not sy:
                continue
            n += 1
            if sy.get("delta_ns") is not None:
                deltas.append(abs(sy["delta_ns"]) / 1e6)
            if sy.get("time_source") == "arrival":
                arrival += 1
        if n:
            has_sync = True
            print("  sync %-17s |delta to target| ms %s | time_source arrival %d/%d" % (sname, fmt_stats(deltas), arrival, n))
    if has_sync:
        mism, checked = 0, 0
        common = set.intersection(*[sets[p] for p in LIDAR_PRODUCTS if sets[p]]) if any(sets[p] for p in LIDAR_PRODUCTS) else set()
        for i in sorted(common)[::5]:
            scans = set()
            for prod in LIDAR_PRODUCTS:
                y = load(os.path.join(cap, prod, "%07d.yaml" % i)) or {}
                sy = y.get("sync") or {}
                scans.add(sy.get("scan_stamp_ns", sy.get("matched_stamp_ns")))
            checked += 1
            if len(scans) != 1:
                mism += 1
        print("  lidar products from different scans: %d/%d frames checked" % (mism, checked))

    # complete-or-absent: a follower file without its visible frame is an orphan
    followers = [s for s in SENSORS if s != "visible" and sets[s]]
    orphans = {s: len(sets[s] - sets["visible"]) for s in followers}
    print("  orphan follower files (no visible frame): %s" % (
        {k: v for k, v in orphans.items() if v} or "none"))

    # GNSS time: host clock minus GNSS UTC per frame
    hmg = []
    for i in sorted(sets["gnss"]):
        y = load(os.path.join(cap, "gnss", "%07d.yaml" % i)) or {}
        g = y.get("gnss_time") or {}
        if g.get("host_minus_gnss_ns") is not None:
            hmg.append(g["host_minus_gnss_ns"] / 1e6)
    if hmg:
        print("  gnss host - GNSS UTC ms: %s" % fmt_stats(hmg))
    nmea = os.path.join(cap, "gnss_nmea", "sentences.csv")
    if os.path.exists(nmea):
        with open(nmea) as f:
            print("  gnss_nmea/sentences.csv rows: %d" % max(0, sum(1 for _ in f) - 1))


if __name__ == "__main__":
    for c in sys.argv[1:]:
        analyze(c)
