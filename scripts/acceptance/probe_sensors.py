#!/usr/bin/env python3
"""Live sensor probe for the Husky multispectral capture chain (ROS1).

Subscribes to every sensor topic for a fixed duration and reports, per topic:
rate, worst inter-arrival gap, the time domain of header.stamp (unix / 2024
boot-clock / device uptime / zero) and stamp-vs-wall-clock offset. For the LWIR
camera it also reports gaps in metadata.frame_counter (frames the camera
produced but ROS never received) and TEST PATTERN frames.

Large messages are read as rospy.AnyMsg and only the leading std_msgs/Header is
parsed, so the probe adds negligible load.

Usage (on the robot, with the ROS env sourced):
    probe_sensors.py --duration 300 [--json out.json]
"""
import argparse
import json
import struct
import sys
import threading
import time
from datetime import datetime, timezone

import rospy

SEC_2026 = datetime(2026, 1, 1, tzinfo=timezone.utc).timestamp()
SEC_2020 = datetime(2020, 1, 1, tzinfo=timezone.utc).timestamp()

# topic -> (label, full deserialization type or None for AnyMsg)
DEFAULT_TOPICS = [
    ("/Multiespectral/visible_camera/image_with_metadata", "visible", "meta"),
    ("/Multiespectral/lwir_camera/image_with_metadata", "lwir", "meta"),
    ("/ouster/points", "ouster_points", None),
    ("/ouster/imu", "ouster_imu", None),
    ("/imu/data", "um7_imu", None),
    ("/gnss/fix", "gnss", "navsat"),
    ("/dht22/data", "dht22", None),
    ("/odometry/combined", "odom_combined", None),
    ("/odometry/gps_aided", "odom_gps_aided", None),
    ("/husky_velocity_controller/odom", "odom_wheels", None),
]


def domain(stamp_sec):
    if stamp_sec == 0:
        return "zero"
    if stamp_sec >= SEC_2026:
        return "unix"
    if stamp_sec >= SEC_2020:
        return "unix_pre2026"  # e.g. PHC stuck at the 2024-06-17 boot clock
    return "uptime"


class TopicStats:
    def __init__(self, label):
        self.label = label
        self.n = 0
        self.first_mono = None
        self.last_mono = None
        self.max_gap = 0.0
        self.domains = {}
        self.offsets = []  # wall - stamp (s), only for unix-domain stamps
        self.extra = {}
        self.lock = threading.Lock()

    def add(self, stamp_sec):
        now_mono = time.monotonic()
        now_wall = time.time()
        with self.lock:
            if self.last_mono is not None:
                self.max_gap = max(self.max_gap, now_mono - self.last_mono)
            else:
                self.first_mono = now_mono
            self.last_mono = now_mono
            self.n += 1
            d = domain(stamp_sec)
            self.domains[d] = self.domains.get(d, 0) + 1
            if d in ("unix", "unix_pre2026"):
                self.offsets.append(now_wall - stamp_sec)

    def summary(self, duration):
        with self.lock:
            off = sorted(self.offsets)
            med = off[len(off) // 2] if off else None
            p95 = off[int(len(off) * 0.95)] if off else None
            span = (self.last_mono - self.first_mono) if self.n > 1 else 0.0
            return {
                "label": self.label,
                "count": self.n,
                "rate_hz": (self.n - 1) / span if span > 0 else 0.0,
                "max_gap_s": round(self.max_gap, 3),
                "stamp_domains": dict(self.domains),
                "wall_minus_stamp_median_s": None if med is None else round(med, 4),
                "wall_minus_stamp_p95_s": None if p95 is None else round(p95, 4),
                **self.extra,
            }


def header_stamp_from_raw(buff):
    # std_msgs/Header: uint32 seq, uint32 secs, uint32 nsecs
    _, secs, nsecs = struct.unpack_from("<III", buff, 0)
    return secs + nsecs * 1e-9


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=300.0)
    ap.add_argument("--json", default=None)
    args = ap.parse_args(rospy.myargv(sys.argv)[1:])

    rospy.init_node("acceptance_probe", anonymous=True, disable_signals=True)
    stats = {}
    subs = []

    meta_cls = None
    try:
        from multiespectral_acquire.msg import ImageWithMetadata as meta_cls  # noqa
    except Exception as e:  # pragma: no cover
        rospy.logwarn("ImageWithMetadata not importable (%s); camera topics read raw", e)
    from sensor_msgs.msg import NavSatFix

    for topic, label, kind in DEFAULT_TOPICS:
        st = TopicStats(label)
        stats[topic] = st
        if kind == "meta" and meta_cls is not None:
            st.extra.update({"fc_gaps": 0, "fc_missing": 0, "fc_resets": 0,
                             "test_pattern": 0, "_last_fc": None})

            def cb(msg, st=st):
                s = msg.image.header.stamp.to_sec()
                st.add(s)
                m = msg.metadata
                with st.lock:
                    if m.camera_timestamp == 0 or m.pixel_format in ("", "UNSET"):
                        st.extra["test_pattern"] += 1
                    fc = int(m.frame_counter)
                    last = st.extra["_last_fc"]
                    if last is not None:
                        if fc > last + 1:
                            st.extra["fc_gaps"] += 1
                            st.extra["fc_missing"] += fc - last - 1
                        elif fc <= last:
                            st.extra["fc_resets"] += 1
                    st.extra["_last_fc"] = fc
            subs.append(rospy.Subscriber(topic, meta_cls, cb, queue_size=50, buff_size=2 ** 25))
        elif kind == "navsat":
            st.extra.update({"fix": 0, "no_fix": 0, "nan": 0})

            def cb(msg, st=st):
                st.add(msg.header.stamp.to_sec())
                with st.lock:
                    if msg.status.status < 0:
                        st.extra["no_fix"] += 1
                    else:
                        st.extra["fix"] += 1
                    if msg.latitude != msg.latitude:
                        st.extra["nan"] += 1
            subs.append(rospy.Subscriber(topic, NavSatFix, cb, queue_size=50))
        else:
            def cb(msg, st=st):
                try:
                    st.add(header_stamp_from_raw(msg._buff))
                except struct.error:
                    pass
            subs.append(rospy.Subscriber(topic, rospy.AnyMsg, cb, queue_size=50, buff_size=2 ** 25))

    t0 = time.monotonic()
    rospy.loginfo("probe running for %.0f s", args.duration)
    while time.monotonic() - t0 < args.duration and not rospy.is_shutdown():
        time.sleep(0.5)
    for s in subs:
        s.unregister()

    out = {"duration_s": args.duration, "probe_end_wall": datetime.now().isoformat(), "topics": {}}
    for topic, st in stats.items():
        summ = st.summary(args.duration)
        summ.pop("_last_fc", None)
        if "fc_missing" in summ and summ["count"]:
            produced = summ["count"] + summ["fc_missing"]
            summ["fc_loss_pct"] = round(100.0 * summ["fc_missing"] / produced, 2)
        out["topics"][topic] = summ

    w = max(len(t) for t in out["topics"])
    for topic, s in out["topics"].items():
        extra = {k: v for k, v in s.items() if k not in
                 ("label", "count", "rate_hz", "max_gap_s", "stamp_domains",
                  "wall_minus_stamp_median_s", "wall_minus_stamp_p95_s")}
        print("%-*s n=%-6d %6.2f Hz  max_gap %6.2fs  domains %-34s lag_med %-8s %s" % (
            w, topic, s["count"], s["rate_hz"], s["max_gap_s"], json.dumps(s["stamp_domains"]),
            s["wall_minus_stamp_median_s"], json.dumps(extra) if extra else ""))
    if args.json:
        with open(args.json, "w") as f:
            json.dump(out, f, indent=2)
    rospy.signal_shutdown("done")


if __name__ == "__main__":
    main()
