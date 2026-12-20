#!/usr/bin/env python3
"""Summarise re-entry logs: is the jump the same every time?

Usage:
    python analyze_reentries.py                 # every session in the default log folder
    python analyze_reentries.py <folder> ...    # one or more session folders, or the folder holding them

Reads jumps.csv (written by the overlay's re-entry logger) and answers one question: if we had
applied one saved offset on every re-entry, how far off would we still have been?

Only the Python standard library is used, so plain Python 3.8+ on Windows is enough.
"""

import csv
import math
import os
import statistics
import sys

GROUP_WINDOW_S = 5.0  # trackers that come back within this many seconds of each other are one re-entry


def default_log_root():
    appdata = os.environ.get("APPDATA")
    if appdata:
        return os.path.join(appdata, "space-calibrator", "logs", "reentry")
    return os.path.join(os.path.expanduser("~"), ".config", "space-calibrator", "logs", "reentry")


def find_sessions(paths):
    sessions = []
    for p in paths:
        if os.path.isfile(os.path.join(p, "jumps.csv")):
            sessions.append(p)
        elif os.path.isdir(p):
            for name in sorted(os.listdir(p)):
                sub = os.path.join(p, name)
                if os.path.isfile(os.path.join(sub, "jumps.csv")):
                    sessions.append(sub)
    return sessions


def num(row, key):
    v = row.get(key, "")
    try:
        return float(v) if v != "" else math.nan
    except ValueError:
        return math.nan


def load_jumps(session):
    rows = []
    with open(os.path.join(session, "jumps.csv"), newline="") as f:
        for row in csv.DictReader(f):
            rows.append({
                "session": os.path.basename(session),
                "dev": row["dev"],
                "role": row["role"],
                "regained_at": num(row, "regained_at"),
                "absence": num(row, "absence_s"),
                "timed_out": row.get("timed_out") == "1",
                "recalibrated": row.get("calibration_changed") == "1",
                "world_dx": num(row, "world_dx_m"),
                "world_dz": num(row, "world_dz_m"),
                "dy": num(row, "calm_dy_m"),
                "horizontal": num(row, "calm_horizontal_m"),
                "yaw": num(row, "calm_dyaw_deg"),
                "walk_yaw": num(row, "walk_dyaw_deg"),
            })
    return rows


def group_reentries(rows):
    """Trackers coming back together are one re-entry; average them (they share the same system jump)."""
    groups = []
    for r in sorted(rows, key=lambda r: (r["session"], r["regained_at"])):
        g = groups[-1] if groups else None
        if g and g["session"] == r["session"] and r["regained_at"] - g["regained_at"] <= GROUP_WINDOW_S:
            g["rows"].append(r)
        else:
            groups.append({"session": r["session"], "regained_at": r["regained_at"], "rows": [r]})
    for g in groups:
        usable = [r for r in g["rows"] if not math.isnan(r["world_dx"]) and not r["recalibrated"]]
        g["usable"] = usable

        def avg(key, src=usable):
            vals = [r[key] for r in src if not math.isnan(r[key])]
            return statistics.fmean(vals) if vals else math.nan

        g["world_dx"], g["world_dz"], g["dy"], g["yaw"] = avg("world_dx"), avg("world_dz"), avg("dy"), avg("yaw")
        g["walk_yaw"] = avg("walk_yaw", g["rows"])
        g["absence"] = max(r["absence"] for r in g["rows"])
        # how much the trackers disagree with each other inside one re-entry (measurement noise, or a slipped tracker)
        if len(usable) >= 2:
            g["spread_cm"] = 100 * max(math.hypot(r["world_dx"] - g["world_dx"], r["world_dz"] - g["world_dz"]) for r in usable)
        else:
            g["spread_cm"] = math.nan
    return groups


def fmt(v, digits=1, scale=1.0, unit=""):
    return "-" if v is None or math.isnan(v) else f"{v * scale:.{digits}f}{unit}"


def main(argv):
    paths = argv[1:] or [default_log_root()]
    sessions = find_sessions(paths)
    if not sessions:
        print("No re-entry sessions found in: " + ", ".join(paths))
        return 1

    rows = [r for s in sessions for r in load_jumps(s)]
    print(f"{len(sessions)} session(s), {len(rows)} tracker measurement(s)\n")
    if not rows:
        print("No re-entries were measured yet.")
        return 0

    groups = group_reentries(rows)
    print(f"{'session':<20} {'t (s)':>8} {'away':>6} {'trk':>3} {'jump x':>8} {'jump z':>8} {'height':>7} {'yaw':>7} {'walk yaw':>8} {'trk spread':>10}")
    for g in groups:
        print(f"{g['session']:<20} {g['regained_at']:>8.0f} {g['absence']:>5.0f}s {len(g['rows']):>3} "
              f"{fmt(g['world_dx'], 1, 100, 'cm'):>8} {fmt(g['world_dz'], 1, 100, 'cm'):>8} {fmt(g['dy'], 1, 100, 'cm'):>7} "
              f"{fmt(g['yaw'], 1, 1, 'deg'):>7} {fmt(g['walk_yaw'], 1, 1, 'deg'):>8} {fmt(g['spread_cm'], 1, 1, 'cm'):>10}")

    complete = [g for g in groups if not math.isnan(g["world_dx"])]
    print()
    if len(complete) < 3:
        print(f"Only {len(complete)} complete re-entries; need at least 3 to judge consistency.")
        return 0

    mx = statistics.fmean(g["world_dx"] for g in complete)
    mz = statistics.fmean(g["world_dz"] for g in complete)
    my = statistics.fmean(g["dy"] for g in complete)
    myaw = statistics.fmean(g["yaw"] for g in complete)
    resid_h = [math.hypot(g["world_dx"] - mx, g["world_dz"] - mz) for g in complete]
    resid_y = [abs(g["dy"] - my) for g in complete]
    resid_yaw = [abs(g["yaw"] - myaw) for g in complete]
    raw_h = [math.hypot(g["world_dx"], g["world_dz"]) for g in complete]

    print(f"Average jump: x {mx * 100:.1f} cm, z {mz * 100:.1f} cm, height {my * 100:.1f} cm, yaw {myaw:.1f} deg")
    print(f"Without any correction, the error after re-entry averaged {statistics.fmean(raw_h) * 100:.1f} cm (worst {max(raw_h) * 100:.1f} cm).")
    print(f"With that average applied as a saved offset, it would average {statistics.fmean(resid_h) * 100:.1f} cm "
          f"(worst {max(resid_h) * 100:.1f} cm), height {statistics.fmean(resid_y) * 100:.1f} cm, yaw {statistics.fmean(resid_yaw):.1f} deg "
          f"(worst {max(resid_yaw):.1f} deg).")
    print()
    if max(resid_h) < 0.05 and max(resid_yaw) < 3.0:
        print("Verdict: the jump is consistent. A saved offset applied on re-entry looks good enough for now.")
    elif statistics.fmean(resid_h) < 0.05 and statistics.fmean(resid_yaw) < 3.0:
        print("Verdict: mostly consistent, with some outliers. A saved offset would help most of the time; look at the outliers above.")
    else:
        print("Verdict: the jump changes from one re-entry to the next. A single saved offset is not enough; the body-model re-alignment is needed.")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
