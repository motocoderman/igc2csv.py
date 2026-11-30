#! /usr/bin/python3
"""
Write a CSV for video-overlay tools (such as Telemetry Overlay) with the wind
relative to the glider as well as relative to north.

One row per K-record that carries wind (J-record codes WDI and WVE or WSP; on
LXNav LX90xx this is the HAWK wind). Each row takes the glider's track and
speed from the B-records at the same time, interpolated if there is no fix at
that second, and works out the heading from the wind triangle:

    air velocity = ground velocity - wind

Heading is the direction of the air velocity, i.e. the direction the air flows
past the glider. That is where the nose points in coordinated flight; with slip
they differ by the slip angle.

Track and groundspeed come from the B-record TRT and GSP extensions if the file
has them, otherwise from consecutive fixes. Without groundspeed, but with TAS,
the heading comes from the wind correction angle: asin(wind x sin(wind dir -
track) / TAS).

Relative directions are where the wind comes FROM, measured clockwise from the
nose: 0 = headwind, 90 = from the right, 180 = tailwind, 270 = from the left.
Add 180 for an arrow pointing the way the wind blows. Headwind is positive when
the wind is on the nose (negative = tailwind); crosswind is positive from the
right.

This script must sit in the same folder as igc2csv.py, whose parsing it uses.
"""

import argparse
import bisect
import csv
import math
import os
import sys
from datetime import datetime, timedelta

import igc2csv as ic

__version__ = "1.0"

MIN_AIRSPEED_KMH = 60.0  # below this (ground roll, landing) heading is left blank
MAX_FIX_GAP_S = 5.0  # interpolate track only between fixes at most this far apart


def angle_diff(a, b):
    """a - b, in degrees, in the range [0, 360)."""
    return (a - b) % 360.0


def interp_angle(a, b, frac):
    """Interpolate from angle a to angle b the short way round."""
    return (a + ((b - a + 180.0) % 360.0 - 180.0) * frac) % 360.0


def bearing_and_distance(lat1, lon1, lat2, lon2):
    """Initial bearing (deg) and distance (m) between two points."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    bearing = math.degrees(math.atan2(y, x)) % 360.0
    a = math.sin((p2 - p1) / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return bearing, 2 * 6371000.0 * math.asin(math.sqrt(a))


def read_records(path):
    """Return (fixes, winds, codes_b, wind_codes).

    fixes: list of dicts with t (datetime), lat, lon, palt, trt, gsp, tas, oat
    winds: list of (t, direction_deg, speed_kmh)
    """
    ext_b, ext_k, flight_date = {}, {}, None
    with open(path, "r", errors="replace") as f:
        for line in f:
            line = line.rstrip("\r\n")
            if line.startswith("I"):
                ext_b = ic.parse_i_record(line)
            elif line.startswith("J"):
                ext_k = ic.parse_j_record(line)
            elif line.startswith("HFDTEDATE:"):
                flight_date = ic.parse_hfdte(line)
            elif line.startswith("HFDTE") and not flight_date:
                flight_date = ic.parse_hfdte(line)
    if not flight_date:
        raise ValueError("no flight date (HFDTE or HFDTEDATE header); the IGC spec requires one")
    wind_codes = ic.find_wind_fields(ext_k)
    if not wind_codes:
        raise ValueError("no wind in the K-records (the J-record needs WDI and WVE or WSP)")

    def field(line, code, signed=False):
        if code not in ext_b:
            return None
        start, end = ext_b[code]
        return ic.read_scaled(line, start, end, signed)

    fixes, winds = [], []
    current_date, last_time = flight_date, None
    with open(path, "r", errors="replace") as f:
        for line in f:
            line = line.rstrip("\r\n")
            if not (line.startswith("B") or line.startswith("K")) or len(line) < 7:
                continue
            try:
                hh, mm, ss = int(line[1:3]), int(line[3:5]), int(line[5:7])
            except ValueError:
                continue
            dt = datetime.combine(current_date, datetime.min.time()).replace(hour=hh, minute=mm, second=ss)
            if last_time and last_time - dt > ic.ROLLOVER_THRESHOLD:
                current_date += timedelta(days=1)
                dt += timedelta(days=1)
            last_time = dt

            if line.startswith("B"):
                if len(line) < 35 or line[24] != "A":
                    continue
                try:
                    lat, lon = ic.parse_lat_lon(line[7:14], line[14], line[15:23], line[23])
                    palt = int(line[25:30])
                except ValueError:
                    continue
                fixes.append({
                    "t": dt, "lat": lat, "lon": lon, "palt": palt,
                    "trt": field(line, "TRT"), "gsp": field(line, "GSP"),
                    "tas": field(line, "TAS"), "oat": field(line, "OAT", signed=True),
                })
            else:
                d_start, d_end = ext_k[wind_codes[0]]
                s_start, s_end = ext_k[wind_codes[1]]
                direction = ic.read_scaled(line, d_start, d_end)
                speed = ic.read_scaled(line, s_start, s_end)
                if direction is not None and speed is not None:
                    winds.append((dt, direction % 360.0, speed))

    if len(fixes) < 2:
        raise ValueError("fewer than 2 valid B-record fixes")
    if not winds:
        raise ValueError("the K-records declare wind but none of them has a value")

    # Track and groundspeed from positions where the logger didn't record them
    for i, fx in enumerate(fixes):
        if fx["trt"] is not None and fx["gsp"] is not None:
            continue
        a, b = fixes[max(i - 1, 0)], fixes[min(i + 1, len(fixes) - 1)]
        dt_s = (b["t"] - a["t"]).total_seconds()
        if dt_s <= 0 or dt_s > 2 * MAX_FIX_GAP_S:
            continue
        bearing, dist = bearing_and_distance(a["lat"], a["lon"], b["lat"], b["lon"])
        if fx["trt"] is None:
            fx["trt"] = bearing
            fx["trt_src"] = "positions"
        if fx["gsp"] is None:
            fx["gsp"] = dist / dt_s * 3.6
            fx["gsp_src"] = "positions"
    return fixes, winds, ext_b


def glider_at(fixes, times, t):
    """Track, groundspeed, TAS, pressure altitude and OAT at time t, interpolated
    between the fixes either side if they are at most MAX_FIX_GAP_S apart."""
    i = bisect.bisect_left(times, t)
    if i < len(fixes) and fixes[i]["t"] == t:
        return fixes[i]
    if i == 0 or i == len(fixes):
        return None
    a, b = fixes[i - 1], fixes[i]
    span = (b["t"] - a["t"]).total_seconds()
    if span > MAX_FIX_GAP_S:
        return None
    frac = (t - a["t"]).total_seconds() / span
    out = {}
    for key in ("gsp", "tas", "palt", "oat"):
        out[key] = None if a[key] is None or b[key] is None else a[key] + (b[key] - a[key]) * frac
    out["trt"] = None if a["trt"] is None or b["trt"] is None else interp_angle(a["trt"], b["trt"], frac)
    return out


def heading_from_triangle(track, gs, tas, wind_dir, wind_speed):
    """Return (heading, airspeed_kmh) from the wind triangle, or None.

    With groundspeed: air vector = ground vector - wind vector. Without it but
    with TAS: heading = track + wind correction angle."""
    if track is None:
        return None
    if gs is not None:
        tr, wd = math.radians(track), math.radians(wind_dir)
        # The wind blows FROM wind_dir, so its velocity points the other way
        north = gs * math.cos(tr) + wind_speed * math.cos(wd)
        east = gs * math.sin(tr) + wind_speed * math.sin(wd)
        return math.degrees(math.atan2(east, north)) % 360.0, math.hypot(north, east)
    if tas:
        x = wind_speed * math.sin(math.radians(wind_dir - track)) / tas
        if abs(x) > 1:
            return None
        return (track + math.degrees(math.asin(x))) % 360.0, None
    return None


def overlay_csv(igc_file, out_file=None, wind_window=ic.DEFAULT_WIND_WINDOW):
    fixes, winds, ext_b = read_records(igc_file)
    if out_file is None:
        out_file = os.path.splitext(igc_file)[0] + "_overlay.csv"
    times = [fx["t"] for fx in fixes]
    has_tas = "TAS" in ext_b
    has_ias = all(code in ext_b for code in ic.IAS_CODES)

    cols = ["date", "wind_dir", "wind_kt", "avg_wind_dir", "avg_wind_kt", "track", "groundspeed_kt", "heading",
            "wind_rel_dir", "avg_wind_rel_dir", "avg_headwind_kt", "avg_crosswind_kt"]
    if has_tas:
        cols += ["TAS_kt", "TAS_calc_kt"]
    if has_ias:
        cols.append(ic.IAS_COL)

    avg = ic.RollingWindAverage(wind_window)
    rows = with_heading = 0
    with open(out_file, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=cols)
        writer.writeheader()
        for t, wind_dir, wind_kmh in winds:
            avg.add(t, wind_dir, wind_kmh)
            avg_dir, avg_kmh = avg.average(t)
            row = {
                "date": t.strftime("%Y-%m-%dT%H:%M:%SZ"),
                "wind_dir": round(wind_dir),
                "wind_kt": round(wind_kmh / ic.KMH_PER_KT, 1),
                "avg_wind_dir": round(avg_dir),
                "avg_wind_kt": round(avg_kmh / ic.KMH_PER_KT, 1),
            }
            g = glider_at(fixes, times, t)
            if g is not None:
                if g["trt"] is not None:
                    row["track"] = round(g["trt"])
                if g["gsp"] is not None:
                    row["groundspeed_kt"] = round(g["gsp"] / ic.KMH_PER_KT, 1)
                if has_tas and g["tas"] is not None:
                    row["TAS_kt"] = round(g["tas"] / ic.KMH_PER_KT, 1)
                if has_ias and None not in (g["tas"], g["oat"]) and g["palt"]:
                    row[ic.IAS_COL] = round(ic.indicated_airspeed_kt(g["tas"], g["palt"], g["oat"]), 1)
                result = heading_from_triangle(g["trt"], g["gsp"], g["tas"], wind_dir, wind_kmh)
                if result is not None:
                    heading, air_kmh = result
                    airspeed = g["tas"] if g["tas"] is not None else air_kmh
                    if airspeed is not None and airspeed >= MIN_AIRSPEED_KMH:
                        rel_avg = angle_diff(avg_dir, heading)
                        row.update({
                            "heading": round(heading),
                            "wind_rel_dir": round(angle_diff(wind_dir, heading)) % 360,
                            "avg_wind_rel_dir": round(rel_avg) % 360,
                            "avg_headwind_kt": round(avg_kmh * math.cos(math.radians(rel_avg)) / ic.KMH_PER_KT, 1),
                            "avg_crosswind_kt": round(avg_kmh * math.sin(math.radians(rel_avg)) / ic.KMH_PER_KT, 1),
                        })
                        if has_tas and air_kmh is not None:
                            row["TAS_calc_kt"] = round(air_kmh / ic.KMH_PER_KT, 1)
                        with_heading += 1
            writer.writerow(row)
            rows += 1

    sources = []
    if any(fx.get("trt_src") for fx in fixes):
        sources.append("track from positions (no TRT)")
    if any(fx.get("gsp_src") for fx in fixes):
        sources.append("groundspeed from positions (no GSP)")
    note = f"; {', '.join(sources)}" if sources else ""
    print(f"{rows} wind records -> {out_file}, {with_heading} with heading and relative wind{note}")


def main():
    parser = argparse.ArgumentParser(
        description="Write a video-overlay CSV with the wind relative to the glider's heading.",
        epilog=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("igc_file", help="input IGC file")
    parser.add_argument("out_file", nargs="?", help="output CSV (default: <input>_overlay.csv)")
    parser.add_argument(
        "-w", "--wind-window", type=ic.positive_float, default=ic.DEFAULT_WIND_WINDOW, metavar="SECONDS",
        help=f"trailing window for the averaged wind (default: {ic.DEFAULT_WIND_WINDOW:g})",
    )
    parser.add_argument("-v", "--version", action="version", version=f"%(prog)s {__version__}")
    args = parser.parse_args()
    try:
        overlay_csv(args.igc_file, args.out_file, args.wind_window)
    except (OSError, ValueError) as e:
        parser.exit(1, f"{parser.prog}: error: {e.strerror if isinstance(e, OSError) and e.strerror else e}\n")


if __name__ == "__main__":
    main()
