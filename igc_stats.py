#! /usr/bin/python3
"""
Summarise a glider flight from an IGC file, using simple, published definitions.

Every number this script prints comes from the rules below, so results can be
compared between your flights and with other pilots' IGC files, whatever their
logging interval.

Flight
  Takeoff and landing come from the logger's own events when the file has them
  (LXNav: LLXV::TKOFFLAND, or LLXVTAKEOFF for takeoff only). Otherwise takeoff
  is the first fix where groundspeed over the next 10 s exceeds 20 kt, and
  landing is the end of the last such 10 s stretch.

Altitude
  Only the date header and the fixed B-record fields are used; fixes flagged V
  (no valid GPS position) are skipped.
  Pressure altitude, unless the file has none (or you pass --gps). All gains and
  losses are NET: end altitude minus start altitude of a thermal or glide. They
  never add up fix-to-fix changes, so altimeter noise and logging interval don't
  inflate them.

Circling
  A fix is circling when it lies inside a stretch of at most 60 s in which the
  track turns through 360 degrees or more in one direction (--circle-time),
  trimmed at both ends so it holds no straight flight. Circling stretches less than 30 s apart are joined into one thermal
  (--join-gap). A thermal is "mixed" if it includes at least one full turn each
  way; otherwise it is left or right. A thermal with a net altitude loss counts
  as "losing" (circling in sink).

Glides
  The stretches between one thermal and the next. The launch (takeoff to the
  first thermal) and the final glide (last thermal to landing) are listed
  separately and left out of the glide averages. Glide distance is the straight
  line from the start of a glide to its end; L/D is that distance divided by the
  net altitude lost.

Best climb
  The thermal with the highest average climb (at least --best-min-time long), and
  the best climb over any --best-window seconds while circling.
"""

import argparse
import math
import statistics
import sys
from datetime import datetime, timedelta

__version__ = "1.1"

M_TO_FT = 3.28084
MS_TO_KT = 1.0 / 0.514444
MS_TO_FPM = M_TO_FT * 60.0
EARTH_RADIUS_M = 6371000.0

TAKEOFF_SPEED_KT = 20.0
TAKEOFF_WINDOW_S = 10.0
ROLLOVER_THRESHOLD_S = 12 * 3600
COARSE_INTERVAL_S = 5.0


# ---------------------------------------------------------------- parsing


class Fix:
    __slots__ = ("t", "lat", "lon", "alt")

    def __init__(self, t, lat, lon, alt):
        self.t = t  # seconds since 00:00 UTC on the flight date
        self.lat = lat
        self.lon = lon
        self.alt = alt  # metres


def parse_lat_lon(lat_str, lat_dir, lon_str, lon_dir):
    lat = int(lat_str[:2]) + (int(lat_str[2:4]) + int(lat_str[4:7]) / 1000.0) / 60.0
    lon = int(lon_str[:3]) + (int(lon_str[3:5]) + int(lon_str[5:8]) / 1000.0) / 60.0
    return (-lat if lat_dir == "S" else lat), (-lon if lon_dir == "W" else lon)


def parse_date(date_str):
    dd, mm, yy = int(date_str[:2]), int(date_str[2:4]), int(date_str[4:6])
    return datetime(2000 + yy if yy < 80 else 1900 + yy, mm, dd)


def header_value(line):
    """Value of an H record, with or without the long-name prefix ("HFPLTPILOT:x")."""
    return line.split(":", 1)[1].strip() if ":" in line else line[5:].strip()


def read_igc(path, use_gps=False):
    info = {"date": None, "pilot": "", "glider": "", "registration": "", "logger": "", "tz_hours": None}
    raw = []  # (t, lat, lon, pressure_alt, gps_alt)
    info["invalid_fixes"] = 0
    events = {}
    last_t = None
    day_offset = 0

    with open(path, "r", errors="replace") as f:
        for line in f:
            line = line.rstrip("\r\n")
            if line.startswith("HFDTE"):
                value = header_value(line) if line.startswith("HFDTEDATE") else line[5:11]
                info["date"] = parse_date(value[:6])
            elif line.startswith("HFPLT"):
                info["pilot"] = header_value(line)
            elif line.startswith("HFGTY"):
                info["glider"] = header_value(line)
            elif line.startswith("HFGID"):
                info["registration"] = header_value(line)
            elif line.startswith("HFFTY"):
                info["logger"] = header_value(line)
            elif line.startswith("HFTZN"):
                try:
                    info["tz_hours"] = float(header_value(line))
                except ValueError:
                    pass
            elif line.startswith("B") and len(line) >= 35:
                # Validity flag: A = 3D fix; V = 2D or no GPS fix, so the position
                # can't be trusted. Skip V fixes (and anything malformed).
                if line[24] != "A":
                    info["invalid_fixes"] += 1
                    continue
                try:
                    t = int(line[1:3]) * 3600 + int(line[3:5]) * 60 + int(line[5:7])
                except ValueError:
                    continue
                if last_t is not None and (last_t - (t + day_offset)) > ROLLOVER_THRESHOLD_S:
                    day_offset += 86400
                t += day_offset
                last_t = t
                try:
                    lat, lon = parse_lat_lon(line[7:14], line[14], line[15:23], line[23])
                    p_alt = int(line[25:30])
                    g_alt = int(line[30:35])
                except ValueError:
                    continue
                raw.append((t, lat, lon, p_alt, g_alt))
            elif line.startswith("LLXVTAKEOFF") and raw:
                events.setdefault("takeoff_line", raw[-1][0])
            elif line.startswith("LLXV::TKOFFLAND:"):
                parts = line.split(":", 2)[2].split(",")
                if len(parts) >= 3:
                    events["takeoff_ts"], events["landing_ts"] = parts[1], parts[2]
            elif line.startswith("LLXV::SOARINGBEGIN:"):
                parts = line.split(":", 2)[2].split(",")
                if len(parts) >= 2:
                    events["release_ts"] = parts[1]

    if info["date"] is None:
        raise ValueError("no flight date (HFDTE or HFDTEDATE header); the IGC spec requires one")
    if len(raw) < 10:
        raise ValueError(f"only {len(raw)} valid B-record fixes (validity flag A); need at least 10")

    has_pressure = any(r[3] != 0 for r in raw)
    has_gps = any(r[4] != 0 for r in raw)
    if not has_pressure and not has_gps:
        raise ValueError("pressure and GPS altitude are zero in every fix, so there is no altitude to use")
    if use_gps and not has_gps:
        raise ValueError("--gps given, but GPS altitude is zero in every fix")
    if use_gps or not has_pressure:
        info["altitude_source"] = "GPS" + ("" if use_gps else " (file has no pressure altitude)")
        fixes = [Fix(t, la, lo, g) for t, la, lo, p, g in raw]
    else:
        info["altitude_source"] = "pressure"
        fixes = [Fix(t, la, lo, p) for t, la, lo, p, g in raw]

    # Logger timestamps (YYYYMMDDhhmmss) -> seconds since flight-date midnight
    def ts_to_t(ts):
        try:
            dt = datetime.strptime(ts.strip(), "%Y%m%d%H%M%S")
        except ValueError:
            return None
        return (dt - info["date"]).total_seconds()

    for key in ("takeoff_ts", "landing_ts", "release_ts"):
        if key in events:
            events[key[:-3]] = ts_to_t(events.pop(key))
    return info, fixes, events


# ---------------------------------------------------------------- geometry


def distance_m(a, b):
    p1, p2 = math.radians(a.lat), math.radians(b.lat)
    dp, dl = p2 - p1, math.radians(b.lon - a.lon)
    h = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(h)))


def bearing_deg(a, b):
    p1, p2 = math.radians(a.lat), math.radians(b.lat)
    dl = math.radians(b.lon - a.lon)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return math.degrees(math.atan2(y, x)) % 360


def index_at(fixes, t):
    """Index of the first fix at or after time t."""
    lo, hi = 0, len(fixes) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if fixes[mid].t < t:
            lo = mid + 1
        else:
            hi = mid
    return lo


# ---------------------------------------------------------------- flight window


def find_flight(fixes, events):
    def groundspeed_from(i):
        j = i
        while j < len(fixes) - 1 and fixes[j].t - fixes[i].t < TAKEOFF_WINDOW_S:
            j += 1
        dt = fixes[j].t - fixes[i].t
        return (distance_m(fixes[i], fixes[j]) / dt * MS_TO_KT if dt > 0 else 0.0), j

    moving = []
    for i in range(len(fixes)):
        kt, j = groundspeed_from(i)
        if kt > TAKEOFF_SPEED_KT:
            moving.append((i, j))

    if events.get("takeoff") is not None:
        t_off, off_src = events["takeoff"], "logger event"
    elif events.get("takeoff_line") is not None:
        t_off, off_src = events["takeoff_line"], "logger event"
    elif moving:
        t_off, off_src = fixes[moving[0][0]].t, "groundspeed"
    else:
        raise ValueError("Can't find a takeoff: no logger event and groundspeed never exceeds 20 kt")

    if events.get("landing") is not None and events["landing"] > t_off:
        t_land, land_src = events["landing"], "logger event"
    elif moving:
        t_land, land_src = fixes[moving[-1][1]].t, "groundspeed"
    else:
        t_land, land_src = fixes[-1].t, "end of file"

    return index_at(fixes, t_off), min(index_at(fixes, t_land), len(fixes) - 1), off_src, land_src


# ---------------------------------------------------------------- circling


def find_thermals(fixes, circle_time, join_gap):
    """Return thermals as dicts, using cumulative (unwrapped) track heading."""
    n = len(fixes)
    heading = [0.0] * n  # cumulative heading change at each fix, degrees (+ = right)
    signed = [0.0] * n  # heading change between fix i-1 and i
    prev_b = None
    for i in range(1, n):
        if distance_m(fixes[i - 1], fixes[i]) < 1.0:
            heading[i] = heading[i - 1]
            continue
        b = bearing_deg(fixes[i - 1], fixes[i])
        if prev_b is not None:
            d = (b - prev_b + 180) % 360 - 180
            signed[i] = d
            heading[i] = heading[i - 1] + d
        else:
            heading[i] = heading[i - 1]
        prev_b = b

    # Mark every fix inside a full turn: a span that turns >= 360 deg in at most
    # circle_time seconds, trimmed at both ends so it holds no straight flight
    # (no shorter span inside it also turns 360 deg).
    mark = [0] * (n + 1)
    for a in range(n):
        b = a + 1
        while b < n and fixes[b].t - fixes[a].t <= circle_time:
            if abs(heading[b] - heading[a]) >= 360.0:
                while a + 1 < b and abs(heading[b] - heading[a + 1]) >= 360.0:
                    a += 1
                mark[a] += 1
                mark[b + 1] -= 1
                break
            b += 1
    circling = []
    running = 0
    for i in range(n):
        running += mark[i]
        circling.append(running > 0)

    # Runs of circling fixes, then join runs separated by short gaps.
    runs = []
    i = 0
    while i < n:
        if circling[i]:
            j = i
            while j + 1 < n and circling[j + 1]:
                j += 1
            runs.append([i, j])
            i = j + 1
        else:
            i += 1
    joined = []
    for r in runs:
        if joined and fixes[r[0]].t - fixes[joined[-1][1]].t < join_gap:
            joined[-1][1] = r[1]
        else:
            joined.append(r)

    thermals = []
    for s, e in joined:
        left = -sum(d for d in signed[s + 1 : e + 1] if d < 0)
        right = sum(d for d in signed[s + 1 : e + 1] if d > 0)
        if min(left, right) >= 360.0:
            direction = "mixed"
        else:
            direction = "right" if right > left else "left"
        thermals.append(make_segment(fixes, s, e, direction=direction, turns=abs(right - left) / 360.0))
    return thermals


def make_segment(fixes, s, e, **extra):
    a, b = fixes[s], fixes[e]
    seg = {
        "start": s,
        "end": e,
        "t0": a.t,
        "t1": b.t,
        "duration": b.t - a.t,
        "alt0": a.alt,
        "alt1": b.alt,
        "gain": b.alt - a.alt,
        "distance": distance_m(a, b),
    }
    seg.update(extra)
    return seg


def best_window_climb(fixes, thermals, window):
    """Best average climb over any `window` seconds inside a thermal."""
    best = None
    for th in thermals:
        j = th["start"]
        for i in range(th["start"], th["end"] + 1):
            while j < th["end"] and fixes[j].t - fixes[i].t < window:
                j += 1
            dt = fixes[j].t - fixes[i].t
            if dt < window:
                break
            rate = (fixes[j].alt - fixes[i].alt) / dt
            if best is None or rate > best[0]:
                best = (rate, fixes[i].t, fixes[j].t)
    return best


# ---------------------------------------------------------------- output


def hms(seconds):
    seconds = int(round(seconds))
    return f"{seconds // 3600}:{seconds % 3600 // 60:02d}:{seconds % 60:02d}"


def clock(t, tz_hours=0.0):
    t = (t + (tz_hours or 0.0) * 3600) % 86400
    return f"{int(t // 3600):02d}:{int(t % 3600 // 60):02d}:{int(t % 60):02d}"


def ft(m):
    return f"{m * M_TO_FT:,.0f} ft"


def climb(ms):
    return f"{ms * MS_TO_KT:+.1f} kt ({ms * MS_TO_FPM:+,.0f} fpm)"


def ld(distance, loss):
    return f"{distance / -loss:.0f}" if loss < 0 else "n/a (no height lost)"


def rate(seg):
    return seg["gain"] / seg["duration"] if seg["duration"] > 0 else 0.0


def summarise(path, args):
    info, all_fixes, events = read_igc(path, use_gps=args.gps)
    i_off, i_land, off_src, land_src = find_flight(all_fixes, events)
    fixes = all_fixes[i_off : i_land + 1]
    tz = info["tz_hours"] or 0.0
    tz_label = f"UTC{tz:+g}" if info["tz_hours"] is not None else "UTC"

    intervals = [b.t - a.t for a, b in zip(fixes, fixes[1:]) if b.t > a.t]
    interval = statistics.median(intervals) if intervals else 0

    thermals = find_thermals(fixes, args.circle_time, args.join_gap)
    for k, th in enumerate(thermals, 1):
        th["n"] = k

    glides = [make_segment(fixes, a["end"], b["start"]) for a, b in zip(thermals, thermals[1:])]
    for k, g in enumerate(glides, 1):
        g["n"] = k
    launch = make_segment(fixes, 0, thermals[0]["start"]) if thermals else None
    final = make_segment(fixes, thermals[-1]["end"], len(fixes) - 1) if thermals else None

    flight_time = fixes[-1].t - fixes[0].t
    max_fix = max(fixes, key=lambda f: f.alt)
    p = print

    p(f"Flight summary: {path}")
    p(f"  Date            {info['date']:%Y-%m-%d}")
    if info["pilot"]:
        p(f"  Pilot           {info['pilot']}")
    glider = " ".join(x for x in (info["glider"], info["registration"]) if x)
    if glider:
        p(f"  Glider          {glider}")
    if info["logger"]:
        p(f"  Logger          {info['logger']}, fixes every {interval:g} s")
    if interval > COARSE_INTERVAL_S:
        p(f"  WARNING: fixes are {interval:g} s apart; circling detection is unreliable above {COARSE_INTERVAL_S:g} s.")
    p(f"  Altitude        {info['altitude_source']}")
    if info["invalid_fixes"]:
        p(f"  Skipped         {info['invalid_fixes']} fix(es) flagged V (no valid GPS position)")
    p()
    p(f"  Takeoff         {clock(fixes[0].t, tz)} {tz_label}  ({off_src})")
    p(f"  Landing         {clock(fixes[-1].t, tz)} {tz_label}  ({land_src})")
    p(f"  Flight time     {hms(flight_time)}")
    p(f"  Max altitude    {ft(max_fix.alt)} at {clock(max_fix.t, tz)}")
    rel = events.get("release")
    if rel is not None and fixes[0].t <= rel <= fixes[-1].t:
        ri = index_at(fixes, rel)
        p(f"  Release         {clock(rel, tz)}, {ft(fixes[ri].alt - fixes[0].alt)} above takeoff  (logger event)")

    if not thermals:
        p()
        p("  No circling found.")
        return

    climbing = [t for t in thermals if t["gain"] >= 0]
    losing = [t for t in thermals if t["gain"] < 0]
    circ_time = sum(t["duration"] for t in thermals)
    circ_net = sum(t["gain"] for t in thermals)

    p()
    p("Circling")
    p(f"  Time circling   {hms(circ_time)}  ({100 * circ_time / flight_time:.1f}% of flight)")
    p(f"  Thermals        {len(thermals)}  ({len(climbing)} climbing, {len(losing)} losing)")
    p(f"  Net change      {ft(circ_net):>10}   average {climb(circ_net / circ_time)}")
    if climbing:
        g, d = sum(t["gain"] for t in climbing), sum(t["duration"] for t in climbing)
        p(f"  Climbing        {ft(g):>10}   in {hms(d)}, average {climb(g / d)}")
    if losing:
        g, d = sum(t["gain"] for t in losing), sum(t["duration"] for t in losing)
        p(f"  Losing          {ft(g):>10}   in {hms(d)}, average {climb(g / d)}")

    p()
    p(f"  {'':10}{'thermals':>9}{'time':>10}{'net':>12}{'average':>11}")
    for direction in ("left", "right", "mixed"):
        group = [t for t in thermals if t["direction"] == direction]
        if not group:
            continue
        g, d = sum(t["gain"] for t in group), sum(t["duration"] for t in group)
        p(f"  {direction.capitalize():10}{len(group):>9}{hms(d):>10}{ft(g):>12}{g / d * MS_TO_KT:>+8.1f} kt")

    p()
    p("Best climb")
    eligible = [t for t in thermals if t["duration"] >= args.best_min_time]
    if eligible:
        bt = max(eligible, key=rate)
        p(
            f"  Best thermal    {climb(rate(bt))}  #{bt['n']}, {clock(bt['t0'], tz)}-{clock(bt['t1'], tz)}, "
            f"{ft(bt['gain'])} in {hms(bt['duration'])}"
        )
    bw = best_window_climb(fixes, thermals, args.best_window)
    if bw:
        p(f"  Best {args.best_window:g} s       {climb(bw[0])}  {clock(bw[1], tz)}-{clock(bw[2], tz)}")

    p()
    p("Glides (between thermals)")
    if glides:
        dist = sum(g["distance"] for g in glides)
        dur = sum(g["duration"] for g in glides)
        net = sum(g["gain"] for g in glides)
        p(f"  Glides          {len(glides)}, {dist / 1000:.1f} km in {hms(dur)}")
        p(f"  Average speed   {dist / dur * MS_TO_KT:.1f} kt")
        p(f"  Net change      {ft(net)}")
        p(f"  Overall L/D     {ld(dist, net)}")
        p(f"  Average glide   {dist / len(glides) / 1000:.1f} km")
    else:
        p("  None (only one thermal).")
    for label, seg in (("Launch", launch), ("Final glide", final)):
        p(
            f"  {label:15} {hms(seg['duration'])}, {seg['distance'] / 1000:.1f} km, {ft(seg['gain'])}"
            + (f", L/D {ld(seg['distance'], seg['gain'])}" if label == "Final glide" else "")
        )

    p()
    p(
        f"Thermal: {args.circle_time:g} s or less per full turn; joined across gaps under {args.join_gap:g} s. "
        "Gains and losses are net (end minus start)."
    )

    if args.thermals:
        p()
        p(f"Thermals ({tz_label})")
        p(f"  {'#':>3} {'start':>8} {'end':>8} {'time':>8} {'dir':>6} {'turns':>6} {'start alt':>10} {'net':>10} {'average':>10}")
        for t in thermals:
            p(
                f"  {t['n']:>3} {clock(t['t0'], tz):>8} {clock(t['t1'], tz):>8} {hms(t['duration']):>8} "
                f"{t['direction']:>6} {t['turns']:>6.1f} {ft(t['alt0']):>10} {ft(t['gain']):>10} "
                f"{rate(t) * MS_TO_KT:>+7.1f} kt"
            )

    if args.glides:
        p()
        p(f"Glides ({tz_label})")
        p(f"  {'#':>3} {'start':>8} {'end':>8} {'time':>8} {'km':>6} {'speed':>8} {'net':>10} {'L/D':>5}")
        for g in glides:
            speed = g["distance"] / g["duration"] * MS_TO_KT if g["duration"] > 0 else 0
            glide_ld = f"{g['distance'] / -g['gain']:.0f}" if g["gain"] < 0 else "-"
            p(
                f"  {g['n']:>3} {clock(g['t0'], tz):>8} {clock(g['t1'], tz):>8} {hms(g['duration']):>8} "
                f"{g['distance'] / 1000:>6.1f} {speed:>5.0f} kt {ft(g['gain']):>10} {glide_ld:>5}"
            )


def positive_float(text):
    value = float(text)
    if value <= 0:
        raise argparse.ArgumentTypeError("must be greater than 0")
    return value


def main():
    parser = argparse.ArgumentParser(
        description="Summarise a glider flight from an IGC file with simple, published definitions.",
        epilog=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("igc_file", nargs="+", help="IGC file(s) to summarise")
    parser.add_argument("-t", "--thermals", action="store_true", help="list every thermal")
    parser.add_argument("-g", "--glides", action="store_true", help="list every glide")
    parser.add_argument("--gps", action="store_true", help="use GPS altitude instead of pressure altitude")
    parser.add_argument(
        "--circle-time", type=positive_float, default=60.0, metavar="SECONDS",
        help="longest time a full turn may take and still count as circling (default: 60)",
    )
    parser.add_argument(
        "--join-gap", type=positive_float, default=30.0, metavar="SECONDS",
        help="join circling stretches less than this far apart into one thermal (default: 30)",
    )
    parser.add_argument(
        "--best-window", type=positive_float, default=60.0, metavar="SECONDS",
        help="length of the 'best climb over N seconds' window (default: 60)",
    )
    parser.add_argument(
        "--best-min-time", type=positive_float, default=60.0, metavar="SECONDS",
        help="shortest thermal that can be the best thermal (default: 60)",
    )
    parser.add_argument("-v", "--version", action="version", version=f"%(prog)s {__version__}")
    args = parser.parse_args()

    failed = 0
    for k, path in enumerate(args.igc_file):
        if k:
            print("\n" + "=" * 78 + "\n")
        try:
            summarise(path, args)
        except (OSError, ValueError) as e:
            failed += 1
            print(f"{parser.prog}: error: {path}: {e.strerror if isinstance(e, OSError) and e.strerror else e}",
                  file=sys.stderr)
    if failed:
        sys.exit(1)


if __name__ == "__main__":
    main()
