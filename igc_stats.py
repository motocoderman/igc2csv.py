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

Cross-country phase
  Flying near home (climbing out after launch, waiting to land, the circuit)
  says little about performance, so the circling, thermal, best-climb and glide
  stats cover only the time from first leaving --home-radius (default 5 km) of
  the takeoff point to last re-entering it; thermals and glides are cut at that
  line. Takeoff, landing, flight time, max altitude and engine runs cover the
  whole flight. A flight that never leaves the circle uses the whole flight;
  --home-radius 0 turns this off.

Altitude
  Only the date header and the fixed B-record fields are used; fixes flagged V
  (no valid GPS position) are skipped.
  GPS altitude, unless the file has none (or you pass --pressure). Pressure
  altitude is referenced to 1013.25 hPa, so on a day with a high or low QNH it can
  be hundreds of feet from what the altimeter showed, and QNH changes during a
  long flight; GPS altitude needs no setting. All gains and losses are NET: end
  altitude minus start altitude of a thermal or glide. They never add up
  fix-to-fix changes, so altimeter noise and logging interval don't inflate
  them.

Gain of height
  As for FAI badges (Silver 1,000 m, Gold 3,000 m, Diamond 5,000 m): the largest
  climb from a low point to a later high point, after release (the logger's
  release event, or takeoff if there is none) and never across an engine run. It
  uses pressure altitude, as badge claims do, and GPS only if the file has no
  pressure altitude. Without a release event, release is taken as the top of
  the launch climb: the first altitude peak followed by a 30 m drop. (If an
  engine run starts within 2 minutes of takeoff, it is the launch.) A claim also needs the recorder's calibration correction,
  which the file doesn't hold.

Circling
  A fix is circling when it lies inside a stretch of at most 60 s in which the
  track turns through 360 degrees or more in one direction (--circle-time),
  trimmed at both ends so it holds no straight flight. Circling stretches less
  than 30 s apart are joined into one thermal (--join-gap). A thermal is "mixed" if it includes at least one full turn each
  way; otherwise it is left or right. A thermal with a net altitude loss counts
  as "losing" (circling in sink).

Engine runs
  Needs an ENL (engine noise) or MOP (means of propulsion) B-record extension,
  declared in the I-record; without one the summary says engine runs can't be
  detected. The engine is running while ENL or MOP is at least 500 (of 999,
  --engine-level). Readings closer than 10 s are joined, and a run must last at
  least 30 s, so short noise (winch launch, cable release, landing roll) doesn't
  count. Engine-run fixes are never circling, so a climb under power is not a
  thermal and can't be the best climb.

Glides
  The stretches between one thermal or engine run and the next, if at least
  --join-gap long (plus the stretch from leaving the home circle to the first
  thermal). Glide distance is given two ways: the straight line from the start
  of a glide to its end (progress made), and the length of the track flown
  (every fix-to-fix leg, wiggles included; this is what SeeYou appears to
  use). L/D is each distance divided by the net altitude lost.

Through the air and in lift
  If the file has a TAS extension, glides also show L/D through the air: TAS
  x time divided by the net height lost. Above the polar's best L/D, the air
  along the glides was rising on average. If it has VAT (TE vario), they show
  the share of glide time the TE vario read above zero: time spent flying
  through lift without circling.

Final glide
  From the last thermal or engine run to re-entering the home circle (or to
  landing, with --home-radius 0), reported on its own and left out of the glide
  averages. If the file has a TAS extension, the airspeed flown is shown too:
  a fast final glide costs height to drag that starting it farther out, at a
  lower speed, would save. With pressure altitude, IAS is shown as well, from
  TAS and air density (pressure from pressure altitude, temperature from OAT if
  logged, otherwise the standard atmosphere). Placard speeds such as Va are IAS.
  It can't include the ASI's own position or instrument error. With --home-radius 0 the launch (takeoff to the
  first thermal) is also reported on its own.

Best climb
  The thermal with the highest average climb (at least --best-min-time long), and
  the best climb over any --best-window seconds while circling.
"""

import argparse
import math
import statistics
import sys
from datetime import datetime, timedelta

__version__ = "1.6"

RELEASE_DROP_M = 30.0  # no release event: release is the first peak followed by this drop
SELF_LAUNCH_S = 120.0  # an engine run starting this soon after takeoff is the launch

M_TO_FT = 3.28084
MS_TO_KT = 1.0 / 0.514444
MS_TO_FPM = M_TO_FT * 60.0
EARTH_RADIUS_M = 6371000.0

TAKEOFF_SPEED_KT = 20.0
TAKEOFF_WINDOW_S = 10.0
ROLLOVER_THRESHOLD_S = 12 * 3600
COARSE_INTERVAL_S = 5.0

ENGINE_CODES = ("ENL", "MOP")
ENGINE_JOIN_S = 10.0
ENGINE_MIN_S = 30.0


# ---------------------------------------------------------------- parsing


class Fix:
    __slots__ = ("t", "lat", "lon", "alt", "engine", "tas", "te", "palt", "oat")

    def __init__(self, t, lat, lon, alt, engine=None, tas=None, te=None, palt=None, oat=None):
        self.t = t  # seconds since 00:00 UTC on the flight date
        self.lat = lat
        self.lon = lon
        self.alt = alt  # metres
        self.engine = engine  # highest ENL/MOP reading (0-999), or None
        self.tas = tas  # true airspeed in km/h, or None
        self.te = te  # total-energy vario reading (only its sign is used), or None
        self.palt = palt  # pressure altitude in metres, or None if the file has none
        self.oat = oat  # outside air temperature in deg C, or None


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


def read_igc(path, use_pressure=False):
    info = {"date": None, "pilot": "", "glider": "", "registration": "", "logger": "", "tz_hours": None,
            "gps_datum": ""}
    raw = []  # (t, lat, lon, pressure_alt, gps_alt, engine_level)
    info["invalid_fixes"] = 0
    info["engine_codes"] = []
    engine_fields = []  # (start, end) slices of ENL/MOP in the B-record
    tas_field = None  # (start, end, divisor) of TAS in the B-record
    vat_field = None  # (start, end) of VAT (total-energy vario) in the B-record
    oat_field = None  # (start, end, divisor) of OAT in the B-record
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
            elif line.startswith("HFALG"):
                info["gps_datum"] = header_value(line)
            elif line.startswith("HFGID"):
                info["registration"] = header_value(line)
            elif line.startswith("HFFTY"):
                info["logger"] = header_value(line)
            elif line.startswith("I") and len(line) >= 3 and line[1:3].isdigit():
                for k in range(int(line[1:3])):
                    entry = line[3 + 7 * k : 10 + 7 * k]
                    if len(entry) != 7 or not entry[:4].isdigit():
                        continue
                    start, end = int(entry[:2]) - 1, int(entry[2:4])
                    if entry[4:] in ENGINE_CODES:
                        engine_fields.append((start, end))
                        info["engine_codes"].append(entry[4:])
                    elif entry[4:] == "OAT":
                        # IGC base width is 3 characters (deg C); each extra digit is a decimal place.
                        oat_field = (start, end, 10 ** max(0, end - start - 3))
                    elif entry[4:] == "VAT":
                        vat_field = (start, end)
                    elif entry[4:] == "TAS":
                        # IGC base width is 3 digits (km/h); each extra digit is a decimal place.
                        tas_field = (start, end, 10 ** max(0, end - start - 3))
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
                levels = [line[a:b] for a, b in engine_fields]
                levels = [int(v) for v in levels if v.isdigit()]
                tas = None
                if tas_field and line[tas_field[0] : tas_field[1]].isdigit():
                    tas = int(line[tas_field[0] : tas_field[1]]) / tas_field[2]
                te = None
                if vat_field:
                    try:
                        te = int(line[vat_field[0] : vat_field[1]])
                    except ValueError:
                        pass
                oat = None
                if oat_field:
                    try:
                        oat = int(line[oat_field[0] : oat_field[1]]) / oat_field[2]
                    except ValueError:
                        pass
                raw.append((t, lat, lon, p_alt, g_alt, max(levels) if levels else None, tas, te, oat))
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
    if use_pressure and not has_pressure:
        raise ValueError("--pressure given, but pressure altitude is zero in every fix")
    if has_gps and not use_pressure:
        datum = f" ({info['gps_datum']} in the file header)" if info["gps_datum"] else ""
        info["altitude_source"] = f"GPS{datum}"
        fixes = [Fix(t, la, lo, g, e, v, te, p if has_pressure else None, o) for t, la, lo, p, g, e, v, te, o in raw]
    else:
        info["altitude_source"] = "pressure (1013.25 hPa)" + ("" if use_pressure else "; the file has no GPS altitude")
        fixes = [Fix(t, la, lo, p, e, v, te, p, o) for t, la, lo, p, g, e, v, te, o in raw]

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


def estimate_release(fixes):
    """Index of the top of the launch climb: the first altitude peak that is
    followed by a drop of RELEASE_DROP_M. If the glider climbs on in lift
    straight off tow, this lands later than the real release, which can only
    make the gain of height smaller, never count the launch."""
    alt = (lambda f: f.palt) if any(f.palt for f in fixes) else (lambda f: f.alt)
    peak = 0
    for i, f in enumerate(fixes):
        if alt(f) > alt(fixes[peak]):
            peak = i
        elif alt(fixes[peak]) - alt(f) >= RELEASE_DROP_M:
            return peak
    return None


def gain_of_height(fixes, start, engine_runs):
    """Largest climb from a low point to a later high point, from fix `start` on,
    never across an engine run. Uses pressure altitude when the file has it.
    Returns (gain_m, low_index, high_index, used_pressure) or None."""
    use_palt = any(f.palt for f in fixes)
    alt = (lambda f: f.palt) if use_palt else (lambda f: f.alt)
    # Engine-free stretches after `start`
    stretches, s = [], start
    for es, ee in sorted(engine_runs):
        if ee < s:
            continue
        if es > s:
            stretches.append((s, es))
        s = max(s, ee + 1)
    stretches.append((s, len(fixes)))
    best = None
    for a, b in stretches:
        lo = a
        for j in range(a, b):
            if alt(fixes[j]) < alt(fixes[lo]):
                lo = j
            g = alt(fixes[j]) - alt(fixes[lo])
            if g > 0 and (best is None or g > best[0]):
                best = (g, lo, j, use_palt)
    return best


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


# ---------------------------------------------------------------- engine


def find_engine_runs(fixes, level):
    """Engine runs as (start, end) fix indices: ENL/MOP >= level, joined across
    gaps under ENGINE_JOIN_S, kept if at least ENGINE_MIN_S long."""
    runs = []
    for i, f in enumerate(fixes):
        if f.engine is None or f.engine < level:
            continue
        if runs and f.t - fixes[runs[-1][1]].t <= ENGINE_JOIN_S:
            runs[-1][1] = i
        else:
            runs.append([i, i])
    return [(s, e) for s, e in runs if fixes[e].t - fixes[s].t >= ENGINE_MIN_S]


# ---------------------------------------------------------------- circling


def find_thermals(fixes, circle_time, join_gap, engine_runs=(), window=None):
    """Return thermals as dicts, using cumulative (unwrapped) track heading.
    Only fixes inside window (first, last index) can be circling."""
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
    for s, e in engine_runs:  # a climb under power is not a thermal
        for i in range(s, e + 1):
            circling[i] = False
    if window:
        for i in range(n):
            if i < window[0] or i > window[1]:
                circling[i] = False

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


def indicated_airspeed(f):
    """IAS in km/h from TAS, pressure altitude and OAT (standard-atmosphere
    temperature if no OAT), or None. Strictly this is equivalent airspeed, the
    same as calibrated airspeed at glider speeds; it can't include the ASI's own
    position or instrument error."""
    if f.tas is None or f.palt is None:
        return None
    pressure = 101325.0 * (1 - 2.25577e-5 * f.palt) ** 5.25588  # Pa, from the ISA definition
    kelvin = f.oat + 273.15 if f.oat is not None else 288.15 - 0.0065 * f.palt
    density = pressure / (287.053 * kelvin)
    return f.tas * math.sqrt(density / 1.225)


def air_distance(fixes, segs):
    """Distance flown through the air (TAS x time) over segments, or None without TAS."""
    total, seen = 0.0, False
    for seg in segs:
        for a, b in zip(fixes[seg["start"] : seg["end"]], fixes[seg["start"] + 1 : seg["end"] + 1]):
            if a.tas is not None:
                total += a.tas / 3.6 * (b.t - a.t)
                seen = True
    return total if seen else None


def time_in_lift(fixes, segs):
    """Fraction of time the TE vario reads above zero over segments, or None without VAT."""
    up = total = 0.0
    for seg in segs:
        for a, b in zip(fixes[seg["start"] : seg["end"]], fixes[seg["start"] + 1 : seg["end"] + 1]):
            if a.te is not None:
                total += b.t - a.t
                if a.te > 0:
                    up += b.t - a.t
    return up / total if total else None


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


def air_lines(p, fixes, segs, net):
    """Print L/D through the air (needs TAS) and time in lift (needs VAT)."""
    air = air_distance(fixes, segs)
    if air is None:
        p("  L/D thru air    not available: the file has no TAS extension")
    else:
        p(f"  L/D thru air    {ld(air, net)}  ({air / 1000:.1f} km flown through the air; compare with the polar)")
    lift = time_in_lift(fixes, segs)
    if lift is None:
        p("  Time in lift    not available: the file has no VAT (TE vario) extension")
    else:
        p(f"  Time in lift    {100 * lift:.0f}% of the time the TE vario read above zero")


def summarise(path, args):
    info, all_fixes, events = read_igc(path, use_pressure=args.pressure)
    i_off, i_land, off_src, land_src = find_flight(all_fixes, events)
    fixes = all_fixes[i_off : i_land + 1]
    tz = info["tz_hours"] or 0.0
    tz_label = f"UTC{tz:+g}" if info["tz_hours"] is not None else "UTC"

    intervals = [b.t - a.t for a, b in zip(fixes, fixes[1:]) if b.t > a.t]
    interval = statistics.median(intervals) if intervals else 0

    engine_runs = find_engine_runs(fixes, args.engine_level) if info["engine_codes"] else []
    engines = [make_segment(fixes, s, e) for s, e in engine_runs]

    # Cross-country phase: from first leaving --home-radius of the takeoff point to
    # last re-entering it. Soaring stats cover only this phase.
    last = len(fixes) - 1
    radius_m = args.home_radius * 1000.0
    home_note = None
    p0, p1 = 0, last
    if radius_m > 0:
        away = [i for i, f in enumerate(fixes) if distance_m(fixes[0], f) > radius_m]
        if away:
            p0, p1 = away[0], away[-1]
        else:
            home_note = f"never more than {args.home_radius:g} km from takeoff, so the whole flight is used"
    phased = radius_m > 0 and home_note is None
    phase_time = fixes[p1].t - fixes[p0].t

    thermals = find_thermals(fixes, args.circle_time, args.join_gap, engine_runs, window=(p0, p1))
    for k, th in enumerate(thermals, 1):
        th["n"] = k

    # Engine runs, cut to the phase, also end glides.
    phase_engines = [make_segment(fixes, max(s, p0), min(e, p1)) for s, e in engine_runs if e > p0 and s < p1]

    # Glides run between consecutive thermals or engine runs. A gap shorter than
    # --join-gap (e.g. engine stops, then circling starts) is not a glide. With a
    # home radius, the stretch from leaving it to the first thermal is a glide too.
    breaks = sorted(thermals + phase_engines, key=lambda seg: seg["start"])
    starts = ([{"end": p0}] if phased else []) + breaks
    glides = [
        make_segment(fixes, a["end"], b["start"])
        for a, b in zip(starts, starts[1:])
        if fixes[b["start"]].t - fixes[a["end"]].t >= args.join_gap
    ]
    for k, g in enumerate(glides, 1):
        g["n"] = k

    # Track length: the sum of fix-to-fix legs (the path flown, wiggles included).
    along = [0.0]
    for a, b in zip(fixes, fixes[1:]):
        along.append(along[-1] + distance_m(a, b))
    for g in glides:
        g["track"] = along[g["end"]] - along[g["start"]]

    launch = None if phased or not breaks else make_segment(fixes, 0, breaks[0]["start"])
    final = None
    if breaks and p1 - breaks[-1]["end"] > 0:
        final = make_segment(fixes, breaks[-1]["end"], p1)
        final["track"] = along[final["end"]] - along[final["start"]]

    flight_time = fixes[-1].t - fixes[0].t
    max_fix = max(fixes, key=lambda f: f.alt)
    p = print

    p(f"Flight summary: {path}")
    if info["tz_hours"] is not None:
        local_date = info["date"] + timedelta(seconds=fixes[0].t + tz * 3600)
        p(f"  Date            {local_date:%Y-%m-%d} ({tz_label})")
    else:
        p(f"  Date            {info['date']:%Y-%m-%d} (UTC)")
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
    ri, rel_src = None, ""
    if rel is not None and fixes[0].t <= rel <= fixes[-1].t:
        ri, rel_src = index_at(fixes, rel), "logger event"
    elif not (engine_runs and fixes[engine_runs[0][0]].t - fixes[0].t <= SELF_LAUNCH_S):
        ri = estimate_release(fixes)
        rel_src = "estimated: top of the launch climb"
    if ri is not None:
        rel_t = rel if rel_src == "logger event" else fixes[ri].t
        p(f"  Release         {clock(rel_t, tz)} at {ft(fixes[ri].alt)}  ({rel_src})")
    gain = gain_of_height(fixes, ri or 0, engine_runs)
    if gain:
        g, lo, hi, use_palt = gain
        alt = (lambda f: f.palt) if use_palt else (lambda f: f.alt)
        p(f"  Gain of height  {g:,.0f} m ({ft(g)}): low {ft(alt(fixes[lo]))} at {clock(fixes[lo].t, tz)}, "
          f"high {ft(alt(fixes[hi]))} at {clock(fixes[hi].t, tz)}")
        src = "pressure altitude" if use_palt else "GPS altitude (no pressure altitude in the file)"
        after = "release" if ri is not None else "the engine stopped"
        p(f"                  {src}, after {after}; a badge claim also needs the recorder's calibration")

    p()
    if phased:
        r = f"{args.home_radius:g} km"
        p(f"Cross-country   {clock(fixes[p0].t, tz)}-{clock(fixes[p1].t, tz)}, {hms(phase_time)}  "
          f"(beyond {r} of takeoff; the stats below cover only this)")
        p(f"  Before          {hms(fixes[p0].t - fixes[0].t)} within {r}, left at {ft(fixes[p0].alt)}")
        p(f"  After           {hms(fixes[-1].t - fixes[p1].t)} within {r}, arrived at {ft(fixes[p1].alt)}")
    elif home_note:
        p(f"Cross-country   none: {home_note}")
    else:
        p("Cross-country   not used (--home-radius 0): the stats below cover the whole flight")

    p()
    codes = "/".join(info["engine_codes"])
    if not info["engine_codes"]:
        p("Engine runs     can't be detected: the file has no ENL or MOP extension")
    elif not engines:
        p(f"Engine runs     none ({codes} never at {args.engine_level:g}+ for {ENGINE_MIN_S:g} s)")
    else:
        total = sum(e["duration"] for e in engines)
        p(f"Engine runs     {len(engines)}, {hms(total)} in all, {ft(sum(e['gain'] for e in engines))} net  "
          f"({codes} at {args.engine_level:g}+)")
        for e in engines:
            p(f"  {clock(e['t0'], tz)}-{clock(e['t1'], tz)}  {hms(e['duration'])}  "
              f"{ft(e['alt0'])} -> {ft(e['alt1'])}  ({ft(e['gain'])})")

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
    p(f"  Time circling   {hms(circ_time)}  ({100 * circ_time / phase_time:.1f}% of {'cross-country' if phased else 'flight'})")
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
    p("Glides (between thermals and engine runs)")
    if glides:
        dist = sum(g["distance"] for g in glides)
        dur = sum(g["duration"] for g in glides)
        net = sum(g["gain"] for g in glides)
        track = sum(g["track"] for g in glides)
        p(f"  Glides          {len(glides)} in {hms(dur)}, net {ft(net)}")
        p(f"  {'':16}{'straight line':>15}{'along track':>14}")
        p(f"  {'Distance':16}{dist / 1000:>12.1f} km{track / 1000:>11.1f} km")
        p(f"  {'Average speed':16}{dist / dur * MS_TO_KT:>12.1f} kt{track / dur * MS_TO_KT:>11.1f} kt")
        p(f"  {'Overall L/D':16}{ld(dist, net):>15}{ld(track, net):>14}")
        p(f"  {'Average glide':16}{dist / len(glides) / 1000:>12.1f} km{track / len(glides) / 1000:>11.1f} km")
        air_lines(p, fixes, glides, net)
    else:
        p("  None.")
    if launch:
        p(f"  Launch          {hms(launch['duration'])}, {launch['distance'] / 1000:.1f} km, {ft(launch['gain'])}"
          "  (takeoff to first thermal; not in the averages)")

    p()
    end_label = f"{args.home_radius:g} km from takeoff" if phased else "landing"
    if final:
        p(f"Final glide     last thermal to {end_label}; not in the glide averages")
        p(f"  From            {clock(final['t0'], tz)} at {ft(final['alt0'])}, "
          f"{distance_m(fixes[0], fixes[final['start']]) / 1000:.1f} km from takeoff")
        p(f"  To              {clock(final['t1'], tz)} at {ft(final['alt1'])}")
        p(f"  Time            {hms(final['duration'])}, net {ft(final['gain'])}")
        d = final["duration"] or 1
        p(f"  {'':16}{'straight line':>15}{'along track':>14}")
        p(f"  {'Distance':16}{final['distance'] / 1000:>12.1f} km{final['track'] / 1000:>11.1f} km")
        p(f"  {'Ground speed':16}{final['distance'] / d * MS_TO_KT:>12.1f} kt{final['track'] / d * MS_TO_KT:>11.1f} kt")
        p(f"  {'L/D':16}{ld(final['distance'], final['gain']):>15}{ld(final['track'], final['gain']):>14}")
        air_lines(p, fixes, [final], final["gain"])
        span = fixes[final["start"] : final["end"] + 1]

        def speeds(label, pairs):
            kt = sorted(v / 1.852 for v, f in pairs)
            fast = max(pairs, key=lambda vf: vf[0])[1]
            p(f"  Airspeed ({label})  median {statistics.median(kt):.0f} kt, "
              f"90% of the time below {kt[int(0.9 * (len(kt) - 1))]:.0f} kt, "
              f"max {kt[-1]:.0f} kt at {clock(fast.t, tz)}, {ft(fast.alt)}")

        tas = [(f.tas, f) for f in span if f.tas is not None]
        if tas:
            speeds("TAS", tas)
            ias = [(indicated_airspeed(f), f) for f in span]
            ias = [(v, f) for v, f in ias if v is not None]
            if ias:
                speeds("IAS", ias)
                p("                  IAS from TAS, pressure altitude and "
                  + ("logged OAT" if any(f.oat is not None for v, f in ias) else "standard-atmosphere temperature (no OAT)")
                  + "; compare with placard speeds")
            else:
                p("  Airspeed (IAS)  not available: the file has no pressure altitude")
        else:
            p("  Airspeed (TAS)  not available: the file has no TAS extension")
    else:
        p(f"Final glide     none (no thermal before {end_label})")

    p()
    p(
        f"Thermal: {args.circle_time:g} s or less per full turn; joined across gaps under {args.join_gap:g} s. "
        "Gains and losses are net (end minus start)."
    )
    p(
        "Straight line: start to end of each glide (progress). Along track: the path flown, "
        "wiggles included (as SeeYou appears to use)."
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
        p(f"  {'':41}{'--- straight line ---':>22}  {'---- along track ----':>21}")
        p(f"  {'#':>3} {'start':>8} {'end':>8} {'time':>8} {'net':>10} {'km':>6} {'speed':>8} {'L/D':>5}  "
          f"{'km':>6} {'speed':>8} {'L/D':>5}")
        for g in glides:
            d = g["duration"] or 1
            l1 = f"{g['distance'] / -g['gain']:.0f}" if g["gain"] < 0 else "-"
            l2 = f"{g['track'] / -g['gain']:.0f}" if g["gain"] < 0 else "-"
            p(
                f"  {g['n']:>3} {clock(g['t0'], tz):>8} {clock(g['t1'], tz):>8} {hms(g['duration']):>8} "
                f"{ft(g['gain']):>10} {g['distance'] / 1000:>6.1f} {g['distance'] / d * MS_TO_KT:>5.0f} kt {l1:>5}  "
                f"{g['track'] / 1000:>6.1f} {g['track'] / d * MS_TO_KT:>5.0f} kt {l2:>5}"
            )


def non_negative_float(text):
    value = float(text)
    if value < 0 or math.isinf(value):
        raise argparse.ArgumentTypeError("must be 0 or more")
    return value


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
    parser.add_argument("--pressure", action="store_true", help="use pressure altitude instead of GPS altitude")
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
    parser.add_argument(
        "--home-radius", type=non_negative_float, default=5.0, metavar="KM",
        help="leave out flying within this distance of takeoff at the start and end (default: 5; 0 = off)",
    )
    parser.add_argument(
        "--engine-level", type=positive_float, default=500.0, metavar="LEVEL",
        help="ENL/MOP reading (0-999) at or above which the engine counts as running (default: 500)",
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
