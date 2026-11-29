#! /usr/bin/python3

import csv
import argparse
import math
import os
from collections import deque
from datetime import datetime, timedelta

__version__ = "1.4"

# A timestamp earlier than the previous record by more than this is treated as a
# UTC midnight crossing. Smaller backward steps (e.g. a K-record stamped a second
# before the preceding B-record, or a repeated fix) do not advance the date.
ROLLOVER_THRESHOLD = timedelta(hours=12)

DEFAULT_WIND_WINDOW = 20.0  # seconds

# J-record codes for wind. WDI and WVE are the IGC-standard codes; LXNav
# firmware since about 2025 writes the speed as WSP instead of WVE.
WIND_DIR_CODE = "WDI"
WIND_SPEED_CODES = ("WVE", "WSP")

KMH_PER_KT = 1.852

AVG_DIR_COL = "avg_wind_dir"
AVG_SPEED_COL = "avg_wind_kt"

# B-record extensions needed for indicated airspeed (pressure altitude is a
# mandatory B-record field).
IAS_CODES = ("TAS", "OAT")
IAS_COL = "IAS_kt"


def parse_lat_lon(lat_str, lat_dir, lon_str, lon_dir):
    """Convert IGC lat/lon format to decimal degrees."""
    lat_deg = int(lat_str[:2])
    lat_min = int(lat_str[2:4])
    lat_thousandths = int(lat_str[4:])
    lat = lat_deg + (lat_min + lat_thousandths / 1000.0) / 60.0
    if lat_dir == "S":
        lat = -lat

    lon_deg = int(lon_str[:3])
    lon_min = int(lon_str[3:5])
    lon_thousandths = int(lon_str[5:])
    lon = lon_deg + (lon_min + lon_thousandths / 1000.0) / 60.0
    if lon_dir == "W":
        lon = -lon

    return lat, lon


def parse_i_record(line):
    """
    Parse an I-record (B-record extension description).

    I-record format:
      I NN sssscccc ...
    where each extension is:
      start(2) end(2) code(3)
    start/end are 1-based, inclusive character positions in the B-record.
    We convert them to 0-based [start, end] inclusive indices.
    """
    num_extensions = int(line[1:3])
    extensions = {}
    for i in range(num_extensions):
        base = 3 + i * 7
        start_1 = int(line[base : base + 2])
        end_1 = int(line[base + 2 : base + 4])
        code = line[base + 4 : base + 7]
        # Convert to 0-based inclusive indices
        start_0 = start_1 - 1
        end_0 = end_1 - 1
        extensions[code] = (start_0, end_0)
    return extensions


def parse_j_record(line):
    """
    Parse a J-record (K-record extension description).

    Same format semantics as I-record.
    """
    num_extensions = int(line[1:3])
    extensions = {}
    for i in range(num_extensions):
        base = 3 + i * 7
        start_1 = int(line[base : base + 2])
        end_1 = int(line[base + 2 : base + 4])
        code = line[base + 4 : base + 7]
        start_0 = start_1 - 1
        end_0 = end_1 - 1
        extensions[code] = (start_0, end_0)
    return extensions


def parse_hfdte(line):
    """Extract flight date from HFDTE or HFDTEDATE record."""
    if line.startswith("HFDTEDATE:"):
        date_str = line.split(":")[1].strip()
    elif line.startswith("HFDTE"):
        date_str = line[5:11]
    else:
        return None

    dd, mm, yy = int(date_str[:2]), int(date_str[2:4]), int(date_str[4:6])
    year = 2000 + yy if yy < 80 else 1900 + yy
    return datetime(year, mm, dd).date()


def clean_extension_value(value: str):
    """Convert IGC field value to int/float if possible, else empty string."""
    value = value.strip()
    if not value or set(value) == {"-"}:
        return ""
    # Remove trailing filler dashes only
    while value.endswith("-") and set(value) != {"-"}:
        value = value[:-1]
    try:
        return int(value)
    except ValueError:
        pass
    try:
        return float(value)
    except ValueError:
        return value


def field_divisor(start, end):
    """
    Scale factor for a numeric IGC field from its width.

    The IGC base width for WDI (degrees) and WVE (km/h) is 3 digits; each extra
    digit is one decimal place. For example, LXNav writes wind speed as 5 digits,
    meaning hundredths of a km/h.
    """
    width = end - start + 1
    return 10 ** max(0, width - 3)


def find_wind_fields(extensions_k):
    """
    Return (dir_code, speed_code) when the K-records carry wind direction and
    speed, otherwise None.
    """
    if WIND_DIR_CODE not in extensions_k:
        return None
    for code in WIND_SPEED_CODES:
        if code in extensions_k:
            return WIND_DIR_CODE, code
    return None


def read_scaled(line, start, end, signed=False):
    """Read a numeric field and apply width scaling; None if blank/invalid.
    With signed=True a leading minus sign is allowed (e.g. OAT)."""
    if end >= len(line):
        return None
    raw = line[start : end + 1].strip()
    digits = raw[1:] if signed and raw.startswith("-") else raw
    if not digits.isdigit():
        return None
    return int(raw) / field_divisor(start, end)


def indicated_airspeed_kt(tas_kmh, pressure_alt_m, oat_c):
    """
    IAS in knots from true airspeed, pressure altitude and outside air temperature.

    Air density comes from static pressure (from pressure altitude, by the ISA
    definition) and OAT; IAS = TAS x sqrt(density / sea-level density). Strictly
    this is equivalent airspeed, the same as calibrated airspeed at glider speeds;
    it can't include the ASI's own position or instrument error.
    """
    pressure = 101325.0 * (1 - 2.25577e-5 * pressure_alt_m) ** 5.25588  # Pa
    density = pressure / (287.053 * (oat_c + 273.15))
    return tas_kmh * math.sqrt(density / 1.225) / KMH_PER_KT


class RollingWindAverage:
    """
    Trailing, time-based vector average of wind.

    Each reading becomes an (east, north) vector. Readings are kept while
    they are less than `window_s` seconds older than the newest one, so a
    20 s window at 1 Hz averages 20 readings. Gaps in logging are handled
    because the window is based on time, not on row count.
    """

    def __init__(self, window_s):
        self.window = timedelta(seconds=window_s)
        self.samples = deque()  # (datetime, u_east, v_north)
        self.sum_u = 0.0
        self.sum_v = 0.0

    def add(self, dt, direction_deg, speed):
        theta = math.radians(direction_deg)
        u = speed * math.sin(theta)
        v = speed * math.cos(theta)
        self.samples.append((dt, u, v))
        self.sum_u += u
        self.sum_v += v

    def average(self, now):
        """Return (direction_deg, speed) over the window ending at `now`, or None."""
        while self.samples and now - self.samples[0][0] >= self.window:
            _, u, v = self.samples.popleft()
            self.sum_u -= u
            self.sum_v -= v
        if not self.samples:
            # Reset the running sums so floating-point drift can't build up
            self.sum_u = self.sum_v = 0.0
            return None
        n = len(self.samples)
        u_avg = self.sum_u / n
        v_avg = self.sum_v / n
        speed = math.hypot(u_avg, v_avg)
        direction = math.degrees(math.atan2(u_avg, v_avg)) % 360.0
        return direction, speed


def igc2csv(igc_file, csv_file_b=None, csv_file_k=None, wind_window=DEFAULT_WIND_WINDOW):
    extensions_b = {}
    extensions_k = {}
    flight_date = None

    # Default output names if not provided
    if csv_file_b is None or csv_file_k is None:
        base, _ = os.path.splitext(igc_file)
        if csv_file_b is None:
            csv_file_b = base + ".csv"
        if csv_file_k is None:
            csv_file_k = base + "_k.csv"

    # First pass: read headers for I, J, and HFDTEDATE/HFDTE
    with open(igc_file, "r") as infile:
        for line in infile:
            line = line.rstrip("\r\n")
            if line.startswith("I"):
                extensions_b = parse_i_record(line)
            elif line.startswith("J"):
                extensions_k = parse_j_record(line)
            elif line.startswith("HFDTEDATE:"):
                # Prefer HFDTEDATE if present
                flight_date = parse_hfdte(line)
            elif line.startswith("HFDTE") and not flight_date:
                # Only use plain HFDTE if HFDTEDATE not already found
                flight_date = parse_hfdte(line)

    if not flight_date:
        raise ValueError("no flight date (HFDTE or HFDTEDATE header); the IGC spec requires one")

    # Second pass: parse B- and K-records
    b_count = 0
    k_count = 0

    with open(igc_file, "r") as infile, open(csv_file_b, "w", newline="") as outfile_b:
        # B-record CSV
        fieldnames_b = ["date", "Latitude", "Longitude", "GPS Altitude", "Pressure Altitude"] + list(
            extensions_b.keys()
        )
        ias_ok = all(code in extensions_b for code in IAS_CODES)
        ias_count = 0
        if ias_ok:
            fieldnames_b.append(IAS_COL)
        writer_b = csv.DictWriter(outfile_b, fieldnames=fieldnames_b, quoting=csv.QUOTE_MINIMAL)
        writer_b.writeheader()

        # K-record setup (only if J-records exist)
        writer_k = None
        outfile_k = None
        wind_fields = find_wind_fields(extensions_k)
        wind_avg = RollingWindAverage(wind_window) if wind_fields else None
        wind_count = 0
        if extensions_k:
            outfile_k = open(csv_file_k, "w", newline="")
            fieldnames_k = ["date"] + list(extensions_k.keys())
            if wind_fields:
                fieldnames_k += [AVG_DIR_COL, AVG_SPEED_COL]
            writer_k = csv.DictWriter(outfile_k, fieldnames=fieldnames_k, quoting=csv.QUOTE_MINIMAL)
            writer_k.writeheader()

        current_date = flight_date
        last_time = None

        for line in infile:
            line = line.rstrip("\r\n")
            if not line:
                continue

            if line.startswith("B"):
                if len(line) < 35:
                    continue

                time = line[1:7]
                lat_str = line[7:14]
                lat_dir = line[14]
                lon_str = line[15:23]
                lon_dir = line[23]
                # IGC B-record: ...V PPPPP GGGGG (pressure altitude first, then GNSS altitude)
                pres_alt_raw = line[25:30]
                gps_alt_raw = line[30:35]

                gps_alt = clean_extension_value(gps_alt_raw)
                pres_alt = clean_extension_value(pres_alt_raw)

                lat, lon = parse_lat_lon(lat_str, lat_dir, lon_str, lon_dir)

                # Build datetime from base date + HHMMSS
                hh, mm, ss = int(time[:2]), int(time[2:4]), int(time[4:6])
                dt = datetime.combine(current_date, datetime.min.time()).replace(hour=hh, minute=mm, second=ss)

                # Midnight rollover: only on a large backwards jump (see ROLLOVER_THRESHOLD)
                if last_time and (last_time - dt) > ROLLOVER_THRESHOLD:
                    current_date += timedelta(days=1)
                    dt += timedelta(days=1)

                last_time = dt
                iso_time = dt.strftime("%Y-%m-%dT%H:%M:%SZ")

                row = {
                    "date": iso_time,
                    "Latitude": round(lat, 6),
                    "Longitude": round(lon, 6),
                    "GPS Altitude": gps_alt,
                    "Pressure Altitude": pres_alt,
                }

                # B extensions
                for code, (start, end) in extensions_b.items():
                    # start/end are 0-based inclusive; slice uses end+1
                    raw_val = line[start : end + 1] if end < len(line) else ""
                    row[code] = clean_extension_value(raw_val)

                if ias_ok:
                    tas = read_scaled(line, *extensions_b["TAS"])
                    oat = read_scaled(line, *extensions_b["OAT"], signed=True)
                    # A zero pressure altitude usually means no baro sensor, so leave it blank.
                    if tas is not None and oat is not None and isinstance(pres_alt, int) and pres_alt != 0:
                        row[IAS_COL] = round(indicated_airspeed_kt(tas, pres_alt, oat), 1)
                        ias_count += 1
                    else:
                        row[IAS_COL] = ""

                writer_b.writerow(row)
                b_count += 1

            elif line.startswith("K") and writer_k:
                if len(line) < 7:
                    continue
                time = line[1:7]
                hh, mm, ss = int(time[:2]), int(time[2:4]), int(time[4:6])
                dt = datetime.combine(current_date, datetime.min.time()).replace(hour=hh, minute=mm, second=ss)

                if last_time and (last_time - dt) > ROLLOVER_THRESHOLD:
                    current_date += timedelta(days=1)
                    dt += timedelta(days=1)

                last_time = dt
                iso_time = dt.strftime("%Y-%m-%dT%H:%M:%SZ")

                row = {"date": iso_time}
                for code, (start, end) in extensions_k.items():
                    raw_val = line[start : end + 1] if end < len(line) else ""
                    row[code] = clean_extension_value(raw_val)

                if wind_avg:
                    dir_code, speed_code = wind_fields
                    direction = read_scaled(line, *extensions_k[dir_code])
                    speed_kmh = read_scaled(line, *extensions_k[speed_code])
                    if direction is not None and speed_kmh is not None and direction <= 360:
                        wind_avg.add(dt, direction, speed_kmh / KMH_PER_KT)
                        wind_count += 1
                    avg = wind_avg.average(dt)
                    if avg:
                        row[AVG_DIR_COL] = round(avg[0], 1)
                        row[AVG_SPEED_COL] = round(avg[1], 2)
                    else:
                        row[AVG_DIR_COL] = ""
                        row[AVG_SPEED_COL] = ""

                writer_k.writerow(row)
                k_count += 1

    # Close K-record file if opened
    if "outfile_k" in locals() and outfile_k:
        outfile_k.close()

    # Summary
    if k_count > 0:
        print(f"Conversion complete! {b_count} B-records → {csv_file_b}, {k_count} K-records → {csv_file_k}")
    else:
        print(f"Conversion complete! {b_count} B-records → {csv_file_b}, no K-records found.")

    # IAS summary
    if ias_count > 0:
        print(
            f"IAS: {ias_count} B-records → column {IAS_COL} (kt), from TAS, pressure altitude and OAT "
            "(equivalent airspeed; no ASI position or instrument error)."
        )
    elif ias_ok:
        print(f"No IAS: B-records define TAS and OAT but have no usable readings, so {IAS_COL} is empty.")
    else:
        missing = " and ".join(code for code in IAS_CODES if code not in extensions_b)
        print(f"No IAS column: needs TAS and OAT B-record extensions, and this file has no {missing}.")

    # Wind summary
    if wind_count > 0:
        print(
            f"Wind: {wind_count} readings ({wind_fields[0]}/{wind_fields[1]}) vector-averaged over a "
            f"trailing {wind_window:g} s window → columns {AVG_DIR_COL} (deg), {AVG_SPEED_COL} (kt)."
        )
    elif not extensions_k or k_count == 0:
        print("No wind data: the file has no K-records, so no averaged wind columns were written.")
    elif wind_fields:
        print(
            f"No suitable wind data: K-records define {wind_fields[0]}/{wind_fields[1]} but contain no "
            f"valid readings, so the {AVG_DIR_COL}/{AVG_SPEED_COL} columns are empty."
        )
    else:
        print(
            "No suitable wind data: K-records don't carry wind direction (WDI) and speed "
            f"({'/'.join(WIND_SPEED_CODES)}), so no averaged wind columns were written."
        )


def positive_float(value):
    try:
        f = float(value)
    except ValueError:
        raise argparse.ArgumentTypeError(f"{value!r} is not a number")
    if not f > 0 or math.isinf(f):
        raise argparse.ArgumentTypeError(f"window must be a positive number of seconds, got {value}")
    return f


def main():
    parser = argparse.ArgumentParser(
        description=(
            "Convert IGC flight recorder files into CSV.\n\n"
            "B-records (fixes) are always exported; K-records (supplementary sensor data) "
            "are exported if J/K records exist. Timestamps are converted to ISO 8601 UTC, "
            "with midnight rollover handled automatically. HFDTEDATE (preferred) or HFDTE "
            "is used to determine the flight date.\n\n"
            "If the B-records carry TAS and OAT, an IAS_kt column is added (from TAS, "
            "pressure altitude and OAT). If the K-records carry wind, vector-averaged "
            "wind columns are added."
        ),
        epilog=(
            "Examples:\n"
            "  igc2csv flight.igc\n"
            "      Convert flight.igc to flight.csv and flight_k.csv (if K-records exist).\n\n"
            "  igc2csv flight.igc fixes.csv sensors.csv\n"
            "      Write B-records to fixes.csv and K-records to sensors.csv."
        ),
        formatter_class=argparse.RawTextHelpFormatter,
    )

    parser.add_argument("igc_file", help="Input IGC file")
    parser.add_argument("csv_file_b", nargs="?", help="Output CSV for B-records (default: <input>.csv)")
    parser.add_argument(
        "csv_file_k",
        nargs="?",
        help="Output CSV for K-records (default: <input>_k.csv, skipped if no J/K records)",
    )

    parser.add_argument(
        "-w",
        "--wind-window",
        type=positive_float,
        default=DEFAULT_WIND_WINDOW,
        metavar="SECONDS",
        help=(
            f"Length of the trailing window for the vector-averaged wind columns, in seconds "
            f"(default: {DEFAULT_WIND_WINDOW:g}). Used only when the K-records carry "
            f"WDI plus {' or '.join(WIND_SPEED_CODES)}."
        ),
    )

    parser.add_argument(
        "-v",
        "--version",
        action="version",
        version=f"%(prog)s {__version__}",
    )

    args = parser.parse_args()
    try:
        igc2csv(args.igc_file, args.csv_file_b, args.csv_file_k, wind_window=args.wind_window)
    except (OSError, ValueError) as e:
        detail = e.strerror if isinstance(e, OSError) and e.strerror else e
        parser.exit(1, f"{parser.prog}: error: {args.igc_file}: {detail}\n")


if __name__ == "__main__":
    main()
