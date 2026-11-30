# igc2csv.py
Python script to convert IGC files to CSV with Python. Output includes I-Record defined added fields 
for B-Records and J-Record defined added fields for K-Records. CSV versions of B-Records and K-Records 
output to different files. Timestamps convert to ISO Date-times (UTC)), and assume the availability 
of an HFDTEDATE: record in the IGC file.

## Indicated airspeed
If the I-record defines `TAS` (true airspeed) and `OAT` (outside air temperature), an `IAS_kt` column is added to
the B-Records CSV. It is worked out from air density: static pressure from the pressure altitude, temperature
from OAT, and IAS = TAS × √(density ÷ 1.225 kg/m³). Strictly this is equivalent airspeed, which at glider speeds is
the same as calibrated airspeed. It can't include your ASI's own position or instrument error. Rows with a zero
pressure altitude (usually no baro sensor) are left blank. Fields are scaled by width, as for wind: LXNav's
5-digit TAS is hundredths of a km/h, and its 4-digit OAT is tenths of a °C.

## Averaged wind
If the J-record defines wind direction (`WDI`) and wind speed (`WVE`, or `WSP` as current LXNav firmware
writes it), two columns are added to the K-Records CSV:

* `avg_wind_dir`: vector-averaged wind direction, degrees
* `avg_wind_kt`: vector-averaged wind speed, knots

The average covers a trailing window of time (20 seconds by default), not a fixed number of records, so
gaps in K-Record logging don't stretch the window. Change it with `-w`/`--wind-window`:

    python3 igc2csv.py -w 30 flight.igc

Field scaling comes from the field width in the J-record: 3 digits are whole degrees or km/h, and each
extra digit is a decimal place (LXNav's 5-digit speed is hundredths of a km/h). If the file has no
usable wind data, the script says so at the end of its run.

# igc_stats.py
Prints a flight summary (takeoff and landing, circling, thermals, best climb, glides) from an IGC file,
using simple definitions that are written down, so flights can be compared with each other and with other
pilots' files:

    python3 igc_stats.py flight.igc              # summary
    python3 igc_stats.py -t -g flight.igc        # plus a list of every thermal and glide
    python3 igc_stats.py a.igc b.igc c.igc       # several flights, one after another

* **Takeoff and landing**: from the logger's events (LXNav `LLXV::TKOFFLAND`, or `LLXVTAKEOFF`), otherwise
  from groundspeed (above 20 kt over 10 s).
* **Cross-country phase**: circling, thermals, best climb and glides cover only the time from first leaving
  5 km of the takeoff point to last re-entering it (`--home-radius`; `0` turns it off). Climbing out after launch,
  loitering and the circuit say little about performance. Takeoff, landing, flight time, max altitude and engine
  runs still cover the whole flight. The summary shows how long was spent near home at each end.
* **Altitude**: GPS altitude (`--pressure` for pressure altitude). Pressure altitude is referenced to 1013.25 hPa,
  so on a high- or low-QNH day it can be hundreds of feet from what the altimeter read, and QNH changes over a long
  flight; GPS altitude needs no setting. The summary shows the GPS datum from the file header. LXNav files say
  WGS84 ellipsoid, which differs from height above sea level by the local geoid height (at NZLE, GPS on the ground
  reads about 12 m, 40 ft, above the field elevation). Gains and losses are always
  *net*, the end altitude minus the start altitude of each thermal or glide. They never add up second-by-second
  changes, so a 1 s logging interval doesn't inflate the losses.
* **Release**: the logger's release event (LXNav `LLXV::SOARINGBEGIN`). Without one, the top of the launch climb: the
  first altitude peak followed by a 30 m drop. An engine run starting within 2 minutes of takeoff is a self-launch.
* **Gain of height**: as for FAI badges (Silver 1,000 m, Gold 3,000 m, Diamond 5,000 m), the largest climb from a low
  point to a *later* high point, after release and never across an engine run. It's not simply highest minus lowest,
  because the lowest point may come after the highest. Shown in metres and feet, from pressure altitude as badge
  claims use (GPS only if the file has no pressure altitude). A claim also needs the recorder's calibration
  correction, which isn't in the file.
* **Circling**: the track turns at least 360° in one direction within 60 s (`--circle-time`), trimmed so it
  holds no straight flight. Circling less than 30 s apart counts as one thermal (`--join-gap`). A thermal is
  *mixed* if it has at least one full turn each way, and *losing* if it ends lower than it started.
* **Engine runs**: if the I-record declares `ENL` (engine noise) or `MOP` (means of propulsion), the engine counts
  as running while either reads 500 or more out of 999 (`--engine-level`) for at least 30 s. Readings less than
  10 s apart are joined. Short bursts from a winch launch, cable release or landing roll don't count. A climb
  under power is never a thermal or the best climb. Without ENL or MOP the summary says engine runs can't be
  detected.
* **Glides**: from the end of one thermal or engine run to the start of the next, if at least 30 s long.
  Distance, speed and L/D are given two ways: along the straight line from start to end (progress made), and
  along the track flown (every fix-to-fix leg, wiggles included, which is what SeeYou appears to use). L/D is
  distance over the net height lost. The final glide is reported separately and left out of the glide averages.
* **Through the air and in lift**: if the file logs `TAS`, glides also show *L/D through the air*, which is
  TAS × time divided by the net height lost. Compare it with your polar: above it, the air along your glides
  was rising on average. If the file logs `VAT` (TE vario), glides also show *time in lift*, the share of glide
  time the TE vario read above zero, i.e. lift flown through without circling.
* **Final glide**: from the last thermal to re-entering the home circle (or to landing with `--home-radius 0`),
  reported on its own: start point and height, arrival height, distance, speed and L/D. If the file logs `TAS`,
  the summary also shows airspeed (median, 90th percentile and maximum). That shows whether the final glide was
  flown fast, and therefore started too close in. With pressure altitude it shows IAS too, worked out from TAS and
  air density, using `OAT` if logged and the standard atmosphere if not. Placard speeds such as Va are IAS. The
  IAS doesn't include your ASI's position or instrument error.
* **Best climb**: the best whole thermal (at least 60 s long) and the best 60 s of climb while circling.

Only the mandatory parts of the file are needed: the date header and the fixed fields of each B-record.
Engine detection needs `ENL` or `MOP`, airspeed and L/D through the air need `TAS`, and time in lift needs
`VAT`; without them those lines say "not available". Fixes flagged `V` (no valid GPS position) are skipped. A
file with no date, fewer than 10 valid fixes or no altitude gets a one-line error.

Results agree closely for fixes 1–4 s apart. At 10 s the track can't show turns reliably, and the script warns
about any file logged at more than 5 s.

# overlay_csv.py
Writes a CSV for video-overlay tools such as Telemetry Overlay, with the wind relative to the glider as well as
relative to north. It needs wind in the K-records (`WDI` and `WVE` or `WSP`; on LXNav LX90xx, the HAWK wind) and
must sit in the same folder as igc2csv.py:

    python3 overlay_csv.py flight.igc            # writes flight_overlay.csv

There is one row per wind K-record. Each row takes the glider's track and speed from the B-records at the same time,
interpolated between fixes up to 5 s apart, and gets the heading from the wind triangle: air velocity = ground
velocity − wind. Track and groundspeed come from the `TRT` and `GSP` extensions if the file has them, otherwise from
consecutive fixes, which agrees with `TRT` to about 1–2° at 1 s logging. Heading is the direction the air flows past
the glider: where the nose points in coordinated flight, but off by the slip angle when slipping. It's left blank
below 60 km/h airspeed.

| Column | Meaning |
|---|---|
| `wind_dir`, `wind_kt` | wind as logged (direction it blows *from*, true) |
| `avg_wind_dir`, `avg_wind_kt` | vector average over a trailing window (20 s, `-w`), as in igc2csv.py |
| `track`, `groundspeed_kt` | from the B-records |
| `heading` | from the wind triangle |
| `wind_rel_dir`, `avg_wind_rel_dir` | where the wind comes from, clockwise from the nose: 0 headwind, 90 from the right, 180 tailwind, 270 from the left. Add 180 for an arrow pointing the way the wind blows |
| `avg_headwind_kt`, `avg_crosswind_kt` | averaged wind split along and across the heading; headwind negative = tailwind, crosswind positive = from the right |
| `TAS_kt`, `TAS_calc_kt` | logged TAS, and the airspeed the wind triangle implies (a check: they should agree closely) |
| `IAS_kt` | if the file logs `TAS` and `OAT`, as in igc2csv.py |

# wind_average.py
Superseded by the averaged-wind columns in igc2csv.py and overlay_csv.py, which average over time rather than a
count of lines and read the field scaling from the J-record. Kept for reference.

In the case of LXNav LX90xx glide computers, as of March 2025, the K-Records contain HAWK instantaneous winds
if HAWK is activated. This was according to Uros at LXNav. The "wind_average.py" script in the "LXNav Specific"
directory takes these winds and calculates the vector average over a rolling window that defaults to 30
records (lines) in the K-Records CSV (as output by igc2csv.py). The K-Records from my LX9000 are mostly 
1 each second, but not always, so it's not based on time, just some number of previous lines in the input.

The Python was written in cooperation with ChatGPT.

# use with GoPro cockpit video and the Telemetry Overlay application
The GoPro camera I use to record cockpit video embeds GPS position and time data in the video files along 
with sensor data like accelerometer readings. I've been overlaying this stuff on cockpit videos with a
MacOS program called "Telemetry Overlay" to help with post-flight analysis. You would think syncronizing
the video with IGC data based on GPS time would just work, but I've found the IGC data are offset from the
video by 2 seconds, based on the LX9000 time-of-day info box I can see in the video recording.

Telemetry Overlay supports showing heading-like 360 data with rotating images or arrows, and I've been able
to build a stack of these that tracks quite well with the wind symbols I can see on the LX9000.

So, it's been helpful for me to be able to see something close to the info I could display on the LX9000 in
flight, while watching and listening retrospectively. Things I'm looking for include what are the LX wind
symbols saying when I think I'm following a convergence; or when the sun is on one side of a ridge but the 
wind is on the other, can the wind arrows help me choose the best place to fly? 

![Example of overlaid data on a video frame](./images/2025-03-09_Example.jpg)
**Example of a video frame with overlaid data from an IGC file**
