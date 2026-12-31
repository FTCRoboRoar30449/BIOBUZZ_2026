"""Seed CellShot trial sheets from the checked-in ShooterRed baseline tables.

These are commands to try, not measured hits. Run from the repository root.
"""
import csv
import math
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/ShooterRed.java"
CSV_DIR = ROOT / "TeamCode/src/main/assets/CSV"
SINGLE = CSV_DIR / "CELLSHOT_template.csv"
DUAL = CSV_DIR / "CELLSHOT_simultaneous_template.csv"
code = SOURCE.read_text()
map_code = (ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/robot/RedShotMap.java").read_text()
points_body = re.search(r"private static final double\[\]\[\] POINTS = \{(.*?)\};", map_code, re.S).group(1)
points = [[float(value.strip()) for value in row.split(",")]
          for row in re.findall(r"\{([^{}]+)\}", points_body)]
station_code = (ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/field/RedStations.java").read_text()
station_body = re.search(r"private static final int\[\]\[\] XY = \{(.*?)\};", station_code, re.S).group(1)
stations = [tuple(int(value.strip()) for value in row.split(","))
            for row in re.findall(r"\{([^{}]+)\}", station_body)]
station_number = {position: index for index, position in enumerate(stations, 1)}


def protect_results(path, fields):
    if not path.exists():
        return
    with path.open(newline="") as stream:
        reader = csv.DictReader(line for line in stream if not line.startswith("#"))
        if any(any((row.get(field) or "").strip() for field in fields) for row in reader):
            raise SystemExit(f"Refusing to overwrite recorded results in {path}")


protect_results(SINGLE, ("fired", "missed", "physical_confirmed", "grades"))
protect_results(DUAL, ("p_fired", "p_missed", "n_fired", "n_missed", "physical_confirmed"))


def array(name):
    body = re.search(r"private static final double\[\] " + name + r" = \{(.*?)\};", code, re.S).group(1)
    return [float(v.strip()) for v in body.split(",") if v.strip()]


hoods = [array("POLLEN_HOOD"), array("NECTAR_HOOD")]
speeds = [array("POLLEN_V"), array("NECTAR_V")]


def wrap(angle):
    return (angle + 180) % 360 - 180


def fade(outside, width):
    t = max(0, min(1, outside / width))
    return 1 - t * t * (3 - 2 * t)


def geometry(lane, x, y, heading):
    a = math.radians(heading)
    lat = (-1 if lane == 0 else 1) * 100 / 25.4
    axis_x = x + 105 / 25.4 * math.cos(a) - lat * math.sin(a)
    axis_y = y + 105 / 25.4 * math.sin(a) + lat * math.cos(a)
    dx, dy = 59.242 - axis_x, 56.223 - axis_y
    return math.hypot(dx, dy), wrap(heading - math.degrees(math.atan2(dy, dx)))


def shot(lane, x, y, heading):
    distance, turret = geometry(lane, x, y, heading)

    def setback(hood):
        low, high = ((5.323, 17.011) if lane == 0 else (6.208, 19.579))
        return (low + (hood - 55) * (high - low) / 25) / 25.4

    def index(distance):
        return max(0, min(31, math.floor(distance - 15 + .5)))

    rng = distance + setback(70)
    hood = hoods[lane][index(rng)]
    rng = distance + setback(hood)
    if not 17 <= rng <= 46:
        return None
    i = index(rng)
    hood = hoods[lane][i]
    if hood > 80:
        return None
    rpm = 60 * speeds[lane][i] / (math.pi * .072 * (.435 if lane == 0 else .432))
    blend = (fade(max(42 - x, x - 84), 6) * fade(max(19 - y, y - 29), 5)
             * fade(abs(wrap(heading - 90)) - 3, 12))
    if blend > 0:
        total = candidate_rpm = candidate_hood = residual = 0
        index_at = 2 if lane == 0 else 5
        for point in points:
            px, py = point[:2]
            d2 = (x - px) ** 2 + (y - py) ** 2
            weight = 1 / max(1e-12, d2)
            if d2 < 1e-12:
                total = candidate_rpm = candidate_hood = residual = 0
                weight = 1
            station_range, station_angle = geometry(lane, px, py, 90)
            dr = distance - station_range
            candidate_rpm += weight * (point[index_at] + 10 * dr)
            candidate_hood += weight * (point[index_at + 1] - .4 * dr)
            residual += weight * (point[index_at + 2] - station_angle)
            total += weight
            if d2 < 1e-12:
                break
        turret += blend * residual / total
        hood += blend * (candidate_hood / total - hood)
        rpm += blend * (candidate_rpm / total - rpm)
        if not (abs(turret) <= 105 and 55 <= hood <= 80 and 2500 <= rpm <= 3500):
            return None
    if abs(turret) > 105:
        return None
    return hood, rpm, turret


single_header = ["ball", "mode", "x", "y", "heading", "hood", "rpm", "turret",
                 "turret_meas", "fired", "missed", "ticks_s", "planned",
                 "volts_start", "volts_min", "actual_x", "actual_y", "actual_heading",
                 "physical_confirmed", "grades", "notes", "station", "planned_p", "planned_n"]


def verify_code_poses(header, trial_rows):
    x_at, y_at, heading_at, station_at = (header.index(name)
            for name in ("x", "y", "heading", "station"))
    for row in trial_rows:
        x, y, heading = (int(row[index]) for index in (x_at, y_at, heading_at))
        if (x, y) not in station_number:
            raise ValueError(f"Trial XY {(x, y)} is not a code station")
        if row[station_at] and (heading != 90 or int(row[station_at]) != station_number[x, y]):
            raise ValueError(f"Trial station {row[station_at]} differs from code pose")


rows = []
# Exact code stations provide lateral and distance coverage without a dense grid.
for station, (x, y) in enumerate(stations, 1):
    heading = 90
    for lane, ball in enumerate(("POLLEN", "NECTAR")):
        solution = shot(lane, x, y, heading)
        if solution is None:
            continue
        hood, rpm, turret = solution
        rows.append([ball, "MAGAZINE", str(x), str(y), str(heading),
                     f"{hood:.1f}", f"{rpm:.0f}", f"{turret:+.2f}", "", "", "", "",
                     "4" if lane == 0 else "3", "", "", "", "", "", "", "",
                     "Code station; planner estimate", str(station),
                     "4" if lane == 0 else "0", "3" if lane == 1 else "0"])

# Heading controls use code-station X/Y with whole-number headings.
# Their station field stays blank because RedStations names only the 90-degree pose.
for station in (1, 2):
    x, y = stations[station - 1]
    for heading in (0, 45, 135):
        for lane, ball in enumerate(("POLLEN", "NECTAR")):
            solution = shot(lane, x, y, heading)
            if solution is None:
                continue
            hood, rpm, turret = solution
            planned = 4 if lane == 0 else 3
            rows.append([ball, "MAGAZINE", str(x), str(y), str(heading),
                         f"{hood:.1f}", f"{rpm:.0f}", f"{turret:+.2f}", "", "", "", "",
                         str(planned), "", "", "", "", "", "", "",
                         "Code XY heading control; planner estimate", "",
                         str(planned) if lane == 0 else "0",
                         str(planned) if lane == 1 else "0"])

# Verify a one-ball lane at the first and held-out end station.
for station in (1, 14):
    x, y = stations[station - 1]
    for lane, ball in enumerate(("POLLEN", "NECTAR")):
        solution = shot(lane, x, y, 90)
        if solution is None:
            continue
        hood, rpm, turret = solution
        rows.append([ball, "SINGLE", str(x), str(y), "90",
                     f"{hood:.1f}", f"{rpm:.0f}", f"{turret:+.2f}", "", "", "", "",
                     "1", "", "", "", "", "", "", "",
                     "Code station single control; planner estimate", str(station),
                     "1" if lane == 0 else "0", "1" if lane == 1 else "0"])

# Every supported pure magazine count at Station 1; P4 and N3 already occur
# in the station sweep above.
for ball, count in (("POLLEN", 1), ("POLLEN", 2), ("POLLEN", 3),
                    ("NECTAR", 1), ("NECTAR", 2)):
    station = 1
    x, y = stations[station - 1]
    lane = 0 if ball == "POLLEN" else 1
    hood, rpm, turret = shot(lane, x, y, 90)
    rows.append([ball, "MAGAZINE", str(x), str(y), "90",
                 f"{hood:.1f}", f"{rpm:.0f}", f"{turret:+.2f}", "", "", "", "",
                 str(count), "", "", "", "", "", "", "",
                 "Pure load-size control; planner estimate", str(station),
                 str(count) if lane == 0 else "0", str(count) if lane == 1 else "0"])

# Six supported mixed compositions, paired lane rows per trial. The repeated
# 1P/1N at Station 14 is held out for location validation.
mixed = ((1, 1), (1, 2), (2, 1), (1, 3), (2, 2), (3, 1))
mixed_stations = (1, 2, 5, 9, 12, 14)
sequential_controls = list(zip(mixed, mixed_stations)) + [((1, 1), 14)]
for (pc, nc), station in sequential_controls:
    x, y = stations[station - 1]
    for lane, ball in enumerate(("POLLEN", "NECTAR")):
        solution = shot(lane, x, y, 90)
        if solution is None:
            continue
        hood, rpm, turret = solution
        rows.append([ball, "SEQUENTIAL", str(x), str(y), "90",
                     f"{hood:.1f}", f"{rpm:.0f}", f"{turret:+.2f}", "", "", "", "",
                     str(pc if lane == 0 else nc), "", "", "", "", "", "", "",
                     "Mixed composition control; planner estimate", str(station),
                     str(pc), str(nc)])

verify_code_poses(single_header, rows)
with SINGLE.open("w", newline="") as stream:
    stream.write("# Baseline estimates only; record actual launches, misses and measured pose after each trial.\n")
    stream.write("# Pollen capacity 4; Nectar capacity 3. Blank fired/missed means untested.\n")
    stream.write("# Set physical_confirmed=YES only after physically reconciling all launches and retained balls.\n")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(single_header)
    writer.writerows(rows)

dual_header = ["ball", "mode", "x", "y", "heading", "p_hood", "p_rpm", "n_hood",
               "n_rpm", "turret", "p_fired", "p_missed", "n_fired", "n_missed",
               "planned_p", "planned_n", "volts_start", "volts_min", "actual_x",
               "actual_y", "actual_heading", "physical_confirmed", "p_grades",
               "n_grades", "notes", "station"]
dual_rows = []
# One 1P/1N control at each station, plus heading controls at two positions.
dual_poses = [(station, x, y, 90) for station, (x, y) in enumerate(stations, 1)]
dual_poses += [(station, *stations[station - 1], heading)
               for station in (1, 2) for heading in (0, 45, 135)]
for station, x, y, heading in dual_poses:
    p, n = shot(0, x, y, heading), shot(1, x, y, heading)
    if p is None or n is None or abs(wrap(p[2] - n[2])) > 15:
        continue
    shared = p[2] + wrap(n[2] - p[2]) / 2
    if abs(shared) > 105:
        continue
    loads = mixed if heading == 90 and station == 1 else (
            ((1, 1), (2, 2)) if heading == 90 and station in (2, 9)
            else ((1, 1),))
    for pc, nc in loads:
        dual_rows.append(["BOTH", "SIMULTANEOUS", str(x), str(y), str(heading),
                          f"{p[0]:.1f}", f"{p[1]:.0f}", f"{n[0]:.1f}",
                          f"{n[1]:.0f}", f"{shared:+.2f}", "", "", "", "",
                          str(pc), str(nc), "", "", "", "", "",
                          "", "", "", "Shared aim estimate; verify both lanes physically",
                          str(station) if heading == 90 else ""])

verify_code_poses(dual_header, dual_rows)
with DUAL.open("w", newline="") as stream:
    stream.write("# Shared turret trial estimates: all mixed counts at Station 1, spatial/heading 1P+1N controls.\n")
    stream.write("# Only geometries with both baseline solutions and <=15 degree barrel aim gap are listed.\n")
    stream.write("# Set physical_confirmed=YES only after physically reconciling both lanes.\n")
    writer = csv.writer(stream, lineterminator="\n")
    writer.writerow(dual_header)
    writer.writerows(dual_rows)

print(f"Seeded {len(rows)} single-lane and {len(dual_rows)} simultaneous trial rows")
