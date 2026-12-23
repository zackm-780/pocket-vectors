#!/usr/bin/env python3
"""FAA obstacles (towers, buildings, wind turbines) for the nav pack (WP W9a; DATA.md 5.12).

Reads the FAA Daily Digital Obstacle File (DOF, public domain): one CSV of about 100 MB inside
DAILY_DOF_CSV.ZIP, streamed line by line. It keeps what stands inside the pack's box (--bbox) and
is at least 150 ft high (BLDG and BLDG-TWR: 100 ft), and writes obstacles.csv into --nav-dir:

    lat_deg,lon_deg,agl_ft,amsl_ft,kind,lighting,quantity

Dismantled and removed records, cranes, balloons, fences, landfills and catenary spans are
dropped. It also sets `faa_obstacles = <date of the data>` in nav.ini. Standard library only.

Examples:
    faa_obstacles.py --nav-dir ../../data/nav --bbox=-124.8,37.0,-120.8,48.2   # download a region
    faa_obstacles.py --nav-dir ../../data/nav --bbox=-124.8,37.0,-120.8,48.2 --offline  # cache only
    faa_obstacles.py --nav-dir ../../data/nav --bbox=-123,45,-122,46 --file DAILY_DOF_CSV.ZIP
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import http.client
import io
import math
import re
import sys
import zipfile
import zlib
from collections import Counter
from pathlib import Path
from typing import Iterable

import build_navdb as bn
from osm_taxiways import parse_bbox

DOF_NAME = "DAILY_DOF_CSV.ZIP"
DOF_URL = "https://aeronav.faa.gov/Obst_Data/DAILY_DOF_CSV.ZIP"
DOF_MAX_AGE_DAYS = 1
COLS = ["lat_deg", "lon_deg", "agl_ft", "amsl_ft", "kind", "lighting", "quantity"]
SOURCE_COLS = ("LATDEC", "LONDEC", "TYPE", "QUANTITY", "AGL", "AMSL", "LIGHTING", "ACTION")
CELL_DEG = 0.25

# FAA TYPE -> kind. A type that is neither here nor dropped is `other`.
KIND_OF_TYPE = {faa_type: kind for kind, faa_types in {
    "tower": ("TOWER", "ANTENNA", "MET", "POLE"),
    "building": ("BLDG", "BLDG-TWR", "CTRL TWR", "HANGAR"),
    "turbine": ("WINDMILL",),
    "pylon": ("T-L TWR", "UTILITY POLE"),
    "stack": ("STACK", "COOL TWR"),
    "tank": ("TANK", "SILO", "GRAIN ELEVATOR", "ELEVATOR"),
    "bridge": ("BRIDGE",),
}.items() for faa_type in faa_types}
DROPPED_PARTS = ("CRANE", "BALLOON", "FENCE", "LANDFILL", "CATENARY")
LIGHTING = {"R": "red", "W": "red", "M": "white", "S": "white", "D": "dual", "H": "dual",
            "C": "dual", "N": "none"}  # anything else (F, L, U, blank, new codes) is unknown
MIN_AGL_FT = 150
LOW_LIMIT_TYPES = ("BLDG", "BLDG-TWR")
LOW_LIMIT_AGL_FT = 100


def attribution_line(date: str) -> str:
    # build_datapack.sh writes the same line; a test keeps the two equal.
    return (f"Obstacles (nav/obstacles.csv): FAA Daily Digital Obstacle File of {date}. "
            "US Government work, public domain.")


def _finite(text: str) -> float:
    v = float(text)
    if not math.isfinite(v):
        raise ValueError(text)
    return v


def _quantity(text: str) -> int:
    try:
        return max(1, int(text))
    except ValueError:
        return 1


def _sort_key(row: tuple) -> tuple:
    lat_deg, lon_deg = float(row[0]), float(row[1])  # the rounded values, as written
    return (math.floor(lat_deg / CELL_DEG), math.floor(lon_deg / CELL_DEG), lat_deg, lon_deg,
            *row[2:])


def read_dof(lines: Iterable[str], box: tuple[float, float, float, float]
             ) -> tuple[list[tuple], Counter, Counter]:
    """(sorted rows as in COLS, counts of lines read/cut/bad, FAA types behind `other`).

    Each physical line is parsed on its own, so a cut-off line with an open quote cannot swallow
    the lines after it."""
    west, south, east, north = box
    it = iter(lines)
    names = [n.strip() for n in next(csv.reader([next(it, "")]), [])]
    missing = [c for c in SOURCE_COLS if c not in names]
    if missing:
        raise ValueError(f"the header has no column {', '.join(missing)}")
    col = {c: names.index(c) for c in SOURCE_COLS}
    rows: list[tuple] = []
    count: Counter = Counter()
    other: Counter = Counter()
    for line in it:
        if not line.strip():
            continue
        count["read"] += 1
        try:
            fields = next(csv.reader([line]))
        except csv.Error:
            fields = []
        if len(fields) < len(names):
            count["cut"] += 1
            continue
        v = {c: fields[i].strip() for c, i in col.items()}
        try:
            lat_deg, lon_deg, agl_ft, amsl_ft = (_finite(v[c]) for c in
                                                 ("LATDEC", "LONDEC", "AGL", "AMSL"))
        except ValueError:
            count["bad"] += 1
            continue
        faa_type = v["TYPE"].upper()
        if not (west <= lon_deg <= east and south <= lat_deg <= north):
            continue
        if v["ACTION"].upper() in ("D", "R"):
            continue
        if any(p in faa_type for p in DROPPED_PARTS):
            continue
        if agl_ft < (LOW_LIMIT_AGL_FT if faa_type in LOW_LIMIT_TYPES else MIN_AGL_FT):
            continue
        kind = KIND_OF_TYPE.get(faa_type, "other")
        if kind == "other":
            other[faa_type or "(blank)"] += 1
        rows.append((f"{lat_deg:.6f}", f"{lon_deg:.6f}", round(agl_ft), round(amsl_ft), kind,
                     LIGHTING.get(v["LIGHTING"].upper(), "unknown"), _quantity(v["QUANTITY"])))
    rows.sort(key=_sort_key)
    return rows, count, other


def load(path: Path, box: tuple[float, float, float, float]
         ) -> tuple[str, list[tuple], Counter, Counter]:
    """(date of the data, then as read_dof) of a DOF ZIP or the bare CSV."""
    with open(path, "rb") as f:
        zipped = f.read(2) == b"PK" or path.suffix.lower() == ".zip"
    text_args = {"encoding": "utf-8-sig", "errors": "replace", "newline": ""}
    if not zipped:
        mtime = dt.datetime.fromtimestamp(path.stat().st_mtime, dt.timezone.utc)
        with open(path, **text_args) as text:
            return (mtime.strftime("%Y-%m-%d"), *read_dof(text, box))
    with zipfile.ZipFile(path) as z:
        info = next((i for i in z.infolist() if i.filename.lower().endswith(".csv")), None)
        if info is None:
            raise ValueError("no CSV file in the ZIP")
        date = "{:04d}-{:02d}-{:02d}".format(*info.date_time[:3])
        with z.open(info) as raw, io.TextIOWrapper(raw, **text_args) as text:
            return (date, *read_dof(text, box))


def set_nav_ini_source(nav_ini: Path, date: str) -> None:
    """Sets `faa_obstacles = <date>` under [sources] in an existing nav.ini."""
    if not nav_ini.is_file():
        return
    text = nav_ini.read_text(encoding="utf-8")
    line = f"faa_obstacles = {date}"
    text, n = re.subn(r"^faa_obstacles[ \t]*=.*$", line, text, flags=re.M)
    if not n:
        text, n = re.subn(r"^(\[sources\][ \t]*)$", rf"\1\n{line}", text, count=1, flags=re.M)
    if not n:
        text = text.rstrip("\n") + f"\n[sources]\n{line}\n"
    nav_ini.write_text(text, encoding="utf-8")


def set_attribution(path: Path, date: str) -> None:
    """Appends the obstacle line to ATTRIBUTION.txt, or replaces an older one."""
    text = path.read_text(encoding="utf-8") if path.is_file() else ""
    line = attribution_line(date)
    text, n = re.subn(r"^Obstacles \(nav/obstacles\.csv\):.*$", line, text, flags=re.M)
    if not n:
        if text and not text.endswith("\n"):
            text += "\n"
        text += f"\n{line}\n"
    path.write_text(text, encoding="utf-8")


def summary(date: str, rows: list[tuple], count: Counter, other: Counter, size_bytes: int) -> str:
    kinds = Counter(r[4] for r in rows)
    by_kind = ", ".join(f"{k} {n}" for k, n in sorted(kinds.items(), key=lambda i: (-i[1], i[0])))
    others = ", ".join(f"{t} {n}" for t, n in sorted(other.items(), key=lambda i: (-i[1], i[0])))
    buildings = sorted((r for r in rows if r[4] == "building"), key=lambda r: -r[2])[:3]
    tallest = "; ".join(f"{r[2]} ft at {r[0]},{r[1]}" for r in buildings)
    return (f"obstacles: data of {date}; {count['read']} lines read, {count['cut']} cut off, "
            f"{count['bad']} bad; {len(rows)} rows kept ({by_kind or 'none'}); obstacles.csv "
            f"{size_bytes / 1024:.0f} KB\n"
            f"obstacles: types behind `other`: {others or 'none'}\n"
            f"obstacles: tallest buildings: {tallest or 'none'}")


def run(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--nav-dir", required=True, type=Path,
                    help="nav folder; obstacles.csv goes there, and its nav.ini gets the date")
    ap.add_argument("--bbox", required=True,
                    help="west,south,east,north of the pack's region (write "
                         "--bbox=-124.8,37.0,-120.8,48.2 so the minus sign is not an option)")
    ap.add_argument("--file", type=Path,
                    help="use this saved DOF ZIP or bare CSV instead of downloading")
    ap.add_argument("--offline", action="store_true",
                    help="use the cached download only, however old; no network")
    ap.add_argument("--attribution", type=Path,
                    help="ATTRIBUTION.txt to add (or update) the obstacle line in")
    args = ap.parse_args(argv)

    try:
        box = parse_bbox(args.bbox)
    except ValueError:
        print(f"obstacles: bad --bbox {args.bbox!r}: want west,south,east,north", file=sys.stderr)
        return 2
    path = args.file
    if path is None:
        try:
            path = bn.cached_download(DOF_NAME, DOF_URL, args.offline, DOF_MAX_AGE_DAYS)
        except (bn.BuildError, OSError, http.client.HTTPException) as e:
            print(f"obstacles: {e}", file=sys.stderr)
            return 1
    # Everything is read before anything is written: a damaged file keeps the old obstacles.csv.
    try:
        date, rows, count, other = load(path, box)
    except (OSError, ValueError, EOFError, zipfile.BadZipFile, zlib.error) as e:
        print(f"obstacles: cannot read {path}: {e}", file=sys.stderr)
        return 1
    buf = io.StringIO()
    w = csv.writer(buf, lineterminator="\n")
    w.writerow(COLS)
    w.writerows(rows)
    data = buf.getvalue().encode("utf-8")
    args.nav_dir.mkdir(parents=True, exist_ok=True)
    (args.nav_dir / "obstacles.csv").write_bytes(data)
    set_nav_ini_source(args.nav_dir / "nav.ini", date)
    if args.attribution:
        set_attribution(args.attribution, date)
    print(summary(date, rows, count, other, len(data)), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(run())
