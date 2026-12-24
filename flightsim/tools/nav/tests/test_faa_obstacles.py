"""Offline tests of faa_obstacles.py. All obstacles here are invented, around 10 N 20 E."""
from __future__ import annotations

import contextlib
import csv
import io
import os
import random
import shutil
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest import mock

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

import build_navdb as bn  # noqa: E402
import faa_obstacles as fo  # noqa: E402

FIX = HERE / "fixtures" / "dof" / "obstacles.csv"
SCRIPT = HERE.parent.parent / "datapack" / "build_datapack.sh"
HEADER = FIX.read_text(encoding="utf-8").splitlines(keepends=True)[0]
NAV_INI = "[nav]\nformat = flightsim-nav\nversion = 1\n[sources]\nourairports = 2099-01-01\n"
BOX = "--bbox=20,10,21,11"


def line(type_: str = "TOWER", agl: str = "00200", lat: str = "10.5", lon: str = "20.5",
         qty: str = "1", amsl: str = "00300", light: str = "R", action: str = "A",
         city: str = "MADE UP CITY") -> str:
    return (f"99-000000,O,ZZ,ZZ,{city},{lat},{lon},00 00 00.00N,000 00 00.00E,{type_},{qty},{agl},"
            f"{amsl},{light},1A,N,,{action},2099001\n")


class DofCase(unittest.TestCase):
    def setUp(self) -> None:
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.dir = Path(tmp.name)
        self.nav = self.dir / "nav"
        self.cache = self.dir / "cache"  # never the real tools/nav/cache
        self.nav.mkdir()
        patch = mock.patch.object(bn, "CACHE", self.cache)
        patch.start()
        self.addCleanup(patch.stop)

    def zip_of(self, text: str, name: str = "dof.zip", member: str = "DOF.CSV",
               date: tuple = (2099, 3, 4, 5, 6, 8)) -> Path:
        path = self.dir / name
        info = zipfile.ZipInfo(member, date_time=date)
        info.compress_type = zipfile.ZIP_DEFLATED
        with zipfile.ZipFile(path, "w") as z:
            z.writestr(info, text)
        return path

    def run_tool(self, *args: str, box: str = BOX) -> tuple[int, str, str]:
        out, err = io.StringIO(), io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
            code = fo.run(["--nav-dir", str(self.nav), box, *args])
        return code, out.getvalue(), err.getvalue()

    def rows(self) -> list[dict]:
        with open(self.nav / "obstacles.csv", encoding="utf-8", newline="") as f:
            return list(csv.DictReader(f))

    def convert(self, *lines: str, box: str = BOX) -> tuple[list[dict], str]:
        code, out, err = self.run_tool("--file", str(self.zip_of(HEADER + "".join(lines))), box=box)
        self.assertEqual(code, 0, err)
        return self.rows(), out


class FixtureTests(DofCase):
    def test_output(self):
        path = self.zip_of(FIX.read_text(encoding="utf-8"))
        code, out, err = self.run_tool("--file", str(path))
        self.assertEqual((code, err), (0, ""))
        self.assertEqual((self.nav / "obstacles.csv").read_bytes().decode(), (
            "lat_deg,lon_deg,agl_ft,amsl_ft,kind,lighting,quantity\n"
            "10.100000,20.100000,400,1400,turbine,white,3\n"
            "10.100000,20.600000,120,170,building,none,1\n"
            "10.600000,20.100000,505,605,tower,red,1\n"
            "10.600000,20.600000,200,250,other,dual,1\n"))
        self.assertIn("obstacles: data of 2099-03-04; 5 lines read, 0 cut off, 0 bad; 4 rows kept "
                      "(building 1, other 1, tower 1, turbine 1); obstacles.csv 0 KB", out)
        self.assertIn("types behind `other`: POWER PLANT 1", out)
        self.assertIn("tallest buildings: 120 ft at 10.100000,20.600000", out)


class RuleTests(DofCase):
    def test_every_kind(self):
        want = {
            "tower": ["TOWER", "ANTENNA", "MET", "POLE"],
            "building": ["BLDG", "BLDG-TWR", "CTRL TWR", "HANGAR"],
            "turbine": ["WINDMILL"],
            "pylon": ["T-L TWR", "UTILITY POLE"],
            "stack": ["STACK", "COOL TWR"],
            "tank": ["TANK", "SILO", "GRAIN ELEVATOR", "ELEVATOR"],
            "bridge": ["BRIDGE"],
            "other": ["SIGN", "DAM", ""],
        }
        pairs = [(kind, t) for kind, types in want.items() for t in types]
        rows, out = self.convert(*(line(t, lat=f"10.{i:02d}") for i, (_, t) in enumerate(pairs)))
        got = {round((float(r["lat_deg"]) - 10) * 100): r["kind"] for r in rows}
        self.assertEqual(got, {i: kind for i, (kind, _) in enumerate(pairs)})
        self.assertIn("types behind `other`: (blank) 1, DAM 1, SIGN 1", out)

    def test_height_limits(self):
        cases = [("BLDG", 99), ("BLDG", 100), ("BLDG-TWR", 99), ("BLDG-TWR", 100), ("TOWER", 100),
                 ("TOWER", 149), ("TOWER", 150), ("CTRL TWR", 149), ("CTRL TWR", 150),
                 ("HANGAR", 149), ("BLDG", 149)]
        rows, _ = self.convert(*(line(t, f"{h:05d}", amsl=str(1000 + i))
                                 for i, (t, h) in enumerate(cases)))
        kept = sorted(cases[int(r["amsl_ft"]) - 1000] for r in rows)
        self.assertEqual(kept, sorted([("BLDG", 100), ("BLDG-TWR", 100), ("TOWER", 150),
                                       ("CTRL TWR", 150), ("BLDG", 149)]))

    def test_dropped_types_and_actions(self):
        dropped = ["CRANE", "CRANE T", "CRANE MOBILE", "BALLOON", "TETHERED BALLOON", "FENCE",
                   "LANDFILL", "CATENARY"]
        rows, _ = self.convert(*(line(t) for t in dropped), line(action="D"), line(action=" R "),
                               line(amsl="901", action="C"), line(amsl="902", action="A"))
        self.assertEqual([r["amsl_ft"] for r in rows], ["901", "902"])

    def test_lighting_codes(self):
        want = {"R": "red", "W": "red", "M": "white", "S": "white", "D": "dual", "H": "dual",
                "C": "dual", "N": "none", "F": "unknown", "L": "unknown", "U": "unknown",
                " ": "unknown", "Z": "unknown"}
        codes = list(want)
        rows, _ = self.convert(*(line(light=c, amsl=str(i)) for i, c in enumerate(codes)))
        self.assertEqual({codes[int(r["amsl_ft"])]: r["lighting"] for r in rows}, want)

    def test_quantity(self):
        cases = [("5", "5"), ("007", "7"), (" ", "1"), ("0", "1"), ("-2", "1"), ("x", "1"),
                 ("2.5", "1")]
        rows, _ = self.convert(*(line(qty=q, amsl=str(i)) for i, (q, _) in enumerate(cases)))
        self.assertEqual([r["quantity"] for r in rows], [w for _, w in cases])

    def test_box_edges_are_inside(self):
        inside = [("10", "20"), ("11", "21"), ("10", "21"), ("11", "20")]
        outside = [("9.999999", "20.5"), ("11.000001", "20.5"), ("10.5", "19.999999"),
                   ("10.5", "21.000001")]
        rows, _ = self.convert(*(line(lat=a, lon=b) for a, b in inside + outside))
        self.assertEqual(sorted((float(r["lat_deg"]), float(r["lon_deg"])) for r in rows),
                         sorted((float(a), float(b)) for a, b in inside))

    def test_empty_box(self):
        rows, out = self.convert(line(), box="--bbox=-5,-5,-4,-4")
        self.assertEqual(rows, [])
        self.assertEqual((self.nav / "obstacles.csv").read_bytes(),
                         (",".join(fo.COLS) + "\n").encode())
        self.assertIn("0 rows kept (none)", out)


class DamageTests(DofCase):
    def test_cut_off_lines(self):
        cut = "99-000000,O,ZZ,ZZ,MADE UP CITY,10.5,20.5,00 00\n"
        open_quote = '99-000000,O,ZZ,ZZ,"MADE UP CI\n'
        rows, out = self.convert(line(amsl="1"), cut, line(amsl="2"), open_quote, line(amsl="3"),
                                 '99-000000,O,ZZ,ZZ,"MADE UP')
        self.assertEqual([r["amsl_ft"] for r in rows], ["1", "2", "3"])
        self.assertIn("6 lines read, 3 cut off, 0 bad", out)

    def test_bad_numbers(self):
        rows, out = self.convert(line(lat=""), line(lon="east"), line(agl="nan"), line(amsl="inf"),
                                 line(amsl="7"), "\n")
        self.assertEqual([r["amsl_ft"] for r in rows], ["7"])
        self.assertIn("5 lines read, 0 cut off, 4 bad", out)

    def check_keeps_old_output(self, path: Path, needle: str) -> None:
        old = self.nav / "obstacles.csv"
        old.write_text("old\n", encoding="utf-8")
        code, out, err = self.run_tool("--file", str(path))
        self.assertEqual((code, out), (1, ""))
        self.assertEqual(len(err.strip().splitlines()), 1, err)
        self.assertIn(str(path), err)
        self.assertIn(needle, err)
        self.assertEqual(old.read_text(encoding="utf-8"), "old\n")

    def test_truncated_zip(self):
        path = self.zip_of(HEADER + line() * 2000)
        path.write_bytes(path.read_bytes()[:200])
        self.check_keeps_old_output(path, "zip")

    def test_damaged_zip_data(self):
        path = self.zip_of(HEADER + line() * 2000)
        data = bytearray(path.read_bytes())
        start = 30 + len("DOF.CSV")  # past the local file header
        data[start:start + 40] = b"\xff" * 40
        path.write_bytes(data)
        self.check_keeps_old_output(path, "decompressing")

    def test_zip_without_csv(self):
        self.check_keeps_old_output(self.zip_of("x", member="readme.txt"), "no CSV file")

    def test_missing_column(self):
        path = self.zip_of(HEADER.replace("AGL", "HEIGHT") + line())
        self.check_keeps_old_output(path, "no column AGL")

    def test_bad_box(self):
        for box in ("--bbox=1,2,3", "--bbox=a,b,c,d", "--bbox=21,10,20,11"):
            code, out, err = self.run_tool(box=box)
            self.assertEqual((code, out), (2, ""), box)
            self.assertEqual(len(err.strip().splitlines()), 1, err)


class OrderTests(DofCase):
    def test_sorted_by_cell_and_reproducible(self):
        # Cells of 0.25 degrees: latitude band first, then longitude, then the row's values.
        lines = [line(lat="10.30", lon="20.10"), line(lat="10.10", lon="20.30"),
                 line(lat="10.20", lon="20.10"), line(lat="10.20", lon="20.10", agl="1000"),
                 line(lat="10.05", lon="20.20"), line(lat="10.2499996", lon="20.05")]
        self.convert(*lines)
        first = (self.nav / "obstacles.csv").read_bytes()
        self.assertEqual([(r["lat_deg"], r["agl_ft"]) for r in self.rows()],
                         [("10.050000", "200"), ("10.200000", "200"), ("10.200000", "1000"),
                          ("10.100000", "200"),
                          # 10.2499996 is written as 10.250000, so it is in the band above.
                          ("10.250000", "200"), ("10.300000", "200")])
        rng = random.Random(1)
        for _ in range(3):
            rng.shuffle(lines)
            self.convert(*lines)
            self.assertEqual((self.nav / "obstacles.csv").read_bytes(), first)


class MetaTests(DofCase):
    def test_nav_ini_add_and_replace(self):
        ini = self.nav / "nav.ini"
        ini.write_text(NAV_INI, encoding="utf-8")
        self.convert(line())
        self.assertIn("[sources]\nfaa_obstacles = 2099-03-04\nourairports = 2099-01-01\n",
                      ini.read_text(encoding="utf-8"))
        newer = self.zip_of(HEADER + line(), date=(2099, 12, 31, 0, 0, 0))
        self.assertEqual(self.run_tool("--file", str(newer))[0], 0)
        text = ini.read_text(encoding="utf-8")
        self.assertEqual(text.count("faa_obstacles"), 1)
        self.assertIn("faa_obstacles = 2099-12-31\n", text)

    def test_no_nav_ini(self):
        self.convert(line())
        self.assertFalse((self.nav / "nav.ini").exists())

    def test_attribution_append_and_replace(self):
        attr = self.dir / "ATTRIBUTION.txt"
        attr.write_text("Credits", encoding="utf-8")
        path = self.zip_of(HEADER + line())
        for _ in range(2):
            self.assertEqual(self.run_tool("--file", str(path), "--attribution", str(attr))[0], 0)
        self.assertEqual(attr.read_text(encoding="utf-8"),
                         "Credits\n\n" + fo.attribution_line("2099-03-04") + "\n")
        newer = self.zip_of(HEADER + line(), date=(2099, 12, 31, 0, 0, 0))
        self.run_tool("--file", str(newer), "--attribution", str(attr))
        self.assertEqual(attr.read_text(encoding="utf-8"),
                         "Credits\n\n" + fo.attribution_line("2099-12-31") + "\n")

    def test_datapack_script_writes_the_same_line(self):
        lines = [s for s in SCRIPT.read_text(encoding="utf-8").splitlines()
                 if s.startswith("Obstacles (nav/obstacles.csv):")]
        self.assertEqual(lines, [fo.attribution_line("$OBST_DATE")])


class SourceTests(DofCase):
    def test_bare_csv_takes_the_file_date(self):
        path = self.dir / "DOF.CSV"
        shutil.copyfile(FIX, path)
        os.utime(path, (4102531200, 4102531200))  # 2100-01-02 00:00 UTC
        code, out, err = self.run_tool("--file", str(path))
        self.assertEqual((code, err), (0, ""))
        self.assertIn("data of 2100-01-02", out)
        self.assertEqual(len(self.rows()), 4)

    def test_offline_uses_the_cache(self):
        self.cache.mkdir()
        cached = self.zip_of(HEADER + line(), name="cache/" + fo.DOF_NAME)
        os.utime(cached, (0, 0))  # stale, still used
        with mock.patch.object(bn, "http_get", side_effect=AssertionError("network")) as get:
            code, _, err = self.run_tool("--offline")
        self.assertEqual((code, err, get.call_count), (0, "", 0))
        self.assertEqual(len(self.rows()), 1)

    def test_offline_with_an_empty_cache(self):
        with mock.patch.object(bn, "http_get", side_effect=AssertionError("network")) as get:
            code, out, err = self.run_tool("--offline")
        self.assertEqual((code, out, get.call_count), (1, "", 0))
        self.assertEqual(len(err.strip().splitlines()), 1, err)
        self.assertIn("not in the cache", err)
        self.assertFalse((self.nav / "obstacles.csv").exists())

    def test_download_and_failed_download(self):
        data = self.zip_of(HEADER + line()).read_bytes()
        with mock.patch.object(bn, "http_get", side_effect=bn.BuildError("download failed")):
            code, _, err = self.run_tool()
        self.assertEqual((code, err), (1, "obstacles: download failed\n"))
        with mock.patch.object(bn, "http_get", return_value=data) as get:
            self.assertEqual(self.run_tool()[0], 0)
        get.assert_called_once_with(fo.DOF_URL)
        self.assertEqual((self.cache / fo.DOF_NAME).read_bytes(), data)


if __name__ == "__main__":
    unittest.main()
