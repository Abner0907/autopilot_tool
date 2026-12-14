"""Exercise the built report command with small, deterministic ULog records."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import unicodedata
import struct
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zipfile

APP = Path(os.getenv("ATHENA_BIN", "build/AthenaReport")).resolve()


def ulog(topics):
    def packet(kind, payload):
        return struct.pack("<Hc", len(payload), kind) + payload

    data = bytearray(b"ULog\x01\x12\x35\x01" + struct.pack("<Q", 1000000))
    for name, (fields, _, _) in topics.items():
        data += packet(b"F", f"{name}:uint64_t timestamp;{fields}".encode())
    for index, name in enumerate(topics):
        data += packet(b"A", struct.pack("<BH", 0, index) + name.encode())
    for index, (_, fmt, rows) in enumerate(topics.values()):
        for time, *values in rows:
            data += packet(b"D", struct.pack("<HQ" + fmt, index, int((1 + time) * 1e6), *values))
    return data


class ReportTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name)
        self.source = self.path / "test.ulg"
        self.out = self.path / "report"

    def command(self):
        return subprocess.run([APP, self.source, self.out],
                              env=dict(os.environ, QT_QPA_PLATFORM="offscreen"),
                              capture_output=True, text=True)

    def generate(self, topics):
        data = ulog(topics)
        self.source.write_bytes(data)
        result = self.command()
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads((self.out / "analysis.json").read_bytes())
        self.assertEqual(report["sha256"], hashlib.sha256(data).hexdigest())
        self.assertTrue((self.out / "report.pdf").read_bytes().startswith(b"%PDF-"))
        with zipfile.ZipFile(self.out / "report.docx") as doc:
            ET.fromstring(doc.read("word/document.xml"))
        self.sections = {s["id"]: s for s in report["sections"]}
        return report

    def test_flights_and_missing_setpoints(self):
        report = self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (3, 1), (8, 0), (10, 1)]),
            "cpuload": ("float load;", "f", [(0, 1), (2, .4), (5, 1), (9, .5)]),
            "vehicle_status": ("uint8_t nav_state;", "B", [(0, 2), (2, 5), (9, 2), (10, 2)]),
            "mission_result": ("bool valid;uint16_t seq_total;int16_t seq_current;", "BHh",
                               [(0, 0, 0, -1), (8, 1, 5, 0)]),
            "vehicle_local_position": ("float z;", "f", [(1, -2), (2, -1), (5, 99), (9, -2)]),
            "vehicle_local_position_setpoint": ("float z;", "f", [(1, float("nan")), (2, -1), (8, -2)])
        })
        self.assertEqual(report["overall"], "OK")
        self.assertEqual([r[3] for r in self.sections[5]["tables"][0]["rows"]], ["2.00", "2.00"])
        rtl = self.sections[41]["tables"][0]["rows"]
        self.assertEqual([r[4] for r in rtl], ["1.00", "1.00"])
        self.assertEqual(rtl[0][-1], "landing in RTL")
        self.assertEqual(rtl[1][-1], "next mode: Position")
        self.assertEqual(rtl[1][5], "N/A")
        self.assertEqual(self.sections[23]["metrics"][0]["value"], "0.00")
        self.assertEqual(self.sections[33]["status"], "OK")
        self.assertEqual(self.sections[38]["status"], "No data")
        self.assertNotEqual(self.command().returncode, 0)

    def test_open_interval_and_actual_alert(self):
        report = self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (5, 0)]),
            "cpuload": ("float load;", "f", [(0, .5), (2, .99), (4, .5)]),
            "mission_result": ("bool valid;uint16_t seq_total;int16_t seq_current;", "BHh", [(2, 0, 4, 1)])
        })
        self.assertEqual(report["overall"], "Critical")
        self.assertEqual(self.sections[5]["tables"][0]["rows"][0][-1], "Unconfirmed")
        self.assertEqual(self.sections[42]["status"], "Warning")
        self.assertEqual(sum(f["severity"] == "Critical" for f in report["findings"]), 1)

    def test_insufficient_data(self):
        report = self.generate({"cpuload": ("float load;", "f", [(0, float("nan"))])})
        self.assertEqual(report["overall"], "No data")

    def test_sampling_cadence_and_voltage_extremes(self):
        self.generate({
            "input_rc": ("uint16_t[2] values;", "HH", [(0, 1500, 1500), (.5, 1500, 1500), (1, 1500, 1500), (1.58, 1500, 1500)]),
            "battery_status": ("float voltage_v;", "f", [(0, 24), (1, 23), (1, 24), (2, 24)])
        })
        self.assertEqual(self.sections[30]["status"], "OK")
        metrics = {m["name"]: m["value"] for m in self.sections[28]["metrics"]}
        self.assertEqual(metrics["voltage (minimum)"], "23.00")
        self.assertEqual(metrics["voltage (mean)"], "23.83")

    def test_loss_flag_despite_normal_sampling(self):
        self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (3, 1)]),
            "vehicle_status": ("bool rc_signal_lost;", "B", [(0, 0), (2, 1), (3, 0)])
        })
        self.assertEqual(self.sections[30]["status"], "Warning")

    def test_energy_groups_and_gaps(self):
        self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (6, 1)]),
            "battery_status": ("float voltage_v;float current_a;", "ff",
                               [(0, 24, 40), (1, 20, 1), (1, 20, 3), (2, 20, 2),
                                (4, 20, 4), (5, 20, 4), (6, 24, 40)]),
            "vehicle_status": ("uint8_t nav_state;", "B", [(0, 5), (3.5, 2), (5, 2)])
        })
        usage, peaks = self.sections[53]["tables"]
        self.assertEqual(usage["rows"][0][1:6], ["40.0%", "0.03", "1.7", "60.0", "80.0"])
        self.assertEqual(peaks["rows"][0][-3:], ["Position", "RTL", "0.50"])

    def test_rtl_approach_and_home_change(self):
        self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (6, 1)]),
            "vehicle_status": ("uint8_t nav_state;", "B", [(0, 2), (1, 5), (3, 2), (4, 5), (6, 2)]),
            "home_position": ("double lat;double lon;bool valid_hpos;", "ddB",
                              [(0, 10, 20, 1), (5, 11, 20, 1)]),
            "vehicle_global_position": ("double lat;double lon;", "dd",
                                        [(1, 10.0001, 20), (2, 10.00001, 20), (3, 10, 20),
                                         (4, 10.0001, 20), (5, 11, 20), (6, 11, 20)])
        })
        approaches = self.sections[41]["tables"][1]["rows"]
        self.assertEqual(approaches[0][4:6], ["1.00", "1.00"])
        self.assertEqual(approaches[1][-1], "Home changed")
        self.assertEqual(approaches[1][2], "N/A")

    def test_pitch_matching_excludes_ground_and_nan(self):
        self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (5, 1)]),
            "ATT": ("float Pitch;float DesPitch;", "ff",
                    [(0, 80, 0), (1, 3, 0), (2, 4, 0), (3, 20, float("nan")), (5, 60, 0)])
        })
        row = self.sections[52]["tables"][0]["rows"][0]
        self.assertEqual(row[1:5], ["2", "3.54", "4.00", "4.00"])

    def test_peak_span_stops_at_invalid_pairs_and_gaps(self):
        self.generate({
            "vehicle_land_detected": ("bool landed;", "B", [(0, 1), (1, 0), (5, 1)]),
            "ATT": ("float Pitch;float DesPitch;", "ff", [
                (1, 14, 0), (1.05, 15, float("nan")), (1.1, 16, 0), (1.2, 20, 0),
                (1.3, 10, 0), (2, 11, 0), (2.1, 2, 0)])
        })
        peaks = self.sections[52]["tables"][1]
        self.assertEqual(peaks["rows"][0][-1], "0.200")

    def test_english_edition(self):
        self.source = self.path / "飞行记录.ulg"
        data = ulog({"cpuload": ("float load;", "f", [(0, .4), (1, .3)])})
        message = struct.pack("<BQ", ord("4"), 1500000) + "Test 返航".encode()
        data += struct.pack("<Hc", len(message), b"L") + message
        self.source.write_bytes(data)
        result = self.command()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(self.source.read_bytes(), data)
        report = json.loads((self.out / "analysis.json").read_bytes())
        self.assertIn("omitted", report["source"])
        recorder = next(s for s in report["sections"] if s["id"] == 51)
        self.assertIn("omitted", recorder["tables"][0]["rows"][0][-1])
        self.assertNotRegex(json.dumps(report, ensure_ascii=False), "[一-鿿]")
        with zipfile.ZipFile(self.out / "report.docx") as doc:
            xml = doc.read("word/document.xml").decode()
            self.assertNotRegex(xml, "[一-鿿]")
            self.assertIn("Flight data review", xml)
        self.assertEqual(list(self.out.glob("*.pdf")), [self.out / "report.pdf"])
        if shutil.which("pdftotext"):
            text = subprocess.check_output(["pdftotext", self.out / "report.pdf", "-"]).decode()
            self.assertNotRegex(text, "[一-鿿]")
            self.assertIn("omitted", text)

    def test_single_complete_pdf(self):
        self.out = self.path / "single.pdf"
        data = ulog({"cpuload": ("float load;", "f", [(0, .4), (1, .3)])})
        for n in range(205):
            message = struct.pack("<BQ", ord("4"), 1000000 + n) + f"Marker{n}".encode()
            data += struct.pack("<Hc", len(message), b"L") + message
        self.source.write_bytes(data)
        result = self.command()
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(set(self.path.iterdir()), {self.out, self.source})
        self.assertTrue(self.out.read_bytes().startswith(b"%PDF-"))
        if shutil.which("pdftotext"):
            text = subprocess.check_output(["pdftotext", "-layout", self.out, "-"]).decode()
            pages = unicodedata.normalize("NFKC", text).split("\f")
            for name in ["Diagnostic review", "Aircraft Configuration", "Evidence and Methods", "Recorder messages"]:
                entry = re.search(re.escape(name) + r" +([0-9]+)", pages[1])
                self.assertIsNotNone(entry, name)
                self.assertIn(name, pages[int(entry[1])-1].strip().splitlines()[0])
            self.assertIn("Marker204", text)

    def test_reject_non_log(self):
        self.source.write_bytes(b"not a flight log")
        self.assertNotEqual(self.command().returncode, 0)
        self.assertFalse(self.out.exists())


if __name__ == "__main__":
    unittest.main()
