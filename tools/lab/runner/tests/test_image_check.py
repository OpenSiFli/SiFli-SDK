# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
import json
import sys
import unittest
from pathlib import Path
from unittest import mock

try:
    import jsonschema
except ImportError:  # pragma: no cover - jsonschema is a core requirement
    jsonschema = None

from _support import SdkTestCase
from lab.runner import discovery, image_check
from lab.runner.errors import DiscoveryError
from lab.runner.harness.pytest import ENV_IMAGE_CHECK, plugin_env


class ImageCheckTests(SdkTestCase):
    def setUp(self):
        super().setUp()
        self.capture = Path(self.root, "capture.ppm")
        self.refs = [Path(self.root, name) for name in ("z.ppm", "a.ppm")]
        self.report = Path(self.root, "report.json")
        for index, path in enumerate([self.capture, *self.refs]):
            path.write_bytes(b"P6\n1 1\n255\n" + bytes([index]) * 3)
        self.health = mock.Mock(__version__="test")
        self.anomaly = mock.Mock(__version__="test")
        self.frame = {"ok": True, "checks": {"colour": "warning"}}
        self.result = {"anomalous": False, "score": 1.5}
        self.health.check_stream.return_value.to_dict.return_value = {"by_frame": [self.frame]}
        self.anomaly.detect_anomalies.return_value.to_dict.return_value = {"results": [self.result]}

    def compare(self):
        modules = {"camera_health": self.health, "vision_anomaly": self.anomaly}
        with mock.patch.dict(sys.modules, modules):
            report = image_check.run_image_check(self.capture, self.refs, self.report)
        self.assertEqual(json.loads(self.report.read_text()), report)
        self.assertEqual(report["reference_images"], list(map(str, self.refs)))
        return report

    def test_warning_continues_and_all_references_keep_order(self):
        report = self.compare()
        self.assertEqual(report["verdict"], "PASS")
        self.assertEqual(report["camera_health"]["by_frame"], [self.frame])
        self.assertEqual(report["vision_anomaly"]["results"], [self.result])
        self.health.check_stream.assert_called_once_with([str(self.capture)], reference=str(self.refs[0]))
        self.anomaly.detect_anomalies.assert_called_once_with(
            list(map(str, self.refs)), [str(self.capture)], sensitivity=3.0
        )

    def test_health_failure_stops_before_profile_fit(self):
        self.frame["ok"] = False
        report = self.compare()
        self.assertEqual(report["verdict"], "FAIL")
        self.assertIsNone(report["vision_anomaly"])
        self.assertEqual(report["fit_input_count"], 0)
        self.anomaly.detect_anomalies.assert_not_called()

    def test_anomaly_fails(self):
        self.result["anomalous"] = True
        self.assertEqual(self.compare()["verdict"], "FAIL")

    def test_detector_error_keeps_health_evidence(self):
        self.anomaly.detect_anomalies.side_effect = ValueError("bad profile")
        report = self.compare()
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "vision_anomaly")
        self.assertIn("bad profile", report["error"])
        self.assertEqual(report["camera_health"]["by_frame"], [self.frame])

    def test_invalid_inputs(self):
        last = self.refs[-1]
        for payload in (None, b"broken", b"P6\n2 1\n255\nabc"):
            with self.subTest(payload=payload):
                if payload is None:
                    last.unlink()
                else:
                    last.write_bytes(payload)
                report = self.compare()
                self.assertEqual(report["verdict"], "ERROR")
                self.assertEqual(report["error_stage"], "input")
                self.health.check_stream.assert_not_called()
        self.refs.clear()
        self.assertEqual(self.compare()["verdict"], "ERROR")

    def test_single_reference_fits_six_entries(self):
        self.refs.pop()
        report = self.compare()
        self.assertEqual(report["verdict"], "PASS")
        self.assertEqual((report["reference_count"], report["fit_input_count"]), (1, 6))
        self.anomaly.detect_anomalies.assert_called_once_with(
            [str(self.refs[0])] * 6, [str(self.capture)], sensitivity=3.0
        )

    def test_repeated_reference_paths_and_content_reach_detector(self):
        self.refs[1].write_bytes(self.refs[0].read_bytes())
        self.refs.append(self.refs[0])
        report = self.compare()
        self.assertEqual(report["verdict"], "PASS")
        self.assertEqual((report["reference_count"], report["fit_input_count"]), (3, 3))
        self.anomaly.detect_anomalies.assert_called_once_with(
            list(map(str, self.refs)), [str(self.capture)], sensitivity=3.0
        )

    def test_report_cannot_overwrite_reference(self):
        original = self.refs[-1].read_bytes()
        with self.assertRaisesRegex(ValueError, "conflicts"):
            image_check.run_image_check(self.capture, self.refs, self.refs[-1])
        self.assertEqual(self.refs[-1].read_bytes(), original)

    def test_report_write_failure_returns_error(self):
        modules = {"camera_health": self.health, "vision_anomaly": self.anomaly}
        with mock.patch.dict(sys.modules, modules), mock.patch.object(
            Path, "write_text", side_effect=OSError("disk full")
        ):
            report = image_check.run_image_check(self.capture, self.refs, self.report)
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "report_write")
        self.assertIn("disk full", report["report_write_error"])
        self.assertEqual(report["error"], report["report_write_error"])

    def test_report_directory_failure_returns_error(self):
        modules = {"camera_health": self.health, "vision_anomaly": self.anomaly}
        with mock.patch.dict(sys.modules, modules), mock.patch.object(
            Path, "mkdir", side_effect=PermissionError("denied")
        ):
            report = image_check.run_image_check(self.capture, self.refs, self.report)
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "report_write")
        self.assertIn("denied", report["report_write_error"])

    def test_report_write_failure_keeps_detection_error(self):
        modules = {"camera_health": self.health, "vision_anomaly": self.anomaly}
        self.anomaly.detect_anomalies.side_effect = ValueError("bad profile")
        with mock.patch.dict(sys.modules, modules), mock.patch.object(
            Path, "write_text", side_effect=OSError("disk full")
        ):
            report = image_check.run_image_check(self.capture, self.refs, self.report)
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "vision_anomaly")
        self.assertIn("bad profile", report["error"])
        self.assertIn("disk full", report["report_write_error"])

    def test_empty_detector_results_are_errors(self):
        self.health.check_stream.return_value.to_dict.return_value = {"by_frame": []}
        report = self.compare()
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "camera_health")
        self.assertIn("by_frame", report["error"])
        self.anomaly.detect_anomalies.assert_not_called()

        self.health.check_stream.return_value.to_dict.return_value = {"by_frame": [self.frame]}
        self.anomaly.detect_anomalies.return_value.to_dict.return_value = {"results": []}
        report = self.compare()
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "vision_anomaly")
        self.assertIn("results", report["error"])

    def test_malformed_detector_responses_are_errors(self):
        for payload in ({"by_frame": {}}, {"by_frame": [{}]}, {"by_frame": [{"ok": "yes"}]}):
            with self.subTest(payload=payload):
                self.health.check_stream.return_value.to_dict.return_value = payload
                report = self.compare()
                self.assertEqual(report["verdict"], "ERROR")
                self.assertEqual(report["error_stage"], "camera_health")
                self.assertIn("by_frame", report["error"])

    def test_unprovisioned_references_are_skipped(self):
        missing = Path(self.root) / "missing" / "ref.png"
        modules = {"camera_health": self.health, "vision_anomaly": self.anomaly}
        with mock.patch.dict(sys.modules, modules):
            report = image_check.run_image_check(self.capture, [str(missing)], self.report)
        self.assertEqual(report["verdict"], "SKIP")
        self.assertIn("reason", report)
        self.assertFalse(self.health.check_stream.called)
        self.assertFalse(self.anomaly.detect_anomalies.called)
        self.assertEqual(json.loads(self.report.read_text()), report)

    def test_skip_report_write_failure_is_error(self):
        missing = Path(self.root) / "missing" / "ref.png"
        modules = {"camera_health": self.health, "vision_anomaly": self.anomaly}
        with mock.patch.dict(sys.modules, modules), mock.patch.object(
            Path, "write_text", side_effect=OSError("disk full")
        ):
            report = image_check.run_image_check(self.capture, [str(missing)], self.report)
        self.assertEqual(report["verdict"], "ERROR")
        self.assertEqual(report["error_stage"], "report_write")
        self.assertIn("disk full", report["report_write_error"])

    def test_skip_does_not_hide_output_conflict(self):
        missing = Path(self.root) / "missing" / "ref.png"
        with self.assertRaisesRegex(ValueError, "conflicts"):
            image_check.run_image_check(self.capture, [str(missing)], missing)

    def test_references_unprovisioned_when_missing_or_empty(self):
        root = Path(self.root)
        empty = root / "empty"
        empty.mkdir()
        self.assertTrue(image_check.references_unprovisioned([str(root / "missing" / "a.png")]))
        self.assertTrue(image_check.references_unprovisioned([str(empty / "a.png")]))
        self.assertTrue(image_check.references_unprovisioned(
            [str(root / "missing" / "a.png"), str(empty / "a.png")]))

    def test_references_unprovisioned_requires_all_directories_empty(self):
        root = Path(self.root)
        empty = root / "empty2"
        empty.mkdir()
        populated = root / "populated"
        populated.mkdir()
        (populated / "other.png").write_bytes(b"x")
        self.assertFalse(image_check.references_unprovisioned(
            [str(empty / "a.png"), str(populated / "a.png")]))

    def test_references_unprovisioned_false_when_directory_unreadable(self):
        with mock.patch.object(Path, "iterdir", side_effect=PermissionError("denied")):
            self.assertFalse(image_check.references_unprovisioned(
                [str(Path(self.root) / "unreadable" / "a.png")]))

    @unittest.skipIf(jsonschema is None, "jsonschema is not installed")
    def test_schema_rejects_blank_reference_paths(self):
        validator = jsonschema.Draft202012Validator(discovery.load_schema())
        case = {"tests": {"capture": {"harness": "pytest"}}}
        self.assertEqual(list(validator.iter_errors(case)), [])
        for blank in (" ", "\t", " \t "):
            with self.subTest(blank=blank):
                case["tests"]["capture"]["image_check"] = {"reference_images": [blank]}
                self.assertTrue(list(validator.iter_errors(case)))

    def test_reference_paths_reach_pytest(self):
        paths = [str(self.refs[0]), "imgcheck/a.png"]
        config = {"image_check": {"reference_images": paths}, "harness": "pytest"}
        path = self.write("testcase.yaml", json.dumps({"tests": {"capture": config}}))
        instance, = discovery.parse_testcase_file(path, self.root)
        expected = {"reference_images": [str(self.refs[0]), str(Path(self.root) / paths[1])]}
        self.assertEqual(json.loads(plugin_env(instance, None)[ENV_IMAGE_CHECK]), expected)

    def test_absolute_reference_path_is_preserved(self):
        config = {"image_check": {"reference_images": [str(self.refs[0])]}, "harness": "pytest"}
        path = self.write("testcase.yaml", json.dumps({"tests": {"capture": config}}))
        instance, = discovery.parse_testcase_file(path, self.root)
        self.assertEqual(
            json.loads(plugin_env(instance, None)[ENV_IMAGE_CHECK]),
            {"reference_images": [str(self.refs[0])]})

    def test_obsolete_and_invalid_configs_rejected(self):
        configs = [{"baseline": {"enable": False}}, {"reference_image": "a"},
                   {"reference_images": []}, {"reference_images": ["a", " "]}]
        for config in configs:
            with self.subTest(config=config):
                case = {"image_check": config, "harness": "pytest"}
                path = self.write("testcase.yaml", json.dumps({"tests": {"capture": case}}))
                with self.assertRaises(DiscoveryError):
                    discovery.parse_testcase_file(path, self.root)


if __name__ == "__main__":
    unittest.main()
