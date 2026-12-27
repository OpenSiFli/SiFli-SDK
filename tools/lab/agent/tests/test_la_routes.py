# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""HTTP tests for the logic-analyzer routes.

The server runs for real on an ephemeral port over a fake backend, so routing,
the allocation gate, artifact base64 and the error-to-status mapping are the
production paths.
"""

from __future__ import annotations

import base64
import os
import unittest

import _support  # noqa: F401 - puts tools/ on sys.path

from lab.instruments.logic_analyzer import LogicAnalyzerService
from lab.instruments.logic_analyzer.base import LA_FIXTURE
from test_logic_analyzer_service import FakeLaBackend
from test_logic_analyzer_service import LA_CONFIG
from test_logic_analyzer_service import OPTIONS
from test_server import ServerTestCase


class LaServerTestCase(ServerTestCase):
    """A real server over a fake analyzer backend."""

    config_yaml = LA_CONFIG

    def setUp(self):
        super().setUp()
        self.backend = self.backend_class()
        self.service = LogicAnalyzerService(
            self.backend,
            OPTIONS,
            testbed_id="tb_la",
            artifact_dir=os.path.join(self.root, "artifacts"),
        )
        self.addCleanup(self.service.shutdown)
        for runtime in self.manager._runtimes.values():
            runtime.set_host_factory(LA_FIXTURE, lambda testbed: self.service)

    backend_class = FakeLaBackend

    def allocate_la(self):
        return self.board_of(
            self.allocate(testbed_id="tb_la", fixtures=["logic_analyzer"])
        )

    def arm(self, **overrides):
        body = {"channels": ["D0", "D1"], "samplerate": 1000, "time_s": 0.5}
        body.update(overrides)
        status, payload = self.request(
            "POST", "/testbed/tb_la/la/arm", body
        )
        self.assertEqual(status, 200, payload)
        return payload["token"]


class TestLaGating(LaServerTestCase):
    def test_capabilities_answer_without_an_allocation(self):
        status, payload = self.request("GET", "/testbed/tb_la/la/capabilities")
        self.assertEqual(status, 200, payload)
        self.assertTrue(payload["supported"])
        self.assertEqual(payload["driver"], "fake")

    def test_arm_without_an_allocation_is_a_409(self):
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {"channels": ["D0"], "samplerate": 1000, "time_s": 0.1},
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "not_allocated")

    def test_arm_without_the_fixture_is_a_409(self):
        self.allocate(testbed_id="tb_la")
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {"channels": ["D0"], "samplerate": 1000, "time_s": 0.1},
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "fixture_not_requested")


class TestLaCapture(LaServerTestCase):
    def test_arm_wait_artifact_and_close(self):
        self.allocate_la()
        token = self.arm()

        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=5"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["state"], "done")
        self.assertEqual(payload["summary"]["samples"], 4800)
        self.assertEqual(payload["artifacts"]["sr"], "capture.sr")

        status, payload = self.request(
            "GET",
            f"/testbed/tb_la/la/{token}/artifact?name=sr&offset=0&length=3",
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(base64.b64decode(payload["data"]), b"SRD")

        status, payload = self.request(
            "POST", f"/testbed/tb_la/la/{token}/close"
        )
        self.assertEqual(status, 200, payload)
        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=1"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")

    def test_decode_merges_annotations(self):
        self.allocate_la()
        token = self.arm()
        self.request("GET", f"/testbed/tb_la/la/{token}/wait?timeout=5")
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/decode",
            {"token": token, "stack": [{"id": "usb_packet"}]},
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["annotations"]["usb_packet"]["total"], 2)
        self.assertIn("decode", payload["artifacts"])

    def test_stop_ends_a_running_capture(self):
        self.allocate_la()
        self.backend.polls_running = 1000
        token = self.arm()
        status, payload = self.request(
            "POST", f"/testbed/tb_la/la/{token}/stop"
        )
        self.assertEqual(status, 200, payload)
        self.assertEqual(payload["state"], "stopped")

    def test_wait_timeout_is_a_408_with_partial_artifacts(self):
        self.allocate_la()
        self.backend.polls_running = 1000
        token = self.arm()
        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=0.05"
        )
        self.assertEqual(status, 408)
        self.assertEqual(payload["code"], "timeout")
        self.assertEqual(payload["details"]["state"], "timed_out")
        self.assertIn("sr", payload["details"]["artifacts"])

    def test_a_nonzero_exit_is_a_503_capture_failed(self):
        self.allocate_la()
        self.backend.exit_code = 1
        token = self.arm()
        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=5"
        )
        self.assertEqual(status, 503, payload)
        self.assertEqual(payload["code"], "capture_failed")
        self.assertEqual(payload["details"]["summary"]["samples"], 4800)

    def test_arm_rejects_both_time_and_samples(self):
        self.allocate_la()
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {"channels": ["D0"], "samplerate": 1000, "time_s": 0.1, "samples": 10},
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_an_unknown_channel_is_a_capability_error(self):
        self.allocate_la()
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {"channels": ["D7"], "samplerate": 1000, "time_s": 0.1},
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "capability")

    def test_a_bad_trigger_mode_is_a_400_not_a_500(self):
        self.allocate_la()
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {
                "channels": ["D0"],
                "samplerate": 1000,
                "time_s": 0.1,
                "trigger": {"D0": "sideways"},
            },
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_a_bad_trigger_channel_is_a_400_not_a_500(self):
        self.allocate_la()
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {
                "channels": ["D0"],
                "samplerate": 1000,
                "time_s": 0.1,
                "trigger": {"1D0": "rising"},
            },
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_a_released_token_is_404_not_409(self):
        self.allocate_la()
        token = self.arm()
        self.request("GET", f"/testbed/tb_la/la/{token}/wait?timeout=5")
        self.request("POST", "/release", {"group": "tb_la"})
        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=1"
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")
        self.assertNotIn(token, payload["error"])

        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/decode",
            {"token": token, "stack": [{"id": "uart"}]},
        )
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "token_not_found")
        self.assertNotIn(token, payload["error"])

    def test_decode_rejects_empty_stack(self):
        self.allocate_la()
        token = self.arm()
        self.request("GET", f"/testbed/tb_la/la/{token}/wait?timeout=5")
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/decode",
            {"token": token, "stack": []},
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")

    def test_wait_rejects_negative_timeout_without_stopping_capture(self):
        self.allocate_la()
        self.backend.polls_running = 1000
        token = self.arm()
        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=-1"
        )
        self.assertEqual(status, 400)
        self.assertEqual(payload["code"], "bad_request")
        # The capture must still be running rather than killed by the bad wait.
        self.backend.polls_running = 0
        status, payload = self.request(
            "GET", f"/testbed/tb_la/la/{token}/wait?timeout=5"
        )
        self.assertEqual(status, 200)
        self.assertEqual(payload["state"], "done")

    def test_wrong_method_and_unknown_action(self):
        self.allocate_la()
        status, payload = self.request("GET", "/testbed/tb_la/la/arm")
        self.assertEqual(status, 405)
        self.assertEqual(payload["code"], "method_not_allowed")
        status, payload = self.request("GET", "/testbed/tb_la/la/nonsense")
        self.assertEqual(status, 404)
        self.assertEqual(payload["code"], "not_found")


class TestLaKingstVis(LaServerTestCase):
    backend_class = FakeLaBackend

    def setUp(self):
        super().setUp()
        self.backend.kingstvis = True

    def test_kingstvis_is_a_409(self):
        self.allocate_la()
        status, payload = self.request(
            "POST",
            "/testbed/tb_la/la/arm",
            {"channels": ["D0"], "samplerate": 1000, "time_s": 0.1},
        )
        self.assertEqual(status, 409)
        self.assertEqual(payload["code"], "busy")


if __name__ == "__main__":
    unittest.main()
