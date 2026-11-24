# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0

"""Hardware checks for example/rt_device/gpu/render_list_mode."""

import time

import pytest

SCENE = r"Showing scene (\d+)"

MIN_GAP_S = 4.0   # the loop targets 10 s per scene; anything faster is not the timer
MAX_GAP_S = 20.0  # and a much longer gap means the renderer stalled

STATE = {}

def _require(key):
    if not STATE.get(key):
        pytest.skip("earlier step did not pass, skipping")

def _scene(dut, number, timeout):
    text = dut.expect(SCENE, timeout=timeout)
    found = int(text.split()[-1])
    assert found == number, "expected scene %d, the device printed %d" % (number, found)

def test_the_demo_comes_up(dut):
    dut.expect("__main start", timeout=90)
    dut.expect(r"drv_gpu opened", timeout=30)
    dut.expect(r"Found lcd \S+ id:[0-9a-fA-F]+", timeout=30)
    dut.expect("generate_image start", timeout=30)
    dut.expect("generate_image done", timeout=60)
    dut.expect(r"display on", timeout=30)
    STATE["up"] = True

def test_the_first_scene_is_shown(dut):
    _require("up")
    _scene(dut, 1, timeout=60)
    STATE["scene1"] = True

def test_the_scene_advances_on_the_timer(dut):
    _require("scene1")
    started = time.monotonic()
    _scene(dut, 2, timeout=60)
    gap = time.monotonic() - started
    assert MIN_GAP_S <= gap <= MAX_GAP_S, (
        "scene 2 followed scene 1 after %.1f s, outside the %.0f..%.0f s window "
        "the ten-second loop implies" % (gap, MIN_GAP_S, MAX_GAP_S)
    )
    STATE["scene2"] = True

def test_the_loop_keeps_producing_frames(dut):
    _require("scene2")
    _scene(dut, 3, timeout=60)
    STATE["scene3"] = True
