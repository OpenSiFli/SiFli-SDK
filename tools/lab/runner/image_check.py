# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Run the camera-health and vision-anomaly checks on one captured frame."""

import json
import os
import time
from collections.abc import Mapping
from pathlib import Path

from .harness.pytest import ENV_IMAGE_CHECK


def prepare_image_check(output_paths, reference_images=None):
    """Resolve references and protect them before writing any capture output.

    Supply one output path or an iterable of all planned output paths.
    Pass a reference path or list/tuple of paths to override the runner.
    Relative script paths use the working directory. The runner has already
    resolved YAML paths against the testcase directory. Return absolute paths
    in input order, or None when neither source requests a check.
    """
    source = "reference_images"
    if reference_images is None:
        raw = os.environ.get(ENV_IMAGE_CHECK)
        if raw is None:
            return None
        source = ENV_IMAGE_CHECK
        try:
            config = json.loads(raw)
        except json.JSONDecodeError as exc:
            raise ValueError(f"Invalid JSON in {source}: {exc}") from exc
        if not isinstance(config, dict) or set(config) != {"reference_images"}:
            raise ValueError(f"{source} requires reference_images")
        reference_images = config["reference_images"]
    elif isinstance(reference_images, (str, Path)):
        reference_images = [reference_images]

    if not isinstance(reference_images, (list, tuple)) or not reference_images or not all(
        isinstance(path, (str, Path)) and str(path).strip() for path in reference_images
    ):
        raise ValueError(f"{source} requires a non-empty list of image paths")
    references = [str(Path(path).resolve()) for path in reference_images]
    if isinstance(output_paths, (str, Path)):
        output_paths = (output_paths,)
    check_output_paths(references, tuple(output_paths))
    return references


def references_unprovisioned(reference_images):
    """Whether every reference's parent directory is missing or empty.

    A directory that exists but cannot be read counts as provisioned, so the
    check runs and reports the input error rather than hiding it.
    """
    directories = {Path(value).parent for value in reference_images}
    if not directories:
        return False
    for directory in directories:
        try:
            if next(directory.iterdir(), None) is not None:
                return False
        except FileNotFoundError:
            pass
        except OSError:
            return False
    return True


def check_output_paths(reference_images, output_paths):
    """Reject output paths that would overwrite a reference, including aliases."""
    for value in reference_images:
        reference = Path(value).resolve()
        for output in map(Path, output_paths):
            if output.resolve() == reference or (
                reference.exists() and output.exists() and output.samefile(reference)
            ):
                raise ValueError(f"Reference image conflicts with capture output: {output}")


def _frame_verdict(response, detector, frames_key, verdict_key):
    if not isinstance(response, Mapping):
        raise ValueError(f"{detector} response must be an object")
    frames = response.get(frames_key)
    if not isinstance(frames, list) or not frames:
        raise ValueError(f"{detector}.{frames_key} must be a non-empty list")
    if not isinstance(frames[0], Mapping):
        raise ValueError(f"{detector}.{frames_key}[0] must be an object")
    verdict = frames[0].get(verdict_key)
    if not isinstance(verdict, bool):
        raise ValueError(f"{detector}.{frames_key}[0].{verdict_key} must be a boolean")
    return verdict


def _write_report(report, destination):
    """Persist the report, turning a write failure into an ERROR result."""
    try:
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(report, indent=2), encoding="utf-8")
    except OSError as exc:
        report["verdict"] = "ERROR"
        report["report_write_error"] = f"{destination}: {type(exc).__name__}: {exc}"
        report.setdefault("error_stage", "report_write")
        report.setdefault("error", report["report_write_error"])


def run_image_check(captured, reference_images, report_path):
    """Check health against the first normal frame, then fit on all normal frames.

    A checkout without the fixtures records ``SKIP`` and loads neither detector,
    so a capture case can still validate the frame it captured. SKIP is decided
    before the captured image is opened, so validating that image stays the
    caller's responsibility.
    """
    captured = Path(captured).resolve()
    references = [str(Path(path).resolve()) for path in reference_images]
    destination = Path(report_path)
    check_output_paths([captured, *references], [destination])
    started = time.monotonic()
    report = {
        "captured": str(captured),
        "reference_images": references,
        "reference_count": len(references),
        "fit_input_count": 0,
        "verdict": "ERROR",
        "camera_health": None,
        "vision_anomaly": None,
        "sensitivity": 3.0,
        "versions": {},
    }
    if references_unprovisioned(references):
        report["verdict"] = "SKIP"
        report["reason"] = "reference images are not provisioned"
        report["elapsed_seconds"] = time.monotonic() - started
        _write_report(report, destination)
        return report

    stage = "input"
    try:
        from PIL import Image

        if not references:
            raise ValueError("reference_images requires at least one image")
        for path in references:
            with Image.open(path) as image:
                image.load()
        with Image.open(captured) as image:
            image.load()

        stage = "camera_health"
        import camera_health

        report["versions"]["camera-health"] = camera_health.__version__
        health = camera_health.check_stream([str(captured)], reference=references[0]).to_dict()
        report["camera_health"] = health
        ok = _frame_verdict(health, "camera-health", "by_frame", "ok")
        if not ok:
            report["verdict"] = "FAIL"
        else:
            stage = "vision_anomaly"
            import vision_anomaly

            report["versions"]["vision-anomaly"] = vision_anomaly.__version__
            fit_images = references * 6 if len(references) == 1 else references
            report["fit_input_count"] = len(fit_images)
            anomaly = vision_anomaly.detect_anomalies(
                fit_images, [str(captured)], sensitivity=report["sensitivity"]
            ).to_dict()
            report["vision_anomaly"] = anomaly
            anomalous = _frame_verdict(anomaly, "vision-anomaly", "results", "anomalous")
            report["verdict"] = "FAIL" if anomalous else "PASS"
    except Exception as exc:  # Both detectors and image codecs use library-specific exceptions.
        report["error_stage"] = stage
        report["error"] = f"{type(exc).__name__}: {exc}"
        if isinstance(exc, ImportError):
            report["error"] += "; install the missing package in the active SDK Python environment"

    report["elapsed_seconds"] = time.monotonic() - started
    _write_report(report, destination)
    return report
