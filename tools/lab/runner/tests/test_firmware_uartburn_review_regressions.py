# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Regression tests for literal INI values and UARTburn gzip selection."""

import json
import os
import unittest

from _support import SdkTestCase

from lab.runner import firmware


class TestFirmwareUartburnReviewRegressions(SdkTestCase):
    def ini(self, image):
        return self.write(
            "build/downfile.ini",
            f"[FILE_INFO]\nDEV_TYPE=SF32LB52\nFILE_NAME_1={image}\n",
        )

    def test_percent_characters_are_literal(self):
        for image in (r"output\100%.bin", r"output\%(name)s.bin"):
            with self.subTest(image=image):
                self.assertEqual(
                    firmware.read_uartburn_ini(self.ini(image)),
                    ("SF32LB52", [image]),
                )

    def test_only_downfile_images_get_automatic_gzip_companions(self):
        build = self.mkdir("build")
        self.ini(r"output\uart.bin")
        self.write("build/download.jlink", "loadbin probe.bin 0x12000000\n")
        self.write(
            "build/sftool_param.json",
            json.dumps({"write_flash": {"files": [{"path": "serial.bin"}]}}),
        )
        for image in ("output/uart.bin", "probe.bin", "serial.bin"):
            self.write("build/" + image, "image")
            self.write("build/" + image + "_gzip", "compressed")
        self.assertEqual(
            set(firmware.collect(build)),
            {"download.jlink", "sftool_param.json", "downfile.ini",
             "probe.bin", "serial.bin", "output/uart.bin", "output/uart.bin_gzip"},
        )

    def test_other_manifests_without_downfile_do_not_add_gzip(self):
        build = self.mkdir("build")
        self.write("build/main.bin", "image")
        self.write("build/main.bin_gzip", "compressed")
        manifests = {
            "download.jlink": "loadbin main.bin 0x12000000\n",
            "sftool_param.json": json.dumps(
                {"write_flash": {"files": [{"path": "main.bin"}]}}
            ),
        }
        for name, content in manifests.items():
            with self.subTest(manifest=name):
                manifest_path = self.write("build/" + name, content)
                self.assertNotIn("main.bin_gzip", firmware.collect(build))
                os.remove(manifest_path)

    def test_downfile_does_not_require_optional_gzip(self):
        build = self.mkdir("build")
        self.ini("main.bin")
        self.write("build/main.bin", "image")
        self.assertEqual(firmware.collect(build), ["downfile.ini", "main.bin"])


if __name__ == "__main__":
    unittest.main()
