# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Tests for the process-wide PPK2 port reservation registry."""

from __future__ import annotations

import threading
import time
import unittest
from types import SimpleNamespace
from unittest import mock

from _support import LabTestCase
from _support import serial_port_for_test

from lab.instruments.ppk2 import Ppk2Busy
from lab.instruments.ppk2 import Ppk2Options
from lab.instruments.ppk2 import Ppk2Service
from lab.instruments.ppk2 import registry
from lab.instruments.ppk2 import service as service_module
from lab.instruments.ppk2.base import PPK2_FIXTURE
from lab.agent.usb_host.base import ComPort
from lab.agent.usb_host.base import UsbDevice
from lab.agent.usb_host.base import UsbHostOptions
from lab.agent.usb_host.errors import UsbHostPortForbidden
from lab.agent.usb_host.service import UsbHostService


CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: bench_a
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: ppk2
        ppk2:
          port: auto
          voltage_mv: 3300
  - id: bench_b
    platform: eh-lb563
    console:
      port: {serial_port_for_test(30)}
    connections:
      - fixture: usb_host
"""

EXPLICIT_CONFIG = f"""
runner:
  name: test-runner
  host: 127.0.0.1
  port: 0
  console_poll: 0.01

testbed:
  - id: bench_a
    platform: sf32lb52-lcd_n16r8
    console:
      port: {serial_port_for_test(13)}
    connections:
      - fixture: ppk2
        ppk2:
          port: COM7
          voltage_mv: 3300
"""


class FakePpk2Service:
    """A PPK2 service that reports whichever ports the test sets."""

    name = "fake"
    supported = True

    def __init__(self) -> None:
        self.ports = ()

    def capabilities(self):
        return {"supported": True, "port": self.ports[0] if self.ports else None}

    def claim(self):
        self.ports = ("COM7", "COM8")

    def release_claim(self):
        pass

    def shutdown(self):
        pass

    def status(self):
        return {"port": self.ports[0] if self.ports else None}

    def ppk2_reserved_ports(self):
        return self.ports


class FakeUsbBackend:
    def __init__(self, devices) -> None:
        self.devices = list(devices)

    def capabilities(self):
        return {"supported": True}

    def enumerate(self):
        return list(self.devices)

    def volumes(self):
        return []


class FakeSerialHandle:
    def __init__(self) -> None:
        self.dtr = False
        self.rts = False

    def read(self, size):
        time.sleep(0.005)
        return b""

    def write(self, data):
        return len(data)

    def close(self):
        pass


class FakePpk2Backend:
    """A PPK2 backend with two interfaces and a recorded call list."""

    name = "fake"
    supported = True

    def __init__(self, ports=("COM7", "COM8")) -> None:
        self.ports = tuple(ports)
        self.calls = []

    def capabilities(self):
        return {
            "supported": True,
            "port": self.ports[0] if self.ports else None,
            "ports": [{"port": port} for port in self.ports],
        }

    def open(self):
        self.calls.append("open")

    def close(self):
        self.calls.append("close")

    def power_on(self):
        self.calls.append("on")

    def power_off(self):
        self.calls.append("off")

    def set_voltage(self, voltage_mv):
        self.calls.append(("voltage", voltage_mv))
        return 1


class SlowOpenBackend(FakePpk2Backend):
    """A supply whose ``open`` blocks until the test lets it finish."""

    def __init__(self, *args, **kwargs) -> None:
        super().__init__(*args, **kwargs)
        self.open_entered = threading.Event()
        self.open_release = threading.Event()

    def open(self):
        self.calls.append("open")
        self.open_entered.set()
        self.open_release.wait(5.0)


class TestRegistry(unittest.TestCase):
    def setUp(self) -> None:
        registry.reset()
        self.addCleanup(registry.reset)

    def test_static_and_dynamic_entries_are_unioned(self):
        registry.declare("a", ["COM1"])
        registry.reserve("b", ["COM2", "COM3"])
        self.assertEqual(registry.reserved(), ("COM1", "COM2", "COM3"))

    def test_reserve_replaces_only_its_own_source(self):
        registry.reserve("a", ["COM7", "COM8"])
        registry.reserve("b", ["COM9", "COM10"])
        registry.reserve("a", ["COM11"])

        reserved = registry.reserved()
        self.assertIn("COM11", reserved)
        self.assertIn("COM9", reserved)
        self.assertNotIn("COM7", reserved)
        self.assertNotIn("COM8", reserved)

    def test_clear_drops_static_and_dynamic_entries(self):
        registry.declare("a", ["COM1"])
        registry.reserve("a", ["COM2"])
        registry.clear("a")
        self.assertEqual(registry.reserved(), ())

    def test_normalization_is_case_insensitive_only_on_windows(self):
        prefix = "\\\\.\\"
        with mock.patch.object(
            registry, "os", SimpleNamespace(name="nt")
        ):
            self.assertEqual(
                registry.normalize_port(" com7 "), "COM7"
            )
            self.assertEqual(
                registry.normalize_port(prefix + "COM10"), "COM10"
            )
            self.assertEqual(
                registry.normalize_port(prefix + "com10"), "COM10"
            )
            self.assertEqual(
                registry.normalize_port(prefix + "COM10"),
                registry.normalize_port("COM10"),
            )
        with mock.patch.object(
            registry, "os", SimpleNamespace(name="posix")
        ):
            self.assertEqual(registry.normalize_port("ttyACM0"), "ttyACM0")
            self.assertEqual(
                registry.normalize_port(prefix + "COM10"),
                prefix + "COM10",
            )


class TestUsbHostReservation(LabTestCase):
    def device(self):
        return UsbDevice(
            key="k",
            com_ports=(
                ComPort("COM7"),
                ComPort("COM8"),
                ComPort("COM9"),
            ),
        )

    def usb_service(self):
        service = UsbHostService(
            FakeUsbBackend([self.device()]),
            serial_factory=lambda port, baud: FakeSerialHandle(),
        )
        self.addCleanup(service.close_all)
        return service

    def test_a_port_reserved_by_a_ppk2_is_forbidden(self):
        registry.reserve("bench_a", ["COM7", "COM8"])
        service = self.usb_service()
        with self.assertRaises(UsbHostPortForbidden):
            service.open_serial("k", "COM8")

    def test_windows_forbidden_ports_ignore_prefix_and_case(self):
        device = UsbDevice(key="k", com_ports=(ComPort("COM8"),))
        with mock.patch.object(registry, "os", SimpleNamespace(name="nt")):
            service = UsbHostService(
                FakeUsbBackend([device]),
                forbidden_ports=["\\\\.\\COM8"],
                serial_factory=lambda port, baud: FakeSerialHandle(),
            )
            self.addCleanup(service.close_all)
            with self.assertRaises(UsbHostPortForbidden):
                service.open_serial("k", "COM8")
        with mock.patch.object(registry, "os", SimpleNamespace(name="nt")):
            service = UsbHostService(
                FakeUsbBackend([device]),
                UsbHostOptions(exclude_ports=("COM8",)),
                serial_factory=lambda port, baud: FakeSerialHandle(),
            )
            self.addCleanup(service.close_all)
            with self.assertRaises(UsbHostPortForbidden):
                service.open_serial("k", "\\\\.\\COM8")

    def test_posix_forbidden_ports_keep_case_sensitivity(self):
        device = UsbDevice(
            key="k",
            com_ports=(ComPort("COM8"), ComPort("com8")),
        )
        with mock.patch.object(registry, "os", SimpleNamespace(name="posix")):
            service = UsbHostService(
                FakeUsbBackend([device]),
                forbidden_ports=["COM8"],
                serial_factory=lambda port, baud: FakeSerialHandle(),
            )
            self.addCleanup(service.close_all)
            payload = service.open_serial("k", "com8")
        self.assertEqual(payload["port"], "com8")

    def test_a_replugged_device_replaces_the_old_ports(self):
        registry.reserve("bench_a", ["COM7", "COM8"])
        service = self.usb_service()
        with self.assertRaises(UsbHostPortForbidden):
            service.open_serial("k", "COM7")

        registry.reserve("bench_a", ["COM9", "COM10"])
        opened = service.open_serial("k", "COM7")
        self.assertEqual(opened["port"], "COM7")
        with self.assertRaises(UsbHostPortForbidden):
            service.open_serial("k", "COM9")

    def test_an_injected_callback_replaces_the_global_registry(self):
        registry.reserve("bench_a", ["COM7"])
        service = UsbHostService(
            FakeUsbBackend([self.device()]),
            serial_factory=lambda port, baud: FakeSerialHandle(),
            reserved_ports=lambda: ["COM8"],
        )
        self.addCleanup(service.close_all)
        self.assertEqual(
            service.open_serial("k", "COM7")["port"], "COM7"
        )
        with self.assertRaises(UsbHostPortForbidden):
            service.open_serial("k", "COM8")


class TestPortArbitration(LabTestCase):
    """usb_host and a PPK2 claim never open the same interface concurrently.

    Both sides hold :func:`registry.arbitration` across "check the port and
    open it", and a usb_host session's ports are visible to a claim through
    :func:`registry.open_ports`, so neither can register after the other has
    already opened.
    """

    def setUp(self) -> None:
        super().setUp()
        registry.reset()
        self.addCleanup(registry.reset)
        with service_module._DEVICE_LOCK:
            service_module._DEVICE_OWNERS.clear()

    @staticmethod
    def usb_device():
        return UsbDevice(
            key="k",
            com_ports=(
                ComPort("COM7"),
                ComPort("COM8"),
                ComPort("COM9"),
            ),
        )

    def usb_service(self, opened=None):
        def factory(port, baud):
            if opened is not None:
                opened.append(port.upper())
            return FakeSerialHandle()

        service = UsbHostService(
            FakeUsbBackend([self.usb_device()]), serial_factory=factory
        )
        self.addCleanup(service.close_all)
        return service

    def ppk2_service(self, backend=None):
        service = Ppk2Service(
            backend or FakePpk2Backend(),
            Ppk2Options(port="COM7", voltage_mv=3300),
            testbed_id="bench_a",
        )
        self.addCleanup(service.shutdown)
        return service

    def test_a_usb_session_is_recorded_and_cleared_on_close(self):
        service = self.usb_service()
        self.assertEqual(registry.open_ports(), ())
        token = service.open_serial("k", "COM8")["token"]
        self.assertIn(registry.normalize_port("COM8"), registry.open_ports())

        service.close_serial(token)
        self.assertEqual(registry.open_ports(), ())

    def test_close_all_clears_every_port_it_released(self):
        service = self.usb_service()
        service.open_serial("k", "COM7")
        service.open_serial("k", "COM8")
        self.assertEqual(len(registry.open_ports()), 2)

        service.close_all()
        self.assertEqual(registry.open_ports(), ())

    def test_a_claim_is_busy_when_usb_host_already_holds_an_interface(self):
        usb = self.usb_service()
        usb.open_serial("k", "COM8")
        backend = FakePpk2Backend()

        with self.assertRaises(Ppk2Busy) as caught:
            self.ppk2_service(backend).claim()

        self.assertIn("usb_host", str(caught.exception))
        self.assertEqual(backend.calls.count("open"), 0)

    def test_usb_host_opens_neither_interface_after_a_claim(self):
        service = self.ppk2_service()
        service.claim()
        opened = []
        usb = self.usb_service(opened=opened)

        for port in ("COM7", "COM8"):
            with self.subTest(port=port):
                with self.assertRaises(UsbHostPortForbidden):
                    usb.open_serial("k", port)
        self.assertEqual(opened, [])
        self.assertEqual(usb.sessions.tokens(), [])

    def test_a_usb_open_cannot_slip_between_the_claim_and_its_reservation(self):
        backend = SlowOpenBackend()
        service = self.ppk2_service(backend)
        # LIFO cleanup: let the blocked open finish before shutdown joins it.
        self.addCleanup(backend.open_release.set)
        opened = []
        usb = self.usb_service(opened=opened)

        claimed = []

        def claim():
            try:
                service.claim()
                claimed.append(True)
            except Exception as exc:  # noqa: BLE001 - asserted below
                claimed.append(exc)

        worker = threading.Thread(target=claim, daemon=True)
        self.addCleanup(worker.join, 5)
        worker.start()
        self.assertTrue(backend.open_entered.wait(2.0), "the claim never opened")

        outcome = {}

        def open_usb():
            try:
                outcome["payload"] = usb.open_serial("k", "COM7")
            except Exception as exc:  # noqa: BLE001 - asserted below
                outcome["error"] = exc

        usb_worker = threading.Thread(target=open_usb, daemon=True)
        self.addCleanup(usb_worker.join, 5)
        usb_worker.start()
        # The claim holds the arbitration lock across its open: the usb open
        # must wait, and must not have touched the port meanwhile.
        usb_worker.join(0.2)
        self.assertTrue(
            usb_worker.is_alive(),
            "the usb open ran while the claim had not yet reserved the ports",
        )
        self.assertEqual(opened, [])

        backend.open_release.set()
        worker.join(5.0)
        usb_worker.join(5.0)
        self.assertEqual(claimed, [True])
        self.assertIsInstance(outcome.get("error"), UsbHostPortForbidden)
        self.assertEqual(opened, [])


class TestRuntimeRegistration(LabTestCase):
    def test_an_explicit_port_is_reserved_from_construction(self):
        from lab.agent.testbed import TestBedRuntime

        testbed = self.make_config(EXPLICIT_CONFIG).testbeds[0]
        runtime = TestBedRuntime(testbed)
        self.addCleanup(runtime.host_shutdown)
        self.assertIn(registry.normalize_port("COM7"), registry.reserved())

        runtime.host_shutdown()
        self.assertEqual(registry.reserved(), ())

    def test_claim_registers_both_interfaces_and_replug_replaces_them(self):
        from lab.agent.testbed import TestBedRuntime

        config = self.make_config(CONFIG)
        ppk2 = FakePpk2Service()
        runtime = TestBedRuntime(
            config.testbeds[0],
            host_factories={PPK2_FIXTURE: lambda testbed: ppk2},
        )
        self.addCleanup(runtime.host_shutdown)
        runtime.allocate("holder", [PPK2_FIXTURE])

        usb = UsbHostService(
            FakeUsbBackend(
                [
                    UsbDevice(
                        key="k",
                        com_ports=(
                            ComPort("COM7"),
                            ComPort("COM8"),
                            ComPort("COM9"),
                        ),
                    )
                ]
            ),
            serial_factory=lambda port, baud: FakeSerialHandle(),
        )
        self.addCleanup(usb.close_all)
        with self.assertRaises(UsbHostPortForbidden):
            usb.open_serial("k", "COM8")

        ppk2.ports = ("COM9", "COM10")
        runtime.host_call(PPK2_FIXTURE, lambda service: None)
        self.assertEqual(usb.open_serial("k", "COM7")["port"], "COM7")
        with self.assertRaises(UsbHostPortForbidden):
            usb.open_serial("k", "COM9")


class TestServiceReservedPorts(LabTestCase):
    def test_all_interfaces_and_the_open_port_are_returned(self):
        class Backend:
            name = "fake"
            supported = True

            def capabilities(self):
                return {
                    "supported": True,
                    "port": "COM7",
                    "ports": [
                        {"port": "COM7", "description": "a"},
                        {"port": "COM8", "description": "b"},
                    ],
                }

            def close(self):
                pass

        service = Ppk2Service(Backend(), None, testbed_id="tb_01")
        self.addCleanup(service.shutdown)
        self.assertEqual(
            service.ppk2_reserved_ports(), ("COM7", "COM8")
        )


if __name__ == "__main__":
    unittest.main()
