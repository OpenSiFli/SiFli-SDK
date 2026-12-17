#!/usr/bin/env python3
#
# SPDX-FileCopyrightText: 2026 HalfSweet
# SPDX-License-Identifier: Apache-2.0
"""Clock, FIFO and memory interactions between the PTM core and its environment."""

from __future__ import annotations

import dataclasses
import os
import sys
import unittest
from typing import List

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.realpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, HERE)

import ptmc_programs  # noqa: E402
from ptmc_programs import ccr  # noqa: E402
from ptmc_programs import d7_on_ch0  # noqa: E402
from ptmc_programs import icr  # noqa: E402

from ptmc.machine import interp  # noqa: E402
from ptmc.machine import isa  # noqa: E402
from ptmc.machine.env import BusReply  # noqa: E402
from ptmc.machine.env import BusRequest  # noqa: E402
from ptmc.machine.env import Environment  # noqa: E402
from ptmc.machine.env import Faulted  # noqa: E402
from ptmc.machine.env import Finished  # noqa: E402
from ptmc.machine.env import History  # noqa: E402
from ptmc.machine.env import Inputs  # noqa: E402
from ptmc.machine.env import ScriptedEnv  # noqa: E402
from ptmc.machine.env import Timeline  # noqa: E402
from ptmc.machine.env import Unfinished  # noqa: E402
from ptmc.machine.env import WindowClosed  # noqa: E402
from ptmc.machine.isa import Op  # noqa: E402
from ptmc.machine.isa import Reg  # noqa: E402
from ptmc.machine.isa import Rel  # noqa: E402
from ptmc.machine.isa import Shift  # noqa: E402
from ptmc.machine.isa import ShiftDir  # noqa: E402
from ptmc.machine.isa import WaitSrc  # noqa: E402
from ptmc.machine.params import OutR  # noqa: E402
from ptmc.machine.params import Params  # noqa: E402
from ptmc.machine.params import StallEffects  # noqa: E402
from ptmc.machine.params import Unmodelled  # noqa: E402
from ptmc.machine.state import Core  # noqa: E402
from ptmc.machine.state import EntryState  # noqa: E402
from ptmc.machine.state import IoConfig  # noqa: E402
from ptmc.machine.state import ShiftChannel  # noqa: E402

END = isa.Wait(WaitSrc.TRIG0, 0)
PULL8 = isa.Io(Shift(ShiftDir.PULL, 8))
ALWAYS = (Reg.ZERO, isa.Cond.EQ, Reg.ZERO)

#: 0: sample 8 channels, which pushes Y with the sample in its top byte; 1: back to 0
SAMPLE_LOOP = [isa.encode(PULL8), isa.encode(isa.Jmp(Rel(-1), *ALWAYS))]
SAMPLE_ICR = icr(ififo=1, iauto=1, irsh=1, ilimit=8)


class Probe(Environment):
    """Passes everything on to ``inner`` and keeps what it was shown."""

    def __init__(self, inner: Environment) -> None:
        self.inner = inner
        self.input_calls: List[tuple] = []
        self.bus_calls: List[tuple] = []
        self.views: List[History] = []
        self.peeked: List[str] = []

    def inputs(self, tick: int, past: History) -> Inputs:
        self.input_calls.append((tick, len(past)))
        self.views.append(past)
        try:
            past[tick]
            self.peeked.append(f"tick {tick} was readable in tick {tick}")
        except IndexError:
            pass
        return self.inner.inputs(tick, past)

    def bus(self, tick: int, request: BusRequest, past: History) -> BusReply:
        self.bus_calls.append((tick, len(past), request))
        return self.inner.bus(tick, request, past)


class Echo(Environment):
    """Drives the data pins with the number of words the core has pushed so far, as far as it can tell."""

    def inputs(self, tick: int, past: History) -> Inputs:
        return Inputs(pins=d7_on_ch0(sum(1 for obs in past if obs.ififo_pushed is not None)))

    def bus(self, tick: int, request: BusRequest, past: History) -> BusReply:
        return BusReply()


class CausalityTest(unittest.TestCase):
    def test_the_inputs_of_a_tick_are_asked_for_before_the_tick_exists(self):
        probe = Probe(ScriptedEnv())
        result = interp.run(SAMPLE_LOOP, 0, SAMPLE_ICR, 0, EntryState(), probe, 12)
        self.assertEqual(probe.input_calls, [(tick, tick) for tick in range(12)])
        self.assertEqual(probe.peeked, [])
        self.assertEqual(len(result.trace), 12)

    def test_a_view_that_is_kept_does_not_grow(self):
        probe = Probe(ScriptedEnv())
        result = interp.run(SAMPLE_LOOP, 0, SAMPLE_ICR, 0, EntryState(), probe, 12)
        for tick, view in enumerate(probe.views):
            with self.subTest(tick=tick):
                self.assertEqual(len(view), tick)
                self.assertEqual(tuple(view), result.trace[:tick])
                with self.assertRaises(IndexError):
                    view[tick]
                self.assertEqual(view[:], result.trace[:tick])
                self.assertEqual(view[-5:tick + 5], result.trace[max(tick - 5, 0):tick])

    def test_a_word_pushed_in_a_tick_reaches_the_pins_a_tick_later_at_the_earliest(self):
        # the core pushes in the ticks 0, 2, 4, 6.  In tick 2k the environment knows of k pushes: the word
        # pushed in that tick carries k and not k + 1
        result = interp.run(SAMPLE_LOOP, 0, SAMPLE_ICR, 0, EntryState(), Echo(), 8)
        self.assertEqual([(obs.tick, obs.ififo_pushed >> 24) for obs in result.trace if obs.ififo_pushed is not None],
                         [(0, 0), (2, 1), (4, 2), (6, 3)])
        self.assertEqual([obs.inputs.pins for obs in result.trace],
                         [d7_on_ch0(count) for count in (0, 1, 1, 2, 2, 3, 3, 4)])

    def test_the_record_of_a_tick_cannot_be_changed(self):
        result = interp.run(SAMPLE_LOOP, 0, SAMPLE_ICR, 0, EntryState(), ScriptedEnv(), 4)
        with self.assertRaises(dataclasses.FrozenInstanceError):
            result.trace[0].do = 1
        with self.assertRaises(dataclasses.FrozenInstanceError):
            result.trace[0].inputs.pins = 1
        self.assertIsInstance(result.trace, tuple)
        self.assertIsInstance(result.trace[0].ififo_taken, tuple)

    def test_a_bus_reply_can_follow_the_address_of_its_request(self):
        class Mirror(ScriptedEnv):
            def bus(self, tick, request, past):
                return BusReply(request.addr ^ 0xFFFFFFFF)

        program = [isa.encode(isa.Ldm(Reg.X, 0x20000010)), isa.encode(isa.Ldr(Reg.Y, Reg.X, 1)), isa.encode(END)]
        result = interp.run(program, ccr(end0=2), 0, 0, EntryState(), Mirror(), 8)
        # the word read in tick 0 is the base of the access of tick 1
        self.assertEqual([obs.bus.addr for obs in result.trace[:2]], [0x20000010, 0xDFFFFFF0])
        self.assertEqual((result.final.x, result.final.y), (0xDFFFFFEF, 0x2000000F))

    def test_a_bus_reply_can_follow_the_data_of_its_request(self):
        class OddIsAnError(ScriptedEnv):
            def bus(self, tick, request, past):
                return BusReply(error=bool(request.data & 1))

        program = [isa.encode(isa.Stm(Reg.X, 0x20000000)), isa.encode(END)]
        even = interp.run(program, ccr(end0=1), 0, 0, EntryState(x=2), OddIsAnError(), 8)
        self.assertEqual(even.outcome, Finished(2))
        odd = interp.run(program, ccr(end0=1), 0, 0, EntryState(x=3), OddIsAnError(), 8)
        self.assertEqual(odd.outcome, Faulted(0, 0))

    def test_a_bus_reply_sees_the_ticks_before_its_own_only(self):
        probe = Probe(ScriptedEnv(memory={0x20000000: 7}))
        program = [isa.encode(END), isa.encode(isa.Stm(Reg.X, 0x20000000)), isa.encode(isa.Ldm(Reg.Y, 0x20000000))]
        interp.run(program, ccr(end0=2), 0, 0, EntryState(x=9), probe, 8)
        self.assertEqual(probe.bus_calls, [(1, 1, BusRequest(0x20000000, 9)), (2, 2, BusRequest(0x20000000))])


class DeterminismTest(unittest.TestCase):
    DVP = ptmc_programs.words(ptmc_programs.DCMI_C, "core_code")

    def capture(self, env: Environment, entry: EntryState = EntryState(x=7), params: Params = Params()):
        return interp.run(self.DVP, ccr(rep=255, end0=9), icr(ififo=1, iauto=1, irsh=1), 0, entry, env, 136, params,
                          core=1, pub=(Reg.X, Reg.Y))

    def camera(self) -> ScriptedEnv:
        frames = ((0x11, 0x22, 0x33, 0x44), (0xA1, 0xA2, 0xA3, 0xA4))
        return ScriptedEnv(pins=ptmc_programs.dvp_pins(ptmc_programs.dvp_slots(*frames)), ififo_take={100: 1})

    def test_the_same_run_twice_gives_the_same_result(self):
        first = self.capture(self.camera())
        self.assertEqual(first, self.capture(self.camera()))
        self.assertEqual(first.trace, self.capture(self.camera()).trace)

    def test_an_environment_serves_any_number_of_runs(self):
        env = self.camera()
        self.assertEqual(self.capture(env), self.capture(env))

    def test_the_entry_state_and_the_parameters_are_the_only_other_inputs(self):
        base = self.capture(self.camera())
        self.assertNotEqual(base.trace, self.capture(self.camera(), entry=EntryState(x=8)).trace)
        self.assertNotEqual(base.trace, self.capture(self.camera(), params=Params(wait_cycles=2)).trace)

    def test_the_memory_of_a_scripted_environment_starts_over_with_each_run(self):
        # X = [A]; X = X + 1; [A] = X; Y = [A]
        program = [isa.encode(ins) for ins in (isa.Ldm(Reg.X, 0x20000000), isa.Set(Reg.X, Reg.X, Op.ADD, 1),
                                               isa.Stm(Reg.X, 0x20000000), isa.Ldm(Reg.Y, 0x20000000))]
        env = ScriptedEnv(memory={0x20000000: 5})
        first = interp.run(program, ccr(end0=3), 0, 0, EntryState(), env, 8)
        self.assertEqual((first.final.x, first.final.y), (6, 6))
        self.assertEqual(interp.run(program, ccr(end0=3), 0, 0, EntryState(), env, 8), first)


class TimelineTest(unittest.TestCase):
    def timeline(self, entry: EntryState = EntryState(), inp: ShiftChannel = ShiftChannel(),
                 out: ShiftChannel = ShiftChannel(), limit: int = 8, pub=(), **script) -> Timeline:
        return Timeline(entry, IoConfig(inp, out), ScriptedEnv(**script), limit, pub=pub)

    def test_no_tick_is_open_at_first(self):
        tl = self.timeline()
        self.assertEqual(tl.tick, -1)
        self.assertEqual(tl.result(Unfinished(0)).trace, ())
        tl.advance()
        self.assertEqual(tl.tick, 0)
        # the open tick is not part of the trace yet
        self.assertEqual(tl.result(Unfinished(0)).trace, ())

    def test_advance_publishes_the_open_tick_and_opens_the_next(self):
        tl = self.timeline(pins=[1, 2, 3])
        tl.advance()
        tl.core.do = 0x55
        tl.advance(2)
        self.assertEqual((tl.tick, tl.inputs.pins), (2, 3))
        self.assertEqual([(obs.tick, obs.inputs.pins, obs.do) for obs in tl.result(Unfinished(0)).trace],
                         [(0, 1, 0x55), (1, 2, 0x55)])

    def test_the_window_has_limit_ticks(self):
        tl = self.timeline(limit=3)
        tl.advance(3)
        self.assertEqual(tl.tick, 2)
        with self.assertRaises(WindowClosed):
            tl.advance()
        # the last tick was published before the window closed
        self.assertEqual(len(tl.result(Unfinished(3)).trace), 3)
        with self.assertRaises(WindowClosed):
            self.timeline(limit=0).advance()
        for limit in (-1, 1.5, None):
            with self.subTest(limit=limit), self.assertRaises(ValueError):
                self.timeline(limit=limit)

    def test_close_publishes_once(self):
        tl = self.timeline()
        tl.advance()
        tl.close()
        tl.close()
        self.assertEqual(len(tl.result(Unfinished(0)).trace), 1)

    def test_a_tick_records_the_state_after_it(self):
        tl = self.timeline(EntryState(x=0x11112222, events=0x0010, do=1, doe=3, ififo=(1, 2), ofifo=(3,)),
                           inp=ShiftChannel(fifo=True), out=ShiftChannel(fifo=True), pub=(Reg.X, Reg.XH, Reg.B))
        tl.advance()
        tl.core.b = 0x1234
        tl.close()
        obs = tl.result(Unfinished(0)).trace[0]
        self.assertEqual((obs.do, obs.doe, obs.events, obs.ififo_level, obs.ofifo_level), (1, 3, 0x0010, 2, 1))
        self.assertEqual(obs.pub, (0x11112222, 0x1111, 0x1234))
        self.assertEqual((obs.events_set, obs.ififo_pushed, obs.ififo_dropped, obs.ofifo_popped, obs.ififo_taken,
                          obs.bus), (0, None, None, None, (), None))

    def test_the_environment_acts_before_the_core(self):
        # events: cleared, then set; IFIFO: read oldest first; OFIFO: written in the order given
        tl = self.timeline(EntryState(events=0x00F0, ififo=(7, 8), ofifo=(1,)),
                           inp=ShiftChannel(fifo=True), out=ShiftChannel(fifo=True),
                           clear_events={0: 0x0030}, set_events={0: 0x0003}, ififo_take={0: 1}, ofifo_put={0: (2, 3)})
        tl.advance()
        self.assertEqual((tl.core.evt, tl.core.ififo, tl.core.ofifo), (0x00C3, [8], [1, 2, 3]))
        self.assertEqual(tl.log.ififo_taken, [7])

    def test_reading_the_empty_ififo_returns_0(self):
        # SVD IFIFOn.DAT: "Read this entry to pop IFIFO. Return 0 if IFIFO empty."
        tl = self.timeline(EntryState(ififo=(7,)), inp=ShiftChannel(fifo=True), ififo_take={0: 3})
        tl.advance()
        tl.close()
        self.assertEqual(tl.result(Unfinished(0)).trace[0].ififo_taken, (7, 0, 0))

    def stops(self, item: str, tl: Timeline, ticks: int = 1) -> None:
        with self.assertRaises(Unmodelled) as raised:
            tl.advance(ticks)
        self.assertEqual(raised.exception.item, item, raised.exception)

    def test_writing_the_full_ofifo_is_not_modelled(self):
        # docs/source/zh_CN/hal/ptm.md:213
        alone = self.timeline(out=ShiftChannel(fifo=True), ofifo_put={0: tuple(range(8)), 1: (8,)})
        alone.advance()
        self.stops("U4", alone)
        shared = self.timeline(inp=ShiftChannel(fifo=True), out=ShiftChannel(fifo=True),
                               ofifo_put={0: tuple(range(5))})
        self.stops("U4", shared)

    def test_a_fifo_that_is_not_enabled_is_not_modelled(self):
        self.stops("U3", self.timeline(ififo_take={0: 1}))
        self.stops("U3", self.timeline(ofifo_put={0: (1,)}))

    def test_p17_an_event_set_and_cleared_at_once_is_not_modelled(self):
        tl = self.timeline(set_events={0: 0x0003, 2: 0x0010}, clear_events={0: 0x000C, 2: 0x0030})
        tl.advance(2)
        self.assertEqual(tl.core.evt, 0x0003)
        self.stops("P17", tl)

    def test_the_entry_state_has_to_fit_the_fifos(self):
        with self.assertRaises(ValueError):
            self.timeline(EntryState(ififo=(1,)))
        with self.assertRaises(ValueError):
            self.timeline(EntryState(ofifo=(1,)))
        with self.assertRaises(ValueError):
            self.timeline(EntryState(ififo=tuple(range(5))), inp=ShiftChannel(fifo=True), out=ShiftChannel(fifo=True))
        self.timeline(EntryState(ififo=tuple(range(8))), inp=ShiftChannel(fifo=True))

    def test_only_registers_can_be_exported(self):
        for reg in (Reg.FIFO, Reg.EVTS, Reg.ZERO, Reg.OS):
            with self.subTest(reg=reg), self.assertRaises(ValueError):
                self.timeline(pub=(reg,))

    def test_one_bus_access_per_tick(self):
        tl = self.timeline(memory={0x100: 5})
        tl.advance()
        self.assertEqual(tl.bus(BusRequest(0x100)), BusReply(5))
        with self.assertRaises(RuntimeError):
            tl.bus(BusRequest(0x100))
        tl.advance()
        self.assertEqual(tl.bus(BusRequest(0x100, 6)), BusReply())

    def refused(self, item: str, addr: int) -> None:
        """A read and a write at ``addr`` stop with ``item`` and neither reaches the environment."""
        for data in (None, 0x55):
            with self.subTest(addr=hex(addr), write=data is not None):
                probe = Probe(ScriptedEnv())
                tl = Timeline(EntryState(), IoConfig(), probe, 8)
                tl.advance()
                with self.assertRaises(Unmodelled) as raised:
                    tl.bus(BusRequest(addr, data))
                self.assertEqual(raised.exception.item, item, raised.exception)
                self.assertEqual(probe.bus_calls, [])
                self.assertIsNone(tl.log.bus)

    def test_p8_an_access_to_the_ptm_itself_is_not_modelled(self):
        # PTM1_BASE is 0x500a1000 (register.h:467) and the block is 0x1000 bytes (SVD).  ISR is the first
        # register; CCR0 is at 0x30 and a core takes 0x30 bytes (ptm.h), so PC0 is 0x30 + 0x1c and Y of
        # core 1 is 0x60 + 0x10; the TCM of core 0 starts at 0x200 (ptm_ins.h:662) and that of core 3 ends
        # before 0x300
        for addr in (0x500A1000, 0x500A104C, 0x500A1070, 0x500A1200, 0x500A12FC, 0x500A1FFC):
            self.refused("P8", addr)

    def test_the_addresses_next_to_the_ptm_go_to_the_environment(self):
        for addr in (0x500A0FFC, 0x500A2000, 0x00000000, 0xFFFFFFFC):
            with self.subTest(addr=hex(addr)):
                probe = Probe(ScriptedEnv(memory={addr: 0x1234}))
                tl = Timeline(EntryState(), IoConfig(), probe, 8)
                tl.advance()
                self.assertEqual(tl.bus(BusRequest(addr)), BusReply(0x1234))
                self.assertEqual(probe.bus_calls, [(0, 0, BusRequest(addr))])

    def test_u7_an_address_that_is_not_word_aligned_is_not_modelled(self):
        for addr in (0x20000001, 0x20000002, 0x20000003, 0xFFFFFFFE, 0x500A1002):
            self.refused("U7", addr)

    def test_an_environment_that_answers_with_something_else_is_refused(self):
        class Careless(ScriptedEnv):
            def inputs(self, tick, past):
                return None if tick == 1 else super().inputs(tick, past)

            def bus(self, tick, request, past):
                return 5

        tl = Timeline(EntryState(), IoConfig(), Careless(), 8)
        tl.advance()
        with self.assertRaises(TypeError):
            tl.bus(BusRequest(0))
        with self.assertRaises(TypeError):
            tl.advance()


class TransferTest(unittest.TestCase):
    """The automatic transfers: level conditions at the end of every tick and before tick 0 (P20, P21)."""

    OUT = ShiftChannel(fifo=True, auto=True, right=True, threshold=8)
    INP = ShiftChannel(fifo=True, auto=True, right=True, threshold=8)

    def test_a_word_before_the_start_is_in_x_before_tick_0(self):
        # ``P20 1 word(s) before the start``, ``P20 2 word(s) before the start``
        for words in ((0x44332211,), (0x44332211, 0x88776655)):
            with self.subTest(words=len(words)):
                tl = Timeline(EntryState(ofifo=words), IoConfig(out=self.OUT), ScriptedEnv(), 4)
                self.assertEqual((tl.core.x, tl.core.x_cnt, tuple(tl.core.ofifo)), (0x44332211, 8, words[1:]))

    def test_a_word_the_environment_writes_is_in_x_at_the_end_of_the_tick(self):
        # ``P20 one word, OAUTO = 1, OLIMIT = 8, no shift``: the core shifts nothing
        tl = Timeline(EntryState(), IoConfig(out=self.OUT), ScriptedEnv(ofifo_put={1: (0x44332211,)}), 4)
        tl.advance(2)
        self.assertEqual(tl.core.ofifo, [0x44332211])
        tl.close()
        self.assertEqual((tl.core.x, tl.core.ofifo), (0x44332211, []))
        self.assertEqual([(obs.ofifo_popped, obs.ofifo_level) for obs in tl.result(Unfinished(0)).trace],
                         [(None, 0), (0x44332211, 0)])

    def test_without_oauto_or_with_bits_left_nothing_moves(self):
        for out, left in ((ShiftChannel(fifo=True, right=True, threshold=8), 0), (self.OUT, 3)):
            with self.subTest(auto=out.auto, left=left):
                tl = Timeline(EntryState(x_cnt=left, ofifo=(7,)), IoConfig(out=out), ScriptedEnv(), 4)
                tl.advance(2)
                self.assertEqual((tl.core.x, tl.core.ofifo), (0, [7]))

    def test_a_complete_word_is_pushed_when_the_ififo_has_room(self):
        # ``P21 words in the IFIFO after 10 steps, a read and one step``: full again right after the read
        full = tuple(range(8))
        tl = Timeline(EntryState(y=0x12345678, y_cnt=8, ififo=full), IoConfig(inp=self.INP),
                      ScriptedEnv(ififo_take={2: 1}), 4)
        tl.advance(3)
        tl.close()
        ticks = tl.result(Unfinished(0)).trace
        self.assertEqual([(obs.ififo_pushed, obs.ififo_level) for obs in ticks],
                         [(None, 8), (None, 8), (0x12345678, 8)])
        self.assertEqual(tl.core.y_cnt, 0)

    def test_a_set_and_the_transfer_through_one_fifo_in_one_tick_are_not_modelled(self):
        tl = Timeline(EntryState(x_cnt=0), IoConfig(out=self.OUT), ScriptedEnv(ofifo_put={0: (1, 2)}), 4)
        tl.advance()
        tl.core.ofifo.pop(0)
        tl.log.ofifo_popped = 1
        with self.assertRaises(Unmodelled) as raised:
            tl.close()
        self.assertEqual(raised.exception.item, "U3")
        tl = Timeline(EntryState(), IoConfig(inp=self.INP), ScriptedEnv(), 4)
        tl.advance()
        tl.core.y_cnt = 8
        tl.core.ififo.append(5)
        tl.log.ififo_pushed = 5
        with self.assertRaises(Unmodelled) as raised:
            tl.close()
        self.assertEqual(raised.exception.item, "U3")


class InputsTest(unittest.TestCase):
    def test_the_defaults_do_nothing(self):
        self.assertEqual(Inputs(), Inputs(0, 0, 0, 0, (), 0, 0))

    def test_what_does_not_exist_on_the_chip_is_refused(self):
        for fields in (dict(pins=1 << 16), dict(pins=-1), dict(pins=True), dict(triggers=1 << 128), dict(triggers=1),
                       dict(pads=1 << 80), dict(ififo_take=-1), dict(ififo_take=1.0), dict(ofifo_put=[1]),
                       dict(ofifo_put=(1 << 32,)), dict(clear_events=1 << 16), dict(set_events=1 << 16)):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                Inputs(**fields)
        Inputs(pins=0xFFFF, triggers=(1 << 128) - 2, pads=(1 << 80) - 1, ififo_take=9, ofifo_put=(0xFFFFFFFF,),
               clear_events=0xFFFF, set_events=0)

    def test_a_bus_reply_is_a_word(self):
        for fields in (dict(data=1 << 32), dict(data=-1), dict(error=1)):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                BusReply(**fields)


class ScriptedEnvTest(unittest.TestCase):
    def test_a_level_is_a_constant_a_function_or_a_sequence(self):
        env = ScriptedEnv(pins=0x0003, triggers=lambda tick: 2 << tick, pads=[1, 2, 4])
        past = History([], 0)
        self.assertEqual([env.inputs(tick, past).pins for tick in (0, 9)], [3, 3])
        self.assertEqual([env.inputs(tick, past).triggers for tick in (0, 1, 5)], [2, 4, 64])
        # the last level of a sequence lasts
        self.assertEqual([env.inputs(tick, past).pads for tick in (0, 1, 2, 3, 99)], [1, 2, 4, 4, 4])

    def test_the_actions_of_a_tick(self):
        env = ScriptedEnv(ififo_take={3: 2}, ofifo_put={3: [7, 8]}, clear_events={3: 0x10}, set_events={4: 0x20})
        past = History([], 0)
        self.assertEqual(env.inputs(2, past), Inputs())
        self.assertEqual(env.inputs(3, past), Inputs(ififo_take=2, ofifo_put=(7, 8), clear_events=0x10))
        self.assertEqual(env.inputs(4, past), Inputs(set_events=0x20))

    def run_bus(self, env: ScriptedEnv, *instructions: isa.Instruction, entry: EntryState = EntryState()):
        program = [isa.encode(ins) for ins in instructions]
        return interp.run(program, ccr(end0=len(program) - 1), 0, 0, entry, env, 16)

    def test_the_memory_holds_what_it_was_given_and_what_the_core_stored(self):
        env = ScriptedEnv(memory={0x100: 0x11, 0x104: 0x22})
        result = self.run_bus(env, isa.Ldm(Reg.X, 0x104), isa.Ldm(Reg.Y, 0x108), END)
        self.assertEqual((result.final.x, result.final.y), (0x22, 0))
        # the last word stored wins, an address at a time
        result = self.run_bus(env, isa.Stm(Reg.X, 0x100), isa.Set(Reg.X, Reg.X, Op.ADD, 1), isa.Stm(Reg.X, 0x100),
                              isa.Stm(Reg.X, 0x108), isa.Ldm(Reg.Y, 0x100), isa.Ldm(Reg.X, 0x104), END,
                              entry=EntryState(x=0x70))
        self.assertEqual((result.final.y, result.final.x), (0x71, 0x22))

    def test_an_address_that_faults_does_so_for_reads_and_writes(self):
        env = ScriptedEnv(memory={0x100: 0x11}, bus_errors=[0x100])
        self.assertEqual(self.run_bus(env, isa.Ldm(Reg.X, 0x100), END).outcome, Faulted(0, 0))
        self.assertEqual(self.run_bus(env, END, isa.Stm(Reg.X, 0x100), END).outcome, Faulted(1, 1))
        self.assertEqual(self.run_bus(env, isa.Ldm(Reg.X, 0x104), END).outcome, Finished(2))

    def test_a_store_that_faulted_is_not_in_the_memory(self):
        class FaultsOnce(ScriptedEnv):
            def bus(self, tick, request, past):
                return BusReply(error=True) if tick == 0 else super().bus(tick, request, past)

        timeline = Timeline(EntryState(), IoConfig(), FaultsOnce(memory={0x100: 0x11}), 8)
        timeline.advance()
        self.assertTrue(timeline.bus(BusRequest(0x100, 0x99)).error)
        timeline.advance()
        self.assertEqual(timeline.bus(BusRequest(0x100)), BusReply(0x11))


class HistoryTest(unittest.TestCase):
    def test_a_history_is_a_read_only_sequence_of_fixed_length(self):
        ticks = list("abcde")
        view = History(ticks, 3)
        self.assertEqual((len(view), list(view)), (3, ["a", "b", "c"]))
        self.assertEqual((view[0], view[2], view[-1], view[-3]), ("a", "c", "c", "a"))
        self.assertEqual((view[1:], view[:10], view[::-1]), (("b", "c"), ("a", "b", "c"), ("c", "b", "a")))
        self.assertEqual(list(reversed(view)), ["c", "b", "a"])
        for index in (3, 4, -4):
            with self.subTest(index=index), self.assertRaises(IndexError):
                view[index]
        with self.assertRaises(TypeError):
            view[0] = "z"
        self.assertFalse(hasattr(view, "append"))


class EntryStateTest(unittest.TestCase):
    BEFORE = EntryState(x=1, y=2, a=3, b=4, y_cnt=24, x_cnt=5, ififo=(6,), ofifo=(7, 8), events=0x0011, do=0x0003,
                        doe=0x0007)

    def test_the_default_is_the_state_after_a_reset_of_the_whole_ptm(self):
        self.assertEqual(EntryState(), EntryState(0, 0, 0, 0, 0, 0, (), (), 0, 0, 0))
        self.assertEqual(EntryState.after_reset(), EntryState())

    def test_a_core_reset_clears_the_registers_and_the_fifos_of_the_core(self):
        # SVD CER.RST0: "will reset all status and registers including X/Y/A/B/PC/FIFO"; the events and
        # the channel outputs are not of one core
        self.assertEqual(EntryState.after_reset(before=self.BEFORE), EntryState(events=0x0011, do=0x0003, doe=0x0007))

    def test_p18_a_core_reset_that_keeps_the_bit_counts(self):
        kept = EntryState.after_reset(Params(reset_clears_bit_counts=False), before=self.BEFORE)
        self.assertEqual(kept, EntryState(y_cnt=24, x_cnt=5, events=0x0011, do=0x0003, doe=0x0007))

    def test_values_a_core_cannot_hold_are_refused(self):
        for fields in (dict(x=1 << 32), dict(y=-1), dict(a=1 << 16), dict(b=1 << 16), dict(y_cnt=33), dict(x_cnt=-1),
                       dict(ififo=[1]), dict(ofifo=(1 << 32,)), dict(events=1 << 16), dict(do=1 << 16),
                       dict(doe=1 << 16), dict(x=1.0)):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                EntryState(**fields)
        EntryState(x=0xFFFFFFFF, a=0xFFFF, y_cnt=32, x_cnt=32, events=0xFFFF, do=0xFFFF, doe=0xFFFF)

    def test_the_state_of_a_run_and_back(self):
        core = Core.from_entry(self.BEFORE)
        self.assertEqual(core.snapshot(), self.BEFORE)
        core.ififo.append(9)
        core.write(Reg.XH, 0xABCD)
        self.assertEqual(self.BEFORE.ififo, (6,))
        self.assertEqual((core.snapshot().x, core.snapshot().ififo), (0xABCD0001, (6, 9)))

    def test_a_shift_path_has_the_ranges_of_its_register_fields(self):
        for fields in (dict(threshold=0), dict(threshold=33), dict(extra_shift=32), dict(extra_shift=-1),
                       dict(fifo=1), dict(auto=None)):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                ShiftChannel(**fields)
        ShiftChannel(fifo=True, auto=True, right=True, block=True, threshold=1, extra_shift=31)

    def test_the_depth_of_a_fifo_follows_the_other_one(self):
        # SVD ICRx.IFIFO / OCRx.OFIFO: 8 words alone, 4 words each when both are enabled
        on, off = ShiftChannel(fifo=True), ShiftChannel()
        self.assertEqual([(io.ififo_depth, io.ofifo_depth) for io in (IoConfig(off, off), IoConfig(on, off),
                                                                      IoConfig(off, on), IoConfig(on, on))],
                         [(0, 0), (8, 0), (0, 8), (4, 4)])


class ParamsTest(unittest.TestCase):
    def test_the_defaults(self):
        # the working assumptions: every instruction one tick, no tick for a wrap
        params = Params()
        self.assertEqual((params.jmp_taken_cycles, params.jmp_not_taken_cycles, params.wait_cycles,
                          params.mem_cycles, params.wrap_cycles), (1, 1, 1, 1, 0))
        self.assertEqual((params.out_r, params.stall_effects), (OutR.TOGGLE, StallEffects.ON_COMPLETION))

    def test_values_outside_a_parameter_are_refused(self):
        for fields in (dict(jmp_taken_cycles=0), dict(jmp_not_taken_cycles=0), dict(wait_cycles=0),
                       dict(mem_cycles=0), dict(fetch_hclk=0), dict(wrap_cycles=-1), dict(wait_cycles=1.0),
                       dict(wrap_cycles=True),
                       dict(dec_when_not_taken=1), dict(compare_signed=None), dict(out_r="toggle"),
                       dict(stall_effects="entry"), dict(out_r=StallEffects.ON_ENTRY)):
            with self.subTest(fields=fields), self.assertRaises(ValueError):
                Params(**fields)


if __name__ == "__main__":
    unittest.main()
