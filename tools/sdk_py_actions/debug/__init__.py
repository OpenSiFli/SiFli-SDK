# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Implementation behind ``sdk.py debug``.

The CLI entry point (:mod:`sdk_py_actions.debug_ext`) only parses options and
prints; everything that decides what happens to hardware lives here. This
package owns no I/O of its own: serial ports and the J-Link probe come from
:mod:`lab.agent.transport`, and binding parsing from
:mod:`lab.runner.binding`, so ``debug`` and the automated-test framework cannot
drift into two behaviours.

Two execution modes share that layer:

* local direct connect -- :class:`~sdk_py_actions.debug.backends.LocalDebugBackend`
  talks to this machine;
* a Lab Agent -- :class:`~sdk_py_actions.debug.backends.AgentDebugBackend`
  drives a leased board through ``/debug/*``. The lease and its firmware
  baseline live in ``~/.sifli/debug-leases.json`` (:mod:`.state`).
"""
