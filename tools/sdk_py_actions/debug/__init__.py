# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Implementation behind ``sdk.py debug``.

The CLI entry point (:mod:`sdk_py_actions.debug_ext`) only parses options and
prints; everything that decides what happens to hardware lives here. This
package owns no I/O of its own: serial ports and the J-Link probe come from
:mod:`lab_agent.transport`, and binding parsing from
:mod:`sdk_test.binding`, so ``debug`` and the automated-test framework cannot
drift into two behaviours.

Phase 1 is the local direct-connect mode: no Lab Agent, no ``/debug/*`` routes,
no leases. A command talks to the machine it is run on.
"""
