# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""SiFli SDK lab infrastructure: test runner, hardware agent, and analysis.

Kept deliberately empty of runtime imports so importing lightweight
subpackages (such as :mod:`lab.instruments.logic_analyzer.analysis` or :mod:`lab.agent` without
numpy) never pulls in unrelated dependencies.
"""
