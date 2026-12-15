#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
"""Generate a comparison HTML page of the current report.html vs baseline/report.html.

Single data/formatting entry: reuse hw / nw / pix / all fmt_* functions from _compare_baseline.py
to avoid duplicated computation causing inconsistent results.
"""
import sys
from html import escape
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
import importlib.util as u

import env_info

here = Path(__file__).resolve().parent
s = u.spec_from_file_location('c', str(here / '_compare_baseline.py'))
c = u.module_from_spec(s); s.loader.exec_module(c)
hw, nw, pages, pix = c.load_reports()

# environment of both runs; a baseline collected before the block existed yields None and prints "-"
env_diff_html = env_info.render_diff_html(
    env_info.load_from_html(here / 'baseline' / 'report.html'),
    env_info.load_from_html(here / 'report.html'))


rows = []
for i in pages:
    h, n = hw.get(i, {}), nw.get(i, {})
    hf, nf, df_txt, df_cls = c.fps_comparison(h, n)
    hc, nc = h.get('cpu', '-'), n.get('cpu', '-')
    try:
        dc = round(float(nc.rstrip('%')) - float(hc.rstrip('%')), 1) if hc and nc else None
        dc_cls = 'ok' if dc is not None and abs(dc) <= 3 else 'warn' if dc is not None else ''
        dc_txt = f"{dc:+.1f}%" if dc is not None else '-'
    except ValueError:
        dc_cls, dc_txt = '', '-'
    h_max = h.get('heap_max', '')
    n_max = n.get('heap_max', '')
    heap_html = c.fmt_heap_diff(h.get('heap', ''), n.get('heap', ''))
    heap_max_html = c.fmt_heap_max_diff(h_max, n_max)
    memheap_html = c.fmt_memheap_diff(h.get('memheap', ''), n.get('memheap', ''))
    pd = pix.get(i, {})
    pd_s = escape(c.m.pixel_text(pd))
    pd_cls = 'ok' if pd and pd['diff_any'] == 0 else ('warn' if pd else '')
    rows.append(f"""
        <tr>
          <td>{i}</td>
          <td>{c.m.PAGE_NAMES.get(i, str(i))}</td>
          <td>{escape(hf)} / {escape(nf)} <span class="d {df_cls}">{df_txt}</span></td>
          <td class="num">{hc} / {nc} <span class="d {dc_cls}">{dc_txt}</span></td>
          <td class="heap">{heap_html}</td>
          <td class="heap">{heap_max_html}</td>
          <td>{memheap_html}</td>
          <td class="num {pd_cls}">{pd_s}</td>
          <td>{c.m.snapshot_html(h, here)}</td>
          <td>{c.m.snapshot_html(n, here)}</td>
        </tr>""")

note_pix = c.pixel_summary(pages, pix)

note_html = f"""<div class="note">
<b>{note_pix}.</b>
FPS diff within +/-2 (6 s sampling window noise), CPU diff within 3%. Memory pools are highlighted for a capacity change or a usage change over 10 KB. Rounded MB fields in older reports are shown without a delta.
</div>"""

html = f"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<title>New Firmware vs Baseline Comparison Report</title>
<style>
  body {{ font-family: "Segoe UI", Arial, sans-serif; margin: 24px; color: #222; }}
  h1 {{ color: #2b3a67; }}
  .meta {{ color: #666; font-size: 13px; }}
  table {{ border-collapse: collapse; width: 100%; margin-top: 16px; table-layout: fixed; }}
  th, td {{ overflow-wrap: anywhere; border: 1px solid #ddd; padding: 6px 8px; text-align: left; font-size: 13px; vertical-align: top; }}
  th {{ background: #2b3a67; color: #fff; position: sticky; top: 0; }}
  tr:nth-child(even) {{ background: #f8f9fb; }}
  .num, .heap {{ font-variant-numeric: tabular-nums; }}
  .heap {{ line-height: 1.5; }}
  .heap > span:first-child, .heap > .d {{ display: block; margin-left: 0; }}
  .d {{ font-size: 11px; color: #999; margin-left: 4px; }}
  .d.ok {{ color: #1a7f37; }}
  .d.warn {{ color: #c0392b; font-weight: bold; }}
  span.ok, td.ok {{ color: #1a7f37; }}
  span.warn, td.warn {{ color: #c0392b; font-weight: bold; }}
  th .dim {{ color: #dbe1f0; font-size: 12px; }}
  img {{ display: inline-block; border: 1px solid #ccc; width: 120px; height: 138px; }}
  .mh-row {{ line-height: 1.5; font-size: 12px; color: #444; }}
  .mh-row.warn {{ color: #b33a3a; }}
  .note {{ background: #eef2ff; padding: 12px 16px; border-radius: 6px; margin-top: 12px; font-size: 13px; }}
  th.w25 {{ width: 25px; }}  th.w90 {{ width: 90px; }}  th.w105 {{ width: 105px; }}
  th.w110 {{ width: 110px; }}  th.w240 {{ width: 240px; }}  th.w185 {{ width: 185px; }}
  th.w320 {{ width: 320px; }}  th.w80  {{ width: 80px; }}   th.w130 {{ width: 130px; }}
  .env {{ margin-top: 14px; border: 1px solid #dbe1f0; border-radius: 6px; padding: 10px 16px; background: #fbfcff; }}
  .env h2 {{ font-size: 15px; color: #2b3a67; margin: 0 0 8px 0; }}
  .envt {{ border-collapse: collapse; width: auto; margin-top: 0; font-size: 13px; }}
  .envt th, .envt td {{ border: 1px solid #e3e7f2; padding: 4px 10px; text-align: left; vertical-align: top; background: none; }}
  .envt th {{ color: #444; font-weight: 600; background: #f1f4fb; }}
  .envt th.envhead {{ color: #2b3a67; background: #e6ebf8; }}
  .envnote {{ margin-top: 6px; font-size: 12px; color: #888; }}
</style></head><body>

<h1>New Firmware vs Baseline Comparison Report</h1>
<p class="meta">Baseline: <code>baseline/report.html</code> &nbsp;|&nbsp; Current: <code>report.html</code></p>

{env_diff_html}

{note_html}

<table>
  <tr>
    <th class="w25">id</th>
    <th class="w90">Page</th>
    <th class="w105">FPS hw / new <span class="dim">Delta</span></th>
    <th class="w110">CPU hw / new <span class="dim">Delta</span></th>
    <th class="w240">heap used / total <span class="dim">(hw to new)</span></th>
    <th class="w185">heap peak <span class="dim">(hw to new Delta)</span></th>
    <th class="w320">memheap per pool <span class="dim">(hw to new; red = capacity change or usage change &gt;10 KB)</span></th>
    <th class="w80">Pixel diff</th>
    <th class="w130">Baseline</th>
    <th class="w130">Current</th>
  </tr>
  {''.join(rows)}
</table>
</body></html>
"""
out = here / 'report_compare.html'
out.write_text(html, encoding='utf-8')
print(f'html -> {out}')
