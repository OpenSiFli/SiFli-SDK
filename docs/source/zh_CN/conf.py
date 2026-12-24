# -*- coding: utf-8 -*-
# SPDX-FileCopyrightText: 2025-2026 SiFli Technologies(Nanjing) Co., Ltd
# SPDX-License-Identifier: Apache-2.0
#
# Configuration file for the Sphinx documentation builder.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

import os

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information
import datetime

current_year = datetime.datetime.now().year
project = 'SiFli SDK编程指南'
copyright = '2019 - {} 思澈科技（南京）有限公司'.format(current_year)
author = 'SiFli'
language = 'zh_CN'
version = os.environ.get('SIFLI_DOC_VERSION', 'latest')

if "SF32LB55X" in tags:
    chip = 'sf32lb55x'
elif "SF32LB56X" in tags:
    chip = 'sf32lb56x'
elif "SF32LB57X" in tags:
    chip = 'sf32lb57x'
elif "SF32LB58X" in tags:
    chip = 'sf32lb58x'
elif "SF32LB52X" in tags:
    chip = 'sf32lb52x'
else:
    chip = 'sf32lb52x'

# Algolia DocSearch configuration
docsearch_app_id = os.environ.get('ALGOLIA_DOCSEARCH_APP_ID', '')
docsearch_api_key = os.environ.get('ALGOLIA_DOCSEARCH_SEARCH_API_KEY', '')
docsearch_index_name = f"sdk_{version}_{chip}"

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = ["breathe", 
              "myst_parser", 
              "sphinx_rtd_theme",
              # "sphinx_book_theme",
              "sphinx_multiversion",
              "sphinxcontrib.mermaid",
              "sphinx_copybutton",
              "sphinx.ext.intersphinx",
              #"sphinx_ext_substitution",
              "sphinx_design",
              "sphinx_selective_exclude.eager_only",
              "sphinx_selective_exclude.search_auto_exclude",
              "sphinx_docsearch",
              ]

templates_path = ['_templates']
exclude_patterns = []

numfig = False


# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

# html_theme = 'sphinx_rtd_theme'
# html_theme = 'sphinx_book_theme'
html_theme = 'shibuya'
html_static_path = ['../_static', 'static']

html_context = {
    "versions": [
        ("latest", "latest"),
        # 只保留latest版本，其他版本通过JavaScript动态加载
    ],
    "chips": [
        ("SF32LB52x", "sf32lb52x"),
        ("SF32LB56x", "sf32lb56x"),
        ("SF32LB57x", "sf32lb57x"),
        ("SF32LB58x", "sf32lb58x"),
        ("SF32LB55x", "sf32lb55x"),
    ],
    "current_version": version,
    "current_chip": chip,
    "languages": [
        ("English", "", "en"),
        ("中文", "", "zh_CN"),
    ],
    "portal_url": "https://www.sifli.com",
    "wiki_url": "https://wiki.sifli.com",
}

html_logo = '../_static/logo_white.png'
html_favicon = '../_static/logo_favicon.png'

html_show_sourcelink = False
#html_show_copyright = False

html_theme_options = {
    # 'collapse_navigation' : False,
    # 'style_nav_header_background': 'white',
    # 'logo_only': False,
    "accent_color": "blue",
    "github_url": "https://github.com/OpenSiFli/SiFli-SDK",
}

html_css_files = [
    'css/custom.css',
    'css/feedback.css',
    'css/lightbox.css',
]

html_js_files = [
    'js/baidu.js',
    'js/feedback.js',
    'js/lightbox.js',
]

html_js_files.append((
    "https://knowledge.sifli.com/weknora-widget.js",
    {
        "defer": "defer",
        "data-channel": "f7b67891-ade5-4788-93d2-47768cea06f6",
        "data-token": "em_O-0xDo4XuuwhKNPo2BQjvft6DeScadZXtJLKcv2Ro0Y",
        "data-position": "bottom-right",
        "data-title": "SiFli SDK AI 助手",
        "data-primary-color": "#2563eb",
    },
))

html_js_files.append((
    "js/weknora-context.js",
    {"defer": "defer"},
))

# -- Options for Breathe ----------------------------------------------------

breathe_projects = {"coresdk": os.path.join(os.path.dirname(__file__), r"../../doxygen/xml")}
breathe_default_project = "coresdk"
breathe_domain_by_extension = {"h" : "c"}
breathe_implementation_filename_extensions = ['.c', '.cc', '.cpp']

# -- Options for myst_parser ----------------------------------------------------

myst_enable_extensions = [
    "amsmath",
    "attrs_inline",
    "attrs_block",
    "colon_fence",
    "deflist",
    "dollarmath",
    "fieldlist",
    "html_admonition",
    "html_image",
    "replacements",
    "smartquotes",
    "strikethrough",
    "substitution",
    "tasklist",
]

myst_fence_as_directive = ["mermaid"]

# temp solution to include files according to chip series, esp-docs has more elegant solution. It extends `toctree` directive by `toctree_filter.py`
# `only`和`toctree`指示符不能嵌套使用，当把toctree嵌在only里时，虽然页面上的目录树可以正常显示，但侧边导航栏的显示不正确，而且即使没有被toctree引用的文件也会被转成html
if "SF32LB55X" in tags:
    # HAL
    exclude_patterns = ["**/audcodec.md", "**/audprc.md", "**/atim.md", "**/facc.md", "**/fft.md", "**/hash.md", "**/mpi.md",
                        "**/ptm.md", "**/ptm_lang.md", "**/ptm_asm.md"]
    # Drivers
    exclude_patterns += ["**/spi_flash_52x.md"]
    # App note
    exclude_patterns += ["**/quick_start_52x_56x.md"]
    # Middlware
    exclude_patterns += ["**/bt_service.md"]
    # Example 
    exclude_patterns += ["**/hash/**", "example/bt/**", "example/hal/ptm/**"]
    # app_development
    exclude_patterns += ["**/startup_flow_sf32lb52x.md"]


if "SF32LB58X" in tags:
    # HAL
    exclude_patterns = ["**/hash.md", "**/psram.md", "**/qspi.md", "**/ptm.md", "**/ptm_lang.md", "**/ptm_asm.md"]
    # Drivers
    exclude_patterns += ["**/spi_flash_52x.md"]
    # App note
    exclude_patterns += ["**/quick_start_55x.md", "**/memory_usage.md", "**/dualcore.md"]
    # Middlware
    exclude_patterns += []
    # Example 
    exclude_patterns += ["**/hash/**", "example/hal/ptm/**"]
    # app_development
    exclude_patterns += ["**/startup_flow_sf32lb52x.md"]


if "SF32LB56X" in tags:
    # HAL
    exclude_patterns = ["**/dsi.md", "**/psram.md", "**/qspi.md", "**/ptm.md", "**/ptm_lang.md", "**/ptm_asm.md"]
    # Drivers
    exclude_patterns += ["**/spi_flash_52x.md"]
    # App note
    exclude_patterns += ["**/quick_start_55x.md", "**/memory_usage.md", "**/dualcore.md"]
    # Middlware
    exclude_patterns += []
    # Example 
    exclude_patterns += ["example/hal/ptm/**"]
    # app_development
    exclude_patterns += ["**/startup_flow_sf32lb52x.md"]


if "SF32LB57X" in tags:
    # HAL
    exclude_patterns = ["**/busmon.md", "**/dsi.md", "**/facc.md", "**/fft.md", "**/nnacc.md", "**/psram.md", "**/qspi.md", "**/tsen.md"]
    # Drivers
    exclude_patterns += ["**/spi_flash.md"]
    # App note
    exclude_patterns += ["**/quick_start_55x.md", "**/memory_usage.md", "**/dualcore.md"]
    # Middlware
    exclude_patterns += []
    # Example
    exclude_patterns += ["example/multicore/**", "example/hal/tsen/**"]


if "SF32LB52X" in tags:
    # HAL
    exclude_patterns = ["**/busmon.md", "**/dsi.md", "**/facc.md", "**/fft.md", "**/nnacc.md", "**/psram.md", "**/qspi.md", "**/ptm.md", "**/ptm_lang.md", "**/ptm_asm.md"]
    # Drivers
    exclude_patterns += ["**/spi_flash.md"]
    # App note
    exclude_patterns += ["**/quick_start_55x.md", "**/memory_usage.md", "**/dualcore.md"]
    # Middlware
    exclude_patterns += []
    # Example 
    exclude_patterns += ["example/multicore/**", "example/hal/ptm/**"]


exclude_patterns += ["example/52x_mode_test/*", "example/gpadc/*", "example/micropython/*",
                     "example/hal_example/*", "**/get-started-keil.md"]
