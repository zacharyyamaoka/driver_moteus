"""The docs build ``--strict``, and every gallery card shows its example's real figure, never the placeholder.

WHY (Zach, /rate bad 2026-12-10: "please ensure that all the gallery thumbnails show something sensible"): an example
that only printed got mkdocs-gallery's placeholder card. The gallery_cards hook (package_template 6973038) turns a
figure-less example into a build warning, so the strict build is the ruler; this test runs it so it can't regress.

Slow (it runs every gallery example): about a minute. It needs the docs group, which it adds to the project's
environment (``--inexact``: never removes the dev group this test runs under).
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = sorted(path.stem for path in (ROOT / "examples").glob("plot_*.py"))
THUMB_MIN_BYTES = 20_000  # mkdocs-gallery's placeholder thumbnail is ~9 kB; a drawn figure at 800x500 is larger


@pytest.fixture(scope="module")
def build(tmp_path_factory):
    site = tmp_path_factory.mktemp("site")
    # WHY start from no docs/gallery (gitignored, all generated): mkdocs-gallery never removes a page whose example was
    # renamed or ignored since, and the hook rightly flags such a stale page as a card with no picture.
    shutil.rmtree(ROOT / "docs" / "gallery", ignore_errors=True)
    result = subprocess.run(
        ["uv", "run", "--project", str(ROOT), "--inexact", "--group", "docs", "mkdocs", "build", "--strict",
         "--site-dir", str(site)],
        cwd=ROOT, capture_output=True, text=True, env={**os.environ, "NO_MKDOCS_2_WARNING": "1", "VIRTUAL_ENV": ""})
    return result, site


def test_the_docs_build_strict(build):
    result, _site = build
    assert result.returncode == 0, result.stdout[-3000:] + result.stderr[-3000:]


def test_the_gallery_has_every_runnable_example_and_not_the_device_only_one(build):
    _result, site = build
    index = (site / "gallery" / "index.html").read_text(encoding="utf-8")
    assert len(EXAMPLES) >= 3
    for example in EXAMPLES:
        assert example in index, example
    assert "00_vendor_only" not in index, "rung D0 needs the real device: it stays out of the gallery"


@pytest.mark.parametrize("example", EXAMPLES)
def test_every_card_is_the_examples_own_figure(build, example):
    images = ROOT / "docs" / "gallery" / "images"
    assert (images / f"mkd_glr_{example}_001.png").exists(), f"{example} draws no figure"
    thumb = images / "thumb" / f"mkd_glr_{example}_thumb.png"
    assert thumb.exists() and thumb.stat().st_size > THUMB_MIN_BYTES, f"{example}: the card is the placeholder"


def test_the_cards_are_links_not_zoom_boxes(build):
    _result, site = build
    index = (site / "gallery" / "index.html").read_text(encoding="utf-8")
    thumbs = re.findall(r"<img[^>]*images/thumb/[^>]*>", index)
    assert thumbs and all("pz-ignore" in tag for tag in thumbs), thumbs[:2]
