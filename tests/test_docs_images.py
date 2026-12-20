"""These are the dimensions of the panel and report views used in both READMEs."""
from pathlib import Path
import struct
import subprocess
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
IMAGES = ROOT / 'docs/images'
PANELS = ['panel-main', 'panel-advanced', 'panel-results']
REPORTS = ['report-speed', 'report-registers']


@pytest.mark.parametrize('name', PANELS + REPORTS)
def test_documentation_image_has_the_expected_viewport(name):
    data = (IMAGES / (name + '.png')).read_bytes()
    assert data.startswith(b'\x89PNG\r\n\x1a\n')
    assert struct.unpack_from('>II', data, 16) == ((800, 480) if name in PANELS else (1200, 640))


def test_screenshots_fit_the_readme_download_budget():
    assert sum((IMAGES / (name + '.png')).stat().st_size for name in PANELS + REPORTS) <= 400 * 1024


def test_renderer_refuses_to_replace_an_existing_directory(tmp_path):
    previous = tmp_path / 'panel-main.png'
    previous.write_bytes(b'previous image')
    result = subprocess.run([sys.executable, ROOT / 'scripts/render_docs_images.py', 'KlipperScreen',
                             tmp_path], capture_output=True, text=True)
    assert result.returncode and 'already exists' in result.stderr
    assert previous.read_bytes() == b'previous image'
