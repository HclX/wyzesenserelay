# tools/update_gateway.py: the gateway image a relay carries follows openwyzesense's latest release (#31). No network.
import hashlib
import json
import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import update_gateway  # noqa: E402
from test_gwsync import image  # noqa: E402

OLD, NEW = image(1, version='v0.2.7'), image(2, version='v0.2.24')


def release(img=NEW, version='v0.2.24', product='gateway-contact-v1', sha=None):
    """What GitHub answers, by URL."""
    files = {
        'manifest.json': json.dumps(
            {
                'version': version,
                'files': [
                    {'file': 'gw.bin', 'product': product, 'sha256': sha or hashlib.sha256(img).hexdigest()},
                ],
            }
        ).encode(),
        'gw.bin': img,
    }
    assets = [{'name': n, 'browser_download_url': 'https://example.invalid/' + n} for n in files]
    pages = {'https://example.invalid/' + n: b for n, b in files.items()}
    pages[update_gateway.LATEST] = json.dumps({'assets': assets}).encode()
    return pages.__getitem__


@pytest.fixture
def carried(tmp_path, monkeypatch):
    p = tmp_path / 'gw.bin'
    p.write_bytes(OLD)
    monkeypatch.setattr(update_gateway, 'CARRIED', p)
    return p


def test_a_newer_release_is_taken(carried, capsys):
    assert update_gateway.main(['--check'], release()) == 0
    assert '::warning::' in capsys.readouterr().out and carried.read_bytes() == OLD
    assert update_gateway.main([], release()) == 0
    assert carried.read_bytes() == NEW
    assert update_gateway.main(['--check'], release()) == 0
    assert '::warning::' not in capsys.readouterr().out.splitlines()[-1]


def test_an_older_release_is_not(carried):
    carried.write_bytes(NEW)
    assert update_gateway.main([], release(OLD, 'v0.2.7')) == 0
    assert carried.read_bytes() == NEW


@pytest.mark.parametrize(
    'bad',
    [
        release(sha='0' * 64),
        release(product='gateway-dongle'),
        release(version='v0.2.25'),
        release(image(2, app='sensor', version='v0.2.24')),
    ],
)
def test_a_wrong_image_is_refused(carried, bad):
    assert update_gateway.main([], bad) == 1
    assert carried.read_bytes() == OLD
    assert update_gateway.main(['--check'], bad) == 0  # CI goes on


def test_versions_compare_as_in_c():
    up = ['v0.2.7', 'v0.2.7-79-gdeadbee', 'v0.2.24', 'v0.2.24+1', 'v0.10.0', 'v1.0.0']
    assert sorted(reversed(up), key=update_gateway.version_key) == up
