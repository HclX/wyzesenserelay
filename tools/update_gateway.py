#!/usr/bin/env python3
"""Keep firmware/gateway-contact-v1-app.bin, the gateway image a relay carries, at openwyzesense's latest release (#31).

    update_gateway.py            download the released image over the carried one, if it is newer
    update_gateway.py --check    only compare; on a difference warn (a GitHub Actions annotation) and exit 0

The release's manifest.json names the image and its SHA-256; an image that does not match, or that is not the
v1 contact's gateway, is refused. Needs the network; GITHUB_TOKEN is used when set (rate limits).
"""

import argparse
import hashlib
import json
import os
import pathlib
import re
import sys
import urllib.request

import image_id

ROOT = pathlib.Path(__file__).resolve().parents[1]
CARRIED = ROOT / 'firmware' / 'gateway-contact-v1-app.bin'
LATEST = 'https://api.github.com/repos/HclX/openwyzesense/releases/latest'
PRODUCT = 'gateway-contact-v1'


def fetch(url: str) -> bytes:
    req = urllib.request.Request(url, headers={'User-Agent': 'update_gateway.py'})
    if url.startswith('https://api.github.com/') and os.environ.get('GITHUB_TOKEN'):
        req.add_header('Authorization', 'Bearer ' + os.environ['GITHUB_TOKEN'])
    with urllib.request.urlopen(req, timeout=30) as r:
        return r.read()


def version_key(version: str) -> tuple[int, ...]:
    """As gwsync_version_newer() in contact/gwsync.c: the numbers, then the commits after them."""
    m = re.match(r'v?(\d+)\.(\d+)\.(\d+)(?:[-+](\d+))?', version)
    return tuple(int(x or 0) for x in m.groups()) if m else (0, 0, 0, 0)


def released(get=fetch) -> tuple[str, bytes]:
    """The latest release's version and its gateway image, checked."""
    release = json.loads(get(LATEST))
    urls = {a['name']: a['browser_download_url'] for a in release['assets']}
    manifest = json.loads(get(urls['manifest.json']))
    entry = next((f for f in manifest['files'] if f['product'] == PRODUCT), None)
    if entry is None:
        raise ValueError(f'release {manifest["version"]} has no {PRODUCT} image')
    image = get(urls[entry['file']])
    if hashlib.sha256(image).hexdigest() != entry['sha256']:
        raise ValueError(f'{entry["file"]}: wrong SHA-256')
    info = image_id.parse(image)
    if info['product'] != PRODUCT or info['app'] != 'gateway' or info['version'] != manifest['version']:
        raise ValueError(f'{entry["file"]} is not {PRODUCT} {manifest["version"]}: {info}')
    return manifest['version'], image


def main(argv=None, get=fetch) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', action='store_true', help='only compare and warn')
    a = ap.parse_args(argv)
    have = image_id.parse(CARRIED.read_bytes())['version']
    try:
        want, image = released(get)
    except (OSError, KeyError, ValueError) as e:
        print(f'::warning::could not read the latest openwyzesense release: {e}' if a.check else f'failed: {e}')
        return 0 if a.check else 1
    if version_key(have) >= version_key(want):
        print(f'carried gateway {have}: up to date (latest release: {want})')
    elif a.check:
        print(f'::warning::the carried gateway is {have}, the latest release {want}: run tools/update_gateway.py')
    else:
        CARRIED.write_bytes(image)
        print(f'carried gateway: {have} -> {want}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
