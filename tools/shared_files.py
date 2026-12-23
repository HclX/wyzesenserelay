#!/usr/bin/env python3
"""The files this repository shares with HclX/openwyzesense, compared, so that they cannot drift apart unseen (#38).

    uv run python tools/shared_files.py                # against the commit pinned here: exit 1 if different
    uv run python tools/shared_files.py --latest       # against its main: what is new there, exit 0
    uv run python tools/shared_files.py --upstream DIR # against a clone in DIR instead (either way)

openwyzesense has the originals: change a file there first, copy it here, then move PINNED to that commit. Two kinds:
whole files that are the same byte for byte, and Python files where everything the original defines at the top level
is the same here, except the names listed with a reason (this repository's copy may define more).
"""

import argparse
import ast
import pathlib
import sys
import urllib.request

ROOT = pathlib.Path(__file__).resolve().parents[1]
PINNED = 'aee336affa1e81b6512039fe04d6de75fc90f5c8'
RAW = 'https://raw.githubusercontent.com/HclX/openwyzesense'

SAME = {  # here: there
    'common/build_info.h': 'firmware/common/build_info.h',
    'common/endian.h': 'firmware/common/endian.h',
    'common/host_proto.c': 'firmware/common/host_proto.c',
    'common/host_proto.h': 'firmware/common/host_proto.h',
    'tools/image_id.py': 'tools/image_id.py',
    'tools/ws_bridge.py': 'tools/ws_bridge.py',
}
DEFINES = {  # a file at the same path in both: the names that may differ here
    'tools/sbl_common.py': {},
    'tools/uart_sbl.py': {
        'check_page31': 'takes the CCFG addresses from sbl_common.py: there is no uniflash.py here',
        'main': 'the same, no default port and no nv_json.py',
    },
}


def definitions(source):
    """The top-level definitions of a Python file: {name: its syntax tree as text}, without comments and layout."""
    out = {}
    for node in ast.parse(source).body:
        if isinstance(node, ast.FunctionDef | ast.ClassDef):
            out[node.name] = ast.dump(node)
        elif isinstance(node, ast.Assign):
            for t in node.targets:
                out[ast.unparse(t)] = ast.dump(node.value)
    return out


def differences(upstream, root=ROOT):
    """What differs, one line each. upstream(path) gives a file's bytes from openwyzesense."""
    out = []
    for here, there in SAME.items():
        if (root / here).read_bytes() != upstream(there):
            out.append(f'{here}: not the same as {there}')
    for path, may_differ in DEFINES.items():
        ours = definitions((root / path).read_bytes())
        for name, tree in definitions(upstream(path)).items():
            if name not in may_differ and ours.get(name) != tree:
                out.append(f'{path}: {name} is {"different" if name in ours else "missing"}')
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--latest', action='store_true', help="compare with openwyzesense's main, and only report")
    ap.add_argument('--upstream', type=pathlib.Path, help='a clone of openwyzesense to compare with, as it is')
    a = ap.parse_args()
    ref = 'main' if a.latest else PINNED

    def upstream(path):
        if a.upstream:
            return (a.upstream / path).read_bytes()
        with urllib.request.urlopen(f'{RAW}/{ref}/{path}', timeout=30) as r:
            return r.read()

    found = differences(upstream)
    for line in found:
        print(f'::warning::openwyzesense main has moved on: {line}' if a.latest else line)
    if not found:
        print(f'shared files: the same as in openwyzesense {a.upstream or ref[:12]}')
    sys.exit(1 if found and not a.latest else 0)


if __name__ == '__main__':
    main()
