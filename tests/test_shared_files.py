# tools/shared_files.py (#38) with an "openwyzesense" made of this repository's own files: no network.
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import shared_files as sf  # noqa: E402


def upstream(changed=None):
    here = {there: here for here, there in sf.SAME.items()}

    def get(path):
        data = (ROOT / here.get(path, path)).read_bytes()
        return changed[1](data) if changed and path == changed[0] else data

    return get


def test_no_difference():
    assert sf.differences(upstream()) == []


def test_a_changed_c_file_is_noticed():
    there = 'firmware/common/host_proto.h'
    assert sf.differences(upstream((there, lambda d: d + b'// new\n'))) == [
        f'common/host_proto.h: not the same as {there}'
    ]


def test_a_python_file_is_compared_by_its_definitions():
    f = 'tools/sbl_common.py'
    more = b'\n\ndef new_check():\n    pass\n\n\nAPP_END = 0x1D000\n'
    assert sf.differences(upstream((f, lambda d: d + more))) == [
        f'{f}: APP_END is different',
        f'{f}: new_check is missing',
    ]
    # comments, layout, and what only this repository has are no difference
    assert sf.differences(upstream((f, lambda d: b'# a comment\n' + d.replace(b'def slots_image', b'def other')))) == [
        f'{f}: other is missing'
    ]


def test_the_exceptions_are_still_there():
    for path, names in sf.DEFINES.items():
        assert set(names) <= set(sf.definitions((ROOT / path).read_bytes()))
