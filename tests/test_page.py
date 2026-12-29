"""The relays' web page (web/index.html) in a real browser, against a stand-in for a relay: it starts without a script
error on every chip and role, shows what the status says, sends what the forms hold, and never takes text for HTML
(#17, #20 were bugs of this kind). And the page and both firmwares agree on the names in the status JSON.

Uses the machine's Google Chrome (GitHub's runners have it). Without one the tests are skipped; in CI that is an error.
"""

import copy
import http.server
import json
import os
import re
import threading
import urllib.parse
from pathlib import Path

import pytest

playwright = pytest.importorskip('playwright.sync_api')
expect = playwright.expect

ROOT = Path(__file__).resolve().parents[1]
PAGE = (ROOT / 'web/index.html').read_text()

BUILD = {'version': 'v0.2.24', 'id': '1122334455667788'}
RELAY = {
    'name': 'ows-relay-ab12',
    'mdns': 'ows-relay-ab12.local',
    'ssid': 'test-net',
    'url': 'ws://bridge.example:8080/ws/bridge',
    'ip': '192.0.2.7',
    'ap': False,
    'auth': True,
    'role': 0,
    'skip_gwsync': False,
    'gw_fw': 'ows',
    'stock_stored': False,
    'contact_flash': 'auto',
    'rssi': -61,
    'relay': 'connected',
    'connects': 2,
    'queued': 5,
    'replayed': 4,
    'dropped': 1,
    'waiting': 0,
    'uart_tx': 1000,
    'uart_rx': 2000,
    'uptime': 93784,
    'heap': 123456,
    'log': 'connected',
    'flash': '',
    'contact_mac': '777B42DF',
    'wires': {'power': 'red', 'minus': 'black', 'r': 'white', 't': '', 'm': '', 'c': '', 's': ''},
    'pins': {'power': 7, 'r': 5, 't': 4, 'm': 1, 'c': 2, 's': 6, 'w': -1},
    'build': 'v0.1.3 (ota_0)',
    'chip': 'ESP32-S3',
    'board': 'devkit',
    'fw_file': 'idf/build/ows_relay.bin',
    'gw': {
        'checked': True,
        'result': 'same',
        'via_cjtag': False,
        'msg': 'runs the carried gateway',
        'steps': 'asked its build\nthe same',
        'carried': BUILD,
        'running': BUILD,
    },
    'sensors': [
        {'mac': '77770001', 'type': 1, 'rssi': -50, 'bat_mv': 2950, 'seen_s': 3},
        {'mac': '77770002', 'type': 2, 'rssi': -90, 'bat_mv': 0, 'seen_s': 7200},
    ],
}
STATION = {**RELAY, 'role': 2, 'relay': 'down', 'log': 'station-only mode', 'sensors': []}
STATION['gw'] = {**RELAY['gw'], 'carried': None, 'running': None, 'steps': '', 'msg': 'provisioning station'}
ESP8266 = {k: v for k, v in RELAY.items() if k not in ('role', 'contact_flash')}
ESP8266 |= {'chip': 'ESP8266', 'board': 'd1_mini', 'pins': {**RELAY['pins'], 'power': -1}}

CJTAG = {
    'state': 'idle',
    'mode': 'none',
    'phase': 'none',
    'transport': 'cjtag',
    'active_transport': 'none',
    'pin_a': 1,
    'pin_b': 2,
    'tck_pin': -1,
    'tms_pin': -1,
    'power_detected': True,
    'bench_power': False,
    'power_on': False,
    'sbl_map': {'found': False},
    'mac': '',
    'user_id': '0x00000000',
    'bl_config': '0x00000000',
    'ieee_mac': '0000000000000000',
    'pages_done': 0,
    'total_pages': 32,
    'slips': 0,
    'done_seq': 0,
    'awaiting_detach': False,
    'staged_bytes': 0,
    'staged_pages': 0,
    'staged_wipe_nv': False,
    'staged_name': '',
    'identified': False,
    'id_transport': 'none',
    'id_tck': -1,
    'id_tms': -1,
    'history_count': 0,
    'slots_max': 64,
    'pool_used': 0,
    'pool_total': 288,
    'health': {'valid': False},
    'dumps': [],
    'msg': 'Ready',
}


class Relay:
    """Serves the page and the two JSONs, and keeps what was posted."""

    def __init__(self, status, cjtag=None):
        self.status, self.cjtag, self.posts = copy.deepcopy(status), copy.deepcopy(cjtag or CJTAG), []
        relay = self

        class Handler(http.server.BaseHTTPRequestHandler):
            def log_message(self, *args):
                pass

            def answer(self, code, ctype, body):
                self.send_response(code)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                path = self.path.split('?')[0]
                if path in ('/', '/setup'):
                    self.answer(200, 'text/html', PAGE.encode())
                elif path in ('/api/status', '/api/cjtag'):
                    a = relay.status if path == '/api/status' else relay.cjtag
                    self.answer(200, 'application/json', a if isinstance(a, bytes) else json.dumps(a).encode())
                elif path.startswith('/pads/') or path == '/favicon.ico':
                    self.answer(200, 'image/svg+xml', b'<svg xmlns="http://www.w3.org/2000/svg"/>')
                else:
                    self.answer(404, 'text/plain', b'no such page')

            def do_POST(self):
                body = self.rfile.read(int(self.headers.get('Content-Length', 0)))
                relay.posts.append((self.path, body))
                self.answer(200, 'text/plain', b'done <b>it</b>\n')

        self.server = http.server.ThreadingHTTPServer(('127.0.0.1', 0), Handler)
        self.url = f'http://127.0.0.1:{self.server.server_port}'
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()


@pytest.fixture(scope='module')
def browser():
    with playwright.sync_playwright() as pw:
        try:
            b = pw.chromium.launch(channel='chrome')
        except playwright.Error as e:
            if os.environ.get('CI'):
                raise
            pytest.skip(f'no Google Chrome here: {str(e).splitlines()[0]}')
        yield b
        b.close()


@pytest.fixture
def open_page(browser):
    """open_page(status, cjtag=None, path='/') -> (page, relay). Any script error fails the test at its end."""
    errors, todo = [], []

    def open_(status, cjtag=None, path='/', width=1200):
        relay = Relay(status, cjtag)
        page = browser.new_page(viewport={'width': width, 'height': 800})
        todo.append((page, relay))
        page.on('pageerror', lambda e: errors.append(str(e)))
        page.on('dialog', lambda d: errors.append(f'dialog: {d.message}'))
        page.goto(relay.url + path)
        expect(page.locator('#pilltext')).not_to_have_text('loading')
        return page, relay

    yield open_
    for page, relay in todo:
        page.close()
        relay.close()
    assert errors == []


def text(page, sel):
    return page.locator(sel).inner_text()


@pytest.mark.parametrize('status', [RELAY, STATION, ESP8266], ids=['relay', 'station', 'esp8266'])
@pytest.mark.parametrize('width', [390, 1200])
def test_every_tab_opens(open_page, status, width):
    page, _ = open_page(status, width=width)
    expect(page).to_have_title(re.compile('ows-relay-ab12 · ESP'))
    tabs = page.locator('nav button:visible')
    names = [tabs.nth(i).get_attribute('data-tab') for i in range(tabs.count())]
    assert names == (['status', 'probe', 'update', 'setup'] if status is STATION else ['status', 'update', 'setup'])
    for name in names:
        page.click(f'nav button[data-tab={name}]')
        shown = page.locator('main section:visible')
        assert shown.count() == 1 and shown.get_attribute('id') == name
        # no sideways scrolling, on a phone either
        assert page.evaluate('document.documentElement.scrollWidth <= innerWidth')
        assert page.locator('#fwonline').is_visible() == (name == 'update' and status is not ESP8266)


def test_status_values(open_page):
    page, relay = open_page(RELAY)
    assert text(page, '#pilltext') == 'gateway link connected' and text(page, '#url') == RELAY['url']
    assert text(page, '#where') == '192.0.2.7 · ows-relay-ab12.local'
    assert text(page, '#up') == '1d 2h 3m' and text(page, '#rssi') == '-61 dBm' and text(page, '#queued') == '5 alarms'
    assert text(page, '#gwrun') == 'v0.2.24 · 11223344' and text(page, '#gwmsg') == 'runs the carried gateway'
    rows = [r.split('\t') for r in page.locator('#snsbody').inner_text().split('\n')]
    assert rows[0] == ['77770001', 'contact v1', '-50 dBm', '2.95 V (2950 mV)', 'just now']
    assert rows[1] == ['77770002', 'motion v1', '-90 dBm', '–', '2h 0m ago']

    # the next poll: a lost link, a sensor gone, the gateway did not answer
    relay.status |= {'relay': 'down', 'sensors': RELAY['sensors'][1:]}
    relay.status['gw'] |= {'running': None, 'result': 'failed', 'msg': 'no answer'}
    expect(page.locator('#pilltext')).to_have_text('gateway link not connected')
    assert page.locator('#snsbody tr').count() == 1 and text(page, '#gwrun') == 'unknown'
    assert page.locator('#gwmsg').get_attribute('class') == 'bad'

    # not set up yet
    relay.status |= {'url': '', 'ip': '', 'ap': True}
    expect(page.locator('#pilltext')).to_have_text('no bridge set up')
    assert text(page, '#where') == 'not on Wi-Fi · setup access point ows-relay-ab12 up'


def test_a_broken_answer_is_said_and_gets_over_it(open_page):
    page, relay = open_page(RELAY)
    good, relay.status = relay.status, b'{"name":"ows'  # cut short, as in #17
    expect(page.locator('#pilltext')).to_have_text('relay not answering')
    relay.status = good
    expect(page.locator('#pilltext')).to_have_text('gateway link connected')


def test_text_is_never_html(open_page):
    bad = '<img src=x onerror=alert(1)>"\'&'
    status = copy.deepcopy(STATION)
    status |= {k: bad for k in ('name', 'mdns', 'ssid', 'url', 'log', 'flash', 'contact_mac', 'build', 'board')}
    status['wires'] = dict.fromkeys(status['wires'], bad)
    status['gw'] |= {'msg': bad, 'steps': bad, 'running': {'version': bad, 'id': bad}}
    status['sensors'] = [{**RELAY['sensors'][0], 'mac': bad}]
    dump = {'slot': 0, 'mac': bad, 'ieee_mac': bad, 'model': bad, 'fw_info': bad, 'exported': False, 'seq': 1}
    health = {'valid': True, 'mac_source': 'none', 'sbl_state': 'x', 'model': bad, 'fw_info': bad, 'cached_slot': 0}
    cjtag = {**CJTAG, 'mac': bad, 'msg': bad, 'staged_name': bad, 'staged_pages': 1, 'dumps': [dump], 'health': health}
    page, _ = open_page(status, cjtag)
    page.click('nav button[data-tab=probe]')
    expect(page.locator('#cjmsg')).to_have_text(bad)
    page.click('nav button[data-tab=setup]')
    assert page.locator('img[src=x]').count() == 0
    assert text(page, '#name').startswith(bad)


def test_setup_sends_the_form(open_page):
    page, relay = open_page(RELAY, path='/setup')
    assert page.locator('#setup').is_visible()
    assert page.input_value('#seturl') == 'bridge.example:8080' and page.input_value('#ssid') == 'test-net'
    page.fill('input[name=token]', ' a&b=c% ')
    for typed in ('other.example:9000', 'http://other.example:9000/ws/bridge '):  # as asked for, or pasted whole
        page.fill('#seturl', typed)
        with page.expect_response('**/setup'):
            page.click('#setupform button')
        path, body = relay.posts.pop()
        form = dict(urllib.parse.parse_qsl(body.decode(), keep_blank_values=True))
        assert path == '/setup' and form['url'] == 'ws://other.example:9000/ws/bridge' and form['token'] == 'a&b=c%'
        assert form['ssid'] == 'test-net' and form['role'] == '0' and form['gw_fw'] == 'ows'
        assert 'token_clear' not in form and 'admin_pass_clear' not in form
    page.check('input[name=token_clear]')
    page.check('input[name=admin_pass_clear]')
    with page.expect_response('**/setup'):
        page.click('#setupform button')
    path, body = relay.posts.pop()
    form = dict(urllib.parse.parse_qsl(body.decode(), keep_blank_values=True))
    assert path == '/setup' and form['token_clear'] == '1' and form['admin_pass_clear'] == '1'
    expect(page.locator('#setupmsg')).to_have_text('done <b>it</b>')


def test_radio_upload(open_page, tmp_path):
    image = tmp_path / 'app.bin'
    block = (
        b'OWSB\x01\0\0\0'
        + bytes(range(8))
        + b'gateway-contact-v1'.ljust(24, b'\0')
        + b'Wyze Sense v1 contact'.ljust(24, b'\0')
        + b'gateway'.ljust(12, b'\0')
    )
    image.write_bytes(b'\xff' * 64 + block + b'v9.9'.ljust(40, b'\0') + b'\xff' * 12)
    page, relay = open_page(RELAY)
    page.click('nav button[data-tab=update]')
    page.set_input_files('#gwfile', image)
    expect(page.locator('#cgwver')).to_have_text('v9.9 · 00010203')
    assert text(page, '#cgwapp') == 'gateway · gateway-contact-v1 (Wyze Sense v1 contact)'
    assert not page.locator('#gwgo').is_disabled()
    page.click('#gwgo')
    expect(page.locator('#cgwmsg')).to_have_text('done <b>it</b>')
    path, body = relay.posts.pop(0)
    assert path == '/contact/flash?keep=1' and b'name="image"' in body and image.read_bytes() in body

    dongle = tmp_path / 'dongle.bin'
    dblock = (
        b'OWSB\x01\0\0\0'
        + bytes(range(8))
        + b'gateway-dongle'.ljust(24, b'\0')
        + b'Wyze Sense dongle'.ljust(24, b'\0')
        + b'gateway'.ljust(12, b'\0')
    )
    dongle.write_bytes(b'\xff' * 64 + dblock + b'v9.9'.ljust(40, b'\0') + b'\xff' * 12)
    page.set_input_files('#gwfile', dongle)
    expect(page.locator('#cgwmsg')).to_contain_text('Board/app mismatch')
    assert page.locator('#gwgo').is_disabled() and page.locator('#gwforcewrap').is_visible()
    page.check('#gwforce')
    assert not page.locator('#gwgo').is_disabled()
    page.click('#gwgo')
    expect(page.locator('#cgwmsg')).to_have_text('done <b>it</b>')
    path, _ = relay.posts.pop(0)
    assert path == '/contact/flash?keep=1&force=1'


def test_station_states(open_page):
    dumps = [
        {
            'slot': s,
            'mac': f'7777000{s}',
            'ieee_mac': '00124B0000000001',
            'model': 'leak-v2',
            'fw_info': 'Stock leak-v2',
        }
        | {'exported': s == 0, 'seq': s + 1}
        for s in range(2)
    ]
    page, relay = open_page(STATION, {**CJTAG, 'dumps': dumps, 'pool_used': 33, 'history_count': 7})
    page.click('nav button[data-tab=probe]')
    expect(page.locator('#cjdmpcnt')).to_have_text('2')
    assert text(page, '#cjstate') == 'Ready' and text(page, '#cjpool') == '33/288' and text(page, '#cjhistcnt') == '7'
    rows = page.locator('#cjdmptbl tr')
    assert '77770001' in rows.nth(0).inner_text() and 'New' in rows.nth(0).inner_text()  # the newest first
    assert 'Exported' in rows.nth(1).inner_text()
    assert page.is_enabled('#cjclrexp') and text(page, '#cjexpunexp') == 'Export New (1) (.tar)'

    with page.expect_response('**/cjtag/provision*'):
        page.click('#cjarmdumponly')
    assert [path for path, _ in relay.posts] == ['/cjtag/provision?transport=cjtag&auto_fix=1&force_dump=0&flash=0']

    relay.cjtag |= {'state': 'running', 'mode': 'dump', 'phase': 'dump', 'mac': '77770003', 'pages_done': 16}
    expect(page.locator('#cjstate')).to_have_text('Dumping…')
    assert text(page, '#cjpages') == '16 / 32 pages (50%)' and page.is_disabled('#cjarmprov')
    relay.cjtag |= {'state': 'slipped', 'slips': 1, 'msg': 'hold on'}
    expect(page.locator('#cjstate')).to_have_text('Paused (probe slip) — reconnect sensor')
    assert text(page, '#cjpages').endswith('1 slip(s)') and page.is_enabled('#cjdisarm')
    relay.cjtag |= {'state': 'done', 'pages_done': 32, 'done_seq': 1}
    relay.cjtag['health'] = {'valid': True, 'mac_source': 'page29', 'sbl_state': 'enable_no_erase', 'in_history': False}
    relay.cjtag['health'] |= {'cached_slot': 1, 'model': 'leak-v2', 'fw_info': 'Stock leak-v2'}
    expect(page.locator('#cjstate')).to_have_text('Complete!')
    assert 'Cached (slot #2)' in text(page, '#cjhealth') and page.is_visible('#cjrepdiag')
    assert page.input_value('#cjrelsensor') == 'leak-v2'


# --- the names in the JSON: what the page reads, the firmware writes ---


def keys_written(path, start, end='\n}\n'):
    source = (ROOT / path).read_text()
    body = source[source.index(start) :]
    return set(re.findall(r'\\"(\w+)\\"\s*:', body[: body.index(end)]))


def keys_read(start, end, var):
    body = PAGE[PAGE.index(start) :]
    return set(re.findall(rf'(?<![\w$.)]){var}\.([a-z]\w*)', body[: body.index(end)]))


def keys_of(value):
    if isinstance(value, dict):
        return set(value) | set().union(*map(keys_of, value.values()))
    return set().union(*map(keys_of, value)) if isinstance(value, list) else set()


def test_status_names_agree():
    esp32 = keys_written('idf/main/web.c', 'static esp_err_t api_status(')
    esp8266 = keys_written('esp8266/src/main.cpp', 'void api_status()')
    read = keys_read('async function poll()', 'setInterval(poll', 's') | keys_read('function noteWires', '}\n', 's')
    assert len(read) > 25  # the search above still finds them
    assert read <= esp32 and read - {'role', 'contact_flash'} <= esp8266
    assert keys_of(RELAY) <= esp32  # the stand-in above makes nothing up


def test_station_names_agree():
    written = keys_written('idf/main/cjtag_task.c', 'size_t cjtag_task_json(')
    read = keys_read('async function pollCjtag()', 'setInterval(pollCjtag', 'c')
    read |= keys_read('async function pollCjtag()', 'setInterval(pollCjtag', 'h')
    read |= keys_read('function renderDumps', 'async function pollCjtag()', 'd')
    assert len(read) > 40
    assert read <= written
    assert keys_of(CJTAG) <= written
