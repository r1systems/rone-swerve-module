"""Real local HTTP, simulation lifecycle, configuration and export integration."""
import io
import json
import threading
import time
import urllib.error
import urllib.request
import zipfile
from http.server import ThreadingHTTPServer
from pathlib import Path

import pytest
from rone_swerve.workbench import Workbench, handler_for


@pytest.fixture
def server(tmp_path, monkeypatch):
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    app = Workbench(tmp_path / 'config.json')
    http = ThreadingHTTPServer(('127.0.0.1', 0), handler_for(app))
    thread = threading.Thread(target=http.serve_forever, daemon=True)
    thread.start()
    yield app, f'http://127.0.0.1:{http.server_port}'
    http.shutdown()
    http.server_close()
    app.close()
    thread.join()


def request(server, path, data=None, headers=None):
    app, url = server
    defaults = {'X-Rone-Token': app.token, 'Content-Type': 'application/json'}
    defaults.update(headers or {})
    raw = None if data is None else json.dumps(data).encode()
    return urllib.request.urlopen(urllib.request.Request(url + path, data=raw, headers=defaults), timeout=5)


def test_local_session_boundary(server):
    html = request(server, '/').read().decode()
    assert server[0].token in html and '__RONE_TOKEN__' not in html
    for path, body, headers in [('/api/connect', {}, {'X-Rone-Token': 'wrong'}),
                                ('/api/connect', {}, {'Origin': 'https://unrelated.example'}),
                                ('/api/state', None, {'Host': 'rebound.example'})]:
        with pytest.raises(urllib.error.HTTPError) as exc:
            request(server, path, body, headers)
        assert exc.value.code == 403


def test_simulated_control_and_diagnostics(server):
    request(server, '/api/connect', {})
    request(server, '/api/start', {'suppress_notice': True})
    request(server, '/api/command', {'vx': .2, 'vy': 0, 'wz': 0})
    deadline = time.monotonic() + .4
    while time.monotonic() < deadline:
        state = json.load(request(server, '/api/state'))
        if any((m['drive_velocity_rad_s'] or 0) > 0 for m in state['modules']):
            break
        time.sleep(.02)
    assert state['running']
    assert any((m['drive_velocity_rad_s'] or 0) > 0 for m in state['modules'])
    assert state['preferences']['suppress_motion_notice']
    request(server, '/api/stop', {})
    assert not json.load(request(server, '/api/state'))['running']
    recording = json.load(request(server, '/api/download/diagnostics'))
    assert recording['can_frames'] and recording['state']['history']
    assert all('timestamp' in frame for frame in recording['can_frames'])


def test_exports_and_invalid_config_are_transactional(server):
    original = json.load(request(server, '/api/state'))['config']
    bad = json.loads(json.dumps(original))
    bad['modules'][0]['wheel_radius_m'] = -1
    with pytest.raises(urllib.error.HTTPError):
        request(server, '/api/config', {'config': bad})
    assert json.load(request(server, '/api/state'))['config'] == original
    with zipfile.ZipFile(io.BytesIO(request(server, '/api/download/bundle').read())) as archive:
        assert {'rone.json', 'rone_config.h', 'rone.urdf', 'rone.yaml'} <= set(archive.namelist())
        assert json.loads(archive.read('rone.json'))['modules'] == original['modules']


def test_stop_cancels_commissioning_without_waiting_for_timeout(server):
    request(server, '/api/connect', {})
    server[0].system.transport.missing.add(('rs04', 1))
    request(server, '/api/commission', {'action': 'readback', 'module': 'front_left', 'params': {}})
    time.sleep(.01)
    began = time.monotonic()
    request(server, '/api/stop', {})
    assert time.monotonic() - began < 1
    state = json.load(request(server, '/api/state'))
    assert not state['running']
    assert state['jobs'][-1]['status'] == 'failed'
    assert 'cancelled' in state['jobs'][-1]['message']
    assert not server[0].system.cancel_event.is_set()
    server[0].system.transport.missing.clear()
    request(server, '/api/start', {})
    assert json.load(request(server, '/api/state'))['running']
    request(server, '/api/stop', {})


def test_discovery_response_lists_selectable_devices(server):
    request(server, '/api/connect', {})
    found = json.load(request(server, '/api/discover', {}))['devices']
    assert len(found) == 8
    assert {item['protocol'] for item in found} == {'rs04', 'r1_driver'}
    assert all(item['serial'] for item in found if item['protocol'] == 'rs04')


def test_usb_setup_round_trip(server):
    def post(route, **values):
        with request(server, '/api/usb-' + route, values) as response:
            return json.load(response)

    app, _ = server
    initial = app.config.to_dict()
    port, = post('ports')['ports']
    for offset in (3, 1, 2, 0):
        review = post('preview', port=port, offset=offset)
        assert review['proposed']['can_send_id'] == 0x1801E001 + 3 * offset
        assert review['proposed']['can_receive_id'] == 0x1801E600 + offset
        assert review['proposed']['can_bitrate'] == 500000
        with pytest.raises(urllib.error.HTTPError):
            post('save', ticket=review['ticket'])
        assert post('save', ticket=review['ticket'], confirm=True) == dict(verified=True, simulated=True)
        with pytest.raises(urllib.error.HTTPError):
            post('save', ticket=review['ticket'], confirm=True)
        assert post('preview', port=port, offset=offset)['ticket'] is None
    assert app.config.to_dict() == initial


def test_usb_rejects_invalid_targets_and_stale_reviews(server):
    app, _ = server
    port, = app.action('usb-ports', {})['ports']
    for invalid in [dict(offset=63), dict(offset=True), dict(bitrate=1000000), dict(port='/tmp/fake')]:
        with pytest.raises(ValueError):
            app.action('usb-preview', {**dict(offset=1, port=port), **invalid})
    review = app.action('usb-preview', dict(port=port, offset=1, bitrate=250000))
    app.usb.simulated.maximum_speed_rpm += 1
    with pytest.raises(RuntimeError, match='changed'):
        app.action('usb-save', dict(ticket=review['ticket'], confirm=True))
    assert app.usb.simulated.can_bitrate == 500000
    app.action('connect', {})
    with pytest.raises(ValueError, match='Disconnect'):
        app.action('usb-preview', dict(port=port, offset=2))


def test_retired_adapter_reopens_in_simulation(tmp_path, monkeypatch):
    from rone_swerve import Config
    monkeypatch.setattr(Path, 'home', lambda: tmp_path)
    path = tmp_path / 'old.json'
    config = Config.default_vehicle().to_dict()
    config['can'].update(backend='retired', bitrate=250000)
    path.write_text(json.dumps(config))
    app = Workbench(path)
    try:
        assert app.config['can'] == dict(backend='simulator', channel='can0', bitrate=250000)
        assert json.loads(path.read_text()) == config
    finally:
        app.close()
