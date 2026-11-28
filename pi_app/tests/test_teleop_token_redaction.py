"""The drive token stays out of the access log (2026-11-28).

werkzeug logs the full request line, and the phone has to send the token as
?token= (a WebSocket cannot set headers), so every connect wrote it to the
wall-e journal in plain text.
"""

import logging

import pytest

from pi_app.web.teleop import RedactTokenFilter, TeleopSession, install_token_redaction

SECRET = "0123456789abcdef0123456789abcdef"


class _Capture(logging.Handler):
    def __init__(self):
        super().__init__()
        self.lines = []

    def emit(self, record):
        self.lines.append(record.getMessage())


def _logger(name):
    lg = logging.getLogger(name)
    lg.filters = []
    cap = _Capture()
    lg.addHandler(cap)
    lg.setLevel(logging.INFO)
    lg.propagate = False
    return lg, cap


@pytest.mark.parametrize("line", [
    f"GET /ws/drive?token={SECRET} HTTP/1.1",
    f"GET /ws/drive?cid=abc&token={SECRET}&x=1 HTTP/1.1",
    f"GET /drive?TOKEN={SECRET} HTTP/1.1",
    f"GET /ws/camera?token={SECRET}",
])
def test_werkzeug_style_record_is_redacted(line):
    lg, cap = _logger("test.redact.werkzeug")
    lg.addFilter(RedactTokenFilter())
    # werkzeug: _log("info", '%s - - [%s] "%s" %s %s', ...) with the request line in args
    lg.info('127.0.0.1 - - [28/Nov/2026 13:30:30] "%s" %s %s', line, "200", "-")
    assert len(cap.lines) == 1
    assert SECRET not in cap.lines[0]
    assert "REDACTED" in cap.lines[0]
    assert '" 200 -' in cap.lines[0]          # the rest of the line is kept


def test_lines_without_a_token_pass_unchanged():
    lg, cap = _logger("test.redact.plain")
    lg.addFilter(RedactTokenFilter())
    lg.info('"%s" %s %s', "GET /api/charger HTTP/1.1", "200", "-")
    assert cap.lines == ['"GET /api/charger HTTP/1.1" 200 -']


def test_register_teleop_installs_the_filter_once(tmp_path):
    from flask import Flask
    from pi_app.web.teleop import register_teleop
    lg = logging.getLogger("werkzeug")
    saved = list(lg.filters)
    try:
        lg.filters = []
        for _ in range(2):
            app = Flask(__name__)
            s = TeleopSession(command_sink=lambda l, r: None, require_rc_arm=False)
            register_teleop(app, s, token="T0K", token_path=str(tmp_path / "tok"))
        assert sum(isinstance(f, RedactTokenFilter) for f in lg.filters) == 1
        install_token_redaction()
        assert sum(isinstance(f, RedactTokenFilter) for f in lg.filters) == 1
    finally:
        lg.filters = saved
