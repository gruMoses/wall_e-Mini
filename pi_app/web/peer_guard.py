"""Local-peer guard for the web control routes (docs/status_audit_2026-11-25.md
section 2, item 3).

The control POST routes (follow-me, netting mute, waypoint nav, charger)
have no authentication. This guard refuses any peer that is not on a local
or tailnet address, with HTTP 403 and one warning line:

- loopback (127.0.0.0/8, ::1): a shell on the robot, and ``tailscale serve``,
  which proxies the tailnet HTTPS address to 127.0.0.1:8080;
- RFC 1918 private LAN (10/8, 172.16/12, 192.168/16): the phone on home Wi-Fi;
- Tailscale CGNAT 100.64.0.0/10 and its IPv6 range fd7a:115c:a1e0::/48;
- IPv6 link-local and unique-local (fe80::/10, fc00::/7).

The server binds IPv4 0.0.0.0 (``OakWebViewerConfig.host``); the IPv6 ranges
are for a future dual-stack bind.

Behind ``tailscale serve`` the socket peer is always loopback, so two more
checks apply to a loopback peer only (a LAN peer's headers are its own and
are ignored):
- a ``Tailscale-Funnel-Request`` header refuses: Funnel would put the robot
  on the public internet, and it must never be on (docs/phone_app_tailscale.md);
- the last ``X-Forwarded-For`` entry (the one the proxy adds: the real
  client) must itself be an allowed address.

This is not authentication: any device on the home LAN or the tailnet
passes. It closes the routes to everything else.
"""

from __future__ import annotations

import functools
import ipaddress
import json
import logging
import threading
import time

logger = logging.getLogger(__name__)

ALLOWED_NETWORKS = tuple(ipaddress.ip_network(n) for n in (
    "127.0.0.0/8",
    "10.0.0.0/8",
    "172.16.0.0/12",
    "192.168.0.0/16",
    "100.64.0.0/10",        # Tailscale IPv4
    "::1/128",
    "fd7a:115c:a1e0::/48",  # Tailscale IPv6
    "fe80::/10",
    "fc00::/7",
))

FUNNEL_HEADER = "Tailscale-Funnel-Request"
_WARN_EVERY_S = 10.0


def _parse_ip(text):
    if not isinstance(text, str):
        return None
    text = text.strip()
    if text.startswith("[") and text.endswith("]"):
        text = text[1:-1]
    text = text.split("%", 1)[0]   # IPv6 zone id
    try:
        ip = ipaddress.ip_address(text)
    except ValueError:
        return None
    mapped = getattr(ip, "ipv4_mapped", None)
    return mapped if mapped is not None else ip


def address_allowed(text) -> bool:
    """True when ``text`` is an IP address on a local or tailnet network."""
    ip = _parse_ip(text)
    return ip is not None and any(ip in net for net in ALLOWED_NETWORKS)


def check_peer(remote_addr, headers) -> tuple[bool, str]:
    """(allowed, reason). ``headers`` is any mapping with ``get``."""
    ip = _parse_ip(remote_addr)
    if ip is None:
        return False, "unparsable peer address"
    if not any(ip in net for net in ALLOWED_NETWORKS):
        return False, "peer not on a local or tailnet network"
    if ip.is_loopback and headers is not None:
        if headers.get(FUNNEL_HEADER) is not None:
            return False, "Tailscale Funnel request"
        xff = headers.get("X-Forwarded-For")
        if xff is not None:
            client = xff.split(",")[-1].strip()
            if not address_allowed(client):
                return False, f"forwarded client {client!r} not on a local or tailnet network"
    return True, "ok"


class _WarnLimiter:
    """At most one warning per peer every ``_WARN_EVERY_S``, so a scanner
    cannot flood the journal."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._last: dict[str, float] = {}

    def should_log(self, key: str, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else now
        with self._lock:
            last = self._last.get(key)
            if last is not None and now - last < _WARN_EVERY_S:
                return False
            if len(self._last) > 256:
                self._last.clear()
            self._last[key] = now
            return True


_limiter = _WarnLimiter()


def local_peer_required(view):
    """Flask view decorator: 403 JSON and a warning for a non-local peer."""

    @functools.wraps(view)
    def wrapper(*args, **kwargs):
        from flask import Response, request

        ok, reason = check_peer(request.remote_addr, request.headers)
        if not ok:
            peer = str(request.remote_addr)
            if _limiter.should_log(peer):
                logger.warning("Refused %s %s from %s: %s (X-Forwarded-For %r)",
                               request.method, request.path, peer, reason,
                               request.headers.get("X-Forwarded-For"))
            return Response(json.dumps({"error": "local network only", "reason": reason}),
                            status=403, content_type="application/json")
        return view(*args, **kwargs)

    return wrapper
