"""The saved shape of a replay route (route_v2), pure and hardware-free.

A route_v2 file is a JSON OBJECT, never a list. That is deliberate: the
legacy ``waypoint_nav.load_waypoints()`` reads a JSON list of waypoint dicts,
so handing it a route_v2 file raises instead of driving a route it cannot
understand (a dict iterates as its string keys and ``wp["lat"]`` then fails).
Phase 1 keeps that fail-closed property as a test.

File shape::

    {
      "version": 2,
      "name": "garage_to_barn",
      "created_iso": "2026-12-13T12:00:00",        # optional
      "segments": [
        {"id": "seg_1", "type": "DRIVE_RTK",
         "waypoints": [{"lat": 44.1, "lon": -123.2, "name": ""}],
         "arrive_heading_deg": null, "max_speed_byte": null,
         "arrival_radius_m": null},
        {"id": "seg_2", "type": "GATE_PASS", "gate_kind": "farm",
         "start_mode": "watch", "stage_lat": 44.1, "stage_lon": -123.2,
         "stage_heading_deg": 97.5, "clear_lat": null, "clear_lon": null}
      ]
    }

Segment types ``BRIDGE_CROSS``, ``EXIT_INDOOR``, ``ENTER_INDOOR`` and
``LOCK_RUN`` belong to later phases. They are accepted here (a route saved
by a later phase still parses, and their extra keys are not rejected because
this phase does not know them yet) but ``RouteMission`` refuses to run them.

Validation is strict for everything Phase 1 executes: version exactly 2, a
non-empty segment list, unique non-empty ids, finite coordinates inside
[-90, 90] / [-180, 180], known enums, and no unknown keys on a ``DRIVE_RTK``
or ``GATE_PASS`` segment (a typo there must not read as "field absent").
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any, Optional

ROUTE_VERSION = 2

DRIVE_RTK = "DRIVE_RTK"
GATE_PASS = "GATE_PASS"
BRIDGE_CROSS = "BRIDGE_CROSS"
EXIT_INDOOR = "EXIT_INDOOR"
ENTER_INDOOR = "ENTER_INDOOR"
LOCK_RUN = "LOCK_RUN"

# Every type a route file may name.
SEGMENT_TYPES: tuple[str, ...] = (
    DRIVE_RTK,
    GATE_PASS,
    BRIDGE_CROSS,
    EXIT_INDOOR,
    ENTER_INDOOR,
    LOCK_RUN,
)
# The types Phase 1 knows how to run. Everything else fails closed.
EXECUTABLE_SEGMENT_TYPES: tuple[str, ...] = (DRIVE_RTK, GATE_PASS)

GATE_KINDS: tuple[str, ...] = ("farm", "wire", "man")
GATE_START_MODES: tuple[str, ...] = ("watch", "operator")

# Motor bytes are 0-254 with 126 = stop, so a speed CAP is an offset from
# neutral: 1..127.
MAX_SPEED_BYTE_RANGE = (1, 127)
ARRIVAL_RADIUS_RANGE_M = (0.1, 50.0)

_WAYPOINT_KEYS = frozenset({"lat", "lon", "name"})
_DRIVE_RTK_KEYS = frozenset({
    "id", "type", "waypoints", "arrive_heading_deg", "max_speed_byte",
    "arrival_radius_m",
})
_GATE_PASS_KEYS = frozenset({
    "id", "type", "gate_kind", "start_mode", "stage_lat", "stage_lon",
    "stage_heading_deg", "clear_lat", "clear_lon",
})
_ROUTE_KEYS = frozenset({"version", "name", "created_iso", "segments"})


class RouteSchemaError(ValueError):
    """A route file or object that must not be driven."""


def _is_num(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _finite(where: str, value: Any) -> float:
    if not _is_num(value):
        raise RouteSchemaError(f"{where}: expected a number, got {type(value).__name__}")
    out = float(value)
    if not math.isfinite(out):
        raise RouteSchemaError(f"{where}: must be finite, got {value!r}")
    return out


def _lat(where: str, value: Any) -> float:
    out = _finite(where, value)
    if not -90.0 <= out <= 90.0:
        raise RouteSchemaError(f"{where}: latitude out of range [-90, 90]: {out}")
    return out


def _lon(where: str, value: Any) -> float:
    out = _finite(where, value)
    if not -180.0 <= out <= 180.0:
        raise RouteSchemaError(f"{where}: longitude out of range [-180, 180]: {out}")
    return out


def _heading(where: str, value: Any) -> float:
    out = _finite(where, value)
    if not -360.0 <= out <= 360.0:
        raise RouteSchemaError(f"{where}: heading out of range [-360, 360]: {out}")
    return out


def _str(where: str, value: Any, allow_empty: bool = True) -> str:
    if not isinstance(value, str):
        raise RouteSchemaError(f"{where}: expected a string, got {type(value).__name__}")
    if not allow_empty and not value.strip():
        raise RouteSchemaError(f"{where}: must not be empty")
    return value


def _enum(where: str, value: Any, allowed: tuple[str, ...]) -> str:
    out = _str(where, value)
    if out not in allowed:
        raise RouteSchemaError(f"{where}: {out!r} is not one of {list(allowed)}")
    return out


def _reject_unknown(where: str, obj: dict, allowed: frozenset) -> None:
    unknown = sorted(set(obj) - allowed)
    if unknown:
        raise RouteSchemaError(f"{where}: unknown key(s) {unknown}")


@dataclass(frozen=True)
class RouteWaypoint:
    lat: float
    lon: float
    name: str = ""

    def to_json(self) -> dict:
        return {"lat": self.lat, "lon": self.lon, "name": self.name}


@dataclass(frozen=True)
class RouteSegment:
    """One leg of a route. Which fields carry meaning depends on ``type``.

    ``DRIVE_RTK``: ``waypoints`` (at least one) plus the optional
    ``arrive_heading_deg``, ``max_speed_byte`` and ``arrival_radius_m``
    overrides. ``GATE_PASS``: ``gate_kind``, ``start_mode``, the staging pose
    (``stage_lat``, ``stage_lon``, ``stage_heading_deg``) and the optional
    clear point behind the gate (``clear_lat``, ``clear_lon``).
    """

    id: str
    type: str
    waypoints: tuple[RouteWaypoint, ...] = ()
    arrive_heading_deg: Optional[float] = None
    max_speed_byte: Optional[int] = None
    arrival_radius_m: Optional[float] = None
    gate_kind: Optional[str] = None
    start_mode: Optional[str] = None
    stage_lat: Optional[float] = None
    stage_lon: Optional[float] = None
    stage_heading_deg: Optional[float] = None
    clear_lat: Optional[float] = None
    clear_lon: Optional[float] = None

    @property
    def executable(self) -> bool:
        return self.type in EXECUTABLE_SEGMENT_TYPES

    def to_json(self) -> dict:
        if self.type == DRIVE_RTK:
            return {
                "id": self.id,
                "type": self.type,
                "waypoints": [wp.to_json() for wp in self.waypoints],
                "arrive_heading_deg": self.arrive_heading_deg,
                "max_speed_byte": self.max_speed_byte,
                "arrival_radius_m": self.arrival_radius_m,
            }
        if self.type == GATE_PASS:
            return {
                "id": self.id,
                "type": self.type,
                "gate_kind": self.gate_kind,
                "start_mode": self.start_mode,
                "stage_lat": self.stage_lat,
                "stage_lon": self.stage_lon,
                "stage_heading_deg": self.stage_heading_deg,
                "clear_lat": self.clear_lat,
                "clear_lon": self.clear_lon,
            }
        return {"id": self.id, "type": self.type}


@dataclass(frozen=True)
class RouteV2:
    name: str
    segments: tuple[RouteSegment, ...]
    version: int = ROUTE_VERSION
    created_iso: Optional[str] = None

    def __len__(self) -> int:
        return len(self.segments)

    def segment(self, index: int) -> RouteSegment:
        return self.segments[index]

    def to_json(self) -> dict:
        out: dict[str, Any] = {"version": self.version, "name": self.name}
        if self.created_iso is not None:
            out["created_iso"] = self.created_iso
        out["segments"] = [seg.to_json() for seg in self.segments]
        return out


def _parse_waypoint(where: str, obj: Any) -> RouteWaypoint:
    if not isinstance(obj, dict):
        raise RouteSchemaError(f"{where}: expected an object, got {type(obj).__name__}")
    _reject_unknown(where, obj, _WAYPOINT_KEYS)
    for key in ("lat", "lon"):
        if key not in obj:
            raise RouteSchemaError(f"{where}: missing {key!r}")
    return RouteWaypoint(
        lat=_lat(f"{where}.lat", obj["lat"]),
        lon=_lon(f"{where}.lon", obj["lon"]),
        name=_str(f"{where}.name", obj.get("name", "")),
    )


def _parse_drive_rtk(where: str, obj: dict, seg: RouteSegment) -> RouteSegment:
    _reject_unknown(where, obj, _DRIVE_RTK_KEYS)
    raw = obj.get("waypoints")
    if not isinstance(raw, list):
        raise RouteSchemaError(
            f"{where}.waypoints: expected a list, got {type(raw).__name__}"
        )
    if not raw:
        raise RouteSchemaError(f"{where}.waypoints: DRIVE_RTK needs at least one waypoint")
    waypoints = tuple(
        _parse_waypoint(f"{where}.waypoints[{i}]", wp) for i, wp in enumerate(raw)
    )

    arrive = obj.get("arrive_heading_deg")
    if arrive is not None:
        arrive = _heading(f"{where}.arrive_heading_deg", arrive)

    speed = obj.get("max_speed_byte")
    if speed is not None:
        if not isinstance(speed, int) or isinstance(speed, bool):
            raise RouteSchemaError(
                f"{where}.max_speed_byte: expected an int, got {type(speed).__name__}"
            )
        lo, hi = MAX_SPEED_BYTE_RANGE
        if not lo <= speed <= hi:
            raise RouteSchemaError(
                f"{where}.max_speed_byte: out of range [{lo}, {hi}]: {speed}"
            )

    radius = obj.get("arrival_radius_m")
    if radius is not None:
        radius = _finite(f"{where}.arrival_radius_m", radius)
        lo, hi = ARRIVAL_RADIUS_RANGE_M
        if not lo <= radius <= hi:
            raise RouteSchemaError(
                f"{where}.arrival_radius_m: out of range [{lo}, {hi}]: {radius}"
            )

    return replace(
        seg,
        waypoints=waypoints,
        arrive_heading_deg=arrive,
        max_speed_byte=speed,
        arrival_radius_m=radius,
    )


def _parse_gate_pass(where: str, obj: dict, seg: RouteSegment) -> RouteSegment:
    _reject_unknown(where, obj, _GATE_PASS_KEYS)
    for key in ("gate_kind", "start_mode", "stage_lat", "stage_lon", "stage_heading_deg"):
        if key not in obj:
            raise RouteSchemaError(f"{where}: missing {key!r}")

    clear_lat = obj.get("clear_lat")
    clear_lon = obj.get("clear_lon")
    if (clear_lat is None) != (clear_lon is None):
        raise RouteSchemaError(
            f"{where}: clear_lat and clear_lon must both be set or both be null"
        )
    if clear_lat is not None:
        clear_lat = _lat(f"{where}.clear_lat", clear_lat)
        clear_lon = _lon(f"{where}.clear_lon", clear_lon)

    return replace(
        seg,
        gate_kind=_enum(f"{where}.gate_kind", obj["gate_kind"], GATE_KINDS),
        start_mode=_enum(f"{where}.start_mode", obj["start_mode"], GATE_START_MODES),
        stage_lat=_lat(f"{where}.stage_lat", obj["stage_lat"]),
        stage_lon=_lon(f"{where}.stage_lon", obj["stage_lon"]),
        stage_heading_deg=_heading(f"{where}.stage_heading_deg", obj["stage_heading_deg"]),
        clear_lat=clear_lat,
        clear_lon=clear_lon,
    )


def _parse_segment(index: int, obj: Any) -> RouteSegment:
    where = f"segments[{index}]"
    if not isinstance(obj, dict):
        raise RouteSchemaError(f"{where}: expected an object, got {type(obj).__name__}")
    if "id" not in obj:
        raise RouteSchemaError(f"{where}: missing 'id'")
    if "type" not in obj:
        raise RouteSchemaError(f"{where}: missing 'type'")
    seg = RouteSegment(
        id=_str(f"{where}.id", obj["id"], allow_empty=False),
        type=_enum(f"{where}.type", obj["type"], SEGMENT_TYPES),
    )
    if seg.type == DRIVE_RTK:
        return _parse_drive_rtk(where, obj, seg)
    if seg.type == GATE_PASS:
        return _parse_gate_pass(where, obj, seg)
    # A later phase's type: the id and the type are all this phase validates,
    # and RouteMission refuses to run it.
    return seg


def parse_route_v2(obj: Any) -> RouteV2:
    """Validate a decoded route_v2 object. Raises RouteSchemaError."""
    if isinstance(obj, list):
        raise RouteSchemaError(
            "route_v2 is a JSON object, not a list (a bare list is a legacy "
            "waypoint file)"
        )
    if not isinstance(obj, dict):
        raise RouteSchemaError(
            f"route_v2: expected an object, got {type(obj).__name__}"
        )
    _reject_unknown("route", obj, _ROUTE_KEYS)

    version = obj.get("version")
    if not isinstance(version, int) or isinstance(version, bool):
        raise RouteSchemaError(
            f"route.version: expected int {ROUTE_VERSION}, got {version!r}"
        )
    if version != ROUTE_VERSION:
        raise RouteSchemaError(f"route.version: expected {ROUTE_VERSION}, got {version}")

    name = _str("route.name", obj.get("name", ""), allow_empty=False)

    created = obj.get("created_iso")
    if created is not None:
        created = _str("route.created_iso", created)

    raw = obj.get("segments")
    if not isinstance(raw, list):
        raise RouteSchemaError(
            f"route.segments: expected a list, got {type(raw).__name__}"
        )
    if not raw:
        raise RouteSchemaError("route.segments: must not be empty")
    segments = tuple(_parse_segment(i, seg) for i, seg in enumerate(raw))

    seen: set[str] = set()
    for seg in segments:
        if seg.id in seen:
            raise RouteSchemaError(f"route.segments: duplicate segment id {seg.id!r}")
        seen.add(seg.id)

    return RouteV2(name=name, segments=segments, version=version, created_iso=created)


def load_route_v2(path: str | Path) -> RouteV2:
    """Read and validate a route_v2 file. Raises RouteSchemaError."""
    p = Path(path)
    try:
        text = p.read_text()
    except OSError as exc:
        raise RouteSchemaError(f"{p}: cannot read: {exc}") from exc
    try:
        obj = json.loads(text)
    except json.JSONDecodeError as exc:
        raise RouteSchemaError(f"{p}: not valid JSON: {exc}") from exc
    try:
        return parse_route_v2(obj)
    except RouteSchemaError as exc:
        raise RouteSchemaError(f"{p}: {exc}") from exc


def dump_route_v2(route: RouteV2) -> dict:
    """The JSON-safe object for a route. Round-trips through parse_route_v2."""
    return route.to_json()
