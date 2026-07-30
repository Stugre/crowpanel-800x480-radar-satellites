#!/usr/bin/env python3
"""Append current SD snapshots into history JSON files.

This is intended for times when the SD card is mounted on the PC. It preserves
the latest aircraft and satellite snapshots as timestamped observations and
also maintains a small aircraft index for quick later lookups.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import sys
from pathlib import Path


def utc_now() -> str:
    return dt.datetime.now(dt.timezone.utc).replace(microsecond=0).isoformat()


def read_json(path: Path) -> dict:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, payload: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


def stable_hash(payload: object) -> str:
    text = json.dumps(payload, sort_keys=True, separators=(",", ":"))
    return hashlib.sha256(text.encode("utf-8")).hexdigest()[:16]


def append_unique(history: dict, key: str, observation: dict) -> bool:
    observations = history.setdefault(key, [])
    digest = observation["snapshot_hash"]
    for existing in observations:
        if existing.get("snapshot_hash") == digest:
            return False
    observations.append(observation)
    return True


def update_aircraft_index(history: dict, snapshot: dict, captured_utc: str) -> None:
    index = history.setdefault("aircraft_index", {})
    for aircraft in snapshot.get("aircraft", []):
        ident = aircraft.get("registration") or aircraft.get("callsign")
        if not ident:
            continue
        entry = index.setdefault(
            ident,
            {
                "registration": aircraft.get("registration", ""),
                "callsigns": [],
                "types": [],
                "classes": [],
                "first_seen_utc": captured_utc,
                "last_seen_utc": captured_utc,
                "seen_count": 0,
            },
        )
        for field, target in (
            ("callsign", "callsigns"),
            ("type", "types"),
            ("class", "classes"),
        ):
            value = aircraft.get(field)
            if value is not None and value not in entry[target]:
                entry[target].append(value)
        entry["last_seen_utc"] = captured_utc
        entry["seen_count"] = int(entry.get("seen_count", 0)) + 1


def append_aircraft_history(root: Path, captured_utc: str) -> tuple[bool, int]:
    snapshot_path = root / "radar" / "aircraft_latest.json"
    snapshot = read_json(snapshot_path)
    if not snapshot:
        return False, 0
    history_path = root / "radar" / "history" / "aircraft_history.json"
    history = read_json(history_path) or {
        "created_utc": captured_utc,
        "observations": [],
        "aircraft_index": {},
    }
    observation = {
        "captured_utc": captured_utc,
        "source": str(snapshot_path),
        "snapshot_hash": stable_hash(snapshot),
        "home_latitude": snapshot.get("home_latitude"),
        "home_longitude": snapshot.get("home_longitude"),
        "range_miles": snapshot.get("range_miles"),
        "count": len(snapshot.get("aircraft", [])),
        "aircraft": snapshot.get("aircraft", []),
    }
    added = append_unique(history, "observations", observation)
    if added:
        update_aircraft_index(history, snapshot, captured_utc)
    history["updated_utc"] = captured_utc
    write_json(history_path, history)
    return added, observation["count"]


def append_satellite_history(root: Path, captured_utc: str) -> tuple[bool, int]:
    snapshot_path = root / "radar" / "satellites_latest.json"
    snapshot = read_json(snapshot_path)
    if not snapshot:
        return False, 0
    history_path = root / "radar" / "history" / "satellite_history.json"
    history = read_json(history_path) or {
        "created_utc": captured_utc,
        "observations": [],
    }
    observation = {
        "captured_utc": captured_utc,
        "source": str(snapshot_path),
        "snapshot_hash": stable_hash(snapshot),
        "source_utc": snapshot.get("source_utc"),
        "home_latitude": snapshot.get("home_latitude"),
        "home_longitude": snapshot.get("home_longitude"),
        "count": len(snapshot.get("satellites", [])),
        "satellites": snapshot.get("satellites", []),
    }
    added = append_unique(history, "observations", observation)
    history["updated_utc"] = captured_utc
    write_json(history_path, history)
    return added, observation["count"]


def append_uk_arrivals_history(root: Path, captured_utc: str) -> tuple[bool, int, int]:
    catalog_path = root / "radar" / "catalog" / "aircraft_uk_week.json"
    catalog = read_json(catalog_path)
    if not catalog:
        return False, 0, 0
    history_path = root / "radar" / "history" / "uk_arrivals_history.json"
    history = read_json(history_path) or {
        "created_utc": captured_utc,
        "observations": [],
    }
    aircraft = catalog.get("aircraft", [])
    arrival_count = 0
    if isinstance(aircraft, list):
        for item in aircraft:
            if isinstance(item, dict):
                arrival_count += len(item.get("arrivals", []))
    observation = {
        "captured_utc": captured_utc,
        "source": str(catalog_path),
        "snapshot_hash": stable_hash(catalog),
        "begin": catalog.get("begin"),
        "end": catalog.get("end"),
        "aircraft_count": len(aircraft) if isinstance(aircraft, list) else 0,
        "arrival_count": arrival_count,
        "failed_windows": catalog.get("failed_windows", []),
    }
    added = append_unique(history, "observations", observation)
    history["updated_utc"] = captured_utc
    write_json(history_path, history)
    return added, observation["aircraft_count"], arrival_count


def write_history_manifest(root: Path, captured_utc: str) -> None:
    history_dir = root / "radar" / "history"
    aircraft = read_json(history_dir / "aircraft_history.json")
    satellites = read_json(history_dir / "satellite_history.json")
    uk_arrivals = read_json(history_dir / "uk_arrivals_history.json")
    manifest = {
        "updated_utc": captured_utc,
        "aircraft_observations": len(aircraft.get("observations", [])),
        "aircraft_index_count": len(aircraft.get("aircraft_index", {})),
        "satellite_observations": len(satellites.get("observations", [])),
        "uk_arrivals_observations": len(uk_arrivals.get("observations", [])),
    }
    write_json(history_dir / "manifest.json", manifest)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sd-root", required=True, help="SD card root, e.g. J:\\")
    args = parser.parse_args()
    root = Path(args.sd_root)
    captured_utc = utc_now()
    aircraft_added, aircraft_count = append_aircraft_history(root, captured_utc)
    satellite_added, satellite_count = append_satellite_history(root, captured_utc)
    uk_added, uk_aircraft_count, uk_arrival_count = append_uk_arrivals_history(root, captured_utc)
    write_history_manifest(root, captured_utc)
    print(
        "Aircraft history: "
        f"{'added' if aircraft_added else 'already present'} ({aircraft_count} aircraft)"
    )
    print(
        "Satellite history: "
        f"{'added' if satellite_added else 'already present'} ({satellite_count} tracks)"
    )
    print(
        "UK arrivals history: "
        f"{'added' if uk_added else 'already present'} "
        f"({uk_aircraft_count} aircraft, {uk_arrival_count} arrivals)"
    )
    print(f"History written to {root / 'radar' / 'history'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
