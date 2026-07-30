#!/usr/bin/env python3
"""Build airport country/flag catalog files on the SD card.

Reads existing route and UK-arrivals catalogs, resolves airport codes with the
OurAirports public data file, and downloads compact country flags ready for
the ESP32 UI.
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import sys
import urllib.request
from pathlib import Path


OURAIRPORTS_URL = "https://davidmegginson.github.io/ourairports-data/airports.csv"
FLAG_URL = "https://flagcdn.com/w80/{country}.png"


def fetch_text(url: str) -> str:
    request = urllib.request.Request(url, headers={"User-Agent": "RadarGlobeCatalogBuilder/1.0"})
    with urllib.request.urlopen(request, timeout=60) as response:
        return response.read().decode("utf-8")


def fetch_bytes(url: str) -> bytes:
    request = urllib.request.Request(url, headers={"User-Agent": "RadarGlobeCatalogBuilder/1.0"})
    with urllib.request.urlopen(request, timeout=60) as response:
        return response.read()


def read_json(path: Path) -> dict:
    if not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


def write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


def collect_airport_codes(root: Path) -> set[str]:
    codes: set[str] = set()
    routes = read_json(root / "radar" / "routes.json")
    for item in routes.get("routes", []):
        for key in ("departure_code", "arrival_code"):
            code = str(item.get(key, "")).strip().upper()
            if code and code != "---":
                codes.add(code)

    week = read_json(root / "radar" / "catalog" / "aircraft_uk_week.json")
    for aircraft in week.get("aircraft", []):
        for arrival in aircraft.get("arrivals", []):
            for key in ("airport", "est_departure_airport", "est_arrival_airport"):
                code = str(arrival.get(key, "") or "").strip().upper()
                if code:
                    codes.add(code)
    return codes


def load_airports() -> tuple[dict[str, dict], dict[str, dict]]:
    text = fetch_text(OURAIRPORTS_URL)
    by_ident: dict[str, dict] = {}
    by_iata: dict[str, dict] = {}
    for row in csv.DictReader(io.StringIO(text)):
        ident = row.get("ident", "").upper()
        iata = row.get("iata_code", "").upper()
        if ident:
            by_ident[ident] = row
        if iata:
            by_iata[iata] = row
    return by_ident, by_iata


def resolve_airport(code: str, by_ident: dict[str, dict], by_iata: dict[str, dict]) -> dict | None:
    return by_ident.get(code) or by_iata.get(code)


def build_airport_catalog(root: Path) -> tuple[int, int]:
    catalog = root / "radar" / "catalog"
    flag_dir = catalog / "flags"
    flag_dir.mkdir(parents=True, exist_ok=True)

    codes = collect_airport_codes(root)
    by_ident, by_iata = load_airports()
    airports = []
    countries: dict[str, dict] = {}
    unresolved = []

    for code in sorted(codes):
        row = resolve_airport(code, by_ident, by_iata)
        if not row:
            unresolved.append(code)
            continue
        country = row.get("iso_country", "").upper()
        iata = row.get("iata_code", "").upper()
        ident = row.get("ident", "").upper()
        if not country:
            unresolved.append(code)
            continue
        countries.setdefault(
            country,
            {
                "country": country,
                "flag_path": f"flags/{country.lower()}.png",
                "source": FLAG_URL.format(country=country.lower()),
            },
        )
        airports.append(
            {
                "code": code,
                "ident": ident,
                "iata": iata,
                "name": row.get("name", ""),
                "municipality": row.get("municipality", ""),
                "country": country,
                "flag_path": f"flags/{country.lower()}.png",
                "latitude": row.get("latitude_deg", ""),
                "longitude": row.get("longitude_deg", ""),
            }
        )

    downloaded = 0
    for country in sorted(countries):
        destination = flag_dir / f"{country.lower()}.png"
        if destination.exists() and destination.stat().st_size > 0:
            continue
        destination.write_bytes(fetch_bytes(FLAG_URL.format(country=country.lower())))
        downloaded += 1

    write_json(
        catalog / "airports.json",
        {
            "source": OURAIRPORTS_URL,
            "airports": airports,
            "countries": list(countries.values()),
            "unresolved_codes": unresolved,
        },
    )
    print(f"Airports resolved: {len(airports)}")
    print(f"Countries/flags: {len(countries)} ({downloaded} downloaded)")
    if unresolved:
        print(f"Unresolved airport codes: {', '.join(unresolved[:40])}")
    return len(airports), len(countries)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--sd-root", required=True, help="SD card root, e.g. J:\\")
    args = parser.parse_args()
    build_airport_catalog(Path(args.sd_root))
    return 0


if __name__ == "__main__":
    sys.exit(main())
