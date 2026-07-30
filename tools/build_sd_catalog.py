#!/usr/bin/env python3
"""Build SD-card catalog files for the Radar Globe project.

Outputs files under <sd-root>/radar/catalog:
  - operators.json
  - starlink.json
  - tle_starlink.txt
  - aircraft_uk_week.json, when OpenSky credentials are provided

OpenSky uses OAuth client credentials for the current API. Set
OPENSKY_CLIENT_ID and OPENSKY_CLIENT_SECRET, or pass the command-line flags.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import re
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path


CELESTRAK_STARLINK_JSON = (
    "https://celestrak.org/NORAD/elements/gp.php?GROUP=starlink&FORMAT=json"
)
CELESTRAK_STARLINK_TLE = (
    "https://celestrak.org/NORAD/elements/gp.php?GROUP=starlink&FORMAT=tle"
)
OPENSKY_TOKEN_URL = (
    "https://auth.opensky-network.org/auth/realms/opensky-network/"
    "protocol/openid-connect/token"
)
OPENSKY_API = "https://opensky-network.org/api"
AIRLINE_LOGO_RAW = (
    "https://raw.githubusercontent.com/sexym0nk3y/airline-logos/main/logos/{code}.png"
)
PROJECT_ROOT = Path(__file__).resolve().parents[1]
PROJECT_CACHE = PROJECT_ROOT / "build" / "sd_catalog_test" / "radar" / "catalog"

LOGO_ALIASES = {
    "SHT": "BAW",  # BA Shuttle
    "RUK": "RYR",  # Ryanair UK
    "WUK": "WZZ",  # Wizz Air UK
    "WMT": "WZZ",  # Wizz Air Malta
    "EFW": "EWG",  # Eurowings Discover / Discover Airlines family
    "EAI": "EIN",  # Emerald Airlines often operates Aer Lingus regional routes
    "ULR": "UAE",  # Emirates UK shuttle callsign family, use Emirates branding
    "DHK": "BCS",  # DHL Air UK, use DHL/EAT branding fallback
    "BHL": "BCS",  # DHL/Bahrain cargo branding fallback
    "NSZ": "NAX",  # Norwegian group fallback
    "NOZ": "NAX",  # Norwegian group fallback
    "NHZ": "NAX",  # Norwegian group fallback
    "LHX": "DLH",  # Lufthansa CityLine / Lufthansa group
    "ITY": "AZA",  # ITA Airways legacy branding fallback if available
}

UK_AIRPORTS = [
    ("EGLL", "London Heathrow"),
    ("EGKK", "London Gatwick"),
    ("EGSS", "London Stansted"),
    ("EGGW", "London Luton"),
    ("EGLC", "London City"),
    ("EGCC", "Manchester"),
    ("EGPH", "Edinburgh"),
    ("EGPF", "Glasgow"),
    ("EGPD", "Aberdeen"),
    ("EGNX", "East Midlands"),
    ("EGBB", "Birmingham"),
    ("EGGD", "Bristol"),
    ("EGNT", "Newcastle"),
    ("EGGP", "Liverpool"),
    ("EGFF", "Cardiff"),
    ("EGAA", "Belfast International"),
    ("EGAC", "Belfast City"),
    ("EGHH", "Bournemouth"),
    ("EGHI", "Southampton"),
    ("EGTE", "Exeter"),
    ("EGNM", "Leeds Bradford"),
    ("EGSH", "Norwich"),
    ("EGPE", "Inverness"),
]

OPERATORS = [
    {
        "prefixes": ["EZY", "EJU"],
        "name": "easyJet",
        "background": "#231006",
        "primary": "#ff6900",
        "secondary": "#ffd3a8",
    },
    {
        "prefixes": ["BAW", "SHT"],
        "name": "British Airways",
        "background": "#06172d",
        "primary": "#2e5eb8",
        "secondary": "#f11f3a",
    },
    {
        "prefixes": ["RYR"],
        "name": "Ryanair",
        "background": "#071842",
        "primary": "#ffd200",
        "secondary": "#f0f6ff",
    },
    {
        "prefixes": ["VIR"],
        "name": "Virgin Atlantic",
        "background": "#26080d",
        "primary": "#e10a17",
        "secondary": "#ffffff",
    },
    {
        "prefixes": ["KLM"],
        "name": "KLM",
        "background": "#061b29",
        "primary": "#00a1de",
        "secondary": "#ffffff",
    },
    {
        "prefixes": ["DLH"],
        "name": "Lufthansa",
        "background": "#071225",
        "primary": "#f9ba00",
        "secondary": "#ffffff",
    },
    {
        "prefixes": ["AFR"],
        "name": "Air France",
        "background": "#081327",
        "primary": "#0055a4",
        "secondary": "#ef4135",
    },
    {
        "prefixes": ["TOM", "EXS"],
        "name": "UK Leisure",
        "background": "#051c20",
        "primary": "#70d44b",
        "secondary": "#00a7b5",
    },
    {
        "prefixes": ["WZZ"],
        "name": "Wizz Air",
        "background": "#21071c",
        "primary": "#c6007e",
        "secondary": "#32d5ff",
    },
]


def utc_now() -> str:
    return dt.datetime.now(dt.timezone.utc).replace(microsecond=0).isoformat()


def fetch(url: str, headers: dict[str, str] | None = None, data: bytes | None = None) -> bytes:
    request_headers = {"User-Agent": "RadarGlobeCatalogBuilder/1.0"}
    request_headers.update(headers or {})
    request = urllib.request.Request(url, headers=request_headers, data=data)
    with urllib.request.urlopen(request, timeout=45) as response:
        return response.read()


def write_json(path: Path, payload: object) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(payload, indent=2, sort_keys=True), encoding="utf-8")


def copy_if_exists(source: Path, destination: Path) -> bool:
    if not source.exists():
        return False
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_bytes(source.read_bytes())
    return True


def write_starlink(catalog: Path) -> None:
    starlink_path = catalog / "starlink.json"
    try:
        raw = fetch(CELESTRAK_STARLINK_JSON)
    except urllib.error.HTTPError as exc:
        if exc.code == 403 and starlink_path.exists():
            existing = json.loads(starlink_path.read_text(encoding="utf-8"))
            print(
                "Starlink: kept existing catalog "
                f"({len(existing.get('satellites', []))} objects)"
            )
            return
        cached_starlink = PROJECT_CACHE / "starlink.json"
        if exc.code == 403 and copy_if_exists(cached_starlink, starlink_path):
            existing = json.loads(starlink_path.read_text(encoding="utf-8"))
            cached_tle = PROJECT_CACHE / "tle_starlink.txt"
            copy_if_exists(cached_tle, catalog / "tle_starlink.txt")
            print(
                "Starlink: copied project cache "
                f"({len(existing.get('satellites', []))} objects)"
            )
            return
        raise
    source_items = json.loads(raw.decode("utf-8"))
    satellites = []
    for item in source_items:
        satellites.append(
            {
                "norad_id": item.get("NORAD_CAT_ID"),
                "name": item.get("OBJECT_NAME"),
                "epoch": item.get("EPOCH"),
                "mean_motion": item.get("MEAN_MOTION"),
                "eccentricity": item.get("ECCENTRICITY"),
                "inclination": item.get("INCLINATION"),
                "ra_of_asc_node": item.get("RA_OF_ASC_NODE"),
                "arg_of_pericenter": item.get("ARG_OF_PERICENTER"),
                "mean_anomaly": item.get("MEAN_ANOMALY"),
                "ephemeris_type": item.get("EPHEMERIS_TYPE"),
                "object_type": item.get("OBJECT_TYPE"),
            }
        )
    write_json(
        starlink_path,
        {
            "generated_utc": utc_now(),
            "source": CELESTRAK_STARLINK_JSON,
            "satellites": satellites,
        },
    )
    copy_if_exists(starlink_path, PROJECT_CACHE / "starlink.json")
    try:
        tle = fetch(CELESTRAK_STARLINK_TLE)
        (catalog / "tle_starlink.txt").write_bytes(tle)
        copy_if_exists(catalog / "tle_starlink.txt", PROJECT_CACHE / "tle_starlink.txt")
    except urllib.error.HTTPError as exc:
        print(f"Starlink TLE skipped: HTTP {exc.code}")
    print(f"Starlink: {len(satellites)} objects")


def write_operators(catalog: Path) -> None:
    write_json(
        catalog / "operators.json",
        {
            "generated_utc": utc_now(),
            "operators": OPERATORS,
        },
    )
    print(f"Operators: {len(OPERATORS)} themes")


def write_operator_logos(catalog: Path) -> None:
    logo_dir = catalog / "logos" / "icao"
    logo_dir.mkdir(parents=True, exist_ok=True)
    logos = []
    seen_codes: set[str] = set()
    for operator in OPERATORS:
        for prefix in operator["prefixes"]:
            code = str(prefix).upper()
            if code in seen_codes:
                continue
            seen_codes.add(code)
            url = AIRLINE_LOGO_RAW.format(code=code)
            try:
                data = fetch(url)
            except urllib.error.HTTPError as exc:
                if exc.code == 404:
                    print(f"Logo missing: {code}")
                    continue
                raise
            filename = f"{code}.png"
            (logo_dir / filename).write_bytes(data)
            logos.append(
                {
                    "code": code,
                    "path": f"logos/icao/{filename}",
                    "source": url,
                    "notice": "Airline/operator trademarks remain property of their owners.",
                }
            )
            print(f"Logo: {code}")
    write_json(
        catalog / "logos.json",
        {
            "generated_utc": utc_now(),
            "source": "sexym0nk3y/airline-logos",
            "logos": logos,
        },
    )
    print(f"Logos: {len(logos)} downloaded")


def operator_prefixes_from_aircraft_catalog(catalog: Path, minimum_seen: int) -> dict[str, int]:
    week_path = catalog / "aircraft_uk_week.json"
    if not week_path.exists():
        return {}
    data = json.loads(week_path.read_text(encoding="utf-8"))
    counts: dict[str, int] = {}
    for aircraft in data.get("aircraft", []):
        for callsign in aircraft.get("callsigns", []):
            match = re.match(r"^([A-Z]{2,4})(\d|[A-Z]\d)", str(callsign).upper())
            if match:
                prefix = match.group(1)
                counts[prefix] = counts.get(prefix, 0) + 1
    return {prefix: count for prefix, count in counts.items() if count >= minimum_seen}


def load_logo_manifest(catalog: Path) -> dict[str, dict[str, object]]:
    manifest = catalog / "logos.json"
    if not manifest.exists():
        return {}
    data = json.loads(manifest.read_text(encoding="utf-8"))
    logos = {}
    for item in data.get("logos", []):
        code = str(item.get("code", "")).upper()
        if code:
            logos[code] = item
    return logos


def write_aircraft_catalog_logos(catalog: Path, minimum_seen: int) -> None:
    logo_dir = catalog / "logos" / "icao"
    logo_dir.mkdir(parents=True, exist_ok=True)
    prefixes = operator_prefixes_from_aircraft_catalog(catalog, minimum_seen)
    if not prefixes:
        print("Aircraft catalog logos: no aircraft_uk_week.json prefixes found")
        return
    logos = load_logo_manifest(catalog)
    missing = []
    downloaded = 0
    aliased = 0
    for code, count in sorted(prefixes.items(), key=lambda item: (-item[1], item[0])):
        path = logo_dir / f"{code}.png"
        if path.exists():
            logos.setdefault(
                code,
                {
                    "code": code,
                    "path": f"logos/icao/{code}.png",
                    "source": AIRLINE_LOGO_RAW.format(code=code),
                    "seen_in_uk_week": count,
                    "notice": "Airline/operator trademarks remain property of their owners.",
                },
            )
            logos[code]["seen_in_uk_week"] = count
            continue
        alias = LOGO_ALIASES.get(code)
        if alias:
            alias_path = logo_dir / f"{alias}.png"
            if not alias_path.exists():
                try:
                    alias_path.write_bytes(fetch(AIRLINE_LOGO_RAW.format(code=alias)))
                except urllib.error.HTTPError:
                    pass
            if alias_path.exists():
                path.write_bytes(alias_path.read_bytes())
                logos[code] = {
                    "code": code,
                    "path": f"logos/icao/{code}.png",
                    "source": logos.get(alias, {}).get("source", AIRLINE_LOGO_RAW.format(code=alias)),
                    "alias_of": alias,
                    "seen_in_uk_week": count,
                    "notice": "Airline/operator trademarks remain property of their owners.",
                }
                aliased += 1
                continue
        url = AIRLINE_LOGO_RAW.format(code=code)
        try:
            data = fetch(url)
        except urllib.error.HTTPError as exc:
            if exc.code == 404:
                missing.append({"code": code, "seen_in_uk_week": count, "reason": "not_in_source_repo"})
                continue
            raise
        path.write_bytes(data)
        logos[code] = {
            "code": code,
            "path": f"logos/icao/{code}.png",
            "source": url,
            "seen_in_uk_week": count,
            "notice": "Airline/operator trademarks remain property of their owners.",
        }
        downloaded += 1
    write_json(
        catalog / "logos.json",
        {
            "generated_utc": utc_now(),
            "source": "sexym0nk3y/airline-logos",
            "minimum_seen_in_uk_week": minimum_seen,
            "logos": sorted(logos.values(), key=lambda item: str(item["code"])),
            "missing": missing,
        },
    )
    print(
        "Aircraft catalog logos: "
        f"{len(logos)} available, {downloaded} downloaded, {aliased} aliased, {len(missing)} missing"
    )


class OpenSkyClient:
    def __init__(self, client_id: str, client_secret: str) -> None:
        self.client_id = client_id
        self.client_secret = client_secret
        self.token = ""
        self.expires_at = 0.0

    def headers(self) -> dict[str, str]:
        if not self.token or time.time() > self.expires_at - 30:
            body = urllib.parse.urlencode(
                {
                    "grant_type": "client_credentials",
                    "client_id": self.client_id,
                    "client_secret": self.client_secret,
                }
            ).encode("ascii")
            data = json.loads(
                fetch(
                    OPENSKY_TOKEN_URL,
                    {"Content-Type": "application/x-www-form-urlencoded"},
                    body,
                ).decode("utf-8")
            )
            self.token = data["access_token"]
            self.expires_at = time.time() + int(data.get("expires_in", 1800))
        return {"Authorization": f"Bearer {self.token}"}

    def arrivals(self, airport: str, begin: int, end: int) -> list[dict[str, object]]:
        query = urllib.parse.urlencode({"airport": airport, "begin": begin, "end": end})
        url = f"{OPENSKY_API}/flights/arrival?{query}"
        try:
            data = fetch(url, self.headers())
        except urllib.error.HTTPError as exc:
            if exc.code == 404:
                return []
            detail = exc.read().decode("utf-8", errors="replace").strip()
            if detail:
                print(f"OpenSky error {exc.code} for {airport}: {detail}")
            raise
        return json.loads(data.decode("utf-8"))


def clean_callsign(value: object) -> str:
    if not isinstance(value, str):
        return ""
    return "".join(ch for ch in value.upper().strip() if not ch.isspace())


def write_uk_aircraft(catalog: Path, args: argparse.Namespace) -> None:
    client_id = args.opensky_client_id or os.getenv("OPENSKY_CLIENT_ID")
    client_secret = args.opensky_client_secret or os.getenv("OPENSKY_CLIENT_SECRET")
    if not client_id or not client_secret:
        print("OpenSky credentials not set; skipped aircraft_uk_week.json")
        return

    now = dt.datetime.now(dt.timezone.utc)
    end_day = (now - dt.timedelta(days=1)).date()
    begin_day = end_day - dt.timedelta(days=args.days - 1)
    client = OpenSkyClient(client_id, client_secret)
    aircraft: dict[str, dict[str, object]] = {}
    failed_windows = []

    for airport, airport_name in UK_AIRPORTS:
        print(f"OpenSky arrivals: {airport} {airport_name}")
        for day_offset in range(args.days):
            day = begin_day + dt.timedelta(days=day_offset)
            begin_dt = dt.datetime.combine(day, dt.time.min, tzinfo=dt.timezone.utc)
            end_dt = dt.datetime.combine(day, dt.time.max, tzinfo=dt.timezone.utc)
            begin = int(begin_dt.timestamp())
            end = int(end_dt.timestamp())
            try:
                flights = client.arrivals(airport, begin, end)
            except urllib.error.HTTPError as exc:
                failed_windows.append(
                    {
                        "airport": airport,
                        "date": day.isoformat(),
                        "http_status": exc.code,
                    }
                )
                time.sleep(args.opensky_delay)
                continue
            for flight in flights:
                icao24 = str(flight.get("icao24") or "").lower()
                if not icao24:
                    continue
                callsign = clean_callsign(flight.get("callsign"))
                entry = aircraft.setdefault(
                    icao24,
                    {
                        "icao24": icao24,
                        "callsigns": [],
                        "arrivals": [],
                        "first_seen": None,
                        "last_seen": None,
                    },
                )
                if callsign and callsign not in entry["callsigns"]:
                    entry["callsigns"].append(callsign)
                first_seen = flight.get("firstSeen")
                last_seen = flight.get("lastSeen")
                if isinstance(first_seen, int):
                    old = entry["first_seen"]
                    entry["first_seen"] = first_seen if old is None else min(int(old), first_seen)
                if isinstance(last_seen, int):
                    old = entry["last_seen"]
                    entry["last_seen"] = last_seen if old is None else max(int(old), last_seen)
                entry["arrivals"].append(
                    {
                        "airport": airport,
                        "airport_name": airport_name,
                        "callsign": callsign,
                        "first_seen": first_seen,
                        "last_seen": last_seen,
                        "est_departure_airport": flight.get("estDepartureAirport"),
                        "est_arrival_airport": flight.get("estArrivalAirport"),
                    }
                )
            print(f"  {day.isoformat()}: {len(flights)} arrivals")
            time.sleep(args.opensky_delay)
    begin = int(dt.datetime.combine(begin_day, dt.time.min, tzinfo=dt.timezone.utc).timestamp())
    end = int(dt.datetime.combine(end_day, dt.time.max, tzinfo=dt.timezone.utc).timestamp())

    payload = {
        "generated_utc": utc_now(),
        "source": "OpenSky /flights/arrival",
        "begin": begin,
        "end": end,
        "failed_windows": failed_windows,
        "airports": [{"icao": code, "name": name} for code, name in UK_AIRPORTS],
        "aircraft": sorted(aircraft.values(), key=lambda item: str(item["icao24"])),
    }
    write_json(catalog / "aircraft_uk_week.json", payload)
    print(f"UK arrivals aircraft: {len(payload['aircraft'])}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--sd-root",
        default=".",
        help="SD card root or staging folder. Files go under radar/catalog.",
    )
    parser.add_argument("--days", type=int, default=7)
    parser.add_argument("--skip-starlink", action="store_true")
    parser.add_argument("--skip-aircraft", action="store_true")
    parser.add_argument("--skip-logos", action="store_true")
    parser.add_argument("--logos-from-aircraft", action="store_true")
    parser.add_argument("--logo-min-seen", type=int, default=1)
    parser.add_argument("--opensky-client-id")
    parser.add_argument("--opensky-client-secret")
    parser.add_argument("--opensky-delay", type=float, default=1.0)
    args = parser.parse_args()

    catalog = Path(args.sd_root) / "radar" / "catalog"
    catalog.mkdir(parents=True, exist_ok=True)
    write_operators(catalog)
    if not args.skip_logos:
        write_operator_logos(catalog)
    if not args.skip_starlink:
        write_starlink(catalog)
    if not args.skip_aircraft:
        write_uk_aircraft(catalog, args)
    if args.logos_from_aircraft:
        write_aircraft_catalog_logos(catalog, args.logo_min_seen)
    print(f"Catalog written to {catalog}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
