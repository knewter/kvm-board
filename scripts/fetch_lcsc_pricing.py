#!/usr/bin/env python3
# /// script
# requires-python = ">=3.12"
# dependencies = ["httpx"]
# ///
"""Fetch live LCSC/JLCPCB stock + price tiers for parts in our project BOMs.

Walks every site/src/projects/*-bom.csv, collects unique (MPN, LCSC) pairs,
queries jlcsearch.tscircuit.com (open mirror of JLCPCB parts data, no API
key required), and writes a cache to site/src/data/lcsc-cache.json.

The site's BOM loader merges cache hits into row.unit_price_usd + row.stock
so prices stay live without paying for proper distributor APIs.

Usage:
    uv run scripts/fetch_lcsc_pricing.py [--max N] [--force]

The fetch is incremental: existing entries in the cache are skipped unless
--force is passed. Pricing snapshots include a `fetched_at` timestamp.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import httpx

REPO = Path(__file__).resolve().parents[1]
PROJECTS_DIR = REPO / "site" / "src" / "projects"
CACHE_PATH = REPO / "site" / "src" / "data" / "lcsc-cache.json"
SEARCH_URL = "https://jlcsearch.tscircuit.com/components/list.json"
TIMEOUT = httpx.Timeout(15.0)
SLEEP_BETWEEN = 0.4   # be polite to the free service


def load_cache() -> dict:
    if CACHE_PATH.exists():
        try:
            return json.loads(CACHE_PATH.read_text())
        except json.JSONDecodeError:
            return {}
    return {}


def save_cache(cache: dict) -> None:
    CACHE_PATH.parent.mkdir(parents=True, exist_ok=True)
    CACHE_PATH.write_text(json.dumps(cache, indent=2, sort_keys=True))


def collect_bom_parts() -> list[tuple[str, str]]:
    """Return list of (mpn, lcsc_id_str) pairs across every BOM CSV."""
    seen: set[tuple[str, str]] = set()
    for csv_path in sorted(PROJECTS_DIR.glob("*-bom.csv")):
        with csv_path.open() as f:
            reader = csv.DictReader(f)
            for row in reader:
                mpn = (row.get("MPN") or row.get("mpn") or "").strip().strip('"')
                lcsc = (row.get("LCSC") or row.get("lcsc") or "").strip().strip('"')
                if not mpn:
                    continue
                seen.add((mpn, lcsc))
    return sorted(seen)


def parse_price_tiers(price_field: str) -> list[dict]:
    """The API returns price as a JSON-encoded string of tier objects."""
    if not price_field:
        return []
    try:
        tiers = json.loads(price_field)
    except (TypeError, json.JSONDecodeError):
        return []
    out = []
    for t in tiers:
        out.append({
            "qty_from": t.get("qFrom"),
            "qty_to": t.get("qTo"),
            "price_usd": t.get("price"),
        })
    return out


def best_match(results: list[dict], mpn: str, lcsc: str) -> dict | None:
    """Pick the result whose LCSC matches our cache, falling back to MPN-exact match."""
    if not results:
        return None
    if lcsc:
        # LCSC IDs in our CSV look like "C25905"; the API returns int 25905.
        wanted = lcsc.lstrip("Cc").strip()
        try:
            wanted_int = int(wanted)
        except ValueError:
            wanted_int = None
        if wanted_int is not None:
            for r in results:
                if r.get("lcsc") == wanted_int:
                    return r
    # Fall back: first exact MPN match
    for r in results:
        if (r.get("mfr") or "").strip().lower() == mpn.lower():
            return r
    return results[0]


def fetch_one(client: httpx.Client, mpn: str, lcsc: str) -> dict | None:
    r = client.get(SEARCH_URL, params={"search": mpn})
    if r.status_code != 200:
        return None
    data = r.json()
    comp = best_match(data.get("components", []), mpn, lcsc)
    if comp is None:
        return None
    tiers = parse_price_tiers(comp.get("price") or "")
    # Cheapest tier price as the headline (qty 100+ if available, else any)
    headline_price = None
    for t in tiers:
        if (t["qty_from"] or 0) >= 100 and t["price_usd"]:
            headline_price = t["price_usd"]
            break
    if headline_price is None and tiers:
        headline_price = tiers[0]["price_usd"]
    stock = comp.get("stock")
    return {
        "lcsc": f"C{comp['lcsc']}" if comp.get("lcsc") else None,
        "mfr": comp.get("mfr"),
        "package": comp.get("package"),
        "category": comp.get("category"),
        "subcategory": comp.get("subcategory"),
        "stock": stock,
        "is_basic": comp.get("is_basic"),
        "is_preferred": comp.get("is_preferred"),
        "headline_price_usd": headline_price,
        "tiers": tiers,
        "fetched_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--max", type=int, default=None, help="Limit number of fetches this run")
    p.add_argument("--force", action="store_true", help="Re-fetch even if cached")
    p.add_argument("--age-days", type=int, default=14, help="Re-fetch entries older than N days")
    args = p.parse_args()

    cache = load_cache()
    parts = collect_bom_parts()
    print(f"BOM parts found: {len(parts)}")

    now = datetime.now(timezone.utc)
    fetched = 0
    skipped = 0
    failed = 0

    with httpx.Client(timeout=TIMEOUT, headers={"User-Agent": "kv-boards-pricing/1.0"}) as client:
        for mpn, lcsc in parts:
            key = mpn
            cached = cache.get(key)
            stale = True
            if cached and not args.force:
                fetched_at = cached.get("fetched_at")
                if fetched_at:
                    try:
                        ts = datetime.fromisoformat(fetched_at.replace("Z", "+00:00"))
                        stale = (now - ts).days >= args.age_days
                    except ValueError:
                        stale = True
            if cached and not stale:
                skipped += 1
                continue
            if args.max is not None and fetched >= args.max:
                break

            try:
                info = fetch_one(client, mpn, lcsc)
            except httpx.HTTPError as e:
                print(f"  err  {mpn}: {e}", file=sys.stderr)
                failed += 1
                time.sleep(SLEEP_BETWEEN)
                continue

            if info is None:
                print(f"  miss {mpn} (lcsc={lcsc})")
                cache[key] = {"mfr": mpn, "lcsc": lcsc, "stock": None, "headline_price_usd": None, "tiers": [], "fetched_at": now.isoformat(timespec='seconds'), "miss": True}
            else:
                price = info.get("headline_price_usd")
                stock = info.get("stock")
                price_str = f"${price:.4f}" if price else "-"
                stock_str = f"{stock:,}" if stock else "-"
                print(f"  hit  {mpn:<28} {info.get('lcsc') or '-':<8} stock={stock_str:>12} {price_str}")
                cache[key] = info
            fetched += 1
            time.sleep(SLEEP_BETWEEN)

    save_cache(cache)
    print(f"\nfetched: {fetched}, skipped (cached): {skipped}, failed: {failed}")
    print(f"cache: {CACHE_PATH.relative_to(REPO)}")


if __name__ == "__main__":
    main()
