"""Local destination entry for A1M navigation without comma Connect."""
from __future__ import annotations

import math
from urllib.parse import quote

import requests

from openpilot.a1m.integration.settings import mapbox_token

GEOCODING_URL = "https://api.mapbox.com/geocoding/v5/mapbox.places"
HTTP_TIMEOUT = 10


def _valid_coordinates(latitude: float, longitude: float) -> bool:
  return math.isfinite(latitude) and math.isfinite(longitude) and -90.0 <= latitude <= 90.0 and -180.0 <= longitude <= 180.0


def parse_coordinates(text: str) -> tuple[float, float] | None:
  parts = [part for part in text.replace(",", " ").split() if part]
  if len(parts) != 2:
    return None
  try:
    latitude, longitude = float(parts[0]), float(parts[1])
  except ValueError:
    return None
  return (latitude, longitude) if _valid_coordinates(latitude, longitude) else None


def geocode_destination(query: str, token: str) -> tuple[float, float, str]:
  response = requests.get(
    f"{GEOCODING_URL}/{quote(query, safe='')}.json",
    params={"access_token": token, "limit": 1, "autocomplete": "false"},
    timeout=HTTP_TIMEOUT,
  )
  response.raise_for_status()
  features = response.json().get("features", [])
  if not features:
    raise ValueError("No matching destination")
  feature = features[0]
  longitude, latitude = feature["geometry"]["coordinates"][:2]
  latitude, longitude = float(latitude), float(longitude)
  if not _valid_coordinates(latitude, longitude):
    raise ValueError("Invalid destination coordinates")
  return latitude, longitude, str(feature.get("place_name") or query)


def resolve_destination(text: str, token: str | None = None) -> tuple[float, float, str]:
  text = text.strip()
  if not text:
    raise ValueError("Enter an address or latitude, longitude")
  coordinates = parse_coordinates(text)
  if coordinates is not None:
    latitude, longitude = coordinates
    return latitude, longitude, f"{latitude:.6f}, {longitude:.6f}"
  token = (token if token is not None else mapbox_token()).strip()
  if not token:
    raise ValueError("Mapbox token is not configured")
  return geocode_destination(text, token)


def set_destination(params, latitude: float, longitude: float, name: str | None = None) -> None:
  if not _valid_coordinates(latitude, longitude):
    raise ValueError("Invalid destination coordinates")
  destination = {"latitude": float(latitude), "longitude": float(longitude)}
  if name:
    destination["name"] = name[:120]
  params.put("NavDestination", destination, block=True)


def clear_destination(params) -> None:
  params.remove("NavDestination")


def destination_text(destination) -> str:
  if not isinstance(destination, dict):
    return ""
  if destination.get("name"):
    return str(destination["name"])
  try:
    return f"{float(destination['latitude']):.5f}, {float(destination['longitude']):.5f}"
  except (KeyError, TypeError, ValueError):
    return ""
