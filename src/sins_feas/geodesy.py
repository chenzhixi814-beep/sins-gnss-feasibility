"""PSINS ellipsoid position transforms and local ENU geometry."""

from __future__ import annotations

import numpy as np

from .trajectory import E2, RE


def enu_to_ecef_matrix(position: np.ndarray) -> np.ndarray:
    lat, lon = position[:2]
    sl, cl = np.sin(lat), np.cos(lat)
    so, co = np.sin(lon), np.cos(lon)
    return np.array([[-so, -sl * co, cl * co],
                     [co, -sl * so, cl * so], [0.0, cl, sl]])


def blh_to_ecef(position: np.ndarray) -> np.ndarray:
    lat, lon, height = position
    sl, cl = np.sin(lat), np.cos(lat)
    radius = RE / np.sqrt(1 - E2 * sl * sl)
    return np.array([(radius + height) * cl * np.cos(lon),
                     (radius + height) * cl * np.sin(lon),
                     (radius * (1 - E2) + height) * sl])


def ecef_to_blh(point: np.ndarray) -> np.ndarray:
    x, y, z = point
    lon = np.arctan2(y, x)
    planar = np.hypot(x, y)
    if planar == 0:
        raise ValueError("ECEF point lies on polar axis")
    lat = np.arctan2(z, planar * (1 - E2))
    for _ in range(12):
        sl = np.sin(lat)
        radius = RE / np.sqrt(1 - E2 * sl * sl)
        height = planar / np.cos(lat) - radius
        next_lat = np.arctan2(z, planar * (1 - E2 * radius / (radius + height)))
        if abs(next_lat - lat) < 1e-14:
            lat = next_lat
            break
        lat = next_lat
    radius = RE / np.sqrt(1 - E2 * np.sin(lat) ** 2)
    return np.array([lat, lon, planar / np.cos(lat) - radius])


def perturb_position(position: np.ndarray, enu_offset: np.ndarray) -> np.ndarray:
    point = blh_to_ecef(position) + enu_to_ecef_matrix(position) @ enu_offset
    return ecef_to_blh(point)
