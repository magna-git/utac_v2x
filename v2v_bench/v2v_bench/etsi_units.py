"""Conversions de nos unités vers les entiers ETSI du CAM (EN 302 637-2 V1.4.1).

Chaque fonction renvoie un entier ETSI, ou None si la donnée est inconnue
(cam_etsi.py remplace alors None par la constante UNAVAILABLE du message).
Unités relevées le 10/12/2026 avec `ros2 interface show etsi_its_cam_msgs/msg/CAM`.
"""
from datetime import datetime, timezone

ETSI_EPOCH = datetime(2004, 1, 1, tzinfo=timezone.utc)


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def speed_kmh_to_etsi(kmh):
    """km/h -> 0,01 m/s (0..16382 ; 16383 = inconnu). Valeur absolue (le sens est à part)."""
    if kmh is None:
        return None
    return _clamp(round(abs(kmh) / 3.6 * 100), 0, 16382)


def drive_direction_to_etsi(sens):
    """Sens_Avancement (0 arrière, 1 neutre, 2 avant, 3 ?) -> 0 avant, 1 arrière, None inconnu."""
    if sens is None:
        return None
    return {2: 0, 0: 1}.get(int(sens))


def length_m_to_etsi(m):
    """m -> 0,1 m (1..1022)."""
    return None if m is None else _clamp(round(m * 10), 1, 1022)


def width_m_to_etsi(m):
    """m -> 0,1 m (1..61)."""
    return None if m is None else _clamp(round(m * 10), 1, 61)


def accel_ms2_to_etsi(ms2):
    """m/s² -> 0,1 m/s² (-160..160 ; 161 = inconnu)."""
    return None if ms2 is None else _clamp(round(ms2 * 10), -160, 160)


def yaw_rate_degs_to_etsi(degs):
    """°/s -> 0,01 °/s, positif vers la gauche (-32766..32766 ; 32767 = inconnu)."""
    return None if degs is None else _clamp(round(degs * 100), -32766, 32766)


def heading_deg_to_etsi(deg):
    """° (0 = nord, sens horaire) -> 0,1 ° (0..3599 ; 3601 = inconnu)."""
    return None if deg is None else round((deg % 360.0) * 10) % 3600


def lat_to_etsi(deg):
    """° -> 1e-7 ° (-900000000..900000000)."""
    return None if deg is None else _clamp(round(deg * 1e7), -900000000, 900000000)


def lon_to_etsi(deg):
    """° -> 1e-7 ° (-1800000000..1800000000)."""
    return None if deg is None else _clamp(round(deg * 1e7), -1800000000, 1800000000)


def alt_m_to_etsi(m):
    """m -> cm (-100000..800000)."""
    return None if m is None else _clamp(round(m * 100), -100000, 800000)


def generation_delta_time(unix_s, leap_seconds=5):
    """TimestampIts (ms depuis le 01/01/2004, avec secondes intercalaires) modulo 65536.

    leap_seconds = secondes intercalaires ajoutées depuis 2004 (5 : 2005, 2008, 2012, 2015, 2016).
    """
    ms = round((unix_s - ETSI_EPOCH.timestamp() + leap_seconds) * 1000)
    return ms % 65536
