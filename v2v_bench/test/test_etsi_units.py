"""Tests des conversions vers les unités ETSI (sans ROS) :  python3 -m pytest test/ -v
Les valeurs « attendues » viennent des constantes du message, relevées avec
ros2 interface show etsi_its_cam_msgs/msg/CAM (10/12/2026)."""
from datetime import datetime, timezone

from v2v_bench import etsi_units as u


def test_vitesse():
    assert u.speed_kmh_to_etsi(0.0) == 0            # STANDSTILL = 0
    assert u.speed_kmh_to_etsi(12.0) == 333         # 12 / 3,6 = 3,33 m/s = 333 cm/s
    assert u.speed_kmh_to_etsi(36.0) == 1000        # 10 m/s
    assert u.speed_kmh_to_etsi(-12.0) == 333        # le sens est codé à part
    assert u.speed_kmh_to_etsi(None) is None        # -> UNAVAILABLE (16383)


def test_sens_de_marche():
    assert u.drive_direction_to_etsi(2) == 0        # avant -> FORWARD
    assert u.drive_direction_to_etsi(0) == 1        # arrière -> BACKWARD
    assert u.drive_direction_to_etsi(1) is None     # point mort -> UNAVAILABLE
    assert u.drive_direction_to_etsi(3) is None     # valeur vue à l'arrêt -> UNAVAILABLE


def test_cap():
    assert u.heading_deg_to_etsi(0.0) == 0          # WGS84_NORTH = 0
    assert u.heading_deg_to_etsi(90.0) == 900       # WGS84_EAST = 900
    assert u.heading_deg_to_etsi(180.0) == 1800     # WGS84_SOUTH = 1800
    assert u.heading_deg_to_etsi(270.0) == 2700     # WGS84_WEST = 2700
    assert u.heading_deg_to_etsi(359.99) == 0       # 360° = nord
    assert u.heading_deg_to_etsi(87.5) == 875


def test_lacet_et_accelerations():
    assert u.yaw_rate_degs_to_etsi(-0.13) == -13    # valeur vue à l'arrêt le 9/12
    assert u.yaw_rate_degs_to_etsi(0.01) == 1       # DEG_SEC_000_01_TO_LEFT = 1
    assert u.accel_ms2_to_etsi(0.1) == 1            # POINT_ONE_METER_PER_SEC_SQUARED_FORWARD = 1
    assert u.accel_ms2_to_etsi(-0.1) == -1
    assert u.accel_ms2_to_etsi(50.0) == 160         # bornée (MAX utile = 160)


def test_position():
    assert u.lat_to_etsi(0.000001) == 10            # ONE_MICRODEGREE_NORTH = 10
    assert u.lon_to_etsi(-0.000001) == -10          # ONE_MICRODEGREE_WEST = -10
    assert u.lat_to_etsi(49.3821) == 493821000
    assert u.alt_m_to_etsi(0.01) == 1               # ONE_CENTIMETER = 1


def test_taille():
    assert u.length_m_to_etsi(2.41) == 24           # TEN_CENTIMETERS = 1
    assert u.width_m_to_etsi(1.39) == 14


def test_generation_delta_time():
    t2004 = datetime(2004, 1, 1, tzinfo=timezone.utc).timestamp()
    assert u.generation_delta_time(t2004, leap_seconds=0) == 0
    assert u.generation_delta_time(t2004 + 1.0, leap_seconds=0) == 1000      # ONE_MILLI_SEC = 1
    assert u.generation_delta_time(t2004 + 65.536, leap_seconds=0) == 0      # modulo 65536
