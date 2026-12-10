"""État du véhicule pour le mini-CAM (côté AMI).

Lit les topics déjà publiés par le système de l'AMI (on ne lance rien ici) :
  CAN AMI         /can_ami/signal/Vitesse_Vehicule      km/h
                  /can_ami/signal/Sens_Avancement       0 = arrière, 1 = neutre, 2 = avant (3 = ?)
  Continental     /can_continental/signal/LONG_ACC, LAT_ACC (m/s²), YAW_RATE (°/s) + *_QUAL
  ATLANS (iXblue) /ixblue_ins_driver/standard/navsatfix  sensor_msgs/NavSatFix
                  /ixblue_ins_driver/standard/imu        sensor_msgs/Imu (cap)

Une valeur plus vieille que max_age_s (ou jamais reçue) est envoyée à null = "non disponible".
Les signaux CAN utilisent ami_interfaces/StampedSignal, qui n'existe que sur l'AMI :
l'import est optionnel, le reste du package fonctionne sans.
"""
import math
import time

from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, NavSatFix

try:
    from ami_interfaces.msg import StampedSignal
except ImportError:          # ex. sur le Vikibox
    StampedSignal = None

# Sens_Avancement -> driveDirection (vocabulaire ETSI)
DRIVE_DIRECTION = {2: 'forward', 0: 'backward'}   # 1 (neutre) et 3 -> 'unavailable'
VALID_QUAL = 2   # Continental *_QUAL : 2 = VALID (4 substitut, 6 invalide, 14 indisponible)


class VehicleState:
    def __init__(self, node):
        self.node = node
        p = node.declare_parameter
        self.max_age_s = p('cam_max_age_s', 1.0).value
        self.length_m = p('vehicle_length_m', 2.41).value   # Citroën AMI : à vérifier
        self.width_m = p('vehicle_width_m', 1.39).value     # Citroën AMI : à vérifier
        topics = {
            'speed_kmh': p('topic_speed', '/can_ami/signal/Vitesse_Vehicule').value,
            'sens': p('topic_sens', '/can_ami/signal/Sens_Avancement').value,
            'long_acc': p('topic_long_acc', '/can_continental/signal/LONG_ACC').value,
            'lat_acc': p('topic_lat_acc', '/can_continental/signal/LAT_ACC').value,
            'yaw_rate': p('topic_yaw_rate', '/can_continental/signal/YAW_RATE').value,
            # qualité Continental (DBC SC23S) : 2 = VALID
            'long_acc_qual': p('topic_long_acc_qual', '/can_continental/signal/LONG_ACC_QUAL').value,
            'lat_acc_qual': p('topic_lat_acc_qual', '/can_continental/signal/LAT_ACC_QUAL').value,
            'yaw_rate_qual': p('topic_yaw_rate_qual', '/can_continental/signal/YAW_RATE_QUAL').value,
        }
        topic_fix = p('topic_fix', '/ixblue_ins_driver/standard/navsatfix').value
        topic_imu = p('topic_imu', '/ixblue_ins_driver/standard/imu').value

        self.values = {}   # nom -> (valeur, heure de réception)

        if StampedSignal is None:
            node.get_logger().warn('ami_interfaces introuvable : vitesse, sens, accélérations '
                                   'et lacet seront "non disponibles" dans le CAM')
        else:
            for name, topic in topics.items():
                node.create_subscription(StampedSignal, topic,
                                         lambda m, n=name: self.store(n, m.value), 10)
        node.create_subscription(NavSatFix, topic_fix, self.on_fix, qos_profile_sensor_data)
        node.create_subscription(Imu, topic_imu, self.on_imu, qos_profile_sensor_data)

    def store(self, name, value):
        self.values[name] = (float(value), time.time())

    def on_fix(self, m):
        if m.status.status < 0:          # pas de position valide
            return
        self.store('lat', m.latitude)
        self.store('lon', m.longitude)
        self.store('alt', m.altitude)

    def on_imu(self, m):
        q = m.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        yaw_deg = math.degrees(yaw)
        self.store('yaw_ros_deg', yaw_deg)
        # ROS (REP-103, ENU) : 0° = est, sens trigonométrique.
        # ETSI : 0° = nord, sens horaire.  -> à vérifier avec l'ATLANS dehors.
        self.store('heading_deg', (90.0 - yaw_deg) % 360.0)

    def get(self, name, ndigits=3):
        v = self.get_raw(name)
        return None if v is None else round(v, ndigits)

    def get_raw(self, name):
        """Valeur non arrondie, ou None si absente ou plus vieille que max_age_s."""
        v = self.values.get(name)
        if v is None or time.time() - v[1] > self.max_age_s:
            return None
        return v[0]

    def get_valid(self, name):
        """Valeur Continental seulement si son signal _QUAL vaut 2 (VALID).
        Si le signal de qualité n'arrive pas, la valeur est acceptée telle quelle."""
        v = self.get_raw(name)
        q = self.get_raw(name + '_qual')
        if v is None or (q is not None and int(q) != VALID_QUAL):
            return None
        return v

    @staticmethod
    def _r(v, ndigits=3):
        return None if v is None else round(v, ndigits)

    def cam(self):
        sens = self.get('sens', 0)
        direction = DRIVE_DIRECTION.get(int(sens), 'unavailable') if sens is not None else 'unavailable'
        speed = self.get('speed_kmh', 2)
        signed = None
        if speed is not None:
            signed = -speed if direction == 'backward' else speed
        return {
            'speed_kmh': signed,
            'drive_direction': direction,
            'sens_raw': sens,
            'long_acc_ms2': self._r(self.get_valid('long_acc')),
            'lat_acc_ms2': self._r(self.get_valid('lat_acc')),
            'yaw_rate_degs': self._r(self.get_valid('yaw_rate')),
            'lat': self.get('lat', 7),
            'lon': self.get('lon', 7),
            'alt_m': self.get('alt', 2),
            'heading_deg': self.get('heading_deg', 1),
            'length_m': self.length_m,
            'width_m': self.width_m,
        }
