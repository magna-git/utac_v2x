"""CAM ETSI (EN 302 637-2 V1.4.1) de l'AMI : remplit etsi_its_cam_msgs/CAM et le publie.

  ros2 run v2v_bench cam_etsi --ros-args -p station_id:=39

Chaîne complète (voir ami.launch.py etsi:=true) :
  vehicle_state (topics AMI) -> cam_etsi -> /etsi/cam/out
  -> etsi_its_conversion (encodage UPER) -> /etsi_its_conversion/udp/out -> v2x_link (UDP)

Toute valeur inconnue (None) est remplacée par la constante UNAVAILABLE du message.
Courbure et champs de confiance : UNAVAILABLE (pas encore mesurés).
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from etsi_its_cam_msgs.msg import CAM

from v2v_bench import etsi_units as u
from v2v_bench.vehicle_state import VehicleState


def const(field, name):
    """Constante d'un message ROS 2 (définie sur la classe, pas sur l'instance)."""
    return getattr(type(field), name)


def put(field, value):
    """Écrit value dans field.value, ou la constante UNAVAILABLE de field si value est None."""
    field.value = const(field, 'UNAVAILABLE') if value is None else int(value)


class CamEtsi(Node):
    def __init__(self):
        super().__init__('cam_etsi')
        p = self.declare_parameter
        self.station_id = p('station_id', 39).value
        self.rate_hz = p('rate_hz', 10.0).value
        self.leap_seconds = p('leap_seconds', 5).value
        self.protocol_version = p('protocol_version', 2).value
        topic = p('output_topic', '/etsi/cam/out').value

        self.vehicle = VehicleState(self)
        self.pub = self.create_publisher(CAM, topic, 10)
        self.count = 0
        self.create_timer(1.0 / self.rate_hz, self.tick)
        self.get_logger().info(f'CAM ETSI : station {self.station_id}, {self.rate_hz:g} Hz -> {topic}')

    def build(self):
        v = self.vehicle
        cam = CAM()
        cam.header.protocol_version = self.protocol_version
        cam.header.message_id = const(cam.header, 'MESSAGE_ID_CAM')
        cam.header.station_id.value = self.station_id
        cam.cam.generation_delta_time.value = u.generation_delta_time(time.time(), self.leap_seconds)

        # --- Basic container : type de station + position
        bc = cam.cam.cam_parameters.basic_container
        bc.station_type.value = const(bc.station_type, 'PASSENGER_CAR')
        rp = bc.reference_position
        put(rp.latitude, u.lat_to_etsi(v.get_raw('lat')))
        put(rp.longitude, u.lon_to_etsi(v.get_raw('lon')))
        ell = rp.position_confidence_ellipse
        put(ell.semi_major_confidence, None)
        put(ell.semi_minor_confidence, None)
        put(ell.semi_major_orientation, None)
        put(rp.altitude.altitude_value, u.alt_m_to_etsi(v.get_raw('alt')))
        put(rp.altitude.altitude_confidence, None)

        # --- High frequency container (véhicule) : obligatoire dans chaque CAM
        hfc = cam.cam.cam_parameters.high_frequency_container
        hfc.choice = const(hfc, 'CHOICE_BASIC_VEHICLE_CONTAINER_HIGH_FREQUENCY')
        hf = hfc.basic_vehicle_container_high_frequency

        put(hf.heading.heading_value, u.heading_deg_to_etsi(v.get_raw('heading_deg')))
        put(hf.heading.heading_confidence, None)

        put(hf.speed.speed_value, u.speed_kmh_to_etsi(v.get_raw('speed_kmh')))
        put(hf.speed.speed_confidence, None)

        sens = v.get_raw('sens')
        put(hf.drive_direction, u.drive_direction_to_etsi(sens))

        put(hf.vehicle_length.vehicle_length_value, u.length_m_to_etsi(v.length_m))
        put(hf.vehicle_length.vehicle_length_confidence_indication, None)
        put(hf.vehicle_width, u.width_m_to_etsi(v.width_m))

        put(hf.longitudinal_acceleration.longitudinal_acceleration_value,
            u.accel_ms2_to_etsi(v.get_valid('long_acc')))
        put(hf.longitudinal_acceleration.longitudinal_acceleration_confidence, None)

        put(hf.curvature.curvature_value, None)          # pas encore calculée
        put(hf.curvature.curvature_confidence, None)
        put(hf.curvature_calculation_mode, None)

        put(hf.yaw_rate.yaw_rate_value, u.yaw_rate_degs_to_etsi(v.get_valid('yaw_rate')))
        put(hf.yaw_rate.yaw_rate_confidence, None)

        # optionnels
        lat_acc = u.accel_ms2_to_etsi(v.get_valid('lat_acc'))
        hf.lateral_acceleration_is_present = lat_acc is not None
        if lat_acc is not None:
            hf.lateral_acceleration.lateral_acceleration_value.value = lat_acc
            put(hf.lateral_acceleration.lateral_acceleration_confidence, None)
        for name in ('acceleration_control', 'lane_position', 'steering_wheel_angle',
                     'vertical_acceleration', 'performance_class', 'cen_dsrc_tolling_zone'):
            setattr(hf, name + '_is_present', False)

        cam.cam.cam_parameters.low_frequency_container_is_present = False
        cam.cam.cam_parameters.special_vehicle_container_is_present = False
        return cam

    def tick(self):
        cam = self.build()
        self.pub.publish(cam)
        self.count += 1
        hf = cam.cam.cam_parameters.high_frequency_container.basic_vehicle_container_high_frequency
        lat = cam.cam.cam_parameters.basic_container.reference_position.latitude
        self.get_logger().info(
            f'CAM #{self.count} : vitesse {hf.speed.speed_value.value}, sens {hf.drive_direction.value}, '
            f'lacet {hf.yaw_rate.yaw_rate_value.value}, cap {hf.heading.heading_value.value}, '
            f'position {"OK" if lat.value != const(lat, "UNAVAILABLE") else "inconnue"}',
            throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = CamEtsi()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
