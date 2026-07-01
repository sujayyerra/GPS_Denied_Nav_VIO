import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
from pymavlink import mavutil
import struct
import time

EKF2_GPS_CTRL_ON = 7   # default: lon/lat + altitude + 3D velocity fusion
EKF2_GPS_CTRL_OFF = 0  # GPS fusion fully disabled -> EKF2 falls back to flow + rangefinder


def _wait_px4_heartbeat(mav, timeout=10):
    """PX4 SITL's mavlink instance forwards every connected peer's heartbeat
    to every other peer -- with QGroundControl also attached to udp:14540,
    plain wait_heartbeat() can grab QGC's own GCS-identity heartbeat
    (sysid 255, autopilot=INVALID) instead of PX4's, silently pointing our
    param_set calls at the GCS instead of the flight controller."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if msg and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            mav.target_system = msg.get_srcSystem()
            mav.target_component = msg.get_srcComponent()
            return msg
    raise TimeoutError('No PX4 heartbeat received')


class GpsKillNode(Node):
    """
    Toggles EKF2_GPS_CTRL live over MAVLink to simulate GPS-denied flight.

    gz sim feeds PX4 SITL directly over Gazebo Transport, not a ROS2 topic,
    so there is no GPS message to intercept/republish the way Gazebo Classic's
    gazebo_ros bridge allowed. Disabling the GPS_CTRL fusion bits has the same
    practical effect: EKF2 stops fusing GPS and falls back to whatever other
    sources are enabled (here, optical flow + rangefinder) -- same failsafe
    code path as a real GPS dropout.
    """

    def __init__(self):
        super().__init__('gps_kill_node')

        self.declare_parameter('mavlink_url', 'udp:127.0.0.1:14540')
        url = self.get_parameter('mavlink_url').value

        self.gps_blocked = False
        self.mav = mavutil.mavlink_connection(url)
        _wait_px4_heartbeat(self.mav)
        self.get_logger().info(f'Connected to PX4 ({url})')

        self.create_service(SetBool, '/gps/set_blocked', self.set_blocked_cb)
        self.get_logger().info('GPS kill switch ready -- armed and GPS fusion ON')

    def _set_param(self, name, value):
        # PX4's MAVLink param protocol wants int32 params as their raw bits
        # reinterpreted as float32, not the numeric value cast to float --
        # see set_vio_params.py for the same fix and full explanation.
        encoded = struct.unpack('<f', struct.pack('<i', int(value)))[0]
        self.mav.mav.param_set_send(
            self.mav.target_system, self.mav.target_component,
            name.encode(), encoded,
            mavutil.mavlink.MAV_PARAM_TYPE_INT32)
        time.sleep(0.1)

    def set_blocked_cb(self, request, response):
        self.gps_blocked = request.data
        self._set_param('EKF2_GPS_CTRL', EKF2_GPS_CTRL_OFF if request.data else EKF2_GPS_CTRL_ON)
        state = 'BLOCKED' if request.data else 'RESTORED'
        self.get_logger().warn(f'GPS {state}')
        response.success = True
        response.message = f'GPS {state.lower()}'
        return response


def main():
    rclpy.init()
    node = GpsKillNode()
    rclpy.spin(node)


if __name__ == '__main__':
    main()
