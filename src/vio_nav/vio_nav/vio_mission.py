from pymavlink import mavutil
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
import time

# NOTE on PX4 vs the original ArduPilot-style guide:
# PX4 has no 'GUIDED' mode (that's ArduCopter naming). Arm + MAV_CMD_NAV_TAKEOFF
# is autopilot-agnostic and PX4 auto-switches into AUTO.TAKEOFF on its own.
# Local-position waypoint flight on PX4 requires OFFBOARD mode, which PX4 will
# only accept once setpoints are already streaming at >2Hz -- a single
# set_position_target_local_ned_send() call (as in the original guide) is not
# enough and will be rejected/failsafe out of OFFBOARD almost immediately.


def _wait_px4_heartbeat(mav, timeout=10):
    """PX4 SITL's mavlink instance forwards every connected peer's heartbeat
    to every other peer -- with QGroundControl also attached to udp:14540,
    plain wait_heartbeat() can grab QGC's own GCS-identity heartbeat
    (sysid 255, autopilot=INVALID) instead of PX4's, silently pointing
    target_system/target_component at the GCS and breaking anything that
    depends on autopilot-type detection (e.g. mode_mapping()/set_mode_px4)."""
    deadline = time.time() + timeout
    while time.time() < deadline:
        msg = mav.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
        if msg and msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_PX4:
            mav.target_system = msg.get_srcSystem()
            mav.target_component = msg.get_srcComponent()
            return msg
    raise TimeoutError('No PX4 heartbeat received')


class VioMission(Node):
    def __init__(self):
        super().__init__('vio_mission')
        self.gps_client = self.create_client(SetBool, '/gps/set_blocked')
        self.mav = mavutil.mavlink_connection('udp:127.0.0.1:14540')
        _wait_px4_heartbeat(self.mav)

    def set_gps_blocked(self, blocked):
        req = SetBool.Request()
        req.data = blocked
        future = self.gps_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)

    def arm_and_takeoff(self, alt=3.0):
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0, 1, 0, 0, 0, 0, 0, 0)
        time.sleep(2)
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0, 0, 0, 0, 0, 0, 0, alt)
        print(f'Phase 1: GPS FLIGHT -- takeoff to {alt}m')
        time.sleep(8)

    def _stream_setpoint(self, x, y, z, duration_s, switch_to_offboard=False):
        """Stream a local-NED position setpoint at 10Hz; PX4 requires this
        before and during OFFBOARD or it will reject/exit the mode."""
        type_mask = 0b0000111111111000  # position only
        end = time.time() + duration_s
        switched = not switch_to_offboard
        while time.time() < end:
            self.mav.mav.set_position_target_local_ned_send(
                0, self.mav.target_system, self.mav.target_component,
                mavutil.mavlink.MAV_FRAME_LOCAL_NED,
                type_mask, x, y, z,
                0, 0, 0, 0, 0, 0, 0, 0)
            if not switched:
                self._set_mode('OFFBOARD')
                switched = True
            time.sleep(0.1)

    def run_demo(self):
        # -- Phase 1: normal GPS flight --------------------------------
        self.arm_and_takeoff(alt=3.0)
        self._stream_setpoint(3, 0, -3, duration_s=6, switch_to_offboard=True)

        # -- Phase 2: kill GPS -------------------------------------------
        print('Phase 2: GPS KILL -- cutting signal')
        self.set_gps_blocked(True)
        time.sleep(2)  # let EKF2 detect the loss and stop fusing GPS

        # -- Phase 3: hold position under VIO only ------------------------
        print('Phase 3: VIO HOLD -- flow + rangefinder only')
        self._stream_setpoint(3, 0, -3, duration_s=8)  # observe drift over a held position

        # -- Phase 4: navigate waypoints under VIO -------------------------
        print('Phase 4: VIO NAV -- waypoint flight, no GPS')
        self._stream_setpoint(5, 2, -3, duration_s=6)
        self._stream_setpoint(2, -2, -3, duration_s=6)

        # -- Restore GPS, land -----------------------------------------------
        print('GPS restored -- landing')
        self.set_gps_blocked(False)
        time.sleep(2)
        self._set_mode('LAND')

    def _set_mode(self, mode):
        # PX4 modes are (mode, custom_mode, custom_sub_mode) triples, not a
        # single id like ArduPilot -- set_mode_px4 does the px4_map lookup.
        self.mav.set_mode_px4(mode, 0, 0)


def main():
    rclpy.init()
    node = VioMission()
    node.run_demo()


if __name__ == '__main__':
    main()
