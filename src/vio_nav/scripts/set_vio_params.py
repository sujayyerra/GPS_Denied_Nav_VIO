from pymavlink import mavutil
import struct
import time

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


mav = mavutil.mavlink_connection('udp:127.0.0.1:14540')
_wait_px4_heartbeat(mav)

# PX4's MAVLink param protocol transmits non-float params as their raw int32
# bits reinterpreted as a float32 (the same convention QGroundControl uses),
# NOT the numeric value cast to float. Sending e.g. EKF2_OF_CTRL=1 as a plain
# REAL32 1.0 is silently ignored by PX4 -- it decodes to the denormal float
# whose bit pattern equals int32(1), which is not what param_set expects.
INT_PARAMS = {
    'EKF2_GPS_CTRL', 'EKF2_OF_CTRL', 'EKF2_HGT_REF', 'EKF2_RNG_CTRL', 'EKF2_OF_QMIN',
}


def _encode(name, value):
    if name in INT_PARAMS:
        return struct.unpack('<f', struct.pack('<i', int(value)))[0], mavutil.mavlink.MAV_PARAM_TYPE_INT32
    return float(value), mavutil.mavlink.MAV_PARAM_TYPE_REAL32


# This targets `PX4_SIM_MODEL=x500_flow make px4_sitl gz_x500` -- the plain
# x500 airframe (4001) with the x500_flow model's sensors (flow cam +
# rangefinder) spawned in its place via PX4_SIM_MODEL override. Deliberately
# NOT using the native `gz_x500_flow` target / airframe 4021: that airframe
# forces SYS_HAS_GPS=0, SIM_GPS_USED=0, EKF2_GPS_CTRL=0 at boot and something
# in that combination (not fully root-caused -- reproduced even with zero
# customization) leaves the vehicle permanently arming-denied
# ("Resolve system health failures first") for the whole session, no matter
# what params get set afterward. Airframe 4001 leaves GPS on by default and
# arms immediately, so we only need to configure flow/rangefinder fusion here.
params = {
    'EKF2_GPS_CTRL':    7,    # lon/lat + altitude + 3D velocity fusion (PX4 default, unchanged)
    'EKF2_OF_CTRL':     1,    # already default-on; set explicitly for clarity
    'EKF2_HGT_REF':     2,    # 2 = Range: trust rangefinder over baro for altitude
    'EKF2_RNG_CTRL':    1,
    'EKF2_OF_QMIN':     100,
    'EKF2_OF_N_MIN':    0.05,
    'SENS_FLOW_MINHGT': 0.3,
    'SENS_FLOW_MAXHGT': 5.0,
}

def _read(name):
    mav.mav.param_request_read_send(mav.target_system, mav.target_component, name.encode(), -1)
    for _ in range(15):
        msg = mav.recv_match(type='PARAM_VALUE', blocking=True, timeout=1)
        if msg and msg.param_id.strip('\x00') == name:
            return msg.param_value
    return None


failed = []
for name, value in params.items():
    encoded, mav_type = _encode(name, value)
    mav.mav.param_set_send(
        mav.target_system, mav.target_component,
        name.encode(), encoded, mav_type)
    # Sending param_set calls back-to-back too fast (<0.3s) intermittently
    # trips PX4's mavlink parameter handler into "param types mismatch"
    # rejections -- confirmed by testing the exact same set in isolation
    # with a longer gap, which always succeeds. Verify each one via
    # readback rather than trusting silence.
    time.sleep(0.3)
    readback = _read(name)
    ok = readback is not None and (
        struct.unpack('<i', struct.pack('<f', readback))[0] == int(value)
        if name in INT_PARAMS else abs(readback - float(value)) < 1e-3
    )
    print(f'Set {name} = {value}' + ('' if ok else f'  [FAILED -- readback: {readback}]'))
    if not ok:
        failed.append(name)

if failed:
    print(f'WARNING: these params did not verify after set: {failed}. Re-run this script.')
else:
    print('VIO params configured and verified. This SITL session does not require a '
          'reboot for these to take effect -- run this once right after SITL boots, '
          'before arming.')
