"""Decoded frames of the drone to ROS messages. No node, no clock: one function per message."""
from math import isnan, nan, radians

from acwing_msgs.msg import Event, FlightState, Motors
from acwing_tools import proto_v2 as v2
from diagnostic_msgs.msg import DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, TwistStamped
from sensor_msgs.msg import BatteryState, FluidPressure, Imu, MagneticField, NavSatFix, NavSatStatus, Range
from std_msgs.msg import Float64

from .axes import quat_enu, vec_enu_from_ned

G0 = 9.80665
RUNNING = 1                                    # TLM_F_RUNNING
BASE, LOCAL, TOF = "base_link", "local_enu", "tof_link"


def _set(vector, values):
    vector.x, vector.y, vector.z = (float(v) for v in values)


def imu(state, att_sigma=0.0):
    """``att_sigma``: rad, 0 = unknown, as in the covariances of ROS."""
    m = Imu()
    m.header.frame_id = BASE
    o = m.orientation
    o.x, o.y, o.z, o.w = quat_enu(state.q)
    for i in (0, 4, 8):
        m.orientation_covariance[i] = att_sigma ** 2
    if not int(state.flags) & RUNNING:
        m.orientation_covariance[0] = -1.0     # REP 145: no orientation
    _set(m.angular_velocity, state.gyro - state.bias)
    _set(m.linear_acceleration, state.acc * G0)
    return m


def attitude_tf(state):
    """Attitude only. ``local_enu`` moves with the drone: nobody gives its position yet."""
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = LOCAL, BASE
    r = t.transform.rotation
    r.x, r.y, r.z, r.w = quat_enu(state.q)
    return t


def magnetic_field(state):
    m = MagneticField()
    m.header.frame_id = BASE
    _set(m.magnetic_field, state.mag * 1e-6)
    return m


def flight_state(f):
    return FlightState(
        armed=f.armed, in_air=bool(f.flags & v2.FF_IN_AIR), landed=bool(f.flags & v2.FF_LANDED),
        arm_blocked=bool(f.flags & v2.FF_ARM_BLOCKED), mode=f.mode, automatic=f.auto, input=f.input,
        failsafes=f.failsafes, flight_time=f.flight_time, altitude=f.alt, climb_rate=f.vz, ground_speed=f.speed,
        heading=f.heading, home_distance=f.home_dist)


def battery(p, has_current):
    """In ROS the current of a battery that gives power is negative."""
    return BatteryState(
        voltage=p.volt, current=-p.amp if has_current else nan, temperature=nan, charge=nan, capacity=nan,
        design_capacity=nan, percentage=p.level, present=p.cells > 0,
        power_supply_status=BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,
        power_supply_technology=BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO)


def gnss(n):
    """Topic -> message, empty without a receiver. The altitude of NavSatFix is above the ellipsoid and the drone
    knows the one above the sea (tens of metres apart): it goes on a topic of its own."""
    if n.fix == v2.NO_GNSS:
        return {}
    good = n.fix >= 2
    fix = NavSatFix(latitude=n.lat if good else nan, longitude=n.lon if good else nan, altitude=nan)
    fix.header.frame_id = BASE
    fix.status.status = NavSatStatus.STATUS_FIX if good else NavSatStatus.STATUS_NO_FIX
    fix.status.service = NavSatStatus.SERVICE_GPS
    out = {"gnss/fix": fix}
    if n.fix >= 3:
        vel = TwistStamped()
        vel.header.frame_id = LOCAL
        _set(vel.twist.linear, vec_enu_from_ned(n.vel_ned))
        out.update({"gnss/velocity": vel, "gnss/altitude_msl": Float64(data=n.alt_msl)})
    return out


def height_range(n):
    """None without a measurement. Limits and field of view of the VL53L1X."""
    if isnan(n.tof):
        return None
    m = Range(radiation_type=Range.INFRARED, field_of_view=radians(27), min_range=0.04, max_range=4.0, range=n.tof)
    m.header.frame_id = TOF
    return m


def pressure(n):
    m = FluidPressure(fluid_pressure=n.baro)
    m.header.frame_id = BASE
    return m


def motors(m):
    return Motors(rpm=m.rpm, temperature=m.temp, output=m.out)


def event(e):
    return Event(level=e.level, code=e.code, arg=e.arg, text=e.text)


def diagnostic(name, ok, message, **values):
    return DiagnosticStatus(name=f"acwing: {name}", level=DiagnosticStatus.OK if ok else DiagnosticStatus.WARN,
                            message=message, values=[KeyValue(key=k, value=str(v)) for k, v in values.items()])
