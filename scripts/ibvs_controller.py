#!/usr/bin/env python

"""
Image-Based Visual Servoing controller.

Publishes DIRECTLY to mavros/setpoint_raw/attitude (body rates + thrust),
bypassing the uav_ros_stack tracker/controller entirely. Arming and mode
switching (GUIDED_NOGPS) are done by the ibvs/takeoff service -- this node
only ever streams AttitudeTarget setpoints.

VISION MODULE INTERFACE (topic `ibvs/target_point`, geometry_msgs/PointStamped):
    The controller is agnostic to WHAT is being tracked. The PiOS companion
    detects the target off-board and streams its pixel position over UDP;
    udp_target_receiver republishes it as the point to centre in the image:
        point.x  horizontal PIXEL POSITION of the detection in the image,
                 positive RIGHT, from the image origin (top-left)
        point.y  vertical PIXEL POSITION of the detection in the image,
                 positive DOWN, from the image origin (top-left)
        point.z  apparent SIZE of the target in pixels (optional, 0 = not
                 sent). Used ONLY by the approach test's time-to-contact
                 estimate (how fast the target grows in the image); no real
                 size or distance is ever needed.
    The vision module publishes the POINT it sees and applies no geometry.
    The controller normalizes it against ~image_width / ~image_height, each
    axis by its OWN half-dimension, so the error is +-1.0 at that axis'
    frame edge. NO camera calibration is involved anywhere in the chain.
    ~target_x / ~target_y are the desired offset as a frame-fraction, and
    0.0 is dead centre.

    Raw pixels on the wire on purpose: the commanded body rate is a direct
    function of that difference, so a detection can be read straight off
    `rostopic echo ibvs/target_point` and checked against the rate that
    comes out.
    Publishing on this topic at all means "target in sight": the state
    machine shows TAG_IN_SIGHT and ibvs/start will engage. The controller
    steers so the point goes to the image center (target_x/target_y offsets
    are available).

    The camera mount is selected by mission_mode (land = down, perch = up);
    the image->body axis mapping is set by image_x_sign / image_y_sign so
    the same interface serves either orientation.

IMPORTANT -- how ArduPilot interprets the "thrust" field:
    In GUIDED / GUIDED_NOGPS mode ArduPilot treats AttitudeTarget.thrust
    as a CLIMB RATE command, not raw motor thrust (unless GUID_OPTIONS
    bit 3 is set, which we assume it is not):
        0.0 -> descend at maximum rate (PILOT_SPEED_DN)
        0.5 -> zero climb rate (hold altitude / hover)
        1.0 -> climb at maximum rate (PILOT_SPEED_UP / WPNAV_SPEED_UP)
    This is exactly why hover_thrust defaults to 0.5, and why the vehicle
    only takes off when we command thrust ABOVE 0.5 (climb_thrust).

Control split:
  - Z:   OPEN-RATE climb control through the thrust field (no range sensor).
         During CLIMB (takeoff) a fixed climb_thrust is sent. During
         ALIGN/ALIGNED, while laterally centered, a fixed rate is sent:
         land_descend_thrust (< 0.5, descend) in land mode or
         perch_climb_thrust (> 0.5, climb) in perch mode; off-center or in
         any hold state it is hover_thrust. Landing then disarms on odometry
         altitude (land_disarm_height); perching is finished by the pilot.
  - X-Y: closed-loop IBVS. The setpoint comes ONLY from the detection's
         offset from the image centre (normalized per axis to a
         frame-fraction, +-1.0 at that axis' frame edge, NO camera
         calibration anywhere), and that offset commands a TILT:

             desired_tilt = PID_xy(image error)      (clamped to max_tilt)

         kp is therefore the TILT commanded at the frame edge (rad), not a
         rate. Normalizing each axis by its own half-dimension keeps a 16:9
         frame symmetric: with a single focal length the wide axis reached
         640 px against the short axis' 360 px, so only the wide one could
         saturate (bench tested: pitch pegged while roll topped out at 0.29).

         HOW THE TILT IS SENT is ~command_mode:
           attitude (default) -- publish the target ATTITUDE quaternion and
             let ArduPilot close the attitude loop: 400 Hz, tuned ATC_*
             gains, feedforward. Nothing about the tilt loop runs in Python.
           rate -- publish a body rate from our own inner loop,
             body_rate = kp_att * (desired_tilt - current_tilt), the previous
             behaviour, kept for bench comparison.

         ATTITUDE FEEDBACK comes from mavros/imu/data -- the FCU's own AHRS
         estimate, which needs NO position solution, so it is available with
         no GPS and no OptiTrack. In attitude mode it is needed only for the
         YAW to put in the quaternion (see publish_setpoint); in rate mode it
         closes the tilt loop. (mavros/local_position/odom is not usable for
         either: it requires an EKF POSITION fix and never publishes in this
         setup. It is still read, but only for ALTITUDE -- takeoff_height and
         the landing disarm.)

         WHY COMMANDING A TILT AT ALL -- this is the overshoot fix. A bare
         "rate = kp * error" law leaves tilt as the free INTEGRAL of the
         error: nothing ever commands tilt back toward level, so the vehicle
         reaches the target still tilted and flies straight past it. Only a
         hand-tuned kd could cancel that, and it made the loop third order
             x''' + c*x'' + g*kd*x' + g*kp*x = 0
         whose only x'' damping was aerodynamic drag c, needing c*kd > kp to
         be stable at all -- a knife edge that was flight tested BOTH ways
         (no D term flipped the vehicle; with D it still would not settle).
         Commanding a TILT removes that failure mode structurally:
         desired_tilt is BOUNDED by max_tilt and decays to 0 as the error
         shrinks. kd is no longer a CRASH risk at 0, but it still damps.

         WHY ki IS NON-ZERO -- flight evidence, 2026-08-17-18-30-59.bag. A
         pure-P outer loop cannot hold station against a STEADY disturbance
         (wind, AHRS trim): it needs a standing error big enough to generate
         the balancing tilt, err_ss = (a_dist / g) / kp. At the kp of 0.06
         that bag flew, a modest 0.3 m/s^2 of drift needs HALF THE FRAME of
         standing error -- and that is exactly what the bag shows, the error
         growing to 0.42/-0.59 of the frame over each engagement and staying
         there. It was not diverging; it was sitting at the offset pure P
         implies. ki trims that out (i_max bounds it to ~0.5 m/s^2 worth).

         GAINS ARE ALSO LIMITED BY DETECTION RATE. The D term is computed
         from consecutive detections, so a slow detector both delays the P
         term and blunts the D term. MEASURED across the 2026-08-17 bags:
         3.8-5.9 Hz, median inter-arrival gap 0.157-0.164 s, ~1-2% of gaps
         are multi-second stalls. Raising the detection rate is still the
         single best available improvement.

         MIND ~pid_xy/d_max_dt: it must stay comfortably ABOVE the actual
         detection gap. It shipped at 0.15 s against a measured MEDIAN gap of
         0.157 s -- in 2026-08-17-18-30-59.bag, 92% of gaps exceeded it, so
         the D term was discarded on 92% of detections and kd was very nearly
         inert. At 0.40 s only 1% of that bag's gaps exceed it.

         All in the body FLU convention (mavros converts FLU->FRD for
         MAVLink). Sign conventions (FLU, ROS euler): +pitch = nose down =
         +x accel, +roll = right side down = -y accel.

         AXIS PAIRING: the horizontal image error drives ROLL and the
         vertical error drives PITCH (image right = body RIGHT), which is the
         opposite of the original down-camera assumption (image right = body
         FORWARD). This camera is mounted rotated 90 deg relative to that.
         The per-axis polarity is set by image_x_sign / image_y_sign.

         The outer D term differentiates the DETECTION (computed in
         target_callback from consecutive messages, EMA-filtered by
         ~pid_xy/d_filter), since there is no body-velocity estimate.

State machine (this is what makes the controller "modal"):

    WAIT_ARM --(ibvs/takeoff called; armed & GUIDED_NOGPS confirmed)--> CLIMB
    WAIT_ARM --(engage_on_target; pilot selects GUIDED_NOGPS; servoing on)--> ALIGN / TAG_LOST
    CLIMB --(takeoff_height reached, servoing NOT started)--> HOVER / TAG_IN_SIGHT
    CLIMB --(takeoff_height reached, started & tag seen)--> ALIGN
    CLIMB --(takeoff_height reached, started, NO tag)--> TAG_LOST
    HOVER <--(tag detection appears / disappears)--> TAG_IN_SIGHT
    HOVER/TAG_IN_SIGHT --(ibvs/start called & tag seen)--> ALIGN
    ALIGN --(|error| < align_tolerance_px for align_dwell_time)--> ALIGNED
    ALIGNED --(|error| > align_tolerance_px * hysteresis)--> ALIGN
    (any state) --(disarmed / mode changed)--> WAIT_ARM
    (any flying state) --(ibvs/stop called)--> HOVER
    (ALIGN/ALIGNED) --(no tag for tag_timeout)--> TAG_LOST
    TAG_LOST --(tag seen again)--> ALIGN

  Approach test (~approach_enabled, thrust_mode 'raw'), see update_approach:
    ALIGNED --(approach_dwell_s, at the hold height)--> CLIMBING
    CLIMBING --(not aligned / no tag)--> ALIGN / TAG_LOST   (climb paused,
              back to CLIMBING as soon as ALIGNED again)
    CLIMBING --(close: time-to-contact, and aligned tightly)--> STRIKE
    CLIMBING / STRIKE --(contact: IMU + thrust)--> PUSH
    PUSH --(force >= gripper_activation_force_n for activation_hold_s)--> PERCHED
    PUSH (no force left / not reached in push_timeout_s / over
          max_contact_force_n) / STRIKE (timeout) --> ALIGN, approach FAILED

TAG_IN_SIGHT behaves exactly like HOVER; it is a status distinction for the
operator: the detector currently sees the tag, so `ibvs/start` will engage
immediately. Call ibvs/start when `ibvs/state` shows TAG_IN_SIGHT.

HOLD STATES AND ATTITUDE: outside ALIGN/ALIGNED there is no detection to
servo on, so desired_tilt is 0 -- and because the attitude loop is closed
on the IMU, that means LEVEL FLIGHT IS ACTIVELY COMMANDED. This is NOT the
same as commanding a zero body rate: with IGNORE_ATTITUDE set a zero rate
means "keep whatever tilt you have", which is what used to leave the
vehicle stuck at its last tilt after a TAG_LOST and let it fly away. The
vehicle now levels itself in WAIT_ARM/CLIMB/HOVER/TAG_IN_SIGHT/TAG_LOST.

Levelling is NOT a position hold: level attitude still drifts on attitude
trim bias, and holding a POINT needs an odometry position estimate this
setup does not have. TAG_LOST is still a cue for the safety pilot to take
over -- it is just a stable, level starting point for that now, instead of
a locked-in tilt.

Two-step mission (both std_srvs/Trigger):
    1. `ibvs/takeoff` -- switches to GUIDED_NOGPS, arms, climbs to
       takeoff_height meters (climb_settle_time is the fallback timeout),
       then HOLDS position (HOVER).
    2. `ibvs/start`   -- starts servoing toward the tag (ALIGN).
    `ibvs/stop` aborts servoing back to HOVER at any time. Arming the
    vehicle manually does NOT make it climb; only ibvs/takeoff does.
    Set ~auto_start true to skip the ibvs/start gate (takeoff flows
    straight into ALIGN).

REAL WORLD (~engage_on_target: true, see startup/real_world):
    The safety pilot flies the vehicle manually (e.g. STABILIZE). Two
    things must both be true before the controller does anything:
        1. servoing enabled  -- `ibvs/start` (a joystick button on the
           real RC, or called by hand), or ~auto_start
        2. the PILOT selects GUIDED_NOGPS on the RC mode switch
    Then the controller goes straight to ALIGN (the vehicle is already
    airborne, CLIMB is skipped). `ibvs/stop` disables servoing again, and
    flipping the RC mode switch away from GUIDED_NOGPS hands control back
    instantly, from any state.

ENGAGEMENT -- THE FCU MODE IS THE PILOT'S:
    This node NEVER switches the flight mode on its own. Only the explicit
    `ibvs/takeoff` service (an operator action) may command GUIDED_NOGPS.
    Seeing a target point does not engage anything, and neither does
    arming.

    It used to work the other way: a fresh target point while armed made
    the controller seize GUIDED_NOGPS itself. That meant arming on the
    bench with the tag in view threw the vehicle into GUIDED_NOGPS
    instantly, which is exactly the surprise this design avoids. The mode
    is now the interlock in both directions -- ArduPilot obeys these
    setpoints only in GUIDED_NOGPS, and only the pilot puts it there.

Thrust ("climb rate") per state, mission_mode 'land' / 'perch':
    WAIT_ARM  hover_thrust (neutral; ignored anyway while disarmed)
    CLIMB     climb_thrust (constant climb -> this IS the takeoff)
    HOVER     hover_thrust (hold altitude, wait for ibvs/start)
    ALIGN     centered: land_descend_thrust (land) / perch_climb_thrust
              (perch); off-center: hover_thrust
    ALIGNED   same as ALIGN (land then disarms once low; perch keeps climbing)
    TAG_LOST  hover_thrust (hold altitude, wait for re-detection)

mission_mode 'hover' overrides ALL of the above except CLIMB: every other
state runs the height-hold PID toward ~hover_height instead, regardless of
X-Y alignment -- see MODE_HOVER above and compute_thrust.

~thrust_mode 'raw' (startup/optitrack only; FCU GUID_OPTIONS 8) sends motor
THROTTLE instead of a climb rate: raw_hover_throttle + pid_z_raw on OptiTrack
height, so ArduPilot's own EKF-height loop is out of the picture. See
THRUST_* below for why, and check_fcu_params for the GUID_OPTIONS interlock.
With ~approach_enabled it also runs the APPROACH TEST: after approach_dwell_s
ALIGNED at hover_height the height setpoint climbs slowly, only while ALIGNED
(see APP_* below and approach_goal).
"""

import collections
import math
import traceback

import rospy
import tf.transformations as tft
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from mavros_msgs.msg import AttitudeTarget, State
from mavros_msgs.srv import CommandBool, ParamGet, SetMode
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse


WAIT_ARM = 'WAIT_ARM'
CLIMB = 'CLIMB'
HOVER = 'HOVER'
TAG_IN_SIGHT = 'TAG_IN_SIGHT'
ALIGN = 'ALIGN'
ALIGNED = 'ALIGNED'
TAG_LOST = 'TAG_LOST'
# Approach test states (thrust_mode 'raw', ~approach_enabled):
#   CLIMBING  aligned and going up (X-Y servo keeps aligning)
#   STRIKE    committed final climb: X-Y level, faster climb until contact
#   PUSH      contact detected: force ramped up to activate the gripper
#   PERCHED   activation force delivered and held; light press from now on
CLIMBING = 'CLIMBING'
STRIKE = 'STRIKE'
PUSH = 'PUSH'
PERCHED = 'PERCHED'
# states in which the latched heading is held (yaw_setpoint kept)
YAW_HOLD_STATES = (ALIGN, ALIGNED, CLIMBING, STRIKE, PUSH, PERCHED)
GRAVITY = 9.81
# [N] hard structural limit of the airframe: ~max_contact_force_n may lower it,
# never raise it. More than this between gripper and branch can break the UAV.
FORCE_LIMIT_N = 50.0

# Mission mode -- what the vertical (thrust/climb-rate) axis does. LAND and
# PERCH center the target in the image the same way (X-Y IBVS cascade) and
# differ only in the vertical, gated on lateral centering:
#   MODE_LAND  down-facing camera, target BELOW: descend onto it, then disarm
#              (real touchdown). Uses the range hint (point.z) as height.
#   MODE_PERCH up-facing camera, branch ABOVE: climb toward it while centered.
#              Range is ignored; there is no automatic terminal -- the safety
#              pilot takes over manually once the vehicle is at the branch.
# MODE_HOVER is different in kind, not just direction: it holds a FIXED,
# settable height (~hover_height) via closed-loop PID against ODOMETRY
# altitude (last_odom -- needs ~use_optitrack, see there), UNGATED by
# lateral centering -- Z and X-Y run completely independently. This is for
# BENCH-TESTING the X-Y cascade alone: lock the vehicle at a known height
# and watch it center on the target without Z ever moving. Not yet a
# general-purpose mode -- no settable climb/descend RATE (e.g. cm/s) exists
# yet, just a fixed altitude setpoint.
MODE_LAND = 'land'
MODE_PERCH = 'perch'
MODE_HOVER = 'hover'

# How the desired tilt reaches the FCU (~command_mode).
#   CMD_ATTITUDE  send the target ATTITUDE (quaternion) and let ArduPilot's
#                 own attitude controller close the loop -- 400 Hz, tuned
#                 ATC_* gains. The default, and the point of this version.
#   CMD_RATE      send a body RATE from our own kp_att inner loop, the
#                 previous behaviour. Kept for bench A/B comparison, and used
#                 automatically until the first IMU message arrives.
CMD_ATTITUDE = 'attitude'
CMD_RATE = 'rate'

# What AttitudeTarget.thrust means to the FCU (~thrust_mode). MUST match the
# FCU's GUID_OPTIONS, which the startup session sets from the same setting.
#   THRUST_CLIMB_RATE  GUID_OPTIONS 0: thrust is a climb-rate request (0.5 =
#                      hold). ArduPilot closes that loop on its OWN EKF
#                      height, which indoors follows a junk GPS fix -- and
#                      this firmware (Copter-Larics-4.3.3) has no VISO_TYPE,
#                      so OptiTrack cannot be fed into that EKF. Result:
#                      the slow +-0.4 m / ~23 s height swing of
#                      2026-09-25-13-01-46.bag.
#   THRUST_RAW         GUID_OPTIONS 8: thrust goes straight to the motors
#                      (hover ~0.14 measured on this vehicle), so the height PID
#                      below is the ONLY height loop and it runs on
#                      OptiTrack. Requires mission_mode 'hover' +
#                      use_optitrack -- the open-rate land/perch constants
#                      (0.45 / 0.55) would be raw throttle here.
THRUST_CLIMB_RATE = 'climb_rate'
THRUST_RAW = 'raw'
GUID_OPTIONS_FOR = {THRUST_CLIMB_RATE: 0, THRUST_RAW: 8}
# Height source for thrust_mode 'raw' (~height_source):
#   optitrack  height PID on OptiTrack z (startup/optitrack)
#   size       hold the DISTANCE TO THE BRANCH from the detector's apparent
#              size: size = f*D/d, so ln(size) = const - ln(d) -- holding it
#              holds d without knowing the branch diameter D. No OptiTrack,
#              baro or GPS in the loop (startup/real_world). See
#              compute_size_height_thrust.
HEIGHT_OPTITRACK = 'optitrack'
HEIGHT_SIZE = 'size'

# APPROACH TEST status (thrust_mode 'raw' only, ~approach_enabled), published
# latched on ibvs/approach:
#   OFF       feature disabled
#   IDLE      not engaged (pilot has control)
#   WAITING   engaged: reaching hover_height and waiting to be ALIGNED for
#             approach_dwell_s without a break
#   CLIMBING  height setpoint rising at approach_speed (only while ALIGNED)
#   PAUSED    not ALIGNED (or target lost) -> holding the current height;
#             back to CLIMBING as soon as it is ALIGNED again
#   STRIKE / PUSH / PERCHED   mirror the states of the same name
#   FAILED    strike timed out or the push found no contact force -> holding
#             height and aligning; no more climbing until re-engaged
APP_OFF = 'OFF'
APP_IDLE = 'IDLE'
APP_WAITING = 'WAITING'
APP_CLIMBING = 'CLIMBING'
APP_PAUSED = 'PAUSED'
APP_STRIKE = 'STRIKE'
APP_PUSH = 'PUSH'
APP_PERCHED = 'PERCHED'
APP_FAILED = 'FAILED'

# What starts STRIKE (~strike_trigger):
#   STRIKE_TTC     image only, works outdoors: distance = climb speed x
#                  time-to-contact, the latter from how fast the target's
#                  apparent size (point.z) grows. Needs the detector to send
#                  'size'; without it STRIKE simply never starts.
#   STRIKE_HEIGHT  LAB ONLY: odometry (OptiTrack) height >= strike_height
#   STRIKE_OFF     never strike (contact detection still runs while climbing)
STRIKE_TTC = 'ttc'
STRIKE_HEIGHT = 'height'
STRIKE_OFF = 'off'


def clamp(value, low, high):
    return max(low, min(high, value))


class Pid:
    """Standard PID with output clamp and integral anti-windup.

    The derivative term takes error_dot as a caller-supplied argument (here:
    the differentiated detection, see target_callback) rather than
    differentiating the error signal internally. Whatever is passed as
    `error` and `error_dot` must be a matched pair -- error_dot has to be
    d(error)/dt for the same signal, sign included.
    """

    def __init__(self, kp, ki, kd, out_min, out_max, i_max):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.out_min = out_min
        self.out_max = out_max
        self.i_max = i_max      # clamp on the INTEGRAL CONTRIBUTION (ki * integral)
        self.integral = 0.0
        # Last individual contributions, kept for the ibvs/pid_* debug topics.
        # These are the terms BEFORE the output clamp, so comparing their sum
        # against max_tilt shows when the clamp is actually biting.
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0

    def reset(self):
        self.integral = 0.0
        self.zero_terms()

    def zero_terms(self):
        """Clear the debug terms -- used when this PID is not being run, so
        the debug topic shows 0 rather than the last value from minutes ago."""
        self.p_term = 0.0
        self.i_term = 0.0
        self.d_term = 0.0

    def update(self, error, error_dot, dt, integrate=True):
        """integrate=False freezes the integral (still applied, not grown):
        conditional integration, so a large transient cannot wind it up. A
        number in (0, 1] integrates at that fraction of the rate."""
        i_term = 0.0
        if self.ki > 0.0:
            if integrate:
                self.integral += error * dt * float(integrate)
            # anti-windup: keep the integral contribution bounded
            self.integral = clamp(self.integral,
                                  -self.i_max / self.ki, self.i_max / self.ki)
            i_term = self.ki * self.integral

        self.p_term = self.kp * error
        self.i_term = i_term
        self.d_term = self.kd * error_dot

        out = self.p_term + self.i_term + self.d_term
        return clamp(out, self.out_min, self.out_max)


class IbvsController:

    def __init__(self):
        self.control_rate = rospy.get_param('~control_rate', 20.0)
        self.dt = 1.0 / self.control_rate

        # Mission mode: 'land' (down cam, descend + disarm), 'perch' (up cam,
        # climb toward the branch), or 'hover' (bench test: hold a fixed
        # height, X-Y IBVS runs independently). See MODE_* above.
        self.mission_mode = rospy.get_param('~mission_mode', MODE_LAND)
        if self.mission_mode not in (MODE_LAND, MODE_PERCH, MODE_HOVER):
            rospy.logwarn("ibvs_controller: unknown mission_mode '%s', "
                          "falling back to '%s'", self.mission_mode, MODE_LAND)
            self.mission_mode = MODE_LAND

        # Image->body sign per axis. The vision interface is fixed (point.x
        # positive RIGHT, point.y positive DOWN) but the physical mount is
        # not: a down camera (landing) and an up camera (perching) map the
        # same image error to OPPOSITE body directions. These two knobs
        # absorb both the camera flip and the detector's pixel-sign
        # convention -- set them so a target off to one side
        # produces a correction TOWARD it (negative feedback). Defaults suit
        # the down-facing landing camera.
        self.image_x_sign = rospy.get_param('~image_x_sign', 1.0)
        self.image_y_sign = rospy.get_param('~image_y_sign', 1.0)

        # PERCH: constant climb-rate command sent while centered on the
        # branch above (> hover_thrust = climb). Held to thrust_max.
        self.perch_climb_thrust = rospy.get_param('~perch_climb_thrust', 0.55)

        # LAND: constant slow descent command sent while centered
        # (< hover_thrust = descend). Held to thrust_min. There is no range
        # sensor -- the descent is open-rate and the terminal disarm uses
        # odometry altitude (see maybe_land_disarm).
        self.land_descend_thrust = rospy.get_param('~land_descend_thrust', 0.45)

        # LAND: cut thrust and disarm once centered and this low, using
        # odometry altitude. land_disarm_dwell debounces spurious readings.
        self.disarm_on_land = rospy.get_param('~disarm_on_land', True)
        self.land_disarm_height = rospy.get_param('~land_disarm_height', 0.15)
        self.land_disarm_dwell = rospy.get_param('~land_disarm_dwell', 0.3)
        self.landed = False
        self._land_ready_since = None

        # Z axis ("climb rate" through the thrust field)
        self.hover_thrust = rospy.get_param('~hover_thrust', 0.5)
        self.climb_thrust = rospy.get_param('~climb_thrust', 0.6)
        self.thrust_min = rospy.get_param('~thrust_min', 0.35)
        self.thrust_max = rospy.get_param('~thrust_max', 0.7)
        self.takeoff_height = rospy.get_param('~takeoff_height', 2.0)

        # MODE_HOVER: fixed height setpoint [m], odometry altitude (needs
        # ~use_optitrack). Set to the same value as ~takeoff_height for a
        # clean test -- otherwise CLIMB overshoots/undershoots this target
        # and the height PID has a step correction to make right at handoff
        # (harmless, just an avoidable transient).
        self.hover_height = rospy.get_param('~hover_height', 1.0)
        # thrust_mode 'raw': hold the height the pilot engaged at (never below
        # engage_min_height, so an engagement on/near the ground lifts off
        # first) instead of ramping to hover_height; ALIGN and the climb start
        # from there. hold_height is that target, set at each engagement.
        self.hold_engage_height = rospy.get_param('~hold_engage_height', False)
        self.engage_min_height = rospy.get_param('~engage_min_height', 0.3)
        self.hold_height = None
        kp_z = rospy.get_param('~pid_z/kp', 0.1)
        ki_z = rospy.get_param('~pid_z/ki', 0.0)
        kd_z = rospy.get_param('~pid_z/kd', 0.15)
        i_max_z = rospy.get_param('~pid_z/i_max', 0.05)
        # UNTESTED -- these are conservative starting guesses (see the
        # module docstring's tuning notes for pid_xy for how that was done;
        # this has had none of that yet). Bench/tether test before trusting
        # it: hand-hold or tie the vehicle down and watch the commanded
        # thrust track a step change in ~hover_height before flying free.
        self.pid_z = Pid(kp_z, ki_z, kd_z,
                         self.thrust_min - self.hover_thrust,
                         self.thrust_max - self.hover_thrust, i_max_z)

        # RAW thrust (see THRUST_* above). Separate gains from pid_z on
        # purpose: there the output is a climb-rate request, here it is
        # motor throttle, so the same number means something very different.
        self.thrust_mode = rospy.get_param('~thrust_mode', THRUST_CLIMB_RATE)
        if self.thrust_mode not in GUID_OPTIONS_FOR:
            raise rospy.ROSInitException(
                "ibvs_controller: unknown thrust_mode '%s'" % self.thrust_mode)
        # The throttle this vehicle REALLY hovers at (vfr_hud/throttle in a
        # STABILIZE hover). Must be within raw_thrust_margin of the truth or
        # height cannot be held; the I term only trims the rest. NOT
        # necessarily MOT_THST_HOVER, which can be stale (0.18 on this
        # vehicle vs a measured 0.13-0.15).
        self.raw_hover_throttle = rospy.get_param('~raw_hover_throttle', 0.133)
        # the height PID may move throttle at most this far from hover
        self.raw_thrust_margin = rospy.get_param('~raw_thrust_margin', 0.04)
        # OptiTrack older than this -> hold hover + the learned trim only
        self.raw_odom_timeout = rospy.get_param('~raw_odom_timeout', 0.2)
        self.pid_z_raw = Pid(rospy.get_param('~pid_z_raw/kp', 0.035),
                             rospy.get_param('~pid_z_raw/ki', 0.01),
                             rospy.get_param('~pid_z_raw/kd', 0.04),
                             -self.raw_thrust_margin, self.raw_thrust_margin,
                             rospy.get_param('~pid_z_raw/i_max', 0.035))
        # Big engagements (2026-09-29-13-38-32.bag: switched in at 2.1-2.7 m
        # or 0.4 m) pinned the PID at its throttle limit for ~1 s, the vehicle
        # fell/climbed at up to 1.3 m/s, overshot 0.14-0.47 m, and the
        # integral wound to ~4x its steady value, so it then crept back for
        # 8-10 s. Near the target the loop held +-2 cm. Two fixes, P/D kept:
        #   ramp   the setpoint starts at the height where the pilot engaged
        #          and moves to hover_height at this speed, so the PID only
        #          ever sees a small tracking error
        #   the integral is frozen while the ramp is moving, so it only
        #          learns the steady trim, not the transient. NOT gated on
        #          error size: a battery-sag hover error leaves a standing
        #          offset of (hover error)/kp, e.g. 0.2 m at +0.007, and a
        #          size gate smaller than that would never let I remove it
        #          (simulated: stuck 0.2 m low with a 0.15 m gate).
        self.hover_ramp_speed = rospy.get_param('~hover_ramp_speed', 0.3)
        # let pid_z_raw's integral learn during the approach climb (CLIMBING /
        # STRIKE) too, see compute_raw_height_thrust
        self.climb_integrate = rospy.get_param('~climb_integrate', False)
        # ramped height setpoint [m]; None = not engaged (re-seeded from the
        # current height on the next engagement)
        self.z_ref = None
        self.raw_mode = self.thrust_mode == THRUST_RAW
        # HEIGHT FROM SIZE (height_source 'size', raw mode): the error is
        # ln(size_ref) - ln(size) ~ (d - d_ref)/d, dimensionless; the gains are
        # pid_z_raw's x ~1.5 m (kp 0.035 thr/m -> 0.05 thr per unit). D comes
        # from the expansion rate d ln(size)/dt (= -vz/d), least squares over
        # size_rate_window_s. 2026-10-13 climbs vs OptiTrack: size measures
        # distance to ~5 % per frame, 2.8 cm after 0.3 s, outliers 21-28 cm
        # (gated by size_jump).
        self.height_source = rospy.get_param('~height_source', HEIGHT_OPTITRACK)
        # Damping (D) source for the size hold:
        #   imu     vertical speed from the IMU accelerometer, leaky-integrated
        #           (m/s, no lag); D gain pid_z_size/kd_vz [throttle per m/s]
        #   vision  expansion rate d ln(size)/dt; D gain pid_z_size/kd
        # 2026-10-13-11-41-47 vs OptiTrack: vision rate (0.5 s) 0.17 m/s error
        # (more than the motion itself: 2.6 cm height jitter), IMU (tau 0.7 s)
        # 0.07 m/s with no lag.
        #   fused   IMU speed pulled toward the size-growth speed (rate x
        #           size_distance_nominal) with size_fused_tau: IMU for fast
        #           motion (no lag), size for slow motion and the IMU drift.
        #           12:26 replay: 0.05-0.06 m/s error, corr 0.97, no lag --
        #           vision alone 0.25 m/s (1.6 s oscillation), IMU alone
        #           blind to slow motion (11:56 +-17 cm wander).
        self.size_damping = rospy.get_param('~size_damping', 'imu')
        if self.size_damping not in ('imu', 'vision', 'fused'):
            raise rospy.ROSInitException(
                "ibvs_controller: size_damping must be 'imu', 'vision' or 'fused'")
        kd_size = (rospy.get_param('~pid_z_size/kd_vz', 0.04)
                   if self.size_damping in ('imu', 'fused') else
                   rospy.get_param('~pid_z_size/kd', 0.06))
        self.size_fused_tau = rospy.get_param('~size_fused_tau', 1.5)
        # [m] turns the size growth rate (1/s) into m/s for the fused speed;
        # only the SLOW part depends on it (lab: ~1.6 m below the branch)
        self.size_distance_nominal = rospy.get_param('~size_distance_nominal', 1.6)
        self.size_v_vis = 0.0     # size-growth speed [m/s], control thread
        self.size_v_valid = False  # size_v_vis usable (fresh size, >= 4 samples)
        # fused: the accelerometer BIAS is estimated through the size growth
        # too (2-state complementary filter, critically damped: k2 = k1^2/4
        # with k1 = 1/size_fused_tau). A bias learned only from the IMU mean
        # was 0.3+ m/s^2 off right after spin-up (12:34 E1: fused speed -0.55
        # m/s at a true -0.09 -> pushed the vehicle up into the fence).
        self.size_bias_k2 = rospy.get_param(
            '~size_fused_bias_gain', 0.25 / self.size_fused_tau ** 2)
        # FAST bias learning while the pilot flies (WAIT_ARM): the bias jumps
        # when the motors spin up (12:34: ~-0.1 m/s^2 in flight), and nothing
        # depends on the estimate yet. Engaged: slow, for a smooth hold.
        # 12:34 replay: at E1 (3.5 s after takeoff) -0.10 vs true -0.09 m/s
        # (slow only: -0.49), E3 hold unchanged (0.033 m/s).
        self.size_bias_k2_fast = rospy.get_param('~size_fused_bias_gain_fast', 1.0)
        # SIZE GAPS (no detection, or size distrusted): keep integrating the
        # IMU with the bias the size had just taught it and leak only slowly
        # (size_gap_tau), so the damping still holds the vertical speed. A
        # 1.5 s leak forgot a steady sink: 15:20 E2 sank 0.5 m in 2.6 s after
        # the detections stopped (vz -0.08 -> -0.24, damping ~0). After
        # size_gap_max_s without size the bias is no longer trusted.
        self.size_gap_tau = rospy.get_param('~size_gap_tau', 20.0)
        self.size_gap_max_s = rospy.get_param('~size_gap_max_s', 10.0)
        self.size_vis_last = None     # IMU stamp of the last size correction
        # ...and HOLD the height inertially through the gap: integrate that
        # speed from the moment the size went away and push back with
        # size_gap_kp [throttle per m] (= pid_z_raw kp). 15:20 replay: the
        # integrated drop after 3 s was 0.41 m vs a true 0.46 m.
        self.size_gap_kp = rospy.get_param('~size_gap_kp', 0.035)
        # HARD LIMITS on what a wrong speed estimate can do (16:06: a drifted
        # IMU speed of -0.6 m/s at engagement commanded full climb): the
        # damping sees at most +-size_damp_max_vz, the gap hold at most
        # +-size_gap_max_h. And a level jump above size_jump_max is not a
        # branch piece but a wrong detection: not shifted, rejected.
        self.size_damp_max_vz = rospy.get_param('~size_damp_max_vz', 0.4)
        self.size_gap_max_h = rospy.get_param('~size_gap_max_h', 0.5)
        self.size_jump_max = rospy.get_param('~size_jump_max', 1.5)
        # TIME-TO-CONTACT CLIMB (height_source 'size', approach_enabled): no
        # metres -- the size setpoint grows so that the time-to-contact
        # (size / size growth) counts down from climb_tau0_s at 1 s per s:
        # ln size_ref = ln size_0 - ln(1 - t/tau0), i.e. a CONSTANT approach
        # speed (distance / tau0) and contact after tau0 s. Smooth start over
        # climb_blend_s. Detection lost with less than climb_blind_tau_s to
        # go -> STRIKE: blind, the climb throttle held and the speed kept on
        # the IMU. No contact by tau0 + climb_timeout_extra_s -> FAILED: the
        # size setpoint goes back to the climb start at climb_back_rate.
        self.climb_tau0 = rospy.get_param('~climb_tau0_s', 8.0)
        self.climb_blend_s = rospy.get_param('~climb_blend_s', 1.0)
        self.climb_blind_tau_s = rospy.get_param('~climb_blind_tau_s', 3.0)
        self.climb_timeout_extra_s = rospy.get_param('~climb_timeout_extra_s', 2.0)
        # "branch lost" while CLIMBING = no ACCEPTED size for this long,
        # measured on the ARRIVAL clock (detector latency is not a loss). Was
        # a fixed 0.2 s on the frame stamp: fine at 28 Hz, but at the e-con /
        # YOLO26 ~10 Hz (+0.07 s latency) one late frame crossed it, 5 % of
        # the climb -- 2026-12-08-13-22-38: both climbs went blind at the
        # first allowed moment, branch fully visible (13.5 / 18 px).
        self.climb_lost_s = rospy.get_param('~climb_lost_s', 0.4)
        self.climb_back_rate = rospy.get_param('~climb_back_rate', 0.1)
        # contact is only believed once the branch is close: STRIKE, or the
        # size >= this x the climb start (distance halved); before that the
        # contact zero keeps learning (17:25: leaving ground effect read as
        # 0.7 N pressing -> false contact at 0.49 m, size 1.13x)
        self.climb_contact_size_ratio = rospy.get_param('~climb_contact_size_ratio', 2.0)
        self.climb_t = 0.0            # countdown time (advances only while CLIMBING)
        self.climb_y0 = None          # ln size at the climb start
        self.size_climb_thr = None    # smoothed throttle while CLIMBING (STRIKE base)
        self.size_strike_dv = 0.0     # IMU speed change since STRIKE began [m/s]
        self.size_strike_limit = None # blind STRIKE time limit [s]
        self.size_blind_since = None  # blind climb (STRIKE / short gap) began
        self.size_fail_clip = False   # FAILED: start the way back at the measured size
        self.imu_az_corr = 0.0        # last bias-corrected vertical acceleration
        self.size_gap_h = 0.0         # integrated height change in the gap [m]
        self.size_gap_t0 = None       # gap start (control time)
        self.size_had_ref = False     # a reference existed this engagement
        # E: the reference is only captured while the vehicle is about still
        # (|vertical speed| below this); until then hover + trim + damping
        # only. 14:33 E2/E3: engaged climbing 0.25 m/s -> fence.
        self.size_engage_max_vz = rospy.get_param('~size_engage_max_vz', 0.15)
        # F: size must agree with the IMU. The size-growth speed vs the fused
        # speed differing by more than size_consistency_mps for
        # size_consistency_s = not this branch (14:33 E2: 35 -> 55 px in 1.3 s
        # = 0.5 m/s approach while the IMU said ~0.1) -> size ignored (damping
        # only) until it agrees again, then the reference is re-captured.
        self.size_consistency_mps = rospy.get_param('~size_consistency_mps', 0.3)
        self.size_consistency_s = rospy.get_param('~size_consistency_s', 0.4)
        self.size_inconsistent = False
        self.size_incons_time = 0.0
        self.size_cons_time = 0.0
        # F: after a detection gap, a size more than size_ratio_max times off
        # the recent typical size (EMA over size_typical_tau_s, kept for
        # size_typical_keep_s) is refused -- another object, not the branch.
        self.size_ratio_max = rospy.get_param('~size_ratio_max', 2.0)
        self.size_typical_tau_s = rospy.get_param('~size_typical_tau_s', 3.0)
        self.size_typical_keep_s = rospy.get_param('~size_typical_keep_s', 10.0)
        self.y_typical = None
        self.y_typical_t = None
        # C: a LEVEL JUMP of the size between consecutive detections (no
        # detection gap: the gate rejected everything for size_timeout_s and
        # then re-seeded) is the detector measuring another piece of the
        # branch, not motion -- the reference is shifted by the same jump
        # (11:59: +20 % at one height -> descended into the fence)
        self.size_last_sample_t = None
        self.size_ref_shifts = collections.deque()   # detection -> control
        # G: the size integral learns during ALIGN too, at this fraction of
        # its rate (slow trim errors: battery, ground effect while hovering);
        # full rate once ALIGNED on the final reference
        self.size_align_ki_ratio = rospy.get_param('~size_align_ki_ratio', 0.5)
        self.pid_z_size = Pid(rospy.get_param('~pid_z_size/kp', 0.05),
                              rospy.get_param('~pid_z_size/ki', 0.015),
                              kd_size,
                              -self.raw_thrust_margin, self.raw_thrust_margin,
                              rospy.get_param('~pid_z_size/i_max', 0.035))
        # IMU vertical speed: v += (a_z_world - bias) dt - v dt / imu_vz_tau,
        # bias = slow mean of a_z_world (a held height averages to 0)
        self.imu_vz_tau = rospy.get_param('~imu_vz_tau', 0.7)
        self.imu_bias_tau = rospy.get_param('~imu_bias_tau', 5.0)
        self.imu_vz = 0.0
        self.imu_az_bias = None
        self.imu_last_stamp = None
        self.size_ref_final = False   # True once re-captured at ALIGNED
        self.size_rate_window_s = rospy.get_param('~size_rate_window_s', 0.5)
        self.size_jump = rospy.get_param('~size_jump', 0.15)       # max |d ln| accepted
        self.size_timeout_s = rospy.get_param('~size_timeout_s', 0.5)
        self.size_filter_alpha = rospy.get_param('~size_filter_alpha', 0.4)
        # median of the last size_median samples BEFORE the gate: removes
        # single-frame spikes of any size for (n-1)/2 frames of delay (~40 ms
        # at 3). 2026-10-13 11:56/11:59: 100-110 spikes > 5 % per flight, only
        # 2-4 > 15 % (caught by size_jump); frame-to-frame noise 0.016 -> 0.010
        self.size_median = int(rospy.get_param('~size_median', 1))
        if self.size_median < 1 or self.size_median % 2 == 0:
            raise rospy.ROSInitException(
                "ibvs_controller: size_median must be odd and >= 1 (1 = off)")
        self.y_window = collections.deque(maxlen=self.size_median)
        # Off-centre correction. The branch is a long cylinder about parallel
        # to the image: ALONG it the image width is constant, but seen at an
        # angle theta ACROSS it, it looks WIDER: width = f*D / (d * cos theta).
        # Corrected size = width * cos(theta), theta from the pixel offset on
        # the image axis across the branch (size_slant_axis) and camera/fx.
        # 'u': branch runs up-down in the image (heading aligned to the
        # branch, as in the lab); 'v': the other way; 'none': off.
        self.size_fx = rospy.get_param('~camera/fx', 0.0)
        self.size_slant_axis = rospy.get_param('~size_slant_axis', 'none')
        if self.size_slant_axis not in ('u', 'v', 'none'):
            raise rospy.ROSInitException(
                "ibvs_controller: size_slant_axis must be 'u', 'v' or 'none'")
        # LAB ONLY: with use_optitrack, OptiTrack is ground truth and a fence:
        # if the size hold drifts more than this from the engagement height,
        # hold on OptiTrack (back to the engagement height) for the rest of
        # the engagement. 0 = no fence. Never used for control otherwise.
        self.size_fence_m = rospy.get_param('~size_fence_m', 0.3)
        self.y_hist = collections.deque(maxlen=200)   # (t, ln size) accepted
        self.y_filt = None          # filtered ln(size), detection thread
        self.y_last_accept = None
        self.y_last_accept_rx = None  # ARRIVAL time of that size (climb_lost_s)
        self.y_rejected = 0
        self.y_ref = None           # ln(size) held this engagement
        self.size_engage_z = None   # OptiTrack height at engagement (fence)
        self.size_fence_tripped = False

        # APPROACH TEST (raw mode): simulates the perching approach. Once the
        # vehicle has been ALIGNED without a break for approach_dwell_s at
        # hover_height, the height setpoint climbs at approach_speed -- but
        # only while ALIGNED (it holds as soon as alignment or the target is
        # lost, and resumes when ALIGNED again) until STRIKE or contact; never
        # above max_height. The pilot ends it by leaving GUIDED_NOGPS; the
        # next engagement starts over. Status: ibvs/approach (APP_* above).
        self.approach_enabled = rospy.get_param('~approach_enabled', False)
        self.approach_dwell_s = rospy.get_param('~approach_dwell_s', 5.0)
        self.approach_speed = rospy.get_param('~approach_speed', 0.05)
        # absolute SAFETY limit for the whole approach: neither CLIMBING nor
        # STRIKE ever sets the height above it (lab: OptiTrack range, branch)
        self.max_height = rospy.get_param('~max_height', 2.3)
        if self.approach_enabled and not self.raw_mode:
            rospy.logwarn("ibvs_controller: approach_enabled is ignored -- the "
                          "approach test only exists in thrust_mode 'raw'")
            self.approach_enabled = False
        if self.approach_enabled:
            if self.max_height <= self.hover_height:
                raise rospy.ROSInitException(
                    "ibvs_controller: max_height (%.2f m) must be above "
                    "hover_height (%.2f m)" % (self.max_height, self.hover_height))
            if self.approach_speed <= 0.0 or self.approach_dwell_s < 0.0:
                raise rospy.ROSInitException(
                    "ibvs_controller: approach_speed must be > 0 and "
                    "approach_dwell_s >= 0")
        # --- STRIKE: the committed final climb ---------------------------
        self.strike_trigger = rospy.get_param('~strike_trigger', STRIKE_TTC)
        if self.strike_trigger is False:     # YAML 1.1 reads a bare `off` as false
            self.strike_trigger = STRIKE_OFF
        self.strike_distance = rospy.get_param('~strike_distance', 0.30)
        self.strike_height = rospy.get_param('~strike_height', 1.9)
        self.strike_align_px = rospy.get_param('~strike_align_px', 50.0)
        self.strike_confirm_s = rospy.get_param('~strike_confirm_s', 0.2)
        self.strike_speed = rospy.get_param('~strike_speed', 0.15)
        self.strike_timeout_s = rospy.get_param('~strike_timeout_s', 4.0)
        # time-to-contact from the target's apparent size (point.z, px)
        self.ttc_window_s = rospy.get_param('~ttc_window_s', 1.0)
        self.ttc_min_samples = rospy.get_param('~ttc_min_samples', 10)
        # --- contact (IMU + thrust), PUSH, PERCHED -------------------------
        # contact force [N] = mass * (g * applied_throttle / hover_throttle
        #                             - measured upward specific force)
        # i.e. what the thrust should accelerate us by, minus what the IMU
        # feels: a branch pressing down shows up as a positive force. Free
        # flight stayed within +-0.6 N (std 0.1 N) in 2026-10-08 bags.
        self.vehicle_mass = rospy.get_param('~vehicle_mass', 1.0)
        # two contact signals: a sustained push (filtered force over
        # contact_force_n for contact_dwell_s) and an IMPACT (one raw IMU
        # sample over impact_force_n). Free flight: filtered (0.2 s) never
        # above 0.38 N, raw never above 0.6 N.
        self.contact_force_n = rospy.get_param('~contact_force_n', 0.6)
        self.contact_dwell_s = rospy.get_param('~contact_dwell_s', 0.2)
        self.contact_filter_s = rospy.get_param('~contact_filter_s', 0.2)
        self.impact_force_n = rospy.get_param('~impact_force_n', 2.0)
        self.contact_baseline_s = rospy.get_param('~contact_baseline_s', 3.0)
        self.motor_lag_s = rospy.get_param('~motor_lag_s', 0.1)
        # GRIPPER ACTIVATION: PUSH ramps the contact force up to
        # activation_margin x gripper_activation_force_n (the margin covers
        # the thrust model: +0.03 throttle gave 1.8 of the expected 2.0 N on
        # 2026-10-12) and PERCHED once the measured force has stayed at or
        # above the activation force for activation_hold_s. Force <-> throttle:
        # F = m g (u / u_hover - 1), the same model as the contact estimate.
        self.activation_force_n = rospy.get_param('~gripper_activation_force_n', 2.5)
        self.activation_margin = rospy.get_param('~activation_margin', 1.2)
        self.activation_hold_s = rospy.get_param('~activation_hold_s', 0.5)
        self.push_ramp_s = rospy.get_param('~push_ramp_s', 0.3)
        self.push_timeout_s = rospy.get_param('~push_timeout_s', 3.0)
        # lab safety net: OptiTrack height this far above the contact height,
        # or rising faster than this, while pushing = slid off / branch gave
        # way (the force check sees it too, ~0.1 s later)
        self.push_slip_m = rospy.get_param('~push_slip_m', 0.05)
        self.push_slip_vz = rospy.get_param('~push_slip_vz', 0.25)
        # true: contact detected (IMU + thrust) = perched -- push for
        # push_ramp_s + activation_hold_s, then PERCHED; only rising above the
        # contact point (or the force limit) aborts. false: the force estimate
        # must confirm >= gripper_activation_force_n (and a lost force fails).
        self.perch_on_contact = rospy.get_param('~perch_on_contact', True)
        self.perched_thrust_margin = rospy.get_param('~perched_thrust_margin', 0.01)
        # STRUCTURAL LIMIT: no contact force above this, ever. Half of it is
        # the most the push may command and the most the impact may reach
        # (strike_speed into the stiffest contact expected, peak = v sqrt(k m)),
        # leaving the other half for model error. Measured > limit -> abort.
        self.max_contact_force_n = rospy.get_param('~max_contact_force_n', FORCE_LIMIT_N)
        self.contact_stiffness = rospy.get_param('~contact_stiffness_n_per_m', 2000.0)
        # GRIPPER SNAP MONITOR -- OBSERVE ONLY, changes nothing in the flight.
        # 2026-10-12-17-44-31: 0.9 s into the push the roll rate jumped to
        # 364 deg/s and the vehicle sat ~4 deg off its commanded attitude for
        # ~0.5 s -- probably the gripper closing. The impact itself also
        # spikes (190-230 deg/s) but within the first ~0.1 s of PUSH, hence
        # snap_ignore_s. Published on ibvs/gripper, logged once per push.
        self.snap_gyro_dps = rospy.get_param('~snap_gyro_dps', 150.0)
        self.snap_ignore_s = rospy.get_param('~snap_ignore_s', 0.2)
        self.gyro_peak = 0.0      # max roll/pitch rate since the last tick [deg/s]
        self.snap_at = None       # time of the snap candidate in this push
        self.snap_att_err = 0.0   # max attitude error in the 0.5 s after it
        self.snap_logged = False
        self.push_force_target = self.activation_margin * self.activation_force_n
        if self.approach_enabled:
            if self.strike_trigger not in (STRIKE_TTC, STRIKE_HEIGHT, STRIKE_OFF):
                raise rospy.ROSInitException(
                    "ibvs_controller: strike_trigger must be ttc, height or off")
            if (self.strike_trigger == STRIKE_HEIGHT and
                    not self.hover_height < self.strike_height < self.max_height):
                raise rospy.ROSInitException(
                    "ibvs_controller: strike_height must be between hover_height "
                    "and max_height")
            if not 0.0 < self.strike_speed <= 1.0:
                raise rospy.ROSInitException(
                    "ibvs_controller: strike_speed must be in (0, 1] m/s")
            if not 0.0 < self.max_contact_force_n <= FORCE_LIMIT_N:
                raise rospy.ROSInitException(
                    "ibvs_controller: max_contact_force_n must be in (0, %.0f] N "
                    "(airframe limit)" % FORCE_LIMIT_N)
            half = 0.5 * self.max_contact_force_n
            if not (self.activation_force_n > 0.0 and self.activation_margin >= 1.0
                    and self.push_force_target <= half):
                raise rospy.ROSInitException(
                    "ibvs_controller: need gripper_activation_force_n > 0, "
                    "activation_margin >= 1 and their product (%.1f N) <= half "
                    "of max_contact_force_n (%.1f N)" % (self.push_force_target, half))
            impact = self.strike_speed * math.sqrt(self.contact_stiffness *
                                                   self.vehicle_mass)
            if impact > half:
                raise rospy.ROSInitException(
                    "ibvs_controller: strike_speed %.2f m/s into a %.0f N/m "
                    "contact peaks at ~%.1f N > half of max_contact_force_n "
                    "(%.1f N) -- strike slower" % (self.strike_speed,
                                                   self.contact_stiffness,
                                                   impact, half))
            push_throttle = self.raw_hover_throttle * (
                1.0 + self.push_force_target / (self.vehicle_mass * GRAVITY))
            if push_throttle > 0.9:
                raise rospy.ROSInitException(
                    "ibvs_controller: pushing %.1f N needs throttle %.2f -- the "
                    "vehicle cannot do that with margin" % (self.push_force_target,
                                                            push_throttle))
            if not (self.push_ramp_s >= 0.0 and self.activation_hold_s > 0.0 and
                    self.push_timeout_s > self.push_ramp_s + self.activation_hold_s):
                raise rospy.ROSInitException(
                    "ibvs_controller: need push_timeout_s > push_ramp_s + "
                    "activation_hold_s")
            if not 0.0 <= self.perched_thrust_margin <= 0.03:
                raise rospy.ROSInitException(
                    "ibvs_controller: perched_thrust_margin must be in [0, 0.03]")
            rospy.loginfo("ibvs_controller: gripper activation %.1f N -> push "
                          "%.1f N (throttle ~%.3f), impact at %.2f m/s <= ~%.1f N, "
                          "structural limit %.0f N", self.activation_force_n,
                          self.push_force_target, push_throttle, self.strike_speed,
                          impact, self.max_contact_force_n)
        self.approach = APP_IDLE if self.approach_enabled else APP_OFF
        self.approach_aligned_since = None
        self.climb_steady_since = None   # climbing at approach_speed since
        self.strike_ok_since = None
        self.strike_started = None
        self.strike_start_height = None
        self.fail_height = None
        self.push_started = None
        self.push_contact_z = None       # OptiTrack height when PUSH began
        self.push_expected = 0.0         # model force, filtered like the estimate
        self.activation_since = None     # force >= activation since
        self.push_peak = 0.0             # highest filtered force this push
        self.contact_overload = None     # force above max_contact_force_n [N]
        self.size_hist = collections.deque(maxlen=200)   # (t, size px)
        # commanded X-Y tilt while servoing (control thread only): its mean
        # over the last trim_window_s before STRIKE is the trim held blind
        self.tilt_hist = collections.deque(maxlen=200)   # (t, roll, pitch)
        self.trim_window_s = rospy.get_param('~trim_window_s', 1.0)
        self.strike_trim = (0.0, 0.0)
        # STRIKE keeps correcting X-Y as long as the target is still detected
        # (detection younger than strike_det_timeout_s); only when it is gone
        # does it fall back to holding the trim. 2026-10-11-17-58-16.bag: the
        # target was still seen for 1.3 of the 1.9 s blind phase, and the
        # vehicle drifted ~9 cm holding the trim alone.
        self.strike_xy_correct = rospy.get_param('~strike_xy_correct', True)
        self.strike_det_timeout_s = rospy.get_param('~strike_det_timeout_s', 0.2)
        self.contact_hist = collections.deque(maxlen=200)  # (t, force N)
        self.contact_f_filt = None
        self.contact_baseline = None
        self.contact_since = None
        self.contact_force = 0.0
        self.contact_reason = ''
        self.impact_peak = float('-inf')   # max raw force since the last tick
        self.thrust_applied = self.raw_hover_throttle  # commanded, motor-lagged
        # descend/climb only while laterally centered on the tag, in PIXELS:
        # moving vertically off-center shrinks the camera FOV faster than the
        # X-Y loop converges and the tag falls out of frame (flight-tested).
        # Keep this LARGER than align_tolerance_px, otherwise the vehicle can
        # report ALIGNED and still refuse to descend.
        self.descend_xy_gate_px = rospy.get_param('~descend_xy_gate_px', 60.0)

        # X-Y axis. The outer (image -> desired tilt) loop is always ours;
        # ~command_mode decides who closes the ATTITUDE loop. See CMD_* above.
        self.command_mode = rospy.get_param('~command_mode', CMD_ATTITUDE)
        if self.command_mode not in (CMD_ATTITUDE, CMD_RATE):
            rospy.logwarn("ibvs_controller: unknown command_mode '%s', "
                          "falling back to '%s'", self.command_mode, CMD_ATTITUDE)
            self.command_mode = CMD_ATTITUDE
        # max_tilt bounds the OUTER loop's output, and is the single most
        # important safety limit here: the vehicle can never be commanded to
        # a steeper attitude than this, however large the pixel error.
        self.max_tilt = rospy.get_param('~max_tilt', 0.15)
        # RATE mode only -- inner loop gain and its rate clamp. Unused in
        # attitude mode, where ArduPilot's ATC_* gains do this job. Keep
        # max_body_rate >= kp_att * max_tilt or that inner loop saturates
        # before it can track a full-scale tilt command.
        self.kp_att = rospy.get_param('~kp_att', 1.5)
        self.max_body_rate = rospy.get_param('~max_body_rate', 0.35)

        # Camera RESOLUTION -- the only camera knowledge the controller needs.
        # The vision module publishes the detection's PIXEL POSITION and
        # applies no geometry; the controller normalizes it to a fraction of
        # the half-frame, so the error is +-1.0 at the frame edges on BOTH
        # axes. No focal length, no principal point, NO CALIBRATION: gains
        # and tolerances stay valid if the camera resolution changes.
        #
        # This replaces the earlier fx/fy + depth_guess reconstruction, which
        # made the error a physical distance but needed a calibrated focal
        # length. With fx=fy on a 16:9 frame the x axis could reach 640 px
        # while y stopped at 360 px, so only x hit the rate clamp (bench
        # tested: pitch pegged at 0.35 while roll topped out at 0.29).
        # Normalizing per axis puts both edges at 1.0 and removes that
        # asymmetry.
        self.image_width = rospy.get_param('~image_width', 1280)
        self.image_height = rospy.get_param('~image_height', 720)

        # Altitude source switch (startup/optitrack vs startup/real_world).
        # last_odom (ONLY used for altitude -- see the note where it's
        # declared) normally comes from mavros/local_position/odom, which
        # needs an EKF POSITION fix and never publishes with no GPS / no
        # mocap fed into the FCU. When OptiTrack is running, subscribe
        # DIRECTLY to vrpn_client/estimated_odometry instead (published by
        # uav_ros_general's optitrack.launch / ros_vrpn_client, no relay
        # node in between) -- a straight either/or, not a fallback: if this
        # is true but OptiTrack has not connected yet, altitude simply
        # stays unknown, same as the no-fix case today.
        self.use_optitrack = rospy.get_param('~use_optitrack', False)

        # Forward the OptiTrack HEIGHT to the FCU as a vision pose
        # (mavros/vision_pose/pose -> VISION_POSITION_ESTIMATE), so ArduPilot's
        # own climb-rate loop -- the one the thrust field commands -- runs on
        # a correct height instead of its EKF's. Indoors that EKF followed a
        # junk GPS fix (alt jumping 136-160 m) and flew the vehicle UP at
        # 0.2 m/s while we commanded max descent (2026-09-25-12-30-26.bag).
        # HEIGHT ONLY: x/y are sent as 0 and the orientation is the FCU's own
        # AHRS attitude, so nothing but z carries OptiTrack information.
        # Needs use_optitrack, and on the FCU: VISO_TYPE 1, EK3_SRC1_POSZ 6,
        # EK3_SRC1_POSXY 0, EK3_SRC1_VELXY 0, EK3_SRC1_VELZ 0, EK3_SRC1_YAW 1.
        self.send_vision_height = rospy.get_param('~send_vision_height', False)
        vision_rate = rospy.get_param('~vision_height_rate', 30.0)
        self.vision_period = 1.0 / vision_rate
        self.last_vision_sent = None

        # Raw thrust is only safe where every thrust value comes from the
        # OptiTrack height PID: anything else (land/perch constants, the
        # 0.5 "hover" of the climb-rate convention) is far above hover
        # throttle and climbs away (README: ~5.4 m/s, flight-tested).
        if self.height_source not in (HEIGHT_OPTITRACK, HEIGHT_SIZE):
            raise rospy.ROSInitException(
                "ibvs_controller: height_source must be 'optitrack' or 'size'")
        size_height = self.raw_mode and self.height_source == HEIGHT_SIZE
        if self.raw_mode and not (self.mission_mode == MODE_HOVER and
                                  (self.use_optitrack or size_height)):
            raise rospy.ROSInitException(
                "ibvs_controller: thrust_mode 'raw' needs mission_mode 'hover' "
                "AND a height source: use_optitrack or height_source 'size' "
                "(got mission_mode '%s', use_optitrack %s, height_source '%s')"
                % (self.mission_mode, self.use_optitrack, self.height_source))
        if size_height and self.approach_enabled and not (
                self.climb_tau0 > self.climb_blend_s + 1.0 and
                0.0 < self.climb_blind_tau_s < self.climb_tau0 and
                self.climb_contact_size_ratio > 1.0):
            raise rospy.ROSInitException(
                "ibvs_controller: need climb_tau0_s > climb_blend_s + 1 and "
                "0 < climb_blind_tau_s < climb_tau0_s and "
                "climb_contact_size_ratio > 1")
        if size_height:
            rospy.loginfo("ibvs_controller: HEIGHT FROM SIZE -- holds the distance "
                          "to the branch from the detector's size%s",
                          (" (OptiTrack = ground truth + %.2f m fence, max_height "
                           "ceiling, push slip check)" % self.size_fence_m)
                          if self.use_optitrack and self.size_fence_m > 0.0 else
                          " (no OptiTrack in the loop: no fence, no ceiling, no "
                          "push slip check)")
        # Thrust that means "no vertical correction" in the active mode.
        self.neutral_thrust = (self.raw_hover_throttle if self.raw_mode
                               else self.hover_thrust)
        # FCU GUID_OPTIONS as last read back (None = not known yet). In raw
        # mode engagement is REFUSED until it reads 8 -- see
        # check_fcu_params / update_state_machine.
        self.fcu_guid_options = None
        self.fcu_hover_throttle = None

        # Desired lateral offset as a frame-fraction; 0.0 = dead centre.
        # The centre is subtracted by the normalization, so 0 IS the centre
        # here (unlike the pixel-aim-point scheme this replaces).
        self.target_x = rospy.get_param('~target_x', 0.0)
        self.target_y = rospy.get_param('~target_y', 0.0)

        # The same aim point expressed in PIXELS, as an offset from the frame
        # centre. lateral_error_px works directly in pixels (see there), so it
        # needs the setpoint in pixels too. Inverting the t_x/t_y mapping of
        # target_callback: t = sign * offset_px / half_w for x, and
        # t = -sign * offset_px / half_w for y; the signs are +-1 so dividing
        # by one is the same as multiplying. Constant, so computed once.
        _half_w = self.image_width / 2.0
        self.aim_px_x = self.target_x * _half_w * self.image_x_sign
        self.aim_px_y = -self.target_y * _half_w * self.image_y_sign

        # PID gains for the OUTER loop. NOTE the units: kp is rad of TILT per
        # unit of frame-fraction error, so kp IS the tilt commanded at the
        # frame edge (set kp == max_tilt and the frame edge maps to the tilt
        # limit exactly). This is a tilt, NOT a body rate -- the inner
        # attitude loop turns it into one.
        kp_xy = rospy.get_param('~pid_xy/kp', 0.15)
        ki_xy = rospy.get_param('~pid_xy/ki', 0.0)
        kd_xy = rospy.get_param('~pid_xy/kd', 0.0)
        i_max_xy = rospy.get_param('~pid_xy/i_max', 0.05)
        self.xy_trim_keep = rospy.get_param('~pid_xy/keep_trim', False)
        # The D term differentiates the detection, so it amplifies pixel
        # jitter. This EMA smooths it (1.0 = no filtering).
        self.d_filter = rospy.get_param('~pid_xy/d_filter', 0.3)
        # Longest detection gap still worth differentiating [s]. Beyond this
        # the derivative is zeroed rather than computed across the gap: a
        # slow or stuttering detector otherwise makes the D term, not the
        # position error, the thing steering the aircraft.
        self.d_max_dt = rospy.get_param('~pid_xy/d_max_dt', 0.15)

        # Clamped to max_TILT: these PIDs output a desired attitude now, not
        # a rate. pid_x drives ROLL and pid_y drives PITCH (see the axis
        # pairing note in the module docstring).
        self.pid_x = Pid(kp_xy, ki_xy, kd_xy,
                         -self.max_tilt, self.max_tilt, i_max_xy)
        self.pid_y = Pid(kp_xy, ki_xy, kd_xy,
                         -self.max_tilt, self.max_tilt, i_max_xy)

        # State machine timing / thresholds
        self.climb_settle_time = rospy.get_param('~climb_settle_time', 3.0)
        # Alignment is judged in real PIXELS, not frame-fractions: each axis'
        # fraction is scaled back out by its own half-dimension so the test is
        # a true (possibly non-square) pixel distance, e.g. "within 40 px of
        # centre" regardless of image_width/image_height.
        self.align_tolerance_px = rospy.get_param('~align_tolerance_px', 40.0)
        self.align_dwell_time = rospy.get_param('~align_dwell_time', 2.0)
        self.align_hysteresis = rospy.get_param('~align_hysteresis', 1.5)
        # BRANCH: only the error ACROSS the branch counts for ALIGN/ALIGNED
        # ('u' or 'v' = image axis across it; 'none' = distance from the aim
        # point, as before). Along the branch any point can be gripped: only
        # align_along_tolerance_px (x align_hysteresis to leave) keeps the
        # point in the picture. 16:59: 14 px across, 106 px along (8 cm along
        # the branch, more pixels the closer) paused the climb for 4.8 s.
        self.align_across_axis = rospy.get_param('~align_across_axis', 'none')
        self.align_along_tolerance_px = rospy.get_param('~align_along_tolerance_px', 170.0)
        if self.align_across_axis not in ('none', 'u', 'v'):
            raise rospy.ROSInitException(
                "ibvs_controller: align_across_axis must be 'none', 'u' or 'v', "
                "got %r" % self.align_across_axis)
        self.tag_timeout = rospy.get_param('~tag_timeout', 1.0)
        # IMAGE SETPOINT RAMP: on entering ALIGN the setpoint starts where the
        # target IS and slides to the aim point at this many px/s, so a large
        # start error is crossed at a bounded speed instead of at full tilt
        # (2026-10-12-17-44-31: 395-454 px starts -> 0.4-0.5 m/s, overshoot,
        # aborted; the 50 px start aligned in 2.2 s). 0 = off (step setpoint).
        self.align_ref_rate = rospy.get_param('~align_ref_rate_px_s', 0.0)
        self.ref_x = None     # shaped setpoint, same frame-fraction as t_x
        self.ref_y = None

        # Servoing gate: takeoff only climbs and hovers; flying to the tag
        # starts when the ibvs/start service is called (or ~auto_start: true).
        self.servo_active = rospy.get_param('~auto_start', False)
        # Takeoff gate: being armed in GUIDED_NOGPS alone does NOT climb;
        # the climb happens only after the ibvs/takeoff service is called.
        self.takeoff_requested = False
        # Real-world engagement gate: the vehicle is flown MANUALLY (e.g.
        # STABILIZE) and the SAFETY PILOT decides when the controller takes
        # over, by flipping the RC mode switch to GUIDED_NOGPS. Once armed
        # and in GUIDED_NOGPS with servoing started, the controller goes
        # straight to ALIGN -- no takeoff/climb, it is already airborne.
        #
        # The controller NEVER changes the FCU mode by itself. It used to
        # seize GUIDED_NOGPS as soon as it saw a target point while armed,
        # which meant simply arming on the bench (with the tag in view)
        # threw the vehicle into GUIDED_NOGPS instantly. The mode is the
        # pilot's, and only the explicit ibvs/takeoff service may change it.
        #
        # Seeing a target point does still ENABLE SERVOING (engage_armed),
        # so no button press is needed -- but that only decides what the
        # controller does ONCE THE PILOT has selected GUIDED_NOGPS. Both
        # gates must hold to leave WAIT_ARM, and the mode gate is the
        # pilot's alone. ibvs/stop clears engage_armed so a tag in view
        # cannot re-enable servoing behind the pilot's back; ibvs/start
        # re-arms it.
        self.engage_on_target = rospy.get_param('~engage_on_target', False)
        self.engage_armed = self.engage_on_target


        self.state = WAIT_ARM
        self.state_entered_at = rospy.Time.now()
        self.aligned_since = None

        self.armed = False
        self.mode = ''
        # target reconstructed from the vision module's image point, in the
        # body FLU frame: t_x forward, t_y left. There is no depth axis --
        # the vertical (climb/descend) is open-rate, not target-relative.
        self.t_x = None
        self.t_y = None
        # Detection offset from the frame centre in RAW PIXELS, (dx, dy).
        # Kept separately from t_x/t_y on purpose: the pixel thresholds
        # (align_tolerance_px, descend_xy_gate_px) must not depend on how the
        # control law happens to normalize, so lateral_error_px reads this and
        # never reconstructs pixels from a frame-fraction. None until the first
        # detection.
        self.err_px = None
        # d(target)/dt, differentiated from consecutive detections (filtered).
        # Outer-loop damping only -- there is no body-velocity estimate in
        # this setup (no GPS / OptiTrack), and unlike the bare rate law this
        # replaces, the loop no longer DEPENDS on it to be stable.
        self.t_x_dot = 0.0
        self.t_y_dot = 0.0
        self.last_tag_time = None
        # Attitude source for the inner loop. mavros/imu/data is the FCU's
        # AHRS estimate and needs no position solution, so it is available
        # with no GPS and no OptiTrack -- which is exactly why odom cannot be
        # used for this (it requires an EKF POSITION fix and never publishes
        # here, UNLESS ~use_optitrack redirects it to vrpn_client/estimated_odometry --
        # see where that param is read). last_odom is still kept, but ONLY
        # for altitude, regardless of which topic feeds it.
        self.last_imu = None
        self.last_odom = None
        self.last_odom_time = None
        # Yaw commanded in attitude mode: latched from the IMU on entering
        # ALIGN so the vehicle holds the heading it engaged at. None means
        # "track the current yaw", i.e. never ask for a yaw change.
        self.yaw_setpoint = None

        self.setpoint_pub = rospy.Publisher(
            'mavros/setpoint_raw/attitude', AttitudeTarget, queue_size=1)
        self.vision_pose_pub = rospy.Publisher(
            'mavros/vision_pose/pose', PoseStamped, queue_size=1)
        self.state_pub = rospy.Publisher('ibvs/state', String, queue_size=1, latch=True)
        # approach-test status (APP_* above), latched like ibvs/state
        self.approach_pub = rospy.Publisher('ibvs/approach', String,
                                            queue_size=1, latch=True)
        # Pixel error the loop is actually working on: detection minus the aim
        # point, in raw pixels, published on every detection so it can be
        # plotted straight against ibvs/target_point and the commanded rates.
        self.error_pub = rospy.Publisher('ibvs/error', PointStamped, queue_size=1)

        # --- debug topics, published every control tick (see publish_debug) ---
        # Individual PID contributions, in RADIANS of desired tilt, one topic
        # per axis: PointStamped x = P term, y = I term, z = D term. There are
        # two independent PIDs and only three slots in a PointStamped, hence
        # two topics rather than one. Their sum is the desired tilt BEFORE the
        # max_tilt clamp, so sum vs max_tilt shows when the clamp is biting.
        self.pid_roll_pub = rospy.Publisher(
            'ibvs/pid_roll', PointStamped, queue_size=1)
        self.pid_pitch_pub = rospy.Publisher(
            'ibvs/pid_pitch', PointStamped, queue_size=1)
        # Attitude actually being commanded, in RADIANS:
        #   x = alpha = roll, y = beta = pitch, z = gamma = yaw
        # This is exactly what goes into the quaternion in attitude mode
        # (after the max_tilt clamp), so it can be plotted straight against
        # mavros/imu/data to see the tracking error.
        self.angles_pub = rospy.Publisher(
            'ibvs/control_angles', PointStamped, queue_size=1)
        # Z axis (thrust = climb-rate command), see publish_debug:
        #   ibvs/thrust  x = commanded, y = hover_thrust, z = x - y
        #   ibvs/pid_z   x/y/z = P/I/D of the height-hold PID
        #   ibvs/height  x = setpoint, y = measured, z = error [m]
        self.thrust_pub = rospy.Publisher(
            'ibvs/thrust', PointStamped, queue_size=1)
        self.pid_z_pub = rospy.Publisher(
            'ibvs/pid_z', PointStamped, queue_size=1)
        self.height_pub = rospy.Publisher(
            'ibvs/height', PointStamped, queue_size=1)

        # latch the initial state too -- transitions alone would leave the
        # topic silent until the first state change
        self.state_pub.publish(String(data=self.state))
        self.approach_pub.publish(String(data=self.approach))
        # approach debug: x = contact force estimate (filtered) [N], y = raw
        # impact peak since the last tick [N], z = applied (lagged) throttle
        self.contact_pub = rospy.Publisher(
            'ibvs/contact', PointStamped, queue_size=1)
        # ibvs/gripper (observe only): x = roll/pitch rate peak since the last
        # tick [deg/s], y = |IMU tilt - commanded tilt| [deg], z = 1 once a
        # snap candidate was seen in this PUSH/PERCHED
        self.gripper_pub = rospy.Publisher(
            'ibvs/gripper', PointStamped, queue_size=1)
        # ibvs/size_height (height_source 'size'): x = ln(size) held,
        # y = ln(size) measured (filtered), z = x - y ~ (d - d_ref)/d.
        # NaN while not engaged / no fresh size. Ground truth: ibvs/height y.
        self.size_height_pub = rospy.Publisher(
            'ibvs/size_height', PointStamped, queue_size=1)
        # x = target apparent size [px], y = time-to-contact [s] (NaN if the
        # target is not growing), z = distance estimate [m] (NaN unless
        # climbing steadily: approach_speed x time-to-contact)
        self.closeness_pub = rospy.Publisher(
            'ibvs/closeness', PointStamped, queue_size=1)

        rospy.Subscriber('mavros/state', State, self.mavros_state_callback, queue_size=1)
        rospy.Subscriber('ibvs/target_point', PointStamped, self.target_callback, queue_size=1)
        odom_topic = ('vrpn_client/estimated_odometry' if self.use_optitrack
                     else 'mavros/local_position/odom')
        rospy.Subscriber(odom_topic, Odometry,
                         self.odom_callback, queue_size=1)
        rospy.Subscriber('mavros/imu/data', Imu, self.imu_callback, queue_size=1)

        self.set_mode_srv = rospy.ServiceProxy('mavros/set_mode', SetMode)
        self.arming_srv = rospy.ServiceProxy('mavros/cmd/arming', CommandBool)

        rospy.Service('ibvs/takeoff', Trigger, self.handle_takeoff)
        rospy.Service('ibvs/start', Trigger, self.handle_start)
        rospy.Service('ibvs/stop', Trigger, self.handle_stop)

        self.param_get_srv = rospy.ServiceProxy('mavros/param/get', ParamGet)

        # control loop health: the loop must NEVER go silent. 2026-10-09-12-
        # 10-20.bag: an exception inside the control timer silently killed
        # its thread (rospy prints it to the terminal only), no setpoints
        # went out any more, and the vehicle drifted 1.1 m in GUIDED until
        # the pilot took over. Now every error is caught and logged to rosout
        # (so it is in the bag), and a SAFE setpoint is sent instead; the
        # watchdog covers a loop that HANGS instead of throwing.
        self.loop_errors = 0
        self.last_loop_time = rospy.Time.now()
        self.watchdog_timeout_s = rospy.get_param('~watchdog_timeout_s', 0.3)
        rospy.Timer(rospy.Duration(1.0 / self.control_rate), self.control_loop)
        rospy.Timer(rospy.Duration(2.0), self.check_fcu_params)
        rospy.Timer(rospy.Duration(0.1), self.watchdog)

    def fcu_param(self, name):
        """Read one FCU parameter from mavros' cache, or None if unavailable."""
        try:
            res = self.param_get_srv(param_id=name)
        except (rospy.ServiceException, rospy.ROSException):
            return None
        if not res.success:
            return None
        return res.value.integer if res.value.integer != 0 else res.value.real

    def check_fcu_params(self, _event):
        """Read back GUID_OPTIONS (and MOT_THST_HOVER in raw mode) and shout
        if they disagree with ~thrust_mode / ~raw_hover_throttle.

        GUID_OPTIONS decides what the thrust field MEANS, so a mismatch is
        the fly-away (climb-rate 0.5 read as raw throttle) or a sink (raw
        ~0.14 read as a descent request). The session sets it from the same
        THRUST_MODE setting; this catches it not having stuck.
        """
        guid = self.fcu_param('GUID_OPTIONS')
        if guid is not None:
            self.fcu_guid_options = int(guid)
        want = GUID_OPTIONS_FOR[self.thrust_mode]
        if self.fcu_guid_options is None:
            rospy.logwarn_throttle(
                10.0, "ibvs_controller: cannot read GUID_OPTIONS from the FCU "
                      "yet (want %d for thrust_mode '%s')%s", want,
                self.thrust_mode,
                " -- engagement BLOCKED until it reads back" if self.raw_mode else "")
        elif self.fcu_guid_options != want:
            rospy.logerr_throttle(
                5.0, "ibvs_controller: FCU GUID_OPTIONS is %d but thrust_mode "
                     "'%s' needs %d -- thrust would be misread by the FCU!%s",
                self.fcu_guid_options, self.thrust_mode, want,
                " Engagement BLOCKED." if self.raw_mode else "")

        if self.raw_mode:
            hover = self.fcu_param('MOT_THST_HOVER')
            if hover is not None and hover != self.fcu_hover_throttle:
                self.fcu_hover_throttle = hover
                rospy.loginfo("ibvs_controller: FCU MOT_THST_HOVER = %.3f "
                              "(raw_hover_throttle = %.3f)",
                              hover, self.raw_hover_throttle)
            if (self.fcu_hover_throttle is not None and
                    abs(self.fcu_hover_throttle - self.raw_hover_throttle) > 0.03):
                rospy.logwarn_throttle(
                    30.0, "ibvs_controller: raw_hover_throttle %.3f differs from "
                          "FCU MOT_THST_HOVER %.3f -- fine if raw_hover_throttle "
                          "was MEASURED (vfr_hud/throttle in a hover), since "
                          "MOT_THST_HOVER can be stale", self.raw_hover_throttle,
                    self.fcu_hover_throttle)

    def raw_thrust_ok(self):
        """Raw mode may engage only once the FCU is confirmed on GUID_OPTIONS 8."""
        return self.fcu_guid_options == GUID_OPTIONS_FOR[THRUST_RAW]

    def handle_takeoff(self, _req):
        """Full takeoff sequence: GUIDED_NOGPS -> arm -> CLIMB -> HOVER."""
        if self.raw_mode:
            # CLIMB sends the fixed climb_thrust, which as RAW throttle is a
            # hard climb. Raw mode is pilot-takeoff + engage_on_target only.
            return TriggerResponse(
                success=False,
                message="ibvs/takeoff is disabled in thrust_mode 'raw' -- take "
                        "off manually and select GUIDED_NOGPS")
        if self.state != WAIT_ARM:
            return TriggerResponse(
                success=False,
                message="already flying (state %s)" % self.state)

        # Allow climbing as soon as armed+mode are confirmed by mavros/state.
        self.takeoff_requested = True
        self.landed = False
        self._land_ready_since = None
        try:
            if self.mode != State.MODE_APM_COPTER_GUIDED_NOGPS:
                mode_res = self.set_mode_srv(
                    base_mode=0, custom_mode=State.MODE_APM_COPTER_GUIDED_NOGPS)
                if not mode_res.mode_sent:
                    self.takeoff_requested = False
                    return TriggerResponse(success=False,
                                           message="set_mode GUIDED_NOGPS rejected")
                rospy.sleep(2.0)

            if not self.armed:
                arm_res = self.arming_srv(True)
                if not arm_res.success:
                    self.takeoff_requested = False
                    return TriggerResponse(success=False,
                                           message="arming rejected (result %d)" % arm_res.result)
        except rospy.ServiceException as exc:
            self.takeoff_requested = False
            return TriggerResponse(success=False, message="mavros service error: %s" % exc)

        rospy.loginfo("ibvs_controller: TAKEOFF accepted (ibvs/takeoff)")
        return TriggerResponse(
            success=True,
            message="taking off: climbing %.1fs then holding; call ibvs/start to align"
                    % self.climb_settle_time)

    def handle_start(self, _req):
        self.servo_active = True
        self.landed = False
        self._land_ready_since = None
        self.engage_armed = self.engage_on_target
        rospy.loginfo("ibvs_controller: servoing STARTED (ibvs/start) -- "
                      "flip the RC mode switch to GUIDED_NOGPS to engage")
        return TriggerResponse(success=True, message="IBVS servoing started")

    def handle_stop(self, _req):
        self.servo_active = False
        # a target point must not silently re-enable servoing after an
        # explicit stop -- ibvs/start re-arms that
        self.engage_armed = False
        rospy.loginfo("ibvs_controller: servoing STOPPED (ibvs/stop)")
        return TriggerResponse(success=True, message="IBVS servoing stopped, holding position")

    def mavros_state_callback(self, msg):
        self.armed = msg.armed
        self.mode = msg.mode

    def target_callback(self, msg):
        """Vision-module PIXEL POSITION -> lateral error, as a frame-fraction.

        point.x/point.y are where the detection sits in the image, in whole
        pixels (positive right / positive down); point.z is ignored (there is
        no range sensor). The image_*_sign knobs map the image axes to the
        body frame for the down (land) vs up (perch) camera.

        BOTH AXES ARE NORMALIZED BY THE SAME half-dimension (half_w), NOT each
        by its own. With fx ~ fy, equal ANGULAR offset produces equal PIXEL
        offset on both axes, so dividing y by the shorter half_h would make
        the pitch loop hotter than roll by exactly the aspect ratio
        (640/360 = 1.78x at 1280x720) even though kp is shared between them.
        That asymmetry was measured in 2026-08-18-12-29-58 and -12-32-00: the
        pitch command sat SATURATED at max_tilt in 70-73% of ALIGN samples
        (raw demand averaging 0.077 rad against a 0.035 rad clamp) while roll
        saturated 0-19%, which turned pitch into a relay and produced a
        sustained 2.7-3.5 s limit cycle. Normalizing both by half_w gives the
        two axes the same rad-per-radian gain.

        Consequence: the error is +-1.0 at the LEFT/RIGHT frame edge, and only
        +-image_height/image_width (0.5625 at 16:9) at the TOP/BOTTOM edge.
        lateral_error_px scales BOTH back out by half_w to recover pixels.

        The derivative of the error is taken here, from consecutive
        detections and their real time delta, rather than in the control
        loop -- the detector is slower than control_rate, so differentiating
        per control tick would read zero between detections.
        """
        half_w = self.image_width / 2.0
        half_h = self.image_height / 2.0
        norm_x = (msg.point.x - half_w) / half_w
        norm_y = (msg.point.y - half_h) / half_w

        t_x = self.image_x_sign * norm_x
        t_y = -self.image_y_sign * norm_y
        now = rospy.Time.now()

        if self.t_x is not None and self.last_tag_time is not None:
            dt = (now - self.last_tag_time).to_sec()
            if dt > self.d_max_dt:
                # Detection gap too large to differentiate: (t_x - prev)/dt
                # across a gap is not a velocity, it is the tag having moved
                # (or the vehicle having flown) while we were blind. Dividing
                # a large jump by a large dt still yields a big number, and
                # with kd it dominates the command. Zero it and let P work.
                #
                # d_max_dt must be sized against the REAL detection gap, not
                # guessed: at 0.15 s it sat just below the measured median gap
                # of 0.157 s, so this branch fired on ~80% of detections and
                # silently reduced the loop to P-only. See ~pid_xy/d_max_dt in
                # the config files.
                self.t_x_dot = 0.0
                self.t_y_dot = 0.0
            elif dt > 1e-3:
                a = self.d_filter
                self.t_x_dot = (1.0 - a) * self.t_x_dot + a * (t_x - self.t_x) / dt
                self.t_y_dot = (1.0 - a) * self.t_y_dot + a * (t_y - self.t_y) / dt

        self.t_x = t_x
        self.t_y = t_y
        self.last_tag_time = now
        # apparent target size [px] for time-to-contact (0 = not sent)
        if msg.point.z > 0.0:
            self.size_hist.append((now, float(msg.point.z)))
            # FRAME time (header: detector frame time from its 'age' field),
            # not arrival: the virtual camera forwards after a variable wait
            # for the IMU, and that jitter reset the median / gate and
            # roughened the expansion rate (2026-10-13-11-59-17 replay: noise
            # 0.026 on arrival time, 0.015 on frame time, rejections 22 -> 10)
            stamp = msg.header.stamp if not msg.header.stamp.is_zero() else now
            self.update_size_height(stamp, msg, half_w, half_h)

        # pixel error: detection minus the aim point, in the IMAGE frame
        # (no signs, no normalization) -- positive x = right of centre,
        # positive y = below centre, exactly as the detector reports them.
        # z is always 0: there is no depth here, only a 2-D image offset.
        # This is also what the pixel thresholds are measured against, so it
        # is stored, not just published.
        self.err_px = (msg.point.x - half_w, msg.point.y - half_h)

        err = PointStamped()
        err.header.stamp = now
        err.header.frame_id = msg.header.frame_id
        err.point.x = self.err_px[0]
        err.point.y = self.err_px[1]
        err.point.z = 0.0
        self.error_pub.publish(err)

        # A target point ENABLES SERVOING, but never touches the FCU mode --
        # that belongs to the safety pilot. The controller still only acts
        # once mavros/state reports armed + GUIDED_NOGPS, which the pilot
        # selects on the RC switch (see update_state_machine).
        if self.engage_armed and self.armed and not self.servo_active:
            self.servo_active = True
            rospy.loginfo("ibvs_controller: target point while armed -> "
                          "servoing ENABLED (waiting for the pilot to select "
                          "GUIDED_NOGPS; mode NOT touched)")

    def odom_callback(self, msg):
        self.last_odom = msg
        # receive time, not header.stamp: staleness must not depend on the
        # OptiTrack PC's clock agreeing with ours
        self.last_odom_time = rospy.Time.now()
        if self.send_vision_height and self.use_optitrack:
            self.publish_vision_height(msg)

    def publish_vision_height(self, odom):
        """OptiTrack height -> FCU, rate-limited to ~vision_height_rate.

        OptiTrack streams at ~200 Hz; ArduPilot's vision input wants tens of
        Hz, so this throttles. Skipped until the first IMU message, since the
        orientation field is filled from the FCU's own attitude.
        """
        if self.last_imu is None:
            return
        now = rospy.Time.now()
        if (self.last_vision_sent is not None and
                (now - self.last_vision_sent).to_sec() < self.vision_period):
            return
        self.last_vision_sent = now

        pose = PoseStamped()
        pose.header.stamp = odom.header.stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x = 0.0
        pose.pose.position.y = 0.0
        pose.pose.position.z = odom.pose.pose.position.z
        pose.pose.orientation = self.last_imu.orientation
        self.vision_pose_pub.publish(pose)

    def imu_callback(self, msg):
        self.last_imu = msg
        self.update_imu_vz(msg)
        rate = math.degrees(math.hypot(msg.angular_velocity.x, msg.angular_velocity.y))
        if rate > self.gyro_peak:
            self.gyro_peak = rate
        # impact = raw contact force of THIS sample (a 50 ms hit is 1-3
        # samples at 50 Hz and would be missed sampling at the control rate)
        if self.approach_enabled and self.contact_baseline is not None:
            f = self.contact_force_raw(msg.linear_acceleration.z) - self.contact_baseline
            if f > self.impact_peak:
                self.impact_peak = f

    def current_attitude(self):
        """(roll, pitch, yaw) in body FLU from the FCU's AHRS, or None.

        mavros/imu/data carries the attitude quaternion in the same ENU/FLU
        convention the rest of this node uses, and needs no position
        estimate -- it is available as soon as mavros connects, with no GPS
        and no OptiTrack. Returning None means no IMU message has arrived
        yet; the caller must then command zero rates rather than guess.
        """
        if self.last_imu is None:
            return None
        q = self.last_imu.orientation
        return tft.euler_from_quaternion([q.x, q.y, q.z, q.w])

    def transition(self, new_state):
        if new_state != self.state:
            rospy.loginfo("ibvs_controller: %s -> %s", self.state, new_state)
            # entering closed-loop servoing from a non-servoing state:
            # start the PIDs fresh (drops any stale integral)
            # (from STRIKE / PUSH / PERCHED, i.e. a FAILED approach, the
            # integrator is KEPT: it is the trim the vehicle needs to hold
            # position, still valid a moment later)
            if new_state == ALIGN and self.state not in (ALIGN, ALIGNED, CLIMBING,
                                                         STRIKE, PUSH, PERCHED):
                # the integral is the X-Y TRIM the vehicle needs to stand
                # still (a vehicle property, like the height trim): kept across
                # engagements with xy_trim_keep, else re-learned from 0 each
                # time (2026-10-12 18:05: 14 s to build 1.4 deg of pitch trim)
                if self.xy_trim_keep:
                    self.pid_x.zero_terms()
                    self.pid_y.zero_terms()
                else:
                    self.pid_x.reset()
                    self.pid_y.reset()
                # drop the stale derivative too: the detection gap across a
                # TAG_LOST would otherwise show up as a huge d(error)/dt
                self.t_x_dot = 0.0
                self.t_y_dot = 0.0
                # the image setpoint ramp starts again from the target itself
                self.ref_x = None
                self.ref_y = None
                # Latch the heading to hold for the whole approach (attitude
                # mode commands a quaternion, which must carry SOME yaw).
                att = self.current_attitude()
                self.yaw_setpoint = att[2] if att is not None else None
                if self.yaw_setpoint is not None:
                    rospy.loginfo("ibvs_controller: holding yaw %.1f deg for "
                                  "this approach", math.degrees(self.yaw_setpoint))
            elif new_state not in YAW_HOLD_STATES:
                # not servoing: follow the current heading, never command a change
                self.yaw_setpoint = None
            self.state = new_state
            self.state_entered_at = rospy.Time.now()
            if new_state != ALIGN:
                self.aligned_since = None
            self.state_pub.publish(String(data=new_state))

    def time_in_state(self):
        return (rospy.Time.now() - self.state_entered_at).to_sec()

    def tag_is_fresh(self):
        if self.last_tag_time is None:
            return False
        return (rospy.Time.now() - self.last_tag_time).to_sec() <= self.tag_timeout

    def update_state_machine(self):
        ready_to_fly = self.armed and self.mode == State.MODE_APM_COPTER_GUIDED_NOGPS

        # Global safety transition: falling out of armed+GUIDED_NOGPS always
        # drops back to WAIT_ARM, regardless of current state.
        if not ready_to_fly:
            self.transition(WAIT_ARM)
        elif self.state == WAIT_ARM:
            # Armed + GUIDED_NOGPS alone is not enough: climb only when the
            # ibvs/takeoff service asked for it.
            if self.takeoff_requested:
                self.transition(CLIMB)
            # Mid-flight engagement (real world): the vehicle is already
            # airborne, skip CLIMB and servo right away. The pilot selecting
            # GUIDED_NOGPS is the ONLY trigger -- the controller never takes
            # the mode itself.
            #
            # engage_armed (not servo_active) is the gate, and it is true from
            # startup whenever engage_on_target is set. Requiring servo_active
            # here made engagement ORDER-DEPENDENT: servo_active is set by a
            # target point while armed, so if the pilot selected GUIDED_NOGPS
            # BEFORE the first detection arrived, this branch never fired and
            # the state sat in WAIT_ARM with the rates at exactly zero
            # (2026-08-17-09-58-50.bag: GUIDED_NOGPS at +43.9s, first
            # detection at +56.4s, 5.7s after the pilot had already given up
            # and gone back to STABILIZE). Now the mode switch alone engages,
            # and a missing detection simply means TAG_LOST until one arrives.
            elif self.raw_mode and not self.raw_thrust_ok():
                # Never engage raw thrust on an FCU not confirmed to read it
                # as raw thrust (see check_fcu_params for the loud part).
                pass
            elif self.engage_on_target and self.engage_armed:
                self.servo_active = True
                self.transition(ALIGN if self.tag_is_fresh() else TAG_LOST)
        elif self.state == CLIMB:
            # climb until takeoff_height; climb_settle_time is the fallback
            # timeout in case odometry never reports the altitude
            reached_height = (
                self.last_odom is not None and
                self.last_odom.pose.pose.position.z >= self.takeoff_height)
            if reached_height or self.time_in_state() >= self.climb_settle_time:
                self.takeoff_requested = False   # consumed; next takeoff needs a new call
                if not self.servo_active:
                    self.transition(TAG_IN_SIGHT if self.tag_is_fresh() else HOVER)
                else:
                    # Never climb blindly forever: without a tag, hold instead.
                    self.transition(ALIGN if self.tag_is_fresh() else TAG_LOST)
        elif not self.servo_active:
            # not servoing: hold position; TAG_IN_SIGHT tells the operator
            # the detector sees the tag, i.e. ibvs/start will work
            if self.state not in (HOVER, TAG_IN_SIGHT):
                self.transition(HOVER)           # e.g. ibvs/stop while servoing
            elif self.state == HOVER and self.tag_is_fresh():
                self.transition(TAG_IN_SIGHT)
            elif self.state == TAG_IN_SIGHT and not self.tag_is_fresh():
                self.transition(HOVER)
        elif self.state in (HOVER, TAG_IN_SIGHT):
            self.transition(ALIGN if self.tag_is_fresh() else TAG_LOST)
        elif self.state in (ALIGN, ALIGNED, CLIMBING) and not self.tag_is_fresh():
            self.transition(TAG_LOST)
        elif self.state == TAG_LOST:
            if self.tag_is_fresh():
                self.transition(ALIGN)

        return ready_to_fly

    def lateral_error_px(self):
        """Distance of the detection from the aim point, in real PIXELS, or
        None without a detection.

        Works ENTIRELY IN PIXELS: it reads the raw offset stored by
        target_callback (self.err_px) rather than reconstructing pixels from
        the normalized t_x/t_y. That decoupling is deliberate. The old version
        divided by a half-dimension in target_callback and multiplied by one
        here, 180 lines apart -- so changing the normalization silently
        rescaled align_tolerance_px and descend_xy_gate_px, and mismatching
        the two under-reported the vertical error by the aspect ratio (0.56x
        at 16:9) with no error anywhere. Now the thresholds mean "N pixels
        from the aim point" no matter what the control law does upstream.

        aim_px_* is the setpoint in the same pixel frame (computed once in
        __init__), so a non-zero ~target_x / ~target_y still shifts the aim
        point rather than being silently ignored.
        """
        if self.err_px is None:
            return None
        dx = self.err_px[0] - self.aim_px_x
        dy = self.err_px[1] - self.aim_px_y
        return math.hypot(dx, dy)

    def align_errors_px(self):
        """(error that counts for ALIGN/ALIGNED, error along the branch) in
        real pixels: (|across|, |along|) with align_across_axis 'u' / 'v',
        (distance from the aim point, 0) with 'none'. None without a detection."""
        if self.err_px is None:
            return None, None
        dx = self.err_px[0] - self.aim_px_x
        dy = self.err_px[1] - self.aim_px_y
        if self.align_across_axis == 'u':
            return abs(dx), abs(dy)
        if self.align_across_axis == 'v':
            return abs(dy), abs(dx)
        return math.hypot(dx, dy), 0.0

    def compute_thrust(self):
        """Climb-rate command via the thrust field (0.5 = zero climb rate)."""
        # only compute_height_hold_thrust fills these in; zero them for every
        # other branch so ibvs/pid_z never shows a stale value
        self.pid_z.zero_terms()
        if self.state == CLIMB:
            return self.climb_thrust

        # HOVER: fixed height setpoint, completely independent of X-Y --
        # overrides LAND/PERCH's thrust logic in every other state. See
        # compute_height_hold_thrust and the MODE_HOVER note above.
        if self.raw_mode:
            return self.compute_raw_height_thrust()
        if self.mission_mode == MODE_HOVER:
            return self.compute_height_hold_thrust()

        # PERCH: the branch is ABOVE (up camera). Climb toward it, but only
        # while laterally centered -- climbing off-center drifts the branch
        # out of the shrinking FOV, same funnel logic as the landing descent.
        # Range is ignored; the safety pilot commits the final grab manually.
        if self.mission_mode == MODE_PERCH:
            if self.state in (ALIGN, ALIGNED):
                lateral_error = self.lateral_error_px()
                if lateral_error is not None and lateral_error <= self.descend_xy_gate_px:
                    return min(self.perch_climb_thrust, self.thrust_max)
            return self.hover_thrust

        # LAND: constant slow descent toward the target below, then disarm.
        # Descend ONLY while laterally centered -- descending off-center drops
        # the target out of the shrinking FOV (flight-tested funnel).
        if self.state in (ALIGN, ALIGNED):
            lateral_error = self.lateral_error_px()
            centered = (lateral_error is not None and
                        lateral_error <= self.descend_xy_gate_px)
            if centered:
                return max(self.land_descend_thrust, self.thrust_min)
            return self.hover_thrust

        # WAIT_ARM (ignored while disarmed) and TAG_LOST: hold altitude.
        return self.hover_thrust

    def compute_height_hold_thrust(self):
        """MODE_HOVER: regulate to a FIXED height (~hover_height) via
        closed-loop PID against odometry altitude -- UNGATED by lateral
        centering, unlike LAND/PERCH (Z and X-Y run independently on
        purpose, so X-Y can be bench-tested with Z locked still).

        Requires last_odom (~use_optitrack; see where that's read) for a
        real altitude. Without it, there is nothing to regulate against --
        falls back to hover_thrust with a warning, same graceful "no fix"
        degradation as the rest of the Z logic.
        """
        if self.last_odom is None:
            rospy.logwarn_throttle(
                2.0, "ibvs_controller: mission_mode 'hover' but no odometry "
                     "altitude (last_odom is None) -- sending hover_thrust "
                     "instead of holding %.2f m; is ~use_optitrack set and "
                     "is OptiTrack actually connected?", self.hover_height)
            return self.hover_thrust

        height = self.last_odom.pose.pose.position.z
        height_rate = self.last_odom.twist.twist.linear.z
        error = self.hover_height - height
        delta = self.pid_z.update(error, -height_rate, self.dt)
        return self.hover_thrust + delta

    def compute_raw_height_thrust(self):
        """THRUST_RAW: motor throttle = hover + PID(OptiTrack height).

        The only height loop in the system -- ArduPilot passes this straight
        to the motors, so there is no second loop on the FCU's (wrong) EKF
        height to fight. D uses OptiTrack's own vertical velocity.

        The setpoint is RAMPED (z_ref): seeded with the height at engagement
        and moved toward hover_height at hover_ramp_speed, so a far-off
        engagement is a gentle, bounded-speed approach instead of a
        saturated PID. D is on the tracking-error rate (ramp rate - vz), so
        it does not brake against the ramp itself.

        With ~approach_enabled the ramp's goal and speed come from
        approach_goal(): hover_height first, then -- after approach_dwell_s
        ALIGNED -- a slow climb while ALIGNED, then STRIKE (never above
        max_height).

        Only integrates while engaged (not WAIT_ARM): while the pilot flies
        STABILIZE the FCU ignores this value, and an integral built up then
        would be dumped into the handover -- and even then only once the
        ramp has arrived (frozen while z_ref moves). Stale
        OptiTrack holds hover plus the trim learned so far (never the last
        P/D, which may be large) and freezes the ramp.
        """
        self.pid_z_raw.zero_terms()
        if self.state == WAIT_ARM:
            # The integral is KEPT (not reset): it is the learned hover trim
            # (battery sag), it only grows while engaged, and starting the
            # next engagement from it avoids re-learning it through a
            # standing error every time (2026-09-29: -0.004..-0.012, the
            # same each engagement). Bounded by pid_z_raw/i_max.
            self.z_ref = None
            self.hold_height = None
            self.y_ref = None
            self.size_ref_final = False
            self.size_had_ref = False
            self.size_gap_h = 0.0
            self.size_gap_t0 = None
            self.size_ref_shifts.clear()
            self.climb_y0 = None
            self.climb_t = 0.0
            self.size_blind_since = None
            self.size_engage_z = None
            self.size_fence_tripped = False
            self.approach_aligned_since = None
            self.climb_steady_since = None
            self.strike_ok_since = None
            self.strike_start_height = None
            self.fail_height = None
            self.contact_f_filt = None
            self.contact_baseline = None
            self.contact_since = None
            if self.approach_enabled:
                self.set_approach(APP_IDLE, "not engaged")
            return self.raw_hover_throttle

        odom = self.last_odom
        age = (None if odom is None else
               (rospy.Time.now() - self.last_odom_time).to_sec())
        if self.state not in (PUSH, PERCHED) and self.size_height_active():
            thrust = self.compute_size_height_thrust(rospy.Time.now())
            if thrust is not None:
                return thrust
            # fence tripped: fall through to the OptiTrack hold below
        if self.state in (PUSH, PERCHED):
            # Direct throttle, no height loop: we are pressed against the
            # branch. Keep z_ref at the current height so a FAILED push holds
            # where it is instead of dropping back to an old setpoint.
            if odom is not None and age <= self.raw_odom_timeout:
                self.z_ref = odom.pose.pose.position.z
            if self.state == PERCHED:
                return self.hover_throttle_est() + self.perched_thrust_margin
            # F = m g (u / u_hover - 1)  ->  u = u_hover (1 + F / (m g))
            return self.hover_throttle_est() * (
                1.0 + self.push_force_ref() / (self.vehicle_mass * GRAVITY))
        if odom is None or age > self.raw_odom_timeout:
            rospy.logerr_throttle(
                1.0, "ibvs_controller: RAW thrust with no fresh OptiTrack "
                     "(age %s) -- holding hover throttle + trim, PILOT TAKE "
                     "OVER", "none" if age is None else "%.2fs" % age)
            trim = self.pid_z_raw.ki * self.pid_z_raw.integral
            return self.raw_hover_throttle + trim

        height = odom.pose.pose.position.z
        height_rate = odom.twist.twist.linear.z

        if self.z_ref is None:
            self.z_ref = height
            self.hold_height = (
                min(max(height, self.engage_min_height), self.max_height)
                if self.hold_engage_height else self.hover_height)
            rospy.loginfo("ibvs_controller: height hold engaged at %.2f m, "
                          "holding %.2f m (ramp %.2f m/s)", height,
                          self.hold_height, self.hover_ramp_speed)
            if self.approach_enabled:
                self.set_approach(APP_WAITING, "engaged at %.2f m" % height)
        goal, speed = self.approach_goal()
        step = speed * self.dt
        gap = goal - self.z_ref
        ref_rate = 0.0
        if abs(gap) > step:
            self.z_ref += math.copysign(step, gap)
            ref_rate = math.copysign(speed, gap)
        else:
            self.z_ref = goal

        error = self.z_ref - height
        # The integral is frozen while the setpoint ramps (big engagement
        # ramps wound it up, 2026-09-29) -- except in the approach climb:
        # there it must learn the out-of-ground-effect trim, or the vehicle
        # trails the setpoint (2026-10-12-17-44-31, engaged at 0.3 m: 13-20 cm
        # behind for the whole climb, z_ref hit max_height before contact,
        # and the P term read as ~0.45 N of fake contact force).
        integrate = ref_rate == 0.0 or (self.climb_integrate and
                                        self.state in (CLIMBING, STRIKE))
        delta = self.pid_z_raw.update(error, ref_rate - height_rate, self.dt,
                                      integrate=integrate)
        return self.raw_hover_throttle + delta

    def set_approach(self, new, why=''):
        """Change the approach-test status; log and publish on change only."""
        if new != self.approach:
            rospy.loginfo("ibvs_controller: approach %s -> %s%s", self.approach,
                          new, (" (%s)" % why) if why else "")
            self.approach = new
            self.approach_pub.publish(String(data=new))

    def approach_goal(self):
        """(goal height, ramp speed) for the height setpoint this tick.

        Pure: the approach status is decided in update_approach(), which runs
        earlier in the same control tick.
          plain hold / WAITING   hold_height at hover_ramp_speed (hover_height,
                                 or the engagement height: hold_engage_height)
          state CLIMBING         max_height at approach_speed
          state STRIKE           max_height at strike_speed
          FAILED                 back to where STRIKE started, hover_ramp_speed
          anything else          hold z_ref (PAUSED)
        """
        if not self.approach_enabled or self.approach == APP_WAITING:
            return self.hold_height, self.hover_ramp_speed
        if self.state == STRIKE:
            return self.max_height, self.strike_speed
        if self.state == CLIMBING and self.approach == APP_CLIMBING:
            return self.max_height, self.approach_speed
        if self.approach == APP_FAILED and self.fail_height is not None:
            return self.fail_height, self.hover_ramp_speed
        return self.z_ref, self.approach_speed

    def update_approach(self):
        """APPROACH TEST logic, once per control tick, before the thrust.

        Drives the states CLIMBING / STRIKE / PUSH / PERCHED (see the module
        docstring) and the detailed status on ibvs/approach. The contact
        estimate (update_contact, IMU + thrust) runs every tick and ends
        CLIMBING or STRIKE the moment the vehicle hits something.
        """
        if not self.approach_enabled:
            return
        now = rospy.Time.now()
        # always, also while not engaged: lets the time-to-contact be checked
        # by hand (props off) before it is ever flown
        self.publish_closeness(now)
        if self.state == WAIT_ARM or (self.z_ref is None and
                                      not self.size_height_active()):
            return
        contact = self.update_contact(now)
        st = self.state

        if self.contact_overload is not None:
            over, self.contact_overload = self.contact_overload, None
            if st in (CLIMBING, STRIKE, PUSH, PERCHED):
                rospy.logerr("ibvs_controller: CONTACT FORCE %.1f N ABOVE THE %.0f N "
                             "STRUCTURAL LIMIT -- stopping the push" %
                             (over, self.max_contact_force_n))
                self.fail_approach("contact force %.1f N over the %.0f N limit" %
                                   (over, self.max_contact_force_n))
                return
        if st in (CLIMBING, STRIKE) and contact:
            self.transition(PUSH)
            self.push_started = now
            self.push_expected = 0.0
            self.push_peak = 0.0
            self.activation_since = None
            self.push_contact_z = self.fresh_odom_height(now)
            self.snap_at = None
            self.snap_logged = False
            at = (self.push_contact_z if self.push_contact_z is not None
                  else self.z_ref)
            self.set_approach(APP_PUSH, "contact (%s)%s -> pushing %.1f N "
                              "(gripper needs %.1f N for %.1f s)" % (
                                  self.contact_reason,
                                  "" if at is None else " at %.2f m" % at,
                                  self.push_force_target, self.activation_force_n,
                                  self.activation_hold_s))
            return
        if st in (PUSH, PERCHED):
            t_push = (now - self.push_started).to_sec()
            # what the commanded thrust should press with, filtered like the
            # estimate so the two are comparable during the ramp
            model = self.vehicle_mass * GRAVITY * (
                self.thrust_applied / self.hover_throttle_est() - 1.0)
            self.push_expected += (min(1.0, self.dt / self.contact_filter_s) *
                                   (model - self.push_expected))
            held = self.mean_contact_force(now, 0.15)
            if st == PUSH:
                self.push_peak = max(self.push_peak, held)
            # The one dangerous case: free and RISING ABOVE the contact point
            # (missed it / slid off / it gave way) -- the push thrust then
            # accelerates us upward. Rising while still BELOW it is just the
            # push bringing us back after bouncing down off the branch
            # (2026-10-12 18:02 / 18:05: 4-6 cm down, then back up), which is
            # harmless. Lab only (OptiTrack); vz only after 0.15 s: the impact
            # is still braking us at first (0.23 m/s at PUSH in 10:32).
            z = self.fresh_odom_height(now)
            if (z is not None and self.push_contact_z is not None and
                    self.optitrack_safety()):
                vz = self.last_odom.twist.twist.linear.z
                above = z - self.push_contact_z
                if (above > self.push_slip_m or
                        (t_push >= 0.15 and above > 0.02 and vz > self.push_slip_vz)):
                    self.fail_approach("rising above the contact while pushing "
                                       "(%.2f m above it, %.2f m/s) -- slid off or "
                                       "the branch gave way" % (above, vz))
                    return
            if st == PERCHED:
                return
            if self.perch_on_contact:
                # The hit IS the confirmation: the gripper triggers on impact
                # (it activated on every perch so far). Push for the ramp plus
                # the hold time, whatever the force estimate says, then PERCHED.
                if t_push >= self.push_ramp_s + self.activation_hold_s:
                    self.transition(PERCHED)
                    self.set_approach(APP_PERCHED, "pushed %.1f N for %.1f s after "
                                      "the hit -- perched on contact (force "
                                      "estimate peak %.1f N)" % (
                                          self.push_force_target, t_push,
                                          self.push_peak))
                return
            # perch_on_contact false: the force estimate must confirm it
            if (t_push >= 0.25 and self.push_expected >= 1.0 and
                    held < 0.3 * self.push_expected):
                self.fail_approach("contact lost %.2f s into the push (%.1f of "
                                   "%.1f N)" % (t_push, held, self.push_expected))
                return
            if held >= self.activation_force_n:
                if self.activation_since is None:
                    self.activation_since = now
                elif (now - self.activation_since).to_sec() >= self.activation_hold_s:
                    self.transition(PERCHED)
                    self.set_approach(APP_PERCHED, "gripper activation force "
                                      "delivered: >= %.1f N for %.1f s (peak %.1f N)"
                                      % (self.activation_force_n,
                                         self.activation_hold_s, self.push_peak))
                    return
            else:
                self.activation_since = None
            if t_push >= self.push_timeout_s:
                self.fail_approach("gripper activation force not reached: peak "
                                   "%.1f of %.1f N in %.1f s" % (
                                       self.push_peak, self.activation_force_n,
                                       self.push_timeout_s))
            return
        if st == STRIKE:
            limit = self.strike_timeout_s
            if self.size_height_active() and self.size_strike_limit is not None:
                limit = self.size_strike_limit     # blind: contact was due
            if (now - self.strike_started).to_sec() >= limit:
                self.fail_approach("no contact within %.1f s of STRIKE" % limit)
            return

        if self.size_height_active():
            self.update_size_approach(now, st)
            return
        if self.approach == APP_WAITING:
            at_hover = abs(self.z_ref - self.hold_height) < 1e-6
            if st == ALIGNED and at_hover:
                if self.approach_aligned_since is None:
                    self.approach_aligned_since = now
                elif ((now - self.approach_aligned_since).to_sec() >=
                      self.approach_dwell_s):
                    self.start_climbing(now, "ALIGNED %.1f s at %.2f m -> "
                                        "climbing at %.2f m/s, max %.2f m" % (
                                            self.approach_dwell_s, self.z_ref,
                                            self.approach_speed, self.max_height))
            else:
                self.approach_aligned_since = None
        elif self.approach == APP_PAUSED:
            if st == ALIGNED:
                self.start_climbing(now, "ALIGNED again at %.2f m" % self.z_ref)
        elif self.approach == APP_CLIMBING:
            if st != CLIMBING:
                self.set_approach(APP_PAUSED, "%s -- holding %.2f m" %
                                  (st, self.z_ref))
                self.climb_steady_since = None
                self.strike_ok_since = None
                return
            why = self.strike_ready(now)
            if why:
                self.strike_trim = self.current_trim(now)
                self.transition(STRIKE)
                self.strike_started = now
                self.strike_start_height = self.z_ref
                why += ", holding trim roll %+.2f pitch %+.2f deg" % (
                    math.degrees(self.strike_trim[0]),
                    math.degrees(self.strike_trim[1]))
                self.set_approach(APP_STRIKE, "%s -> striking at %.2f m/s, "
                                  "max %.2f m" % (why, self.strike_speed,
                                                  self.max_height))

    def update_size_approach(self, now, st):
        """Approach on the size height: WAITING (hold) -> CLIMBING (time-to-
        contact countdown, see climb_tau0) -> STRIKE (blind, only when the
        detection is lost close to the branch) -> contact -> PUSH (shared)."""
        if self.approach == APP_WAITING:
            if st == ALIGNED and self.size_ref_final and self.y_ref is not None:
                if self.approach_aligned_since is None:
                    self.approach_aligned_since = now
                elif ((now - self.approach_aligned_since).to_sec() >=
                      self.approach_dwell_s):
                    self.climb_t = 0.0
                    self.climb_y0 = self.y_ref
                    self.size_climb_thr = None
                    self.size_blind_since = None
                    self.start_climbing(now, "ALIGNED %.1f s -> climbing: time to "
                                        "contact counts down from %.1f s" % (
                                            self.approach_dwell_s, self.climb_tau0))
            else:
                self.approach_aligned_since = None
        elif self.approach == APP_PAUSED:
            if st == ALIGNED:
                self.start_climbing(now, "ALIGNED again -- countdown resumes, "
                                    "%.1f s to contact" % (self.climb_tau0 - self.climb_t))
        elif self.approach == APP_CLIMBING:
            remaining = self.climb_tau0 - self.climb_t
            # a REAL loss only (16:41: the size/IMU consistency flag started
            # a false STRIKE 0.8 m below the branch with the detection fine)
            no_size = (self.y_last_accept_rx is None or
                       (now - self.y_last_accept_rx).to_sec() > self.climb_lost_s)
            if (st != CLIMBING or no_size) and remaining <= self.climb_blind_tau_s:
                # close to the branch the detector loses it (no size, or the
                # point swings out of the aligned zone): finish blind
                self.strike_trim = self.current_trim(now)
                self.transition(STRIKE)
                self.strike_started = now
                self.strike_start_height = self.fresh_odom_height(now)
                # contact due in `remaining` s: climb_timeout_extra_s of
                # slack (as for the countdown), then FAILED
                self.size_strike_limit = max(0.5, remaining +
                                             self.climb_timeout_extra_s)
                self.set_approach(APP_STRIKE, "branch lost (%s) %.1f s before "
                                  "contact -> blind: climb throttle held, speed "
                                  "kept on the IMU" % (
                                      "no size" if st == CLIMBING else st,
                                      remaining))
            elif st != CLIMBING:
                self.set_approach(APP_PAUSED, "%s -- countdown paused, %.1f s to "
                                  "contact" % (st, remaining))
            elif self.climb_t >= self.climb_tau0 + self.climb_timeout_extra_s:
                self.fail_approach("no contact %.1f s after the countdown ended" %
                                   self.climb_timeout_extra_s)

    def current_trim(self, now):
        """Tilt (roll, pitch) that held the vehicle in place: the mean
        commanded tilt over the last trim_window_s of servoing (P's steady
        part included, noise averaged out). Falls back to the integrators."""
        pts = [(r, p) for t, r, p in list(self.tilt_hist)
               if (now - t).to_sec() <= self.trim_window_s]
        if len(pts) >= 5:
            return (sum(r for r, _ in pts) / len(pts),
                    sum(p for _, p in pts) / len(pts))
        return (self.pid_x.ki * self.pid_x.integral,
                self.pid_y.ki * self.pid_y.integral)

    def start_climbing(self, now, why):
        self.transition(CLIMBING)
        self.climb_steady_since = now
        self.strike_ok_since = None
        self.set_approach(APP_CLIMBING, why)

    def fail_approach(self, why):
        """Give up this approach: back DOWN to where STRIKE started (away
        from the branch; current height if it never struck), align again,
        and no more climbing until the next engagement."""
        if self.last_odom is not None:
            self.z_ref = self.last_odom.pose.pose.position.z
        self.fail_height = (self.strike_start_height
                            if self.strike_start_height is not None else self.z_ref)
        if self.size_height_active():
            self.size_fail_clip = True
            self.set_approach(APP_FAILED, "%s -- size setpoint back to the "
                              "climb start" % why)
        elif self.fail_height is None:
            self.set_approach(APP_FAILED, "%s -- holding" % why)
        else:
            self.set_approach(APP_FAILED, "%s -- going back to %.2f m" %
                              (why, self.fail_height))
        self.transition(ALIGN)

    def strike_ready(self, now):
        """Reason (str) once STRIKE should start, else None.

        Needs: tag fresh and aligned within strike_align_px, AND "close" --
        ttc: estimated distance < strike_distance (image + climb speed only,
        works outdoors); height: odometry height >= strike_height (lab).
        Both must hold for strike_confirm_s without a break.
        """
        err = self.lateral_error_px()
        close, label = False, ''
        if (self.strike_trigger != STRIKE_OFF and err is not None and
                err <= self.strike_align_px and self.tag_is_fresh()):
            if self.strike_trigger == STRIKE_HEIGHT:
                if self.last_odom is not None:
                    z = self.last_odom.pose.pose.position.z
                    close, label = z >= self.strike_height, "height %.2f m" % z
            else:
                d = self.distance_estimate(now)
                if d is not None:
                    close, label = d < self.strike_distance, "%.2f m to go" % d
        if not close:
            self.strike_ok_since = None
            return None
        if self.strike_ok_since is None:
            self.strike_ok_since = now
            return None
        if (now - self.strike_ok_since).to_sec() < self.strike_confirm_s:
            return None
        return "close (%s), aligned %.0f px" % (label, err)

    def expansion_rate(self, now):
        """d ln(size)/dt [1/s] of the target's apparent size over
        ttc_window_s (least squares), or None. Time-to-contact = 1/rate."""
        # list(deque) is ONE atomic C call: iterating the deque itself while
        # target_callback (another thread) appends to it raises "deque
        # mutated during iteration" -- the suspected cause of the control
        # loop dying in 2026-10-09-12-10-20.bag
        pts = [((t - now).to_sec(), math.log(sz)) for t, sz in list(self.size_hist)
               if (now - t).to_sec() <= self.ttc_window_s]
        if len(pts) < self.ttc_min_samples:
            return None
        n = float(len(pts))
        tm = sum(p[0] for p in pts) / n
        lm = sum(p[1] for p in pts) / n
        stt = sum((p[0] - tm) ** 2 for p in pts)
        if stt <= 1e-9:
            return None
        return sum((p[0] - tm) * (p[1] - lm) for p in pts) / stt

    def distance_estimate(self, now):
        """Distance to the target [m] = climb speed x time-to-contact, or
        None. Valid only after climbing steadily at approach_speed for at
        least ttc_window_s, and only while the target is growing.

        The fitted rate describes the MIDDLE of the window (half a window
        ago), so the distance it gives is v * window / 2 too far; that is
        subtracted to get the distance NOW (exact for a steady climb)."""
        if (self.climb_steady_since is None or
                (now - self.climb_steady_since).to_sec() < self.ttc_window_s):
            return None
        rate = self.expansion_rate(now)
        if rate is None or rate <= 1e-3:
            return None
        return (self.approach_speed / rate -
                self.approach_speed * self.ttc_window_s / 2.0)

    def publish_closeness(self, now):
        m = PointStamped()
        m.header.stamp = now
        hist = list(self.size_hist)
        m.point.x = hist[-1][1] if hist else 0.0
        rate = self.expansion_rate(now)
        m.point.y = 1.0 / rate if rate is not None and rate > 1e-3 else float('nan')
        d = self.distance_estimate(now)
        m.point.z = d if d is not None else float('nan')
        self.closeness_pub.publish(m)

    def hover_throttle_est(self):
        """Throttle that just holds the vehicle: configured + learned trim."""
        pid = self.height_pid()
        return self.raw_hover_throttle + pid.ki * pid.integral

    def size_height_active(self):
        """Raw thrust on the size height (not handed to OptiTrack by the fence)."""
        return (self.raw_mode and self.height_source == HEIGHT_SIZE and
                not self.size_fence_tripped)

    def height_pid(self):
        """The raw-mode height PID in charge (its integral = the hover trim)."""
        if self.height_source == HEIGHT_SIZE and not self.size_fence_tripped:
            return self.pid_z_size
        return self.pid_z_raw

    def update_imu_vz(self, msg):
        """Vertical speed [m/s, up +] from the accelerometer: world-z
        specific force - g - bias, leaky-integrated (imu_vz_tau) so the bias
        that is left cannot run away. Needs no position sensor."""
        q = msg.orientation
        a = msg.linear_acceleration
        az = (2.0 * (q.x * q.z - q.y * q.w) * a.x +
              2.0 * (q.y * q.z + q.x * q.w) * a.y +
              (1.0 - 2.0 * (q.x * q.x + q.y * q.y)) * a.z - GRAVITY)
        stamp = msg.header.stamp.to_sec()
        last, self.imu_last_stamp = self.imu_last_stamp, stamp
        if last is None:
            return
        dt = stamp - last
        if not 0.0 < dt < 0.2:           # gap or reorder: skip, keep the estimate
            return
        if self.imu_az_bias is None:
            self.imu_az_bias = az
        self.imu_az_corr = az - self.imu_az_bias
        if self.size_damping == 'fused' and self.size_v_valid:
            # 2-state complementary filter: integrate the IMU, pull the speed
            # toward the size-growth speed (k1) and correct the bias with the
            # same mismatch (k2) -- the size growth fixes both slow errors
            innov = self.size_v_vis - self.imu_vz
            # not while CLIMBING: the IMU offset moves ~0.1 m/s2 once climbing
            # and the size speed lags, they disagree with both right (16:41);
            # median + jump gate still catch a detector switch
            if (abs(innov) > self.size_consistency_mps and
                    self.approach != APP_CLIMBING):
                # size disagrees with the IMU: do not let it pull (IMU only,
                # with a leak), and after size_consistency_s distrust it
                self.size_incons_time += dt
                self.size_cons_time = 0.0
                if (not self.size_inconsistent and
                        self.size_incons_time >= self.size_consistency_s):
                    self.size_inconsistent = True
                    rospy.logwarn("ibvs_controller: SIZE INCONSISTENT with the IMU "
                                  "(size says %+.2f m/s, IMU %+.2f) -- ignoring size",
                                  self.size_v_vis, self.imu_vz)
                self.imu_vz += ((az - self.imu_az_bias) * dt -
                                self.imu_vz * dt / self.gap_leak_tau(stamp))
                return
            self.size_cons_time += dt
            self.size_incons_time = 0.0
            if self.size_inconsistent and self.size_cons_time >= self.size_consistency_s:
                self.size_inconsistent = False
                rospy.loginfo("ibvs_controller: size consistent with the IMU again")
            k2 = self.size_bias_k2_fast if self.state == WAIT_ARM else self.size_bias_k2
            self.imu_az_bias -= k2 * innov * dt
            self.imu_vz += ((az - self.imu_az_bias) * dt +
                            innov * dt / self.size_fused_tau)
            self.size_vis_last = stamp
            return
        if self.size_damping == 'fused' and self.gap_leak_tau(stamp) > self.size_fused_tau:
            # short size gap while ENGAGED: the bias learned through the size
            # still holds -- integrate it with a slow leak
            self.imu_vz += ((az - self.imu_az_bias) * dt -
                            self.imu_vz * dt / self.size_gap_tau)
            return
        # no usable size (or not fused): bias = slow mean of the IMU, speed
        # leaks to 0 so what is left of the bias cannot run away
        self.imu_az_bias += min(1.0, dt / self.imu_bias_tau) * (az - self.imu_az_bias)
        tau = self.size_fused_tau if self.size_damping == 'fused' else self.imu_vz_tau
        self.imu_vz += (az - self.imu_az_bias) * dt - self.imu_vz * dt / tau

    def gap_leak_tau(self, stamp):
        """Leak of the IMU speed without a size correction: slow (size_gap_tau)
        only while ENGAGED and within size_gap_max_s of the last good size
        correction; otherwise the fast size_fused_tau (16:06: a slow leak
        through a long distrusted stretch before engagement drifted 0.6 m/s)."""
        if (self.state != WAIT_ARM and self.size_vis_last is not None and
                stamp - self.size_vis_last <= self.size_gap_max_s):
            return self.size_gap_tau
        return self.size_fused_tau

    def update_size_height(self, now, msg, half_w, half_h):
        """Detection thread: ln(size) corrected for viewing the branch
        off-centre (size_slant_axis), median of the last size_median samples
        (single-frame spikes), gated for jumps, lightly filtered. Only stores;
        the control loop reads it (the expansion rate uses the medians too)."""
        size = float(msg.point.z)
        if self.size_fx > 0.0 and self.size_slant_axis != 'none':
            off = (msg.point.x - half_w if self.size_slant_axis == 'u'
                   else msg.point.y - half_h)
            # x cos(theta across): 400 px off = 8.6 % (12 cm at 1.5 m)
            size /= math.sqrt(1.0 + (off / self.size_fx) ** 2)
        stale = (self.y_last_accept is None or
                 (now - self.y_last_accept).to_sec() > self.size_timeout_s)
        no_gap = (self.size_last_sample_t is not None and
                  (now - self.size_last_sample_t).to_sec() < 0.2)
        self.size_last_sample_t = now
        y_before = self.y_filt
        if stale:
            self.y_window.clear()      # no median across a detection gap
        self.y_window.append(math.log(size))
        y = sorted(self.y_window)[len(self.y_window) // 2]
        # While CLIMBING a GROWING size is real (we approach the branch): the
        # gate, the level-jump shift and the typical-size check only judge a
        # shrinking one. 17:23: a 20 % catch-up step was rejected for 0.5 s,
        # then taken as a level jump -> setpoint +36 % -> 0.59 m/s; near the
        # branch the real growth was rejected -> blind 0.3 m early.
        growing = self.approach == APP_CLIMBING
        typical_fresh = (self.y_typical is not None and
                         (now - self.y_typical_t).to_sec() <= self.size_typical_keep_s)
        if ((stale or self.y_filt is None) and typical_fresh and
                abs(y - self.y_typical) > math.log(self.size_ratio_max) and
                not (growing and y > self.y_typical)):
            self.y_rejected += 1       # far off the recent branch size: another object
            return
        if stale or self.y_filt is None:
            if (stale and no_gap and y_before is not None and
                    not (growing and y > y_before)):
                # detections kept coming but were all rejected: a level jump
                if (abs(y - y_before) > math.log(self.size_jump_max) and
                        (now - self.y_last_accept).to_sec() <= self.size_typical_keep_s):
                    self.y_rejected += 1   # too big for a branch piece: wrong detection
                    return
                self.size_ref_shifts.append(y - y_before)
            self.y_filt = y
        elif abs(y - self.y_filt) <= self.size_jump or (growing and y > self.y_filt):
            self.y_filt += self.size_filter_alpha * (y - self.y_filt)
        else:
            self.y_rejected += 1          # a jump: another piece of the branch
            return
        self.y_last_accept = now
        self.y_last_accept_rx = rospy.Time.now()
        self.y_hist.append((now, y))
        if self.y_typical is None or not typical_fresh:
            self.y_typical = y
        else:
            k = min(1.0, (now - self.y_typical_t).to_sec() / self.size_typical_tau_s)
            self.y_typical += k * (y - self.y_typical)
        self.y_typical_t = now

    def size_height_measurement(self, now):
        """(filtered ln size, d ln size/dt): (None, None) if no fresh size,
        rate None if fewer than 4 samples in size_rate_window_s."""
        if (self.y_last_accept is None or
                (now - self.y_last_accept).to_sec() > self.size_timeout_s):
            return None, None
        pts = [((t - now).to_sec(), y) for t, y in list(self.y_hist)
               if (now - t).to_sec() <= self.size_rate_window_s]
        rate = None
        if len(pts) >= 4:
            rate = 0.0
            n = float(len(pts))
            tm = sum(p[0] for p in pts) / n
            ym = sum(p[1] for p in pts) / n
            stt = sum((p[0] - tm) ** 2 for p in pts)
            if stt > 1e-9:
                rate = sum((p[0] - tm) * (p[1] - ym) for p in pts) / stt
        return self.y_filt, rate

    def compute_size_height_thrust(self, now):
        """height_source 'size': hold the distance to the branch at engagement.

        e = ln(size_ref) - ln(size) ~ (d - d_ref)/d: positive = further than
        at engagement -> more thrust. D on the expansion rate (-vz/d). No
        fresh size for size_timeout_s -> hover throttle + learned trim, open
        loop (the pilot takes over). Returns None when the lab fence trips:
        the caller then holds on OptiTrack instead.
        """
        pid = self.pid_z_size
        pid.zero_terms()
        z = self.fresh_odom_height(now) if self.use_optitrack else None
        if self.size_engage_z is None and z is not None:
            self.size_engage_z = z
        climbing = self.approach in (APP_CLIMBING, APP_PAUSED, APP_STRIKE)
        if (z is not None and climbing and z > self.max_height and
                self.optitrack_safety()):
            # LAB ceiling while the climb is under way (the hold fence is off:
            # the climb is meant to go 1+ m up)
            self.size_fence_tripped = True
            self.z_ref = z
            rospy.logerr("ibvs_controller: SIZE CLIMB above max_height %.2f m "
                         "(OptiTrack %.2f m) -- OptiTrack takes over",
                         self.max_height, z)
            self.fail_approach("above max_height %.2f m" % self.max_height)
            return None
        if (z is not None and self.size_engage_z is not None and not climbing and
                self.size_fence_m > 0.0 and
                abs(z - self.size_engage_z) > self.size_fence_m):
            self.size_fence_tripped = True
            self.z_ref = z
            self.hold_height = self.size_engage_z
            rospy.logerr("ibvs_controller: SIZE HOLD left the +-%.2f m fence "
                         "(OptiTrack %.2f m, hold height %.2f m) -- holding on "
                         "OptiTrack, back to %.2f m, for this engagement",
                         self.size_fence_m, z, self.size_engage_z,
                         self.size_engage_z)
            if self.approach_enabled and self.approach not in (APP_IDLE, APP_OFF):
                self.set_approach(APP_FAILED, "size hold fence -- no climbing "
                                  "this engagement")
            return None
        if self.state == STRIKE:
            return self.size_blind_thrust(now, "STRIKE")
        y, rate = self.size_height_measurement(now)
        error_dot = (-(rate or 0.0) if self.size_damping == 'vision' else
                     -clamp(self.imu_vz, -self.size_damp_max_vz, self.size_damp_max_vz))
        if y is not None and self.size_inconsistent:
            # F: the size disagrees with the IMU (another object, a detector
            # switch): ignore it, and re-capture the reference when it agrees
            # again (immediately final if still ALIGNED)
            y = None
            if not climbing and self.approach != APP_FAILED:
                self.y_ref = None
                self.size_ref_final = False
            why = "size inconsistent with the IMU"
        else:
            why = "no fresh size"
        if y is None:
            # no size: no height reference, but keep DAMPING on the IMU speed
            # (12:34 E2: engaged climbing 0.4 m/s with no detections, flew on
            # open loop with no damping into the fence), and once the hold had
            # a reference, hold the height INERTIALLY through the gap
            if self.state == CLIMBING and self.climb_y0 is not None:
                # mid-climb (longer than tag_timeout -> TAG_LOST -> PAUSED,
                # held): keep counting down and climbing at the throttle and
                # speed it had -- braking to a hold here stalled the 16:41 climb
                self.advance_countdown()
                return self.size_blind_thrust(now, "%s mid-climb" % why)
            if self.size_had_ref:
                if self.size_gap_t0 is None:
                    self.size_gap_t0 = now
                    self.size_gap_h = 0.0
                if (now - self.size_gap_t0).to_sec() <= self.size_gap_max_s:
                    self.size_gap_h += self.imu_vz * self.dt
                    return self.size_damping_only(pid, error_dot, why, self.size_gap_h)
            return self.size_damping_only(pid, error_dot, why)
        self.size_gap_t0 = None
        self.size_gap_h = 0.0
        self.size_blind_since = None
        if self.y_ref is None:
            # E: capture the reference only while about still
            v = (self.imu_vz if self.size_damping != 'vision'
                 else (rate or 0.0) * self.size_distance_nominal)
            if abs(v) > self.size_engage_max_vz:
                return self.size_damping_only(
                    pid, error_dot, "WAITING to capture the reference: moving "
                    "%+.2f m/s (> %.2f)" % (v, self.size_engage_max_vz))
            self.y_ref = y
            self.size_had_ref = True
            self.size_ref_shifts.clear()   # only jumps AFTER the capture count
            if self.approach_enabled and self.approach == APP_IDLE:
                self.set_approach(APP_WAITING, "size hold engaged")
            rospy.loginfo("ibvs_controller: size height hold engaged: holding "
                          "size %.1f px%s (provisional until ALIGNED)", math.exp(y),
                          (" (OptiTrack %.2f m)" % z) if z is not None else "")
        # The reference taken at engagement is PROVISIONAL: off-centre the
        # detector measures another piece of the branch, which on a sloped or
        # tapered branch has another size at the same height (11:41: 287 px
        # along the branch at engagement -> settled 22 cm higher once
        # aligned). Re-capture it once ALIGNED (no jump: the current value).
        while self.size_ref_shifts:
            shift = self.size_ref_shifts.popleft()
            if self.y_ref is not None:
                self.y_ref += shift
                if self.climb_y0 is not None:
                    self.climb_y0 += shift     # the countdown is built on it
                rospy.logwarn("ibvs_controller: size LEVEL JUMP %+.0f %% (detector "
                              "on another piece of the branch) -- reference "
                              "shifted with it, height kept", 100.0 * (math.exp(shift) - 1))
        if not self.size_ref_final and self.state == ALIGNED:
            self.y_ref = y
            self.size_ref_final = True
            self.size_ref_shifts.clear()
            # D: the fence is centred where the hold actually holds
            if z is not None:
                self.size_engage_z = z
            rospy.loginfo("ibvs_controller: size reference re-captured at "
                          "ALIGNED: holding size %.1f px%s", math.exp(y),
                          (" (OptiTrack %.2f m)" % z) if z is not None else "")
        # G: the integral learns at full rate once ALIGNED on the final
        # reference, slower during ALIGN (the provisional one is biased)
        if self.state == ALIGNED and self.size_ref_final:
            weight = 1.0
        elif self.state == ALIGN:
            weight = self.size_align_ki_ratio
        else:
            weight = 0.0
        if self.state == CLIMBING and self.climb_y0 is not None:
            v_exp = self.advance_countdown()
            if self.size_damping != 'vision':
                error_dot = clamp(v_exp - self.imu_vz,
                                  -self.size_damp_max_vz, self.size_damp_max_vz)
            weight = 1.0
        elif self.approach == APP_FAILED and self.climb_y0 is not None:
            # back toward the climb start, gently, from the size actually
            # measured (the countdown setpoint can be far above it)
            if self.size_fail_clip:
                self.size_fail_clip = False
                self.y_ref = min(self.y_ref, y)
            step = self.climb_back_rate * self.dt
            if self.y_ref > self.climb_y0 + step:
                self.y_ref -= step
            weight = 0.0
        error = self.y_ref - y
        if self.climb_y0 is not None:
            # ln(size) error ~ distance error / d: the same gains get 2-3x
            # stiffer near the branch (16:59: 0.39 -> 0.03 -> 0.42 m/s swings,
            # 3.7 N hit). x d/d0 = size0/size -> constant stiffness in metres
            error *= clamp(math.exp(-(y - self.climb_y0)), 0.05, 2.0)
        delta = pid.update(error, error_dot, self.dt, integrate=weight)
        thrust = self.raw_hover_throttle + delta
        if self.state == CLIMBING:
            k = min(1.0, self.dt / 0.5)
            self.size_climb_thr = (thrust if self.size_climb_thr is None else
                                   self.size_climb_thr + k * (thrust - self.size_climb_thr))
        return thrust

    def advance_countdown(self):
        """TIME-TO-CONTACT COUNTDOWN, one control step: ln size_ref = ln size_0
        - ln(1 - t/tau0) (blended start). Returns the expected speed in the
        fused filter's units: d_nom * size_0/size_ref * d(ln size_ref)/dt =
        d_nom / tau0."""
        self.climb_t += self.dt
        tb = self.climb_blend_s
        t = self.climb_t
        t_eff = t * t / (2.0 * tb) if t < tb else t - 0.5 * tb
        t_eff = min(t_eff, self.climb_tau0 - 0.2)
        self.y_ref = self.climb_y0 - math.log(1.0 - t_eff / self.climb_tau0)
        ramp = min(1.0, t / tb) if tb > 0.0 else 1.0
        return ramp * self.size_distance_nominal / self.climb_tau0

    def size_blind_thrust(self, now, why):
        """Blind climb on the size height (STRIKE, or a short size gap while
        CLIMBING): the smoothed climb throttle from just before, corrected so
        the speed stays what it was (IMU speed change since going blind, bias
        from the size). Contact, or the size coming back, ends it."""
        if self.size_blind_since is None:
            self.size_blind_since = now
            self.size_strike_dv = 0.0
        self.size_strike_dv += self.imu_az_corr * self.dt
        base = (self.size_climb_thr if self.size_climb_thr is not None
                else self.hover_throttle_est())
        dv = clamp(self.size_strike_dv, -self.size_damp_max_vz, self.size_damp_max_vz)
        rospy.logwarn_throttle(1.0, "ibvs_controller: SIZE BLIND (%s) -- speed "
                               "change %+.2f m/s in %.1f s blind" % (
                                   why, dv, (now - self.size_blind_since).to_sec()))
        return clamp(base - self.pid_z_size.kd * dv,
                     self.raw_hover_throttle - self.raw_thrust_margin,
                     self.raw_hover_throttle + self.raw_thrust_margin)

    def size_damping_only(self, pid, error_dot, why, gap_h=None):
        """Size hold without a usable size: hover throttle + learned trim +
        damping on the IMU speed (none in 'vision' mode: no size, no rate),
        plus, in a gap after a reference existed, a push back toward the
        height the gap started at (gap_h = integrated IMU height change)."""
        if gap_h is None:
            rospy.logwarn_throttle(
                1.0, "ibvs_controller: HEIGHT FROM SIZE: %s -- hover throttle + "
                     "trim, IMU damping only, PILOT READY" % why)
        else:
            rospy.logwarn_throttle(
                1.0, "ibvs_controller: HEIGHT FROM SIZE: %s -- holding the height "
                     "on the IMU (moved %+.2f m since), PILOT READY" % (why, gap_h))
        delta = pid.update(0.0, error_dot if self.size_damping != 'vision' else 0.0,
                           self.dt, integrate=False)
        if gap_h is not None and self.size_damping != 'vision':
            gap_h = clamp(gap_h, -self.size_gap_max_h, self.size_gap_max_h)
            delta = clamp(delta - self.size_gap_kp * gap_h,
                          -self.raw_thrust_margin, self.raw_thrust_margin)
        return self.raw_hover_throttle + delta

    def push_force_ref(self):
        """PUSH force setpoint [N]: ramped from 0 to push_force_target over
        push_ramp_s, never above half the structural limit."""
        t = (rospy.Time.now() - self.push_started).to_sec()
        ramp = 1.0 if self.push_ramp_s <= 0.0 else min(1.0, t / self.push_ramp_s)
        return min(self.push_force_target * ramp, 0.5 * self.max_contact_force_n)

    def optitrack_safety(self):
        """OptiTrack safety nets on the size height (hold fence, max_height
        ceiling while climbing, push slip check): off with size_fence_m 0 --
        flown as outdoors, OptiTrack only logged. Other height sources: on."""
        return not (self.size_height_active() and self.size_fence_m <= 0.0)

    def fresh_odom_height(self, now):
        """OptiTrack height [m], or None if there is none or it is stale."""
        if (self.last_odom is None or
                (now - self.last_odom_time).to_sec() > self.raw_odom_timeout):
            return None
        return self.last_odom.pose.pose.position.z

    def contact_force_raw(self, a_z):
        """mass * (g * applied_throttle / hover_throttle - a_z) [N]."""
        return self.vehicle_mass * (GRAVITY * self.thrust_applied /
                                    self.hover_throttle_est() - a_z)

    def update_contact(self, now):
        """IMU + thrust contact estimate; True once contact is CONFIRMED.

        force = mass * (g * applied_throttle / hover_throttle - a_z), a_z
        the IMU's upward specific force. In free flight the thrust explains
        what the IMU feels and this is ~0; a branch pushing down on the
        vehicle (impact, or pressing against it) makes it positive. The
        baseline absorbs the IMU scale / hover-trim bias; it is learned while
        hovering (ALIGN / ALIGNED / TAG_LOST) and, on the size climb, until
        contact becomes plausible (contact_plausible), then FROZEN for the
        rest of CLIMBING and STRIKE, so a slowly building push cannot be
        learned away.
        Contact (checked in CLIMBING and STRIKE):
          impact     one raw IMU sample > impact_force_n
          sustained  filtered force > contact_force_n for contact_dwell_s
        Needs no OptiTrack and no camera.
        """
        if self.last_imu is None:
            return False
        f = self.contact_force_raw(self.last_imu.linear_acceleration.z)
        k = min(1.0, self.dt / self.contact_filter_s)
        self.contact_f_filt = (f if self.contact_f_filt is None else
                               self.contact_f_filt + k * (f - self.contact_f_filt))
        if self.contact_baseline is None:
            self.contact_baseline = self.contact_f_filt
        force = self.contact_f_filt - self.contact_baseline
        # NO size gate: contact is only judged in CLIMBING / STRIKE, so while
        # hovering everything the estimate shows is offset and is learned, in
        # both directions. A gate let a baseline caught on the engagement
        # transient stick for the whole flight: at -0.7 N with |force| < 0.3
        # (2026-10-12-18-02-54, pushes read 0.7 N short), at +0.6 N with
        # force < 0.3 (2026-10-13-10-19-27, false contact as the climb began)
        plausible = self.contact_plausible()
        if self.state in (ALIGN, ALIGNED, TAG_LOST) or not plausible:
            self.contact_baseline += (min(1.0, self.dt / self.contact_baseline_s) *
                                      (self.contact_f_filt - self.contact_baseline))
        impact = self.impact_peak
        self.impact_peak = float('-inf')
        self.contact_force = force
        self.contact_hist.append((now, force))

        m = PointStamped()
        m.header.stamp = now
        m.point.x = force
        m.point.y = impact if impact > float('-inf') else float('nan')
        m.point.z = self.thrust_applied
        self.contact_pub.publish(m)

        if max(force, impact) > self.max_contact_force_n:
            self.contact_overload = max(force, impact)
        if self.state not in (CLIMBING, STRIKE) or not plausible:
            self.contact_since = None
            return False
        if impact > self.impact_force_n:
            self.contact_reason = "impact %.1f N" % impact
            return True
        if force > self.contact_force_n:
            if self.contact_since is None:
                self.contact_since = now
            elif (now - self.contact_since).to_sec() >= self.contact_dwell_s:
                self.contact_reason = "pressing %.1f N for %.1f s" % (
                    force, self.contact_dwell_s)
                return True
        else:
            self.contact_since = None
        return False

    def contact_plausible(self):
        """False only early in the size climb: the branch is not close yet
        (size < climb_contact_size_ratio x the climb start). STRIKE and every
        other mode: True."""
        if (self.state != CLIMBING or self.climb_y0 is None or
                not self.size_height_active()):
            return True
        y = self.y_filt
        return (y is not None and
                y - self.climb_y0 >= math.log(self.climb_contact_size_ratio))

    def monitor_gripper(self, desired_roll, desired_pitch):
        """OBSERVE ONLY: flag a possible gripper snap (see snap_gyro_dps) on
        ibvs/gripper and in the log. Never changes state or setpoints."""
        now = rospy.Time.now()
        peak, self.gyro_peak = self.gyro_peak, 0.0
        att = self.current_attitude()
        att_err = (math.degrees(math.hypot(att[0] - desired_roll,
                                           att[1] - desired_pitch))
                   if att is not None else float('nan'))
        if self.state in (PUSH, PERCHED) and self.push_started is not None:
            t_push = (now - self.push_started).to_sec()
            if (self.snap_at is None and t_push >= self.snap_ignore_s and
                    peak >= self.snap_gyro_dps):
                self.snap_at = now
                self.snap_att_err = 0.0
                rospy.loginfo("ibvs_controller: GRIPPER SNAP? roll/pitch rate "
                              "%.0f deg/s %.2f s after contact (observe only)",
                              peak, t_push)
            if self.snap_at is not None and not self.snap_logged:
                if (now - self.snap_at).to_sec() <= 0.5:
                    self.snap_att_err = max(self.snap_att_err, att_err)
                else:
                    self.snap_logged = True
                    rospy.loginfo("ibvs_controller: ...after the snap the attitude "
                                  "was up to %.1f deg off the command for 0.5 s",
                                  self.snap_att_err)
        m = PointStamped()
        m.header.stamp = now
        m.point.x = peak
        m.point.y = att_err
        m.point.z = 1.0 if self.snap_at is not None else 0.0
        self.gripper_pub.publish(m)

    def mean_contact_force(self, now, window_s):
        vals = [f for t, f in list(self.contact_hist)
                if (now - t).to_sec() <= window_s]
        return sum(vals) / len(vals) if vals else 0.0

    def maybe_land_disarm(self):
        """LAND terminal: once centered and low enough, disarm (touchdown).

        Height comes from ODOMETRY ALTITUDE (there is no range sensor), and
        that is a hard dependency: mavros/local_position/odom needs an EKF
        POSITION solution, so with no GPS and no OptiTrack this terminal
        CANNOT fire at all -- the descent then runs until the safety pilot
        takes over. The warning below exists so that is never silent.

        The condition must hold for land_disarm_dwell seconds so a single
        spurious low reading cannot disarm mid-air. The disarm is one-shot
        (self.landed); a fresh ibvs/takeoff or ibvs/start re-arms it.
        """
        if self.landed or not self.disarm_on_land:
            return
        if self.state not in (ALIGN, ALIGNED):
            self._land_ready_since = None
            return

        lateral_error = self.lateral_error_px()
        if lateral_error is None or lateral_error > self.descend_xy_gate_px:
            self._land_ready_since = None
            return

        if self.last_odom is None:
            # Descending (we are centred in ALIGN/ALIGNED) with no altitude
            # source, so the automatic touchdown disarm can never trigger.
            rospy.logwarn_throttle(
                2.0, "ibvs_controller: DESCENDING but no odometry altitude -- "
                     "automatic land disarm CANNOT fire; the safety pilot must "
                     "take over to stop the descent")
            self._land_ready_since = None
            return
        height = self.last_odom.pose.pose.position.z

        if height > self.land_disarm_height:
            self._land_ready_since = None
            return

        now = rospy.Time.now()
        if self._land_ready_since is None:
            self._land_ready_since = now
            return
        if (now - self._land_ready_since).to_sec() < self.land_disarm_dwell:
            return

        self.landed = True
        self.servo_active = False
        rospy.loginfo("ibvs_controller: LANDED (height %.2f m <= %.2f) -- disarming",
                      height, self.land_disarm_height)
        try:
            self.arming_srv(False)
        except rospy.ServiceException as exc:
            rospy.logerr("ibvs_controller: disarm failed: %s", exc)

    def ramp_image_setpoint(self):
        """Image setpoint for the X-Y PIDs: (ref_x, ref_y, d ref_x/dt,
        d ref_y/dt), in the same frame-fraction as t_x / t_y.

        align_ref_rate_px_s 0: the aim point itself (a step, as before).
        Otherwise the setpoint starts where the target is when ALIGN is
        entered and moves to the aim point in a straight line at that many
        px/s. It never lags behind the target: if the target is already
        closer to the aim point, the setpoint jumps to it -- the ramp only
        bounds how fast the error is closed, it never pulls the vehicle back.
        """
        if self.align_ref_rate <= 0.0:
            return self.target_x, self.target_y, 0.0, 0.0
        if self.ref_x is None:
            self.ref_x, self.ref_y = self.t_x, self.t_y
        if (math.hypot(self.target_x - self.t_x, self.target_y - self.t_y) <
                math.hypot(self.target_x - self.ref_x, self.target_y - self.ref_y)):
            self.ref_x, self.ref_y = self.t_x, self.t_y
        gap = math.hypot(self.target_x - self.ref_x, self.target_y - self.ref_y)
        rate = self.align_ref_rate / (self.image_width / 2.0)   # frame-fraction/s
        step = rate * self.dt
        if gap <= step:
            self.ref_x, self.ref_y = self.target_x, self.target_y
            return self.target_x, self.target_y, 0.0, 0.0
        ux = (self.target_x - self.ref_x) / gap
        uy = (self.target_y - self.ref_y) / gap
        self.ref_x += ux * step
        self.ref_y += uy * step
        return self.ref_x, self.ref_y, ux * rate, uy * rate

    def compute_desired_tilt(self):
        """Outer IBVS loop: image error -> desired (roll, pitch) in rad.

            desired_tilt = PID_xy(image error)       (clamped to max_tilt)

        Pure IBVS: the setpoint comes only from where the detection sits in
        the image -- no calibration, no depth, no attitude feedback in THIS
        stage. How the tilt is then delivered to the FCU is publish_setpoint's
        job and depends on ~command_mode (attitude target, or a body rate via
        the kp_att inner loop).

        Outside ALIGN/ALIGNED there is no detection to servo on, so the
        desired tilt is 0 -- LEVEL FLIGHT, actively commanded. Note this is
        NOT the same as commanding a zero body RATE, which under
        IGNORE_ATTITUDE means "hold the current tilt" and is what used to let
        the vehicle keep flying away after a TAG_LOST.
        """
        # Runs (and drives the ALIGN/ALIGNED transitions) only while servoing
        # on a live detection; every other state wants level.
        desired_roll = 0.0
        desired_pitch = 0.0
        # CLIMBING keeps aligning. STRIKE / PUSH / PERCHED fly blind (the
        # target blurs or leaves the image at the very end) and HOLD THE TRIM:
        # the mean tilt commanded over the last second before STRIKE, i.e. the
        # tilt at which the vehicle stood still (current_trim). Plain level (0 deg) was
        # flown in 2026-10-09-12-25-52.bag and dropped the 0.3-0.6 deg the
        # vehicle needs to stand still -> 10-28 cm/s sideways drift, the
        # branch was missed by 28-65 cm in all three strikes.
        if (self.state == STRIKE and self.strike_xy_correct and
                self.t_x is not None and self.last_tag_time is not None and
                (rospy.Time.now() - self.last_tag_time).to_sec() <=
                self.strike_det_timeout_s):
            # target still in sight: keep correcting, but never leave STRIKE
            # because of the error (no ALIGN/ALIGNED logic here)
            return (self.pid_x.update(-(self.target_x - self.t_x), self.t_x_dot, self.dt),
                    self.pid_y.update(-(self.target_y - self.t_y), self.t_y_dot, self.dt))
        if self.state in (STRIKE, PUSH, PERCHED):
            self.pid_x.zero_terms()
            self.pid_y.zero_terms()
            return (clamp(self.strike_trim[0], -self.max_tilt, self.max_tilt),
                    clamp(self.strike_trim[1], -self.max_tilt, self.max_tilt))
        if self.state in (ALIGN, ALIGNED, CLIMBING) and self.t_x is not None:
            # Lateral error as a frame-fraction -- this drives the outer law.
            err_x = self.target_x - self.t_x
            err_y = self.target_y - self.t_y

            # The ALIGN/ALIGNED test, however, is done in real PIXELS:
            # scaling each frame-fraction back out by its own half-dimension
            # recovers the true (possibly non-square) pixel distance, so the
            # threshold means "within N px of the aim point" whatever the
            # resolution.
            error_norm_px, along_px = self.align_errors_px()

            if self.state == ALIGN:
                if (error_norm_px < self.align_tolerance_px and
                        along_px < self.align_along_tolerance_px):
                    if self.aligned_since is None:
                        self.aligned_since = rospy.Time.now()
                    elif (rospy.Time.now() - self.aligned_since).to_sec() >= self.align_dwell_time:
                        self.transition(ALIGNED)
                else:
                    self.aligned_since = None
            elif (error_norm_px > self.align_tolerance_px * self.align_hysteresis or
                  along_px > self.align_along_tolerance_px * self.align_hysteresis):
                self.transition(ALIGN)

            # Axis pairing (this camera is mounted rotated 90 deg from the
            # original down-camera assumption): HORIZONTAL image error drives
            # ROLL, VERTICAL drives PITCH. Polarity per axis is absorbed by
            # image_x_sign / image_y_sign in target_callback. Each PID gets a
            # matched (error, d(error)/dt) pair -- err_x = -t_x, so
            # d(-err_x)/dt = +t_x_dot; err_y = -t_y, so d(err_y)/dt = -t_y_dot.
            # With the setpoint ramp the PIDs see the error to the MOVING
            # setpoint (and its rate in the D term, so a steady ramp is
            # tracked without lag); the ALIGN/ALIGNED test above still uses
            # the true error.
            ref_x, ref_y, ref_dx, ref_dy = self.ramp_image_setpoint()
            desired_roll = self.pid_x.update(self.t_x - ref_x,
                                             self.t_x_dot - ref_dx, self.dt)
            desired_pitch = self.pid_y.update(self.t_y - ref_y,
                                              self.t_y_dot - ref_dy, self.dt)
            self.tilt_hist.append((rospy.Time.now(), desired_roll, desired_pitch))
        else:
            # PIDs not running: clear their debug terms so ibvs/pid_* reads 0
            # instead of holding whatever it last computed while servoing.
            self.pid_x.zero_terms()
            self.pid_y.zero_terms()

        return desired_roll, desired_pitch

    def tilt_to_body_rates(self, desired_roll, desired_pitch, att):
        """RATE mode inner loop: kp_att * (desired_tilt - measured_tilt).

        Only used when ~command_mode is 'rate'. In 'attitude' mode ArduPilot
        runs this loop itself, at 400 Hz with its own tuned gains, so this
        hand-rolled 30 Hz version is not in the path at all.
        """
        if att is None:
            return 0.0, 0.0
        roll, pitch, _yaw = att
        roll_rate = clamp(self.kp_att * (desired_roll - roll),
                          -self.max_body_rate, self.max_body_rate)
        pitch_rate = clamp(self.kp_att * (desired_pitch - pitch),
                           -self.max_body_rate, self.max_body_rate)
        return roll_rate, pitch_rate

    def control_loop(self, _event):
        """Timer callback: one control step, guarded.

        An exception escaping a rospy.Timer callback kills that timer's
        thread for good (the node itself keeps running, so nothing looks
        dead). So every error is caught here, logged WITH its traceback to
        rosout, and replaced by a safe setpoint for this tick; the next tick
        tries the normal step again.
        """
        try:
            self.control_step()
            if self.loop_errors:
                rospy.logwarn("ibvs_controller: control loop recovered after "
                              "%d failed ticks", self.loop_errors)
            self.loop_errors = 0
        except Exception:
            self.loop_errors += 1
            rospy.logerr_throttle(
                1.0, "ibvs_controller: CONTROL LOOP ERROR (%d tick(s) in a row) "
                     "-- sending SAFE setpoint (level, hover throttle). PILOT "
                     "TAKE OVER.\n%s" % (self.loop_errors, traceback.format_exc()))
            self.publish_safe_setpoint()
        self.last_loop_time = rospy.Time.now()

    def watchdog(self, _event):
        """Separate timer: if the control loop has not completed a tick for
        watchdog_timeout_s (it HANGS), send the safe setpoint from here."""
        try:
            stalled = (rospy.Time.now() - self.last_loop_time).to_sec()
            if stalled > self.watchdog_timeout_s:
                rospy.logerr_throttle(
                    1.0, "ibvs_controller: CONTROL LOOP STALLED for %.2f s -- "
                         "sending SAFE setpoint. PILOT TAKE OVER." % stalled)
                self.publish_safe_setpoint()
        except Exception:
            rospy.logerr_throttle(1.0, "ibvs_controller: watchdog error:\n%s"
                                  % traceback.format_exc())

    def publish_safe_setpoint(self):
        """Level attitude + hover throttle (raw: configured + learned trim;
        climb rate: hover_thrust = zero climb rate). Never raises. Respects
        the raw-mode GUID_OPTIONS interlock like the normal path."""
        try:
            if self.raw_mode and not self.raw_thrust_ok():
                return
            if self.raw_mode:
                try:
                    thrust = self.hover_throttle_est()
                except Exception:
                    thrust = self.raw_hover_throttle
            else:
                thrust = self.hover_thrust
            msg = AttitudeTarget()
            msg.header.stamp = rospy.Time.now()
            yaw = 0.0
            if self.last_imu is not None:
                q = self.last_imu.orientation
                yaw = tft.euler_from_quaternion([q.x, q.y, q.z, q.w])[2]
            if self.yaw_setpoint is not None:
                yaw = self.yaw_setpoint
            q = tft.quaternion_from_euler(0.0, 0.0, yaw)
            msg.type_mask = (AttitudeTarget.IGNORE_ROLL_RATE |
                             AttitudeTarget.IGNORE_PITCH_RATE |
                             AttitudeTarget.IGNORE_YAW_RATE)
            msg.orientation.x, msg.orientation.y = q[0], q[1]
            msg.orientation.z, msg.orientation.w = q[2], q[3]
            msg.thrust = thrust
            self.setpoint_pub.publish(msg)
        except Exception:
            rospy.logerr_throttle(1.0, "ibvs_controller: could not send the "
                                  "safe setpoint:\n%s" % traceback.format_exc())

    def control_step(self):
        self.update_state_machine()
        self.update_approach()
        if self.raw_mode and self.height_source == HEIGHT_SIZE:
            # size-growth speed for the fused filter, EVERY tick -- also before
            # engagement, so speed and bias are already right at the switch
            y, rate = self.size_height_measurement(rospy.Time.now())
            self.size_v_valid = y is not None and rate is not None
            # d = d_nom * size_0 / size: during a climb the distance shrinks,
            # and the size growth rate (speed / d) with it -- keep the speed
            # in metres per second of the climb start
            d = self.size_distance_nominal
            if self.size_v_valid and self.climb_y0 is not None:
                d *= clamp(math.exp(-(y - self.climb_y0)), 0.05, 2.0)
            self.size_v_vis = rate * d if self.size_v_valid else 0.0
        thrust = self.compute_thrust()
        # what the motors are actually producing (first-order motor lag), for
        # the IMU + thrust contact estimate
        self.thrust_applied += ((thrust - self.thrust_applied) *
                                min(1.0, self.dt / self.motor_lag_s))
        desired_roll, desired_pitch = self.compute_desired_tilt()
        # Raw mode on an FCU not confirmed at GUID_OPTIONS 8: send NOTHING.
        # Any thrust value is wrong for one of the two meanings, whereas no
        # setpoints makes GUIDED_NOGPS time out (GUID_TIMEOUT) to level with
        # zero climb rate -- the safest thing the FCU can do on its own.
        if not self.raw_mode or self.raw_thrust_ok():
            self.publish_setpoint(desired_roll, desired_pitch, thrust)
        self.publish_debug(desired_roll, desired_pitch, thrust)
        if self.approach_enabled:
            self.monitor_gripper(desired_roll, desired_pitch)
        if self.raw_mode and self.height_source == HEIGHT_SIZE:
            y, _rate = self.size_height_measurement(rospy.Time.now())
            m = PointStamped()
            m.header.stamp = rospy.Time.now()
            m.point.x = self.y_ref if self.y_ref is not None else float('nan')
            m.point.y = y if y is not None else float('nan')
            m.point.z = (self.y_ref - y if self.y_ref is not None and y is not None
                         else float('nan'))
            self.size_height_pub.publish(m)
        if self.mission_mode == MODE_LAND:
            self.maybe_land_disarm()

    def publish_setpoint(self, desired_roll, desired_pitch, thrust):
        """Send the desired tilt to the FCU, as an ANGLE or as a body RATE.

        ATTITUDE mode (~command_mode: attitude, the default) hands the target
        attitude straight to ArduPilot and lets its own attitude controller
        close the loop -- 400 Hz, tuned ATC_* gains, proper feedforward --
        instead of our 30 Hz kp_att P-loop fed by a ~50 Hz IMU topic.
        type_mask ignores the three RATE fields so the quaternion is what
        gets used.

        The quaternion must be NON-ZERO: Copter-Larics-4.3.3's guided mode
        treats an all-zero attitude quaternion as "use body rates" (it routes
        to input_rate_bf_roll_pitch_yaw, see README section 2), so a
        zero-filled orientation would silently select rate control.

        YAW: a quaternion always carries a yaw, and we do not servo yaw. The
        commanded yaw is therefore yaw_setpoint -- latched from the IMU when
        ALIGN is entered, so the vehicle HOLDS the heading it engaged at
        rather than swinging to north (which yaw=0 would command). Outside
        ALIGN/ALIGNED it tracks the current yaw, i.e. never asks for a change.

        RATE mode (~command_mode: rate) is the previous behaviour, kept so the
        two can be compared on the bench without a rebuild. It is also the
        automatic fallback before the first IMU message, since without an
        attitude estimate there is no safe yaw to put in the quaternion.
        """
        msg = AttitudeTarget()
        msg.header.stamp = rospy.Time.now()
        att = self.current_attitude()

        if self.command_mode == CMD_ATTITUDE and att is not None:
            yaw = self.commanded_yaw(att)
            q = tft.quaternion_from_euler(desired_roll, desired_pitch, yaw)
            msg.type_mask = (AttitudeTarget.IGNORE_ROLL_RATE |
                             AttitudeTarget.IGNORE_PITCH_RATE |
                             AttitudeTarget.IGNORE_YAW_RATE)
            msg.orientation.x = q[0]
            msg.orientation.y = q[1]
            msg.orientation.z = q[2]
            msg.orientation.w = q[3]
        else:
            if self.command_mode == CMD_ATTITUDE:
                rospy.logwarn_throttle(
                    5.0, "ibvs_controller: no mavros/imu/data yet -- cannot "
                         "build an attitude target (yaw unknown), falling back "
                         "to zero body rates")
            roll_rate, pitch_rate = self.tilt_to_body_rates(
                desired_roll, desired_pitch, att)
            msg.type_mask = AttitudeTarget.IGNORE_ATTITUDE
            msg.body_rate.x = roll_rate
            msg.body_rate.y = pitch_rate
            msg.body_rate.z = 0.0

        msg.thrust = thrust
        self.setpoint_pub.publish(msg)

    def commanded_yaw(self, att):
        """Yaw that goes into the attitude target [rad].

        yaw_setpoint while servoing (latched on ALIGN entry, so the approach
        holds the heading it engaged at); otherwise the current yaw, which
        asks for no change. None if there is no attitude source yet.
        """
        if self.yaw_setpoint is not None:
            return self.yaw_setpoint
        return att[2] if att is not None else None

    def publish_debug(self, desired_roll, desired_pitch, thrust):
        """Debug topics, published every control tick.

        ibvs/pid_roll, ibvs/pid_pitch  (PointStamped, RADIANS)
            x = P term, y = I term, z = D term -- the individual contributions
            BEFORE the max_tilt clamp, so their sum against max_tilt shows
            when the clamp is active. One topic per axis: there are two
            independent PIDs and a PointStamped only has three slots. Zero
            outside ALIGN/ALIGNED, where the PIDs do not run.

        ibvs/control_angles  (PointStamped, RADIANS)
            x = alpha = roll, y = beta = pitch, z = gamma = yaw -- the
            attitude actually being commanded, AFTER the clamp. In attitude
            mode this is exactly what the published quaternion encodes, so it
            can be plotted straight against mavros/imu/data to read off the
            tracking error. Yaw is the held heading, not a servoed axis.

        ibvs/thrust  (PointStamped, normalized 0..1 climb-rate command)
            x = thrust actually sent in AttitudeTarget.thrust,
            y = the neutral value: hover_thrust (0.5, zero climb rate) in
                thrust_mode 'climb_rate', raw_hover_throttle in 'raw',
            z = x - y: > 0 pushes up, < 0 down. In mission_mode 'hover' z is
            the height-hold PID's correction AFTER its clamp.

        ibvs/pid_z  (PointStamped, thrust units)
            x = P term, y = I term, z = D term of the height-hold PID
            (pid_z, or pid_z_raw in thrust_mode 'raw'), BEFORE its clamp.
            Only non-zero in mission_mode 'hover' with odometry.

        ibvs/height  (PointStamped, METERS)
            x = height setpoint (the RAMPED one, z_ref, while thrust_mode
                'raw' is engaged; hover_height otherwise),
            y = odometry altitude, z = x - y.
            y and z are NaN while there is no odometry (no OptiTrack).
        """
        now = rospy.Time.now()

        for pub, pid in ((self.pid_roll_pub, self.pid_x),
                         (self.pid_pitch_pub, self.pid_y)):
            m = PointStamped()
            m.header.stamp = now
            m.point.x = pid.p_term
            m.point.y = pid.i_term
            m.point.z = pid.d_term
            pub.publish(m)

        ang = PointStamped()
        ang.header.stamp = now
        ang.point.x = desired_roll                        # alpha
        ang.point.y = desired_pitch                       # beta
        yaw = self.commanded_yaw(self.current_attitude())
        ang.point.z = yaw if yaw is not None else 0.0     # gamma
        self.angles_pub.publish(ang)

        th = PointStamped()
        th.header.stamp = now
        th.point.x = thrust
        th.point.y = self.neutral_thrust
        th.point.z = thrust - self.neutral_thrust
        self.thrust_pub.publish(th)

        pz = PointStamped()
        pz.header.stamp = now
        pid_z = self.height_pid() if self.raw_mode else self.pid_z
        pz.point.x = pid_z.p_term
        pz.point.y = pid_z.i_term
        pz.point.z = pid_z.d_term
        self.pid_z_pub.publish(pz)

        h = PointStamped()
        h.header.stamp = now
        h.point.x = self.z_ref if self.z_ref is not None else self.hover_height
        if self.last_odom is not None:
            h.point.y = self.last_odom.pose.pose.position.z
            h.point.z = h.point.x - h.point.y
        else:
            h.point.y = float('nan')
            h.point.z = float('nan')
        self.height_pub.publish(h)


if __name__ == '__main__':
    rospy.init_node('ibvs_controller')
    try:
        IbvsController()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
