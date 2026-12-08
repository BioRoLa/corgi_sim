import rclpy
import math
import os
import yaml

# --- Webots 控制器模組 (用於控制模擬狀態) ---
from controller import Supervisor

# --- [新增] Supervisor 與 TF 相關模組 ---
from rosgraph_msgs.msg import Clock
from corgi_msgs.msg import TriggerStamped
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Quaternion
from geometry_msgs.msg import Vector3
from tf2_ros import TransformBroadcaster
from corgi_msgs.msg import MotorCmdStamped
from corgi_msgs.msg import MotorStateStamped, MotorState
from corgi_msgs.msg import ImuStamped
from corgi_msgs.msg import RobotStateStamped
from corgi_msgs.msg import SimLegContactStamped, SimLegContact

from . import Controller_TB
from .LegModel import LegModel
from . import module_directions


# ABAD joint range, radians. The real mechanism stops at about +/-70 deg; the
# proto now enforces it (minPosition/maxPosition on each *_ABAD motor) and this
# is the matching software guard, so an out-of-range command is reported rather
# than silently absorbed. Override with CORGI_ABAD_LIMIT_DEG.
ABAD_LIMIT_RAD = math.radians(float(os.environ.get("CORGI_ABAD_LIMIT_DEG", "70")))


# Per-leg directions: theta/beta/gamma from the one table the robot bridge also
# reads (corgi_utils/config/module_directions.yaml, CONVENTIONS.md section 5),
# plus the Webots model's own G-joint and motor polarity (webots_model.yaml).
# A bad or missing table raises here, so the driver does not start on guesses.
LEG_CONFIG, LEG_CONFIG_PATH = module_directions.load_leg_config()

class imu:
    def __init__(self, robot, node, basic_time_step=1):
        """imu Group for Robots

        Args:
            robot (_type_): webots robot
            node (_type_): ROS2 node
            basic_time_step (int, optional): _description_. Defaults to 1.
        """
        # sensors: imu gyro ang_vel
        
        # Inertial Measurement Unit
        # Accelerometer in Webots
        # returns acceleration
        try:
            self.sensor_Accelerometer = robot.getDevice("imu")
            self.sensor_Accelerometer.enable(basic_time_step)
        except:
            self.sensor_Accelerometer = None
            print("No IMU Sensor Found")
        
        # Gyro Sensor
        # Gyro in Webots
        # returns angular velocity
        try:
            self.sensor_Gyro = robot.getDevice("ang_vel")
            self.sensor_Gyro.enable(basic_time_step)
        except:
            self.sensor_Gyro = None
            print("No Gyro Sensor Found")
        
        # Accelerometer Sensor
        # InertialUnit in Webots
        # returns quaternion
        try:
            self.sensor_InertialUnit = robot.getDevice("gyro")
            self.sensor_InertialUnit.enable(basic_time_step)
        except:
            self.sensor_InertialUnit = None
            print("No Accelerometer Sensor Found")
        
        # Node setup
        self.__node = node
        # imu publisher
        self.imu_pub = node.create_publisher(
            ImuStamped,
            'imu',
            1000
        )
        
    def get_msg(self, time_stamp = Time(), seq = -1):
        """
        Get imu message
        Args:
            time_stamp (Time, optional): _description_. Defaults to Time().
            seq (int, optional): _description_. Defaults to -1.
        Returns:
            imuStamped: _description_
        """
        # imustamp:
        # Headers header: self-defined header
        # geometry_msgs/Quaternion orientation
        # geometry_msgs/Vector3 angular_velocity
        # geometry_msgs/Vector3 linear_acceleration
        
        msg = ImuStamped()
        msg.header.stamp = time_stamp
        msg.header.seq = seq
        
        if self.sensor_InertialUnit:
            quat = self.sensor_InertialUnit.getQuaternion()
            msg.orientation = Quaternion(x=quat[0], y=quat[1], z=quat[2], w=quat[3])
        if self.sensor_Gyro:
            gyro = self.sensor_Gyro.getValues()
            msg.angular_velocity = Vector3(x=gyro[0], y=gyro[1], z=gyro[2])
        if self.sensor_Accelerometer:
            acc = self.sensor_Accelerometer.getValues()
            msg.linear_acceleration = Vector3(x=acc[0], y=acc[1], z=acc[2])
        return msg

# --- Torque ceilings ---------------------------------------------------------
#
# PROVENANCE (record it here; the previous value had none). Motor is the Haitai
# HT-04 / HT8115-J6 on BOTH the leg and the ABAD, run at 48 V. Datasheet, after
# the stock 6:1 planetary: rated 11 N.m, stall 29.5 N.m, stall current 45 A,
# torque constant 0.7 N.m/A referred to the output (11/16 = 0.69), max speed
# 330 rpm at 48 V.
#
# Gearboxes: the LEG runs the stock 6:1, so the datasheet figures apply as
# printed. The robot's ABAD ALSO runs the stock 6:1 (29.5 N.m stall): the
# 9:1 ABAD gearbox (torque x1.5, speed /1.5) was planned and never installed
# (log S326). MAX_TORQUE_ABAD below keeps that unfitted 9:1 design value as
# the default; set CORGI_MAX_TORQUE_ABAD=29.5 to simulate the installed
# gearbox. The 9:1 value also assumes equal gearbox efficiency.
#
# These are STALL torques, i.e. the absolute ceiling at zero speed. Available
# torque droops with speed: the leg runs ~40-60 rpm during stance, ~15% of its
# 330 rpm no-load, so its realistic ceiling is nearer 25 N.m. Model that with
# CORGI_MAX_TORQUE_LEG if a run needs to be conservative.
#
# The previous shared value of 35.0 was ABOVE the leg's stall torque -- a torque
# the hardware cannot produce at any speed -- and BELOW the ABAD's 9:1 design
# value (it is above the installed 6:1 ABAD's stall too).
MAX_TORQUE_LEG = 29.5     # N.m, HT-04 stall @ 6:1
MAX_TORQUE_ABAD = 44.25   # N.m, unfitted 9:1 design value (29.5 * 9/6)

# Torque-term decomposition, gated the same way CORGI_FOOT_DEBUG gates the
# foot-frame diagnostic: off by default, costing one dict write per motor per
# step when on. Read once at import so the hot path is a bare bool test.
#
# WHY THIS EXISTS: the measured leg demand is 5-8x what the G-SLIP model
# predicts (80-121 N.m against 15.43), and that factor is the single thing
# holding the trot shut -- every template-side and hardware-side lever together
# tolerates only ~1.87x. check_torque_phase.py established WHEN it happens
# (mid-stance, at peak compression, not at touchdown). This establishes WHAT it
# is made of: stiffness*error, damping, or feedforward.
TORQUE_DEBUG = os.environ.get('CORGI_TORQUE_DEBUG', '0') == '1'
TORQUE_DEBUG_PATH = os.environ.get(
    'CORGI_TORQUE_DEBUG_PATH', '/tmp/corgi_torque_terms.csv')

# Per-contact-point provenance: which SOLID touched the ground, per sample.
# Exists because leg A reads 0.65-0.71 contact duty against a commanded 0.43
# while B/C/D sit on design, and the boolean per-module contact cannot say
# whether that is a real footfall or some other collidable body being assigned
# to module A. Off by default; costs one getFromId per ground contact when on.
CONTACT_DEBUG = os.environ.get('CORGI_CONTACT_DEBUG', '0') == '1'
CONTACT_DEBUG_PATH = os.environ.get(
    'CORGI_CONTACT_DEBUG_PATH', '/tmp/corgi_contact_nodes.csv')

# Full-configuration probe (#33 / log S280): log the LOCAL rotation of every
# Solid in the robot's subtree at 20 Hz -- for an endPoint Solid the local
# rotation IS its joint state, which covers the 16 passive foot-arc hinges
# and the five-bar passenger links that have no sensors at all. The sick
# mode's collapse is invisible to every existing capture; this watches the
# unwatched channels. Long-format CSV: t,path,rx,ry,rz,angle. Off by
# default; ~100 supervisor field reads x 20 Hz over the extern-controller
# TCP link when on (expect a slower RTF -- GAIT_SIM keeps windows honest).
JOINT_PROBE = os.environ.get('CORGI_JOINT_PROBE', '0') == '1'
JOINT_PROBE_PATH = os.environ.get(
    'CORGI_JOINT_PROBE_PATH', '/tmp/corgi_joint_probe.csv')
JOINT_PROBE_INTERVAL = 50   # steps at 1 kHz -> 20 Hz

# Apply the dir_beta frame transform to gains AND feedforward torques (the
# torque-only variant is known to over-correct -- see the Torque Frame Mismatch
# note). The transform was reverted 2026-08-08 after measuring WORSE at the
# 35 N.m clamp; the decomposition work has since shown why that judgement was
# confounded: on B/C the un-mirrored terms accidentally CANCEL (corr -0.96),
# suppressing their demand ~3x, so removing the bug un-masks real demand and
# looks bad exactly when the ceiling clips it. This flag exists to re-judge the
# fix with the ceiling raised, where its own dynamics are visible.
#
# DEFAULT ON since 2026-11-13 (CONVENTIONS.md at the top of corgi_ros2_ws):
# one convention above the boundary, and the robot bridge now converts
# torques, velocities and gains the same way (corgi_utils/module_frame.hpp),
# so sim and robot share the plant. CORGI_DIRBETA_TRANSFORM=0 restores the old
# half-conversion; runs either side of the switch are NOT comparable.
DIRBETA_TRANSFORM = os.environ.get('CORGI_DIRBETA_TRANSFORM', '1') == '1'

# G_Joint load probe (2026-10-12). The G joint closes the leg linkage and is
# driven by setPosition with maxTorque 10000 in the proto, so it can carry leg
# load that never appears in the L/R motor torques motor/state reports. The
# sim force plates read ~2x what force_estimation derives from those torques.
# With this on, the G joint's torque feedback is logged ~1/s (sim time) next
# to the L/R applied torques. Off by default; no effect on the dynamics.
G_JOINT_PROBE = os.environ.get('CORGI_G_JOINT_PROBE', '0') == '1'

# G joint model -- CORGI_G_JOINT_MODE, default "gear" since 2026-10-13.
#
# On the robot the foot arc at G sits on a planetary gearbox that keeps it
# tangent to the foot: its angle is a passive, WORKLESS kinematic function of
# the linkage. The proto puts the foot arc on its own body (Empty_Link_Joint_
# G_Ref_*) hinged at G, with SolidReferences closing the five-bar.
#
#   gear    G motor tracks ang_OGF(MEASURED theta) -- the gear's kinematics --
#           and its reaction -tau_G * d(target)/d(phi) is applied at the L/R
#           joints, so the pair does no net work, as a gear. The L/R torques in
#           motor/state then satisfy tau = -J^T F like the robot's; the
#           reaction is internal to the mechanism and is NOT reported.
#   driven  the original: tracks ang_OGF(COMMANDED theta), no reaction. It
#           injects work and fights the linkage whenever the leg deflects --
#           measured 4-7 N.m per leg, and force_estimation's vertical read 0.53
#           of the sim force plates.
#   passive G motor at 0 N.m: the foot arc becomes a free roller on the G pin,
#           so every toe force passes through G -- vertical right (0.87) but
#           plate fz leaked into estimated fx (+/-0.13..0.19).
# Runs in different modes are NOT comparable. CORGI_G_JOINT_PASSIVE (the
# 2026-10-13 switch) still works when MODE is unset: 1 = passive, 0 = driven.
_g_mode = os.environ.get('CORGI_G_JOINT_MODE', '')
if not _g_mode and 'CORGI_G_JOINT_PASSIVE' in os.environ:
    _g_mode = 'passive' if os.environ['CORGI_G_JOINT_PASSIVE'] == '1' else 'driven'
G_JOINT_MODE = _g_mode or 'gear'
if G_JOINT_MODE not in ('gear', 'driven', 'passive'):
    raise ValueError("CORGI_G_JOINT_MODE must be gear, driven or passive, not %r" % G_JOINT_MODE)
G_JOINT_PASSIVE = G_JOINT_MODE == 'passive'
G_JOINT_GEAR = G_JOINT_MODE == 'gear'

# theta linkage stop (S34's "next thing to worry about", built after S53/S56
# showed the B/C "windup" is really the leg folding THROUGH the five-bar
# singularity into an inverted configuration: measured theta passes 17 deg ->
# ~0 -> negative, the Jacobian-mapped joint gains explode with the
# singularity (kp 1 -> 1456 in 30 ms, run2 t=22.7), and everything clips.
# The hardware linkage physically cannot do this -- theta is bounded to
# [17, 160] deg by the mechanism -- so the sim needs the stop the plant has.
#
# The stop torque is applied AFTER the motor torque clamp: a hard stop reacts
# through the structure, not through the motor winding, so the 29.5 N.m
# ceiling does not apply to it. It is distributed to the two leg motors via
# the numerical Jacobian transpose of theta(phi_L, phi_R), so it acts along
# theta only and does no work on beta.
#
# Default OFF: runs with it on are NOT comparable to prior campaigns.
THETA_STOP = os.environ.get('CORGI_THETA_STOP', '0') == '1'
THETA_STOP_MIN = math.radians(float(os.environ.get('CORGI_THETA_STOP_MIN_DEG', '17.0')))
THETA_STOP_MAX = math.radians(float(os.environ.get('CORGI_THETA_STOP_MAX_DEG', '160.0')))
THETA_STOP_K = float(os.environ.get('CORGI_THETA_STOP_K', '500.0'))    # N.m/rad along theta
THETA_STOP_D = float(os.environ.get('CORGI_THETA_STOP_D', '20.0'))     # N.m.s/rad along theta
THETA_STOP_CAP = float(os.environ.get('CORGI_THETA_STOP_CAP', '80.0')) # per-motor |N.m| cap


def resolve_torque_limits():
    """(leg, abad) ceilings in N.m, with env overrides.

    CORGI_MAX_TORQUE_LEG / _ABAD set one joint each. CORGI_MAX_TORQUE sets BOTH
    -- kept because sweep_torque_ceiling.sh drives it to make the clipped demand
    observable, and that experiment wants one knob, not two.

    Raising any of these does NOT model a stronger motor. It is an instrument
    for seeing demand that would otherwise be clipped, and results taken with it
    raised must not be read as "the robot would do this with better hardware".
    """
    both = os.environ.get("CORGI_MAX_TORQUE")
    leg = float(os.environ.get("CORGI_MAX_TORQUE_LEG", both or MAX_TORQUE_LEG))
    abad = float(os.environ.get("CORGI_MAX_TORQUE_ABAD", both or MAX_TORQUE_ABAD))
    return leg, abad


class LegManager:
    def __init__(self, robot, prefix, controller_tb, basic_time_step=1,
                 max_torque_leg=None, max_torque_abad=None,
                 abad_prefix=None, leg_config=None):
        self.prefix = prefix
        self._abad_clamp_warned = False
        # theta linkage stop state (CORGI_THETA_STOP)
        self.prev_theta_meas = None
        self.g_theta_meas = None   # gear mode: measured theta for the G target
        self.g_react_r = self.g_react_l = 0.0
        self._theta_stop_warned = False
        # motor_name -> decomposition tuple, refilled every step by
        # _apply_torque_control. Empty unless CORGI_TORQUE_DEBUG=1.
        self._torque_terms = {}
        self.motors = {}
        self.sensors = {}
        self.tb = controller_tb

        # module_directions.load_leg_config() row; every key is required
        if leg_config is None:
            raise ValueError(f"[{prefix}] LegManager needs its row of the "
                             "direction table (module_directions.load_leg_config)")
        cfg = leg_config
        self.dir_theta    = cfg['theta']
        self.dir_beta     = cfg['beta']
        self.dir_abad     = cfg['gamma']   # ABAD position, velocity and torque
        self.dir_g_beta   = cfg['g_joint_beta']
        self.dir_motor_l  = cfg['motor_l']
        self.dir_motor_r  = cfg['motor_r']
        motor_names = ["L_Motor", "R_Motor"]
        self.prev_pos_l = None
        self.prev_pos_r = None
        self.prev_pos_h = None
        self.prev_vel_l = 0.0
        self.prev_vel_r = 0.0
        self.prev_vel_h = 0.0
        # 當前速度（用於狀態發布，避免重複計算）
        self.current_vel_l = 0.0
        self.current_vel_r = 0.0
        self.current_vel_h = 0.0
        # 扭矩命令存儲（用於發布命令值）
        self.cmd_trq_l = 0.0
        self.cmd_trq_r = 0.0
        self.cmd_trq_h = 0.0
        self.basic_time_step = basic_time_step
        # Per-joint torque ceilings. The leg and ABAD run the SAME motor
        # (Haitai HT-04 / HT8115-J6, 48 V). The ABAD default is the 9:1
        # design value, 1.5x the leg's (44.25 vs 29.5 N.m), but the robot's
        # ABAD runs the stock 6:1 (log S326), so on the hardware both joints
        # share the 29.5 N.m stall; CORGI_MAX_TORQUE_ABAD=29.5 simulates
        # that. The old single shared 35 N.m clamp was 19% too generous on
        # the leg and 21% too tight against the ABAD's 9:1 design value.
        self.max_torque_leg = (MAX_TORQUE_LEG if max_torque_leg is None
                               else float(max_torque_leg))
        self.max_torque_abad = (MAX_TORQUE_ABAD if max_torque_abad is None
                                else float(max_torque_abad))
        self.max_torque = {
            "L_Motor": self.max_torque_leg,
            "R_Motor": self.max_torque_leg,
            "ABAD":    self.max_torque_abad,
        }
        
        for name in motor_names:
            full_name = prefix + name
            sensor_full_name = full_name + "_sensor"
            sensor = robot.getDevice(sensor_full_name)
            if sensor:
                self.sensors[name] = sensor
                sensor.enable(self.basic_time_step)
            motor = robot.getDevice(full_name)
            if motor:
                self.motors[name] = motor
                # 設定為扭矩控制模式
                motor.setPosition(float('inf'))  # 無限位置 = 不使用位置控制
                motor.setVelocity(0.0)           # 初始速度為 0
                motor.enableTorqueFeedback(self.basic_time_step)
                motor.setAvailableTorque(self.max_torque_leg)
        
        # --- ABAD 馬達 (力矩控制) ---
        self.motor_abad = None
        self.sensor_abad = None
        if abad_prefix:
            abad_name = f"{abad_prefix}_ABAD"
            abad_sensor_name = f"{abad_name}_sensor"

            self.sensor_abad = robot.getDevice(abad_sensor_name)
            if self.sensor_abad:
                self.sensors["ABAD"] = self.sensor_abad
                self.sensor_abad.enable(self.basic_time_step)
            else:
                print(f"Warning: 找不到 ABAD 感測器 {abad_sensor_name}")

            self.motor_abad = robot.getDevice(abad_name)
            if self.motor_abad:
                self.motors["ABAD"] = self.motor_abad
                self.motor_abad.setPosition(float('inf'))
                self.motor_abad.setVelocity(0.0)
                self.motor_abad.enableTorqueFeedback(self.basic_time_step)
                self.motor_abad.setAvailableTorque(self.max_torque_abad)
            else:
                print(f"Warning: 找不到 ABAD 馬達 {abad_name}")
        
        # --- G_Joint 被動追蹤 (透過 LegModel) ---
        self.motor_g_joint = None
        self.leg_model = None
        self.G_Offset = None
        try:
            g_joint_name = prefix + "G_Joint"
            g_joint = robot.getDevice(g_joint_name)
            if g_joint:
                self.motor_g_joint = g_joint
                if G_JOINT_PROBE or G_JOINT_GEAR:
                    g_joint.enableTorqueFeedback(self.basic_time_step)
                if G_JOINT_PASSIVE:
                    g_joint.setTorque(0.0)   # leaves position control for good
                self.leg_model = LegModel(sim=True)
                self.leg_model.forward(math.radians(17), 0.0)
                self.G_Offset = self.leg_model['ang_OGF']
        except Exception:
            self.motor_g_joint = None

    # --- ROS <-> module frame: ONE boundary, matched pairs -------------------
    #
    # joint_dir flips the sense of theta/beta between the ROS convention and
    # this module's own frame. Historically that flip was applied to the
    # POSITION command and to the reported STATE, but not to the feedforward
    # TORQUE -- so legs with dir_beta = -1 (B and C) were commanded a mirrored
    # pose while being fed un-mirrored torques. Statically that is invisible
    # (feedforward ~ 0, the kp term dominates); under load it made B and C
    # reach only 63-70% of their commanded beta sweep against A and D's 92-95%,
    # with a ~28 ms phase lag, which yawed the robot ~15-20 deg per speed rung.
    #
    # These three functions are the whole conversion. Add signs HERE, never at
    # a call site.

    def ros_to_module(self, theta, beta):
        """ROS joint angles -> this module's frame. Self-inverse."""
        return theta * self.dir_theta, beta * self.dir_beta

    def module_to_ros(self, theta, beta):
        """This module's frame -> ROS joint angles. Self-inverse."""
        return theta * self.dir_theta, beta * self.dir_beta

    def convert_torque(self, tau_r, tau_l):
        """Convert motor torques between ROS and module frame. Self-inverse.

        NOT a free convention -- forced by ros_to_module. force_control works
        entirely in ROS-convention phi space:
            fc0 = beta_ros + theta - 17deg      fc1 = beta_ros - theta + 17deg
        while the driver drives IK(theta, beta * dir_beta), so for
        dir_beta = -1 the actual motor angles are
            m0 = -beta_ros + theta - 17 = -fc1      m1 = -fc0
        i.e. SWAP AND NEGATE. Equivalently via virtual work: generalized
        forces transform contravariantly, so flipping beta flips tau_beta and
        leaves tau_theta alone.

        Note the swap is between the (r, l) LABELLED PAIR, which is what makes
        this safe despite force_control indexing fc0 as "l" while the driver's
        coupling calls beta+theta-17 the R motor -- both files are internally
        consistent, and the pair swap is the same operation either way.
        """
        self._require_supported_dirs()
        if self.dir_beta < 0:
            tau_r, tau_l = -tau_l, -tau_r
        return tau_r, tau_l

    def convert_gains(self, g_r, g_l):
        """Convert a PD gain pair between ROS and module frame. Self-inverse.

        The gains need the SAME swap as the torques but WITHOUT the negation,
        and missing this is what made the torque-only fix over-correct.

        The module-frame error flips sign along with the angle
        (err_m0 = -err_fc1), so
            tau_m0 = -tau_fc1 = -kp_fc1 * err_fc1 = kp_fc1 * err_m0
        -- the gain that belongs on module motor 0 is the OTHER motor's gain,
        un-negated. A gain is a positive scalar; negating it would invert the
        servo.
        """
        self._require_supported_dirs()
        if self.dir_beta < 0:
            g_r, g_l = g_l, g_r
        return g_r, g_l

    def _require_supported_dirs(self):
        """dir_theta < 0 is not supported and is not used by any leg.

        A theta flip does NOT reduce to a clean swap, because the coupling
        carries a constant +-17 deg offset: m0 = beta - theta - 17 is not
        +-fc0 or +-fc1. It would need its own derivation. All four legs ship
        dir_theta = +1, so fail loudly rather than apply an unverified map.
        """
        if self.dir_theta < 0:
            raise NotImplementedError(
                f"[{self.prefix}] dir_theta < 0 is not supported: the 17 deg "
                "coupling offset breaks the swap mapping; re-derive first.")

    def _apply_torque_control(self, motor_name, cmd_pos, current_pos, current_vel,
                              kp=0.0, kd=0.0, torque_ff=0.0, torque_stop=0.0):
        """使用 PD + feedforward 控制律計算並套用扭矩。"""
        pos_error = cmd_pos - current_pos
        t_stiff = kp * pos_error
        t_damp = kd * (-current_vel)
        torque_cmd = t_stiff + t_damp + torque_ff
        # motor_name is one of L_Motor / R_Motor / ABAD; fall back to the
        # leg (lower) ceiling rather than the ABAD one if it is ever
        # something else, so an unknown joint fails safe.
        lim = self.max_torque.get(motor_name, self.max_torque_leg)
        torque_demand = torque_cmd          # BEFORE the clamp -- see below
        torque_cmd = max(-lim, min(lim, torque_cmd))
        # theta linkage stop: applied AFTER the motor clamp. A hard stop
        # reacts through the structure, not the motor winding, so the motor
        # ceiling does not bound it. Zero unless CORGI_THETA_STOP=1 and the
        # measured theta is outside its linkage range (see set_target).
        torque_cmd += torque_stop

        # Torque decomposition (no-op unless CORGI_TORQUE_DEBUG=1).
        #
        # This is the ONLY place the leg torque exists in full. force_control
        # publishes gains and a feedforward term separately and never forms the
        # sum, so instrumenting there would capture roughly a third of the
        # demand and miss the kp*error term entirely -- which is the one the
        # mid-stance saturation in check_torque_phase.py points at.
        #
        # It is also the only place the UNCLIPPED demand is visible. Everything
        # downstream reads motor/state, which carries the clamped value, and a
        # clipped signal cannot be distinguished from a satisfied one -- the
        # trap that hid the real 80-121 N.m demand for weeks. torque_demand is
        # captured before the clamp precisely so the decomposition does not
        # need the ceiling raised to be readable.
        if TORQUE_DEBUG:
            self._torque_terms[motor_name] = (
                t_stiff, t_damp, torque_ff, torque_demand, torque_cmd,
                pos_error, kp, kd,
            )

        if motor_name in self.motors:
            self.motors[motor_name].setTorque(torque_cmd)

        return torque_cmd, pos_error

    def set_target(self, theta, beta, kp_r=0.0, kp_l=0.0, kd_r=0.0, kd_l=0.0, torque_r=0.0, torque_l=0.0):
        """
        設定腿部目標 - 純扭矩控制
        
        Args:
            theta: 腿部伸展角 (rad)
            beta: 腿部旋轉角 (rad)
            kp_r, kp_l: 位置比例增益
            kd_r, kd_l: 速度阻尼增益
            torque_r, torque_l: 前饋扭矩 (N·m)
        
        控制律:
            τ = kp × (φ_desired - φ_actual) + kd × (-φ̇_actual) + τ_feedforward
        """
        # 限制最小角度
        theta_0 = math.radians(17)
        if theta < theta_0:
            theta = theta_0
        
        # 計算目標馬達角度 (IK)
        cmd_L, cmd_R = self.tb.IK(theta, beta)
        
        # 讀取當前馬達狀態
        pos_r = self.sensors["R_Motor"].getValue()
        pos_l = self.sensors["L_Motor"].getValue()
        alpha = 1  # 低通濾波係數
        
        # 初始化前一時刻的位置
        if self.prev_pos_r is None:
            self.prev_pos_r = pos_r
        if self.prev_pos_l is None:
            self.prev_pos_l = pos_l
        
        # 計算速度 (rad/s) - 使用數值微分
        dt = self.basic_time_step / 1000.0  # 轉換為秒
        vel_r = (pos_r - self.prev_pos_r) / dt
        vel_l = (pos_l - self.prev_pos_l) / dt
        # 速度低通濾波
        vel_r = alpha * vel_r + (1 - alpha) * self.prev_vel_r
        vel_l = alpha * vel_l + (1 - alpha) * self.prev_vel_l
        # 更新歷史位置和速度
        self.prev_pos_r = pos_r
        self.prev_pos_l = pos_l
        self.prev_vel_r = vel_r
        self.prev_vel_l = vel_l
        # 保存當前速度供get_states使用，避免重複計算
        self.current_vel_l = vel_l
        self.current_vel_r = vel_r
        
        # 處理角度連續性（避免 ±π 跳變）
        cmd_R = self._find_closest_phi(cmd_R, pos_r)
        cmd_L = self._find_closest_phi(cmd_L, pos_l)

        # --- theta linkage stop (CORGI_THETA_STOP=1; see module header) ----
        #
        # The hardware five-bar bounds theta to [17, 160] deg; the sim does
        # not, and S53/S56 caught legs folding through the theta ~ 0
        # singularity into inverted configurations while the Jacobian-mapped
        # gains exploded. Model the stop: a stiff spring-damper along theta,
        # engaged only outside the range, mapped to the two motors by the
        # numerical Jacobian transpose of theta(phi_L, phi_R) so it acts on
        # theta and does no work on beta. Computed in the raw sensor frame
        # (dir_motor is 1.0 for every leg motor in webots_model.yaml -- the
        # same assumption _find_closest_phi already makes above).
        tau_stop_r = tau_stop_l = 0.0
        if THETA_STOP:
            try:
                th_meas, _ = self.tb.FK(pos_l, pos_r)
            except Exception:
                th_meas = float("nan")
            if math.isfinite(th_meas):
                if self.prev_theta_meas is None:
                    self.prev_theta_meas = th_meas
                th_dot = (th_meas - self.prev_theta_meas) / dt
                self.prev_theta_meas = th_meas
                G = 0.0
                if th_meas < THETA_STOP_MIN:
                    # push theta back up; damping resists approach, and the
                    # max() keeps the stop from PULLING the leg outward
                    G = max(0.0, THETA_STOP_K * (THETA_STOP_MIN - th_meas)
                            - THETA_STOP_D * th_dot)
                elif th_meas > THETA_STOP_MAX:
                    G = min(0.0, -THETA_STOP_K * (th_meas - THETA_STOP_MAX)
                            - THETA_STOP_D * th_dot)
                if G != 0.0:
                    d_fd = 1e-4
                    try:
                        th_l, _ = self.tb.FK(pos_l + d_fd, pos_r)
                        th_r, _ = self.tb.FK(pos_l, pos_r + d_fd)
                        jl = (th_l - th_meas) / d_fd
                        jr = (th_r - th_meas) / d_fd
                    except Exception:
                        jl = jr = float("nan")
                    if math.isfinite(jl) and math.isfinite(jr):
                        cap = THETA_STOP_CAP
                        tau_stop_l = max(-cap, min(cap, G * jl))
                        tau_stop_r = max(-cap, min(cap, G * jr))
                        if not self._theta_stop_warned:
                            self._theta_stop_warned = True
                            print(f"[{self.prefix}] THETA STOP ENGAGED: "
                                  f"theta {math.degrees(th_meas):.1f} deg, "
                                  f"G {G:.1f}, tau L/R "
                                  f"{tau_stop_l:.1f}/{tau_stop_r:.1f} N.m",
                                  flush=True)

        # --- planetary gear at G (CORGI_G_JOINT_MODE=gear; module header) ---
        # target f = ang_OGF(theta) - offset, with theta MEASURED. The G motor
        # enforces it; this applies its reaction -tau_G * df/dpos to the leg
        # motors so the pair is workless. Raw sensor frame, as the theta stop.
        self.g_react_r = self.g_react_l = 0.0
        if G_JOINT_GEAR and self.motor_g_joint and self.leg_model:
            try:
                th_g, _ = self.tb.FK(pos_l, pos_r)
            except Exception:
                th_g = float("nan")
            if math.isfinite(th_g):
                self.g_theta_meas = th_g
                d_fd = 1e-4
                try:
                    th_l, _ = self.tb.FK(pos_l + d_fd, pos_r)
                    th_r, _ = self.tb.FK(pos_l, pos_r + d_fd)
                    jl = (th_l - th_g) / d_fd
                    jr = (th_r - th_g) / d_fd
                    df = (self._g_target(th_g + d_fd) - self._g_target(th_g - d_fd)) / (2 * d_fd)
                    tau_g = self.motor_g_joint.getTorqueFeedback()
                    if all(math.isfinite(v) for v in (jl, jr, df, tau_g)):
                        self.g_react_l = -tau_g * df * jl
                        self.g_react_r = -tau_g * df * jr
                except Exception:
                    self.g_react_r = self.g_react_l = 0.0

        # trq = kp * (phi_desired - phi_actual) + kd * (-phi_dot_actual) + torque_ff
        trq_r, err_r = self._apply_torque_control(
            "R_Motor", cmd_R, pos_r * self.dir_motor_r, vel_r * self.dir_motor_r,
            kp=kp_r, kd=kd_r, torque_ff=torque_r * self.dir_motor_r,
            torque_stop=tau_stop_r + self.g_react_r
        )
        trq_l, err_l = self._apply_torque_control(
            "L_Motor", cmd_L, pos_l * self.dir_motor_l, vel_l * self.dir_motor_l,
            kp=kp_l, kd=kd_l, torque_ff=torque_l * self.dir_motor_l,
            torque_stop=tau_stop_l + self.g_react_l
        )
        
        # 保存實際套用的扭矩命令 -- the motor's own torque: the gear reaction is
        # internal to the mechanism, so it is applied but not reported
        self.cmd_trq_r = trq_r - self.g_react_r
        self.cmd_trq_l = trq_l - self.g_react_l
        
        # print debug info
        return "".join([f"[{self.prefix}] Target θ: {theta:.3f} rad, β: {beta:.3f} rad | ",
                                      f"Cmd L: {cmd_L:.3f} rad, R: {cmd_R:.3f} rad | ",
                                      f"Pos L: {pos_l:.3f} rad, R: {pos_r:.3f} rad | ",
                                      f"Err L: {err_l:.3f} rad, R: {err_r:.3f} rad | ",
                                      f"Vel L: {vel_l:.3f} rad/s, R: {vel_r:.3f} rad/s | ",
                                      f"Trq L: {trq_l:.3f} Nm, R: {trq_r:.3f} Nm"])
    
    def set_abad(self, gamma, kp=0.0, kd=0.0, torque=0.0):
        """設定 ABAD 馬達目標角度 (力矩控制)
        
        Args:
            gamma: ABAD 角度 (rad)
            kp: 位置比例增益
            kd: 速度阻尼增益
            torque: 前饋扭矩 (N·m)
        """
        if not self.motor_abad or not self.sensor_abad:
            return None

        pos_h = self.sensor_abad.getValue()
        if self.prev_pos_h is None:
            self.prev_pos_h = pos_h

        dt = self.basic_time_step / 1000.0
        alpha = 1
        vel_h = (pos_h - self.prev_pos_h) / dt
        vel_h = alpha * vel_h + (1 - alpha) * self.prev_vel_h

        self.prev_pos_h = pos_h
        self.prev_vel_h = vel_h

        # The ABAD is a LIMITED joint (+/-70 deg, now enforced in the proto), so
        # it must NOT be unwrapped the way the continuously-rotating hip motors
        # are. _find_closest_phi picks whichever 2*pi-equivalent sits nearest the
        # current position, which on a limited joint means a wound-up ABAD gets
        # FOLLOWED round instead of pulled back -- exactly what let the joints
        # spin through full circles on 2026-08-14 while the logged angles still
        # looked plausible. Command the angle as given, and clamp.
        gamma_target = gamma * self.dir_abad
        if abs(gamma_target) > ABAD_LIMIT_RAD:
            # Print once per leg rather than at 1 kHz. The point is to make an
            # impossible command VISIBLE -- silently clamping is how a pose the
            # hardware cannot reach ends up in a result table.
            if not self._abad_clamp_warned:
                self._abad_clamp_warned = True
                print(f"[{self.prefix}] ABAD command "
                      f"{math.degrees(gamma_target):+.1f} deg is outside the "
                      f"+/-{math.degrees(ABAD_LIMIT_RAD):.0f} deg range; "
                      f"clamping. The hardware cannot reach this pose.",
                      flush=True)
            gamma_target = math.copysign(ABAD_LIMIT_RAD, gamma_target)
        trq_h, _ = self._apply_torque_control(
            "ABAD", gamma_target, pos_h, vel_h,
            kp=kp, kd=kd, torque_ff=torque * self.dir_abad
        )

        self.current_vel_h = vel_h * self.dir_abad
        self.cmd_trq_h = trq_h * self.dir_abad
    
    def update_g_joint(self, theta, beta):
        """根據 theta/beta 更新 G_Joint 被動追蹤
        
        Args:
            theta: 腿部伸展角 (rad)
            beta: 腿部旋轉角 (rad)
        """
        if G_JOINT_PASSIVE:
            return
        if G_JOINT_GEAR:
            # the gear follows the linkage the leg is actually in
            if self.motor_g_joint and self.leg_model and self.g_theta_meas is not None:
                self.motor_g_joint.setPosition(self._g_target(self.g_theta_meas))
            return
        if self.motor_g_joint and self.leg_model:
            self.leg_model.theta = theta
            self.leg_model.beta = beta * self.dir_g_beta
            self.leg_model.calculate()
            g_joint_target = self.leg_model['ang_OGF'] - self.G_Offset
            self.motor_g_joint.setPosition(g_joint_target)
    
    def _g_target(self, theta):
        """G joint angle the foot-arc gear holds at linkage angle theta."""
        self.leg_model.theta = theta
        self.leg_model.beta = 0.0
        self.leg_model.calculate()
        return self.leg_model.ang_OGF - self.G_Offset

    def _find_closest_phi(self, phi_target, phi_current):
        """
        找到最接近的等價角度（處理 2π 週期性）
        """
        diff = (phi_target - phi_current + math.pi) % (2 * math.pi) - math.pi
        return phi_current + diff
      
    def get_states(self):
        pos_l = self.sensors["L_Motor"].getValue()
        pos_r = self.sensors["R_Motor"].getValue()
        pos_h = self.sensor_abad.getValue() * self.dir_abad if self.sensor_abad else 0.0
        
        msg = MotorState()
        theta, beta = self.module_to_ros(*self.tb.FK(pos_l, pos_r))
        msg.theta = float(theta)
        msg.beta = float(beta)
        msg.gamma = float(pos_h)
        
        # 直接使用控制器中計算的速度（已經過濾波）
        #
        # Velocities cross the same frame boundary as the torques below and
        # transform by the SAME map (they are the time-derivative of the phi
        # mapping: m0 = -fc1 implies vel_m0 = -vel_fc1). This line was missed
        # when the transform boundary was built: force_control ingests these
        # as its module-frame phi_vel and feeds them into vel_fb/acc_fb, the
        # B_joint damping coupling, and the friction-compensation sign logic
        # -- so under the transform B/C ran with honest positions, torques
        # and gains but wrong-frame velocities, which surfaced as their 2.5x
        # demand surplus (log S58). Same shape as every dir_beta bug so far.
        #
        # NOTE (corrected 2026-08-20, log S89 lean thread): velocity_h is
        # NOT raw -- set_abad already publishes it through dir_abad
        # (current_vel_h = vel_h * dir_abad, since a85a0bb 2026-04-15), the
        # same frame as pos_h below. The previous claim here that it was
        # "published RAW" was written in 8769650 without checking set_abad;
        # the S60 caveat built on it is retired. No frame inconsistency has
        # existed on the ABAD velocity path in any campaign.
        if DIRBETA_TRANSFORM:
            rep_vr, rep_vl = self.convert_torque(self.current_vel_r,
                                                 self.current_vel_l)
        else:
            rep_vr, rep_vl = self.current_vel_r, self.current_vel_l
        msg.velocity_l = float(rep_vl)
        msg.velocity_r = float(rep_vr)
        msg.velocity_h = float(self.current_vel_h)
        
        # 發布扭矩命令值（命令扭矩，而非回饋）
        #
        # Both ends of the boundary move together: raw when the command path
        # is raw, converted back (the transform is self-inverse) when
        # CORGI_DIRBETA_TRANSFORM=1 applies it on the way in. Reporting raw
        # under the transform would compare A/D's R motor against B/C's L
        # motor in every downstream diagnostic.
        if DIRBETA_TRANSFORM:
            rep_r, rep_l = self.convert_torque(self.cmd_trq_r, self.cmd_trq_l)
        else:
            rep_r, rep_l = self.cmd_trq_r, self.cmd_trq_l
        msg.torque_r = float(rep_r)
        msg.torque_l = float(rep_l)
        msg.torque_h = float(self.cmd_trq_h)
        return msg
    
class CorgiDriver:
    def init(self, webots_node, properties):

        # 1. set webot
        # get webot robot
        self.__robot = webots_node.robot
        self.__timestep = int(self.__robot.getBasicTimeStep())

        # paused flag
        self.has_paused = False

        # 2. init ros2 node
        # 先檢查是否已經 init 過，避免重複報錯
        if not rclpy.ok():
            rclpy.init(args=None)
            
        # 建立名為 corgi_driver 的節點
        self.__node = rclpy.create_node('corgi_driver_internal')
        
        # 取得自己在 Webots 中的節點 (需要 World 裡 supervisor=TRUE)
        self.__self_node = self.__robot.getSelf()
        
        # 建立 /clock 發布器
        self.ros_time_msg = Time()
        self.clock_pub = self.__node.create_publisher(Clock, 'clock', 1000)
        
        # 建立 TF 廣播器 (讓 Rviz 知道機器人在哪)
        self.tf_broadcaster = TransformBroadcaster(self.__node)
        # Body linear velocity, WORLD frame, ground truth, on the /tf tick.
        # corgi_mpc reads it with state_source:=sim_driver.
        self.body_velocity_pub = self.__node.create_publisher(
            Vector3, 'sim/body/velocity', 10)
        
        # Fixed PID parameters (not using ROS2 parameter)
        # TUNED Params — updated from PID sweep 2026-06-29
        self.KP = 120.0      # leg (theta/beta) proportional gain
        self.KI = 0.0
        self.KD = 1.75       # leg derivative gain
        self.GAMMA_KP = 150.0  # abad gamma proportional gain
        self.GAMMA_KD = 1.75   # abad gamma derivative gain
        self.max_torque_leg, self.max_torque_abad = resolve_torque_limits()
        self.trq_feedforward = 0  # N·m 前饋扭矩
        
        # 3. initialize Legs (directions: module_directions.load_leg_config)
        self.legs = {
            leg_id: LegManager(
                self.__robot,
                f"{leg_id}_Module_",
                Controller_TB.Controller_TB(theta_0=math.radians(17)),
                basic_time_step=self.__timestep,
                max_torque_leg=self.max_torque_leg,
                max_torque_abad=self.max_torque_abad,
                abad_prefix=leg_id,
                leg_config=LEG_CONFIG[leg_id],
            )
            for leg_id in ('A', 'B', 'C', 'D')
        }
        # Announce the ceilings. NOTE: this does NOT reach ramp_ctl.log --
        # the Webots driver's output is not captured by that harness -- so do
        # not rely on it to tell you which limits a run used.
        #
        # The trustworthy check is the DUMP ITSELF: a clamped run's max |tau|
        # equals the ceiling exactly (29.500 / 44.250 here). Stamping the env
        # values into the dump instead would be worse than useless -- that is
        # precisely the S28 failure, where the variable was set and the driver
        # ignored it, so the metadata would have recorded a lie.
        # Label each ceiling by whether it is the module default or an env
        # override, so an override (e.g. ABAD 29.5 = the installed 6:1 stall)
        # is not printed under the 9:1 design-intent label.
        leg_label = ("6:1 default" if self.max_torque_leg == MAX_TORQUE_LEG
                     else "override")
        abad_label = ("9:1 design default"
                      if self.max_torque_abad == MAX_TORQUE_ABAD
                      else "override")
        self.__node.get_logger().info(
            f"Torque ceilings: leg {self.max_torque_leg:.2f} N.m ({leg_label}), "
            f"ABAD {self.max_torque_abad:.2f} N.m ({abad_label}) "
            f"[defaults = HT-04 stall @ 48 V; env CORGI_MAX_TORQUE / _LEG / _ABAD]")
        self.__node.get_logger().warn(
            "G JOINT MODE %s (CORGI_G_JOINT_MODE; default gear since 2026-10-13: "
            "foot-arc planetary with a workless reaction on L/R). Runs in "
            "different modes are NOT comparable." % G_JOINT_MODE.upper())
        self.__node.get_logger().info(
            "Leg module directions (shared with the robot bridge): %s  %s" % (
                LEG_CONFIG_PATH, "  ".join(
                    "%s theta %+.0f beta %+.0f gamma %+.0f" % (
                        leg, c['theta'], c['beta'], c['gamma'])
                    for leg, c in sorted(LEG_CONFIG.items()))))
        if DIRBETA_TRANSFORM:
            self.__node.get_logger().warn(
                "DIR_BETA TRANSFORM ON (default since 2026-11-13, CONVENTIONS.md): "
                "gains swapped, torques swapped+negated on dir_beta=-1 legs; "
                "reported torques converted back. Runs are NOT comparable to "
                "any untransformed campaign.")
        else:
            self.__node.get_logger().warn(
                "DIR_BETA TRANSFORM OFF (CORGI_DIRBETA_TRANSFORM=0): LEGACY "
                "half-conversion -- B/C positions mirrored, torques and gains "
                "not. Matches neither the convention nor the robot bridge.")
        if THETA_STOP:
            self.__node.get_logger().warn(
                "THETA LINKAGE STOP ON: theta bounded to [%.1f, %.1f] deg, "
                "K=%.0f D=%.0f cap=%.0f N.m/motor, applied outside the motor "
                "clamp. Runs are NOT comparable to unstopped campaigns." % (
                    math.degrees(THETA_STOP_MIN), math.degrees(THETA_STOP_MAX),
                    THETA_STOP_K, THETA_STOP_D, THETA_STOP_CAP))

        # 4. initialize IMU
        self.imu_sensor = imu(self.__robot, self.__node, basic_time_step=self.__timestep)
        
        # 5. Motor Command Subscriber
        self.motor_sub = self.__node.create_subscription(
            MotorCmdStamped,
            'motor/command',
            self.cb_motor,
            1
        )
        # Latest received command
        self.latest_command = None
        
        
        # Default position when no message received
        self.default_theta = 0.0
        self.default_beta = 0.0
        self.default_gamma = 0.0
        
        # ROS Control Mode Flag
        # motor state publisher
        self.motor_state_pub = self.__node.create_publisher(
            MotorStateStamped,
            'motor/state',
            1
        )
        
        # FSM publisher
        self.fsm_pub = self.__node.create_publisher(
            RobotStateStamped,
            'robot/state',
            1
        )

        # Contact state publisher
        self.contact_pub = self.__node.create_publisher(
            SimLegContactStamped,
            'sim/leg_contact',
            1000
        )
        # Body odometry publisher (Supervisor ground truth).
        #
        # Nothing downstream could measure body speed: the driver published
        # imu, clock, motor/state, robot/state and sim/leg_contact, and
        # ImuStamped carries only linear_acceleration -- integrating that over
        # a 9.5 s speed ramp drifts too far to trust. So flight fraction was
        # the only available proxy for "is the robot running at the speed the
        # template was solved for", and the ramp's actual speed profile was
        # unverified.
        #
        # pose is in the odom (world) frame; twist is in base_link, per the
        # nav_msgs/Odometry convention. Prefer differencing pose.position.x
        # for a headline speed -- it is the least-processed quantity and is
        # immune to any body-frame rotation mistake.
        self.base_odom_pub = self.__node.create_publisher(
            Odometry,
            'sim/base_odom',
            1000
        )
        # CENTRE-OF-MASS ground truth, for alpha. Added 2026-08-22 (log S180).
        #
        # WHY IT IS SEPARATE FROM base_odom. alpha -- the touchdown velocity
        # angle, Lu & Lin's third G-SLIP state -- was measured for the first
        # time in S167 at 43.8 deg against the model's 5-25. That number is
        # BODY-ORIGIN velocity differentiated from position, and S115 measured
        # 17.9-33.8 deg of peak-to-peak pitch, which contaminates it: the model's
        # alpha belongs to a point mass, and the body origin is not the CoM of a
        # massless-leg abstraction. The MEDIAN is robust (pitch is ~zero-mean
        # over a stride); the SPREAD is not, and the spread -- p16-p84 of 51 deg
        # -- is the half that would decide whether a basin computed around a
        # fixed point means anything against our distribution.
        #
        # getCenterOfMass() returns the world-frame CoM of this node AND its
        # descendants, i.e. it moves with the legs, which is exactly what the
        # body origin cannot represent.
        #
        # TWIST IS LEFT ZERO ON PURPOSE. Webots has no getCenterOfMassVelocity,
        # and touchdown_velocity_angle.py already differentiates position with a
        # central difference rather than reading the twist columns -- the twist
        # offsets in a `topic echo --csv` of Odometry depend on the 36-element
        # covariance blocks, and getting that index wrong yields a plausible
        # wrong number rather than an error. Same treatment here.
        #
        # OFF BY DEFAULT so every existing campaign stays bit-identical: this
        # adds one Supervisor read per odom tick, and the config of record has
        # been bitten five times by things that defaulted differently.
        self._publish_com = os.environ.get('CORGI_PUBLISH_COM', '0') == '1'
        self.com_odom_pub = self.__node.create_publisher(
            Odometry,
            'sim/com_odom',
            1000
        )
        # PROOF OF INTENT, from the run's own log. A campaign that meant to
        # measure alpha on the CoM and silently ran without it would produce a
        # body-origin answer that looks exactly like the right one -- which is
        # how S28 lost nine runs to a stale driver. The assert is greppable.
        self.__node.get_logger().warn(
            f"COM PUBLISH: {'ON' if self._publish_com else 'off'} "
            f"(sim/com_odom, CORGI_PUBLISH_COM)")
        # Contact detection: getContactPoints(includeDescendants=True) every 100 steps,
        # result assigned via nearest-module (not quadrant) to avoid cross-boundary bleed.
        self._contact_cache = set()
        # Contact points are refreshed every N simulation steps. At 100 (1 ms
        # step => every 100 ms) a 267 ms hop stride got only ~2.7 contact
        # updates, and its 157 ms flight phase about 1.6 samples -- so whether
        # a flight phase registered at all was close to chance. Measured flight
        # fraction swung between 0% and 36% on identical controller settings,
        # which was mistaken for gait instability.
        #
        # 10 gives ~27 samples per stride, enough to resolve a 43/57 duty
        # split. The refresh calls getContactPoints() on the supervisor, but
        # the per-call loop is only ~12 points; the simulation is dominated by
        # the 300k-triangle mesh physics, not by this.
        self._contact_update_interval = int(
            os.environ.get('CORGI_CONTACT_INTERVAL', '10'))
        # Odometry is sampled on the same interval as contact so the two line
        # up in time -- reading speed against flight phase per stride is the
        # whole point of publishing it.
        self._odom_update_interval = int(
            os.environ.get('CORGI_ODOM_INTERVAL',
                           str(self._contact_update_interval)))
        # Torque CSV rate, decoupled from contact. Historically the torque
        # log sampled on _contact_update_interval, so the event scheduler's
        # CORGI_CONTACT_INTERVAL=1 would silently make the torque CSV 1 kHz
        # (10x) and break every ~100 Hz-calibrated analyser. Unset, this
        # follows the contact interval -- bit-identical to before it
        # existed; the scheduler campaign sets it to 10.
        self._torque_update_interval = int(
            os.environ.get('CORGI_TORQUE_INTERVAL',
                           str(self._contact_update_interval)))
        # Torque decomposition sink, opened lazily on the first sampled step so
        # a run with CORGI_TORQUE_DEBUG unset never touches the filesystem.
        self._torque_fh = None
        # Contact-provenance sink, same lazy pattern (CORGI_CONTACT_DEBUG=1).
        self._contact_debug_fh = None
        # Full-configuration probe sink + node cache (CORGI_JOINT_PROBE=1),
        # same lazy pattern -- see log_joint_probe.
        self._joint_probe_fh = None
        self._joint_probe_nodes = None
        # Module hip positions in robot body frame: A front-left, B front-right, C rear-right, D rear-left
        self._MODULE_XY = {'A': (0.255, 0.12), 'B': (0.255, -0.12),
                           'C': (-0.255, -0.12), 'D': (-0.255, 0.12)}

        # Foot-frame diagnostic (see log_foot_frame). PROTO-internal DEF nodes
        # are reachable from the PROTO's own controller via getFromProtoDef;
        # getFromDef is the fallback for a non-opaque scene tree.
        # DO NOT use the *_FOOT DEFs here. They label DIFFERENT BODIES on
        # different legs: A_FOOT is a real mesh (DEF F_R) partway up the leg,
        # while B/C/D_FOOT are empty reference links
        # ("Empty_Link_Joint_G_Ref_<X>_Module") 81 mm lower down. Comparing
        # them across legs invents a ~40 mm fore-aft offset and a ~30% swing
        # sensitivity difference on leg A that do not exist -- both were chased
        # as a hardware fault before the proto was read.
        #
        # *_WHEEL_R / *_WHEEL_L exist consistently on all four legs, so take
        # their midpoint: comparable by construction, and close to the contact.
        self._foot_debug = os.environ.get('CORGI_FOOT_DEBUG', '0') == '1'
        self._foot_nodes = {}
        if self._foot_debug:
            for leg_id in ('A', 'B', 'C', 'D'):
                pair = []
                for side in ('R', 'L'):
                    node = None
                    for getter in (
                        lambda n: self.__self_node.getFromProtoDef(n),
                        lambda n: self.__robot.getFromDef(n),
                    ):
                        try:
                            node = getter(f'{leg_id}_WHEEL_{side}')
                        except Exception:
                            node = None
                        if node is not None:
                            break
                    pair.append(node)
                self._foot_nodes[leg_id] = pair if all(pair) else None
            found = [k for k, v in self._foot_nodes.items() if v is not None]
            self.__node.get_logger().info(
                f"[FootFrame] debug on; resolved wheel pairs: {found}")

        # Initialize loop counter
        self.loop_counter = 0

        # --- Experiment Mode ---
        self.experiment_mode = os.environ.get('CORGI_EXPERIMENT_MODE', '0') == '1'
        self.support_box_removed = False
        self._support_box_removed_step = -1  # skip contact for 1 step after removal

        if self.experiment_mode:
            self.__node.get_logger().info("[Experiment Mode] Skipping initial pause. Subscribing to /trigger for support box removal.")
            # Subscribe to /trigger to remove the support box when experiment starts
            self.trigger_sub = self.__node.create_subscription(
                TriggerStamped,
                'trigger',
                self._experiment_trigger_cb,
                10
            )
        else:
            # Normal mode: pause simulation at the beginning
            self.__robot.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
        
        container_id = os.environ.get('HOSTNAME', 'Unknown')
        domain_id = os.environ.get('ROS_DOMAIN_ID', '???')
        self.__node.get_logger().info(f"Driver Initialized! Connected from Container: {container_id} (Domain: {domain_id})")
        
    def _experiment_trigger_cb(self, msg):
        """[Experiment Mode] Remove support box when trigger is enabled."""
        if msg.enable and not self.support_box_removed:
            try:
                box_node = self.__robot.getFromDef('SUPPORT_BOX')
                if box_node:
                    box_node.remove()
                    self.support_box_removed = True
                    self._support_box_removed_step = self.loop_counter
                    self.__node.get_logger().info(
                        "[Experiment Mode] Support box removed! Robot is now free-standing."
                    )
                else:
                    self.__node.get_logger().warn(
                        "[Experiment Mode] DEF SUPPORT_BOX not found in world."
                    )
            except Exception as e:
                self.__node.get_logger().error(
                    f"[Experiment Mode] Failed to remove support box: {e}"
                )

    # Motor Command callback
    def cb_motor(self, msg):
        """
        當收到 C++ 發來的 MotorCmdStamped 時觸發
        """
        self.ros_control_active = True # 標記：開始使用 ROS 控制
        
        # 1. 解析訊息（包含 PD 增益、前饋扭矩、及 ABAD gamma）
        CMDS = {
            "A_Theta": msg.module_a.theta, 
            "A_Beta": msg.module_a.beta,
            "A_Gamma": msg.module_a.gamma,
            "A_kp_r": msg.module_a.kp_r,
            "A_kp_l": msg.module_a.kp_l,
            "A_kp_h": msg.module_a.kp_h,
            "A_kd_r": msg.module_a.kd_r,
            "A_kd_l": msg.module_a.kd_l,
            "A_kd_h": msg.module_a.kd_h,
            "A_torque_r": msg.module_a.torque_r,
            "A_torque_l": msg.module_a.torque_l,
            "A_torque_h": msg.module_a.torque_h,
            
            "B_Theta": msg.module_b.theta, 
            "B_Beta": msg.module_b.beta,
            "B_Gamma": msg.module_b.gamma,
            "B_kp_r": msg.module_b.kp_r,
            "B_kp_l": msg.module_b.kp_l,
            "B_kp_h": msg.module_b.kp_h,
            "B_kd_r": msg.module_b.kd_r,
            "B_kd_l": msg.module_b.kd_l,
            "B_kd_h": msg.module_b.kd_h,
            "B_torque_r": msg.module_b.torque_r,
            "B_torque_l": msg.module_b.torque_l,
            "B_torque_h": msg.module_b.torque_h,
            
            "C_Theta": msg.module_c.theta, 
            "C_Beta": msg.module_c.beta,
            "C_Gamma": msg.module_c.gamma,
            "C_kp_r": msg.module_c.kp_r,
            "C_kp_l": msg.module_c.kp_l,
            "C_kp_h": msg.module_c.kp_h,
            "C_kd_r": msg.module_c.kd_r,
            "C_kd_l": msg.module_c.kd_l,
            "C_kd_h": msg.module_c.kd_h,
            "C_torque_r": msg.module_c.torque_r,
            "C_torque_l": msg.module_c.torque_l,
            "C_torque_h": msg.module_c.torque_h,
            
            "D_Theta": msg.module_d.theta, 
            "D_Beta": msg.module_d.beta,
            "D_Gamma": msg.module_d.gamma,
            "D_kp_r": msg.module_d.kp_r,
            "D_kp_l": msg.module_d.kp_l,
            "D_kp_h": msg.module_d.kp_h,
            "D_kd_r": msg.module_d.kd_r,
            "D_kd_l": msg.module_d.kd_l,
            "D_kd_h": msg.module_d.kd_h,
            "D_torque_r": msg.module_d.torque_r,
            "D_torque_l": msg.module_d.torque_l,
            "D_torque_h": msg.module_d.torque_h,
        }
        # Update latest command
        self.latest_command = CMDS.copy()
        
    def execute_motor(self):
        
        # Use latest_command if available, otherwise do nothing (motors will keep their state).
        cmd = self.latest_command

        if cmd:
            # 處理四腿目標（使用固定 PID 參數）
            motor_debug_msg = "\n"
            for leg_id in ('A', 'B', 'C', 'D'):
                leg = self.legs[leg_id]
                # Position AND torque cross the same boundary together. They
                # used to disagree: the pose was mirrored for dir_beta = -1
                # legs while the feedforward torque was not.
                # NOTE: convert_torque / convert_gains are applied under
                # CORGI_DIRBETA_TRANSFORM, ON by default since 2026-11-13
                # (=0 for the legacy plant). History: adopted
                # 2026-08-08, measured worse at the 35 N.m clamp, reverted.
                # The 2026-08-17 decomposition showed that judgement was
                # confounded -- on B/C the un-mirrored terms accidentally
                # cancel (corr -0.96), so the bug SUPPRESSES their demand ~3x
                # and the fix un-masks it, which looks bad exactly when the
                # ceiling clips. It also measured the bug's positional
                # signature directly: left legs fly at beta ~ -9 deg against
                # right legs ~ -1 deg on identical commands. The flag exists to
                # re-judge the fix with the ceiling raised.
                # See [[Torque Frame Mismatch — dir_beta vs Feedforward]].
                theta, beta = leg.ros_to_module(cmd[f"{leg_id}_Theta"],
                                                cmd[f"{leg_id}_Beta"])
                kp_r, kp_l = cmd[f"{leg_id}_kp_r"], cmd[f"{leg_id}_kp_l"]
                kd_r, kd_l = cmd[f"{leg_id}_kd_r"], cmd[f"{leg_id}_kd_l"]
                tq_r = cmd[f"{leg_id}_torque_r"] + self.trq_feedforward
                tq_l = cmd[f"{leg_id}_torque_l"] + self.trq_feedforward
                if DIRBETA_TRANSFORM:
                    # Gains swap without negating; torques swap AND negate.
                    # Both together -- torque-only is known to over-correct.
                    kp_r, kp_l = leg.convert_gains(kp_r, kp_l)
                    kd_r, kd_l = leg.convert_gains(kd_r, kd_l)
                    tq_r, tq_l = leg.convert_torque(tq_r, tq_l)
                motor_debug_msg += leg.set_target(
                    theta, beta,
                    kp_r, kp_l,
                    kd_r, kd_l,
                    tq_r, tq_l,
                )
                leg.set_abad(
                    cmd[f"{leg_id}_Gamma"],
                    cmd[f"{leg_id}_kp_h"],
                    cmd[f"{leg_id}_kd_h"],
                    cmd[f"{leg_id}_torque_h"],
                )
                leg.update_g_joint(theta, beta)
                motor_debug_msg += "\n"
            
            # 顯示扭矩控制參數（使用固定 PID 值）
            self.__node.get_logger().debug(
                motor_debug_msg
            )

        else:
            # If no command has ever been received, set to default position
            for leg_id in ('A', 'B', 'C', 'D'):
                leg = self.legs[leg_id]
                theta, beta = leg.ros_to_module(self.default_theta,
                                                self.default_beta)
                leg.set_target(
                    theta, beta,
                    self.KP, self.KP,
                    self.KD, self.KD,
                    0.0, 0.0,
                )
                leg.set_abad(self.default_gamma, self.GAMMA_KP, self.GAMMA_KD, 0.0)
    
    def pub_tf(self):
        # B. 發布 TF (完美的里程計)
        if self.__self_node:
            # 取得絕對位置 (X, Y, Z)
            pos = self.__self_node.getPosition()
            # getVelocity is a Webots round trip every step (slow from WSL),
            # so only when something listens. [vx, vy, vz, wx, wy, wz], world.
            if self.body_velocity_pub.get_subscription_count() > 0:
                vx, vy, vz = self.__self_node.getVelocity()[:3]
                self.body_velocity_pub.publish(Vector3(x=vx, y=vy, z=vz))
            # 取得旋轉 (Axis-Angle: [x, y, z, angle])
            rot_field = self.__self_node.getField("rotation")
            if rot_field:
                rot = rot_field.getSFRotation()
                # 將 Axis-Angle 轉換為 Quaternion (x, y, z, w)
                half_angle = rot[3] / 2
                sin_half = math.sin(half_angle)
                
                t = TransformStamped()
                # ros_time_msg = Time()
                t.header.stamp = self.ros_time_msg
                t.header.frame_id = "odom"       # 父座標 (世界)
                t.child_frame_id = "base_link"   # 子座標 (機器人本體)
                
                t.transform.translation.x = pos[0]
                t.transform.translation.y = pos[1]
                t.transform.translation.z = pos[2]
                
                # 計算四元數
                t.transform.rotation.x = rot[0] * sin_half
                t.transform.rotation.y = rot[1] * sin_half
                t.transform.rotation.z = rot[2] * sin_half
                t.transform.rotation.w = math.cos(half_angle)
                
                self.tf_broadcaster.sendTransform(t)
    
    def pub_imu(self):
        time_stamp = Time()
        time_stamp.sec = int(self.__robot.getTime())
        time_stamp.nanosec = int((self.__robot.getTime() - int(self.__robot.getTime())) * 1e9)
        imu_msg = self.imu_sensor.get_msg(time_stamp, self.loop_counter)
        self.imu_sensor.imu_pub.publish(imu_msg)
    
    def pub_clock(self):
        """pub sim clock to /clock topic"""
        now = self.__robot.getTime()
        
        sec = int(now)
        nsec = int((now - sec) * 1e9)
        
        # handle nanosecond overflow
        if nsec >= 1000000000:
            sec += 1
            nsec = nsec % 1000000000
        elif nsec < 0:
            nsec = 0
        
        self.ros_time_msg.sec = sec
        self.ros_time_msg.nanosec = nsec
        
        clock_msg = Clock()
        clock_msg.clock = self.ros_time_msg
        self.clock_pub.publish(clock_msg)
    
    def pub_motor_state(self):
        motor_state_msg = MotorStateStamped()
        motor_state_msg.header.seq = self.loop_counter
        motor_state_msg.header.stamp = self.ros_time_msg
        # 取得所有馬達狀態
        motor_state_msg.module_a = self.legs['A'].get_states()
        motor_state_msg.module_b = self.legs['B'].get_states()
        motor_state_msg.module_c = self.legs['C'].get_states()
        motor_state_msg.module_d = self.legs['D'].get_states()
        self.motor_state_pub.publish(motor_state_msg)
    
    def log_torque_terms(self):
        """Append the per-motor torque decomposition. No-op unless CORGI_TORQUE_DEBUG=1.

        One row per leg per motor per sampled step:

            tau_demand = t_stiff + t_damp + t_ff        (BEFORE the clamp)
            t_stiff    = kp * (phi_des - phi_fb)        tracking against the impedance
            t_damp     = kd * (-phi_dot)                damping
            t_ff       = J^T (F_des + M(-acc)) + coupling, from force_control

        Sampled on the SAME interval as contact so the two align stride by
        stride -- pub_contact's interval was raised to 10 for exactly this
        class of question, and a decomposition binned by stance progress is
        useless if its clock does not match the phase signal it is binned by.

        Writes CSV rather than publishing: adding a message type would mean a
        corgi_msgs rebuild, and nothing needs these terms in real time.
        """
        if not TORQUE_DEBUG:
            return
        if self.loop_counter % self._torque_update_interval != 0:
            return
        if self._torque_fh is None:
            self._torque_fh = open(TORQUE_DEBUG_PATH, 'w', buffering=1)
            self._torque_fh.write(
                't,leg,motor,in_contact,t_stiff,t_damp,t_ff,tau_demand,'
                'tau_applied,pos_error,kp,kd,theta,beta,gamma\n')
            print(f"[torque debug] writing {TORQUE_DEBUG_PATH}")
        t = self.__robot.getTime()
        # Contact is carried in the same row rather than time-joined afterwards.
        # pub_contact() runs earlier in step(), so _contact_cache is current,
        # and both are gated on _contact_update_interval so they cannot drift.
        for name in ('A', 'B', 'C', 'D'):
            leg = self.legs[name]
            c = 1 if name in self._contact_cache else 0
            # Pose travels with the row. kp = J^T K J is pose-dependent, so
            # comparing kp across runs that used different gains is only valid
            # at MATCHED pose -- a k_radial sweep against a compliant support
            # changes the sag, and the geometry change swamped the gain change
            # the first time this was attempted.
            try:
                st = leg.get_states()
                th, be, ga = st.theta, st.beta, st.gamma
            except Exception:
                th = be = ga = float('nan')
            for motor, v in leg._torque_terms.items():
                self._torque_fh.write(
                    f"{t:.6f},{name},{motor},{c},"
                    f"{v[0]:.6f},{v[1]:.6f},{v[2]:.6f},{v[3]:.6f},{v[4]:.6f},"
                    f"{v[5]:.6f},{v[6]:.4f},{v[7]:.4f},"
                    f"{th:.6f},{be:.6f},{ga:.6f}\n")

    def pub_fsm(self):
        """Publish robot state with standby mode"""
        fsm_msg = RobotStateStamped()
        fsm_msg.header.seq = self.loop_counter
        fsm_msg.header.stamp = self.ros_time_msg
        fsm_msg.robot_mode = 3  # ACTIVE (was STANDBY)
        self.fsm_pub.publish(fsm_msg)

    def _joint_probe_walk(self, node, path, out, depth=0):
        """Collect (path, rotation_field) for every descendant with a local
        rotation. Traverses 'children' (MFNode) and 'endPoint' (SFNode);
        every access guarded -- the supervisor API returns None freely."""
        if node is None or depth > 30:
            return

        def get_f(n, fname):
            # PROTO instances hide their internals from getField; the
            # proto-internal accessor reaches them (driver comment near
            # _MODULE_XY says the same for getFromProtoDef).
            try:
                f = n.getField(fname)
                if f is not None:
                    return f
            except Exception:
                pass
            try:
                gpf = getattr(n, 'getProtoField', None)
                if gpf is not None:
                    return gpf(fname)
            except Exception:
                pass
            return None

        name_f = get_f(node, 'name')
        try:
            label = name_f.getSFString() if name_f else node.getTypeName()
        except Exception:
            label = '?'
        here = f"{path}/{label}"
        rot_f = get_f(node, 'rotation')
        if rot_f is not None:
            out.append((here, rot_f))
        for fname in ('children', 'endPoint'):
            f = get_f(node, fname)
            if f is None:
                continue
            try:
                if fname == 'endPoint':
                    self._joint_probe_walk(f.getSFNode(), here, out, depth + 1)
                else:
                    for i in range(f.getCount()):
                        self._joint_probe_walk(f.getMFNode(i), here, out,
                                               depth + 1)
            except Exception:
                continue

    def log_g_joint(self):
        if not G_JOINT_PROBE or self.loop_counter % 1000 != 0:
            return
        parts = []
        for leg_id in ('A', 'B', 'C', 'D'):
            leg = self.legs[leg_id]
            g = leg.motor_g_joint.getTorqueFeedback() if leg.motor_g_joint else float('nan')
            parts.append(f"{leg_id} G {g:+7.2f} R {leg.cmd_trq_r:+6.2f} L {leg.cmd_trq_l:+6.2f}"
                         f" react R {leg.g_react_r:+5.2f} L {leg.g_react_l:+5.2f}")
        self.__node.get_logger().info("G_JOINT_PROBE t=%.2f  %s" % (self.__robot.getTime(), " | ".join(parts)))

    def log_joint_probe(self):
        """(#33 / S280) Long-format dump of every solid's LOCAL rotation --
        the joint state of every hinge, sensed or not. No-op unless
        CORGI_JOINT_PROBE=1."""
        if not JOINT_PROBE:
            return
        if self.loop_counter % JOINT_PROBE_INTERVAL != 0:
            return
        if self._joint_probe_nodes is None:
            # The robot node is a PROTO instance: its internals are opaque
            # to getField, so seed the walk from the proto's DEF-named
            # solids via getFromProtoDef (the resolver pattern the foot
            # diagnostic already uses). Below a resolved handle, plain
            # getField traversal works.
            out = []
            seeds = [('robot', self.__self_node)]
            for d in ('A_WHEEL_R', 'A_WHEEL_L', 'B_WHEEL_R', 'B_WHEEL_L',
                      'C_WHEEL_R', 'C_WHEEL_L', 'D_WHEEL_R', 'D_WHEEL_L',
                      'A_FOOT', 'B_FOOT', 'C_FOOT', 'D_FOOT'):
                n = None
                # getFromProtoDef is a method of the PROTO NODE (the robot's
                # self node), not of the Supervisor controller object.
                try:
                    gfpd = getattr(self.__self_node, 'getFromProtoDef', None)
                    if gfpd is not None:
                        n = gfpd(d)
                except Exception:
                    n = None
                if n is None:
                    try:
                        n = self.__robot.getFromDef(d)
                    except Exception:
                        n = None
                if n is not None:
                    seeds.append((d, n))
                else:
                    self.__node.get_logger().warn(
                        f"JOINT PROBE: seed '{d}' did not resolve")
            for label, n in seeds:
                self._joint_probe_walk(n, label, out)
            self._joint_probe_nodes = out
            self._joint_probe_fh = open(JOINT_PROBE_PATH, 'w')
            self._joint_probe_fh.write('t,path,rx,ry,rz,angle\n')
            self.__node.get_logger().warn(
                f"JOINT PROBE ON: {len(out)} rotation channels -> "
                f"{JOINT_PROBE_PATH} at 1/{JOINT_PROBE_INTERVAL} steps")
        t = self.__robot.getTime()
        w = self._joint_probe_fh.write
        for path, rot_f in self._joint_probe_nodes:
            try:
                r = rot_f.getSFRotation()
                w(f"{t:.3f},{path},{r[0]:.4f},{r[1]:.4f},{r[2]:.4f},{r[3]:.5f}\n")
            except Exception:
                continue

    def pub_base_odom(self):
        """Publish Supervisor ground-truth body pose and velocity."""
        if not self.__self_node:
            return
        if self.loop_counter % self._odom_update_interval != 0:
            return

        try:
            pos = self.__self_node.getPosition()
            # [vx, vy, vz, wx, wy, wz], world frame
            vel = self.__self_node.getVelocity()
            # Row-major, maps body -> world (same matrix pub_contact uses)
            R = self.__self_node.getOrientation()
        except Exception as e:
            if self.loop_counter % 5000 == 0:
                self.__node.get_logger().warn(f"[Odom] error: {e}")
            return

        msg = Odometry()
        msg.header.stamp = self.ros_time_msg
        msg.header.frame_id = "odom"
        msg.child_frame_id = "base_link"

        msg.pose.pose.position.x = pos[0]
        msg.pose.pose.position.y = pos[1]
        msg.pose.pose.position.z = pos[2]

        # Reuse the axis-angle -> quaternion conversion pub_tf does, so pose
        # here and the TF frame can never disagree.
        rot_field = self.__self_node.getField("rotation")
        if rot_field:
            rot = rot_field.getSFRotation()
            half_angle = rot[3] / 2
            sin_half = math.sin(half_angle)
            msg.pose.pose.orientation.x = rot[0] * sin_half
            msg.pose.pose.orientation.y = rot[1] * sin_half
            msg.pose.pose.orientation.z = rot[2] * sin_half
            msg.pose.pose.orientation.w = math.cos(half_angle)

        # World -> body is R transposed; indexing matches pub_contact.
        vx, vy, vz = vel[0], vel[1], vel[2]
        wx, wy, wz = vel[3], vel[4], vel[5]
        msg.twist.twist.linear.x = R[0]*vx + R[3]*vy + R[6]*vz
        msg.twist.twist.linear.y = R[1]*vx + R[4]*vy + R[7]*vz
        msg.twist.twist.linear.z = R[2]*vx + R[5]*vy + R[8]*vz
        msg.twist.twist.angular.x = R[0]*wx + R[3]*wy + R[6]*wz
        msg.twist.twist.angular.y = R[1]*wx + R[4]*wy + R[7]*wz
        msg.twist.twist.angular.z = R[2]*wx + R[5]*wy + R[8]*wz

        self.base_odom_pub.publish(msg)

        # CoM ground truth on the SAME tick and the SAME stamp as base_odom, so
        # the two streams are sample-aligned and alpha can be computed from
        # either without interpolating between clocks. S180.
        if self._publish_com:
            try:
                com = self.__self_node.getCenterOfMass()
            except Exception as e:
                if self.loop_counter % 5000 == 0:
                    self.__node.get_logger().warn(f"[CoM] error: {e}")
                return
            cmsg = Odometry()
            cmsg.header.stamp = msg.header.stamp
            cmsg.header.frame_id = "odom"
            cmsg.child_frame_id = "com"
            cmsg.pose.pose.position.x = com[0]
            cmsg.pose.pose.position.y = com[1]
            cmsg.pose.pose.position.z = com[2]
            # Orientation copied from the body so a consumer that reads the
            # quaternion out of this stream gets the body attitude rather than
            # an identity that silently means "no rotation".
            cmsg.pose.pose.orientation = msg.pose.pose.orientation
            self.com_odom_pub.publish(cmsg)

    def log_foot_frame(self):
        """Diagnostic: where each foot sits in the BODY frame, per leg.

        Settles the beta sign convention empirically. Every check inside either
        codebase is done in the leg/module frame, and the modules are mounted
        with a 120 deg rotation (about (1,1,1) for A,B and (1,-1,-1) for C,D),
        so "beta > 0 puts the foot at +x" in the leg model says nothing about
        which way the body actually travels. This reports foot-minus-hip along
        body x: positive = the foot is AHEAD of its own hip.

        Off unless CORGI_FOOT_DEBUG=1; costs four Supervisor reads when on.
        """
        if not self._foot_debug or not self.__self_node:
            return
        if self.loop_counter % 500 != 0:
            return

        try:
            pos = self.__self_node.getPosition()
            R = self.__self_node.getOrientation()
        except Exception:
            return

        # Centre of mass in the BODY frame. The fore/aft COM offset is on
        # record (1.7 mm behind the wheelbase midpoint, from weighing the real
        # robot) but the LATERAL offset has never been checked, and a lateral
        # COM bias is a candidate for the constant per-stride yaw. Supervisor
        # getCenterOfMass returns world coordinates; rotate into the body.
        try:
            com = self.__self_node.getCenterOfMass()
            cx, cy, cz = com[0]-pos[0], com[1]-pos[1], com[2]-pos[2]
            com_x = R[0]*cx + R[3]*cy + R[6]*cz
            com_y = R[1]*cx + R[4]*cy + R[7]*cz
            com_z = R[2]*cx + R[5]*cy + R[8]*cz
            self.__node.get_logger().info(
                f"[COM] body frame x={com_x*1000:+.2f} mm  y={com_y*1000:+.2f} mm"
                f"  z={com_z*1000:+.2f} mm   (y is LATERAL: +y is left)")
        except Exception as e:
            self.__node.get_logger().warn(f"[COM] unavailable: {e}")

        parts = []
        for leg_id in ('A', 'B', 'C', 'D'):
            pair = self._foot_nodes.get(leg_id)
            if not pair:
                continue
            pr, pl = pair[0].getPosition(), pair[1].getPosition()
            fp = [0.5 * (a + b) for a, b in zip(pr, pl)]
            dx, dy, dz = fp[0]-pos[0], fp[1]-pos[1], fp[2]-pos[2]
            # world -> body, same indexing as pub_contact
            bx = R[0]*dx + R[3]*dy + R[6]*dz
            by = R[1]*dx + R[4]*dy + R[7]*dz
            bz = R[2]*dx + R[5]*dy + R[8]*dz
            hip_x, hip_y = self._MODULE_XY[leg_id]

            # Measured joint angles alongside, so the actual foot position can
            # be checked against what the leg model predicts FROM THOSE ANGLES.
            # Disagreement => the Webots geometry and LegModel disagree for
            # this leg. Agreement => the angles themselves are off, i.e. a
            # tracking or load effect. Leg A shows a -40 mm fore-aft offset and
            # ~70% of the others' beta sensitivity; this separates the two.
            leg = self.legs[leg_id]
            th, be = leg.module_to_ros(
                *leg.tb.FK(leg.sensors["L_Motor"].getValue(),
                           leg.sensors["R_Motor"].getValue()))
            parts.append(
                f"{leg_id}: th={math.degrees(th):7.3f} be={math.degrees(be):+7.3f} "
                f"dx={bx-hip_x:+.4f} dy={by-hip_y:+.4f} dz={bz:+.4f}")

        if parts:
            self.__node.get_logger().info("[FootFrame] " + " | ".join(parts))

    def pub_contact(self):
        msg = SimLegContactStamped()
        msg.header.seq = self.loop_counter
        msg.header.stamp = self.ros_time_msg

        contact_set = set()
        n_cp_total  = 0
        n_cp_ground = 0

        # Skip for 1 step immediately after support box removal (avoid Webots segfault on stale physics)
        if self.loop_counter <= self._support_box_removed_step + 1:
            self.contact_pub.publish(msg)
            return

        # Only refresh contact points every N steps
        if self.loop_counter % self._contact_update_interval == 0:
            contact_set = set()
            try:
                pos = self.__self_node.getPosition()
                R   = self.__self_node.getOrientation()
                cps = self.__self_node.getContactPoints(includeDescendants=True)
                n_cp_total = len(cps)

                for cp in cps:
                    pw = cp.getPoint()
                    if pw[2] > 0.02:
                        continue
                    n_cp_ground += 1
                    # Transform to robot body frame
                    dx, dy, dz = pw[0]-pos[0], pw[1]-pos[1], pw[2]-pos[2]
                    bx = R[0]*dx + R[3]*dy + R[6]*dz
                    by = R[1]*dx + R[4]*dy + R[7]*dz
                    # Assign to nearest module (avoids cross-quadrant bleed from arc geometry)
                    best, best_d = 'A', float('inf')
                    for leg_id, (mx, my) in self._MODULE_XY.items():
                        d = (bx-mx)**2 + (by-my)**2
                        if d < best_d:
                            best_d, best = d, leg_id
                    contact_set.add(best)
                    # Which SOLID produced this contact? (CORGI_CONTACT_DEBUG=1)
                    #
                    # The duty question hinges on it: 'contact' here is any
                    # robot solid touching the ground assigned to the nearest
                    # module. The proto has 64 boundingObjects and only 12
                    # tread bodies, so a linkage part scraping the floor is
                    # counted identically to a real footfall -- and only the
                    # node identity can tell them apart.
                    if CONTACT_DEBUG:
                        nid = -1
                        for attr in ('get_node_id', 'getNodeId'):
                            f = getattr(cp, attr, None)
                            if f is not None:
                                try:
                                    nid = f()
                                except Exception:
                                    nid = -1
                                break
                        else:
                            nid = getattr(cp, 'node_id', -1)
                        name = '?'
                        try:
                            nd = self.__robot.getFromId(nid)
                            if nd is not None:
                                d_ = nd.getDef() or ''
                                nf = nd.getField('name')
                                n_ = nf.getSFString() if nf is not None else ''
                                name = f"{d_}|{n_}"
                        except Exception:
                            pass
                        if self._contact_debug_fh is None:
                            self._contact_debug_fh = open(
                                CONTACT_DEBUG_PATH, 'w', buffering=1)
                            self._contact_debug_fh.write(
                                't,module,node_id,node,bx,by,wz\n')
                            print(f"[contact debug] writing {CONTACT_DEBUG_PATH}")
                        self._contact_debug_fh.write(
                            f"{self.__robot.getTime():.6f},{best},{nid},"
                            f"{name},{bx:.4f},{by:.4f},{pw[2]:.4f}\n")

                self._contact_cache = contact_set
                if self.loop_counter % 1000 == 0:
                    self.__node.get_logger().info(
                        f"[Contact] legs={contact_set} n_cp={n_cp_total} ground={n_cp_ground}"
                    )
            except Exception as e:
                if self.loop_counter % 5000 == 0:
                    self.__node.get_logger().warn(f"[Contact] error: {e}")
        else:
            contact_set = self._contact_cache

        module_map = {
            'A': msg.module_a, 'B': msg.module_b,
            'C': msg.module_c, 'D': msg.module_d,
        }
        for leg_id, module in module_map.items():
            module.contact = leg_id in contact_set
            module.rim_ul = module.contact
            module.rim_ll = module.contact
            module.rim_lr = module.contact
            module.rim_ur = module.contact

        self.contact_pub.publish(msg)

    # Webots main loop, Webots will call this function
    def step(self):
        # === 1. pub clock ===
        self.pub_clock()

        # === 2. process ros2 communication ===
        rclpy.spin_once(self.__node, timeout_sec=0)

        # === 3. control logic  ===
        self.execute_motor()

        # === 4. pub datas ===
        # TF
        self.pub_tf()
        # Motor State
        self.pub_motor_state()
        # IMU
        self.pub_imu()
        # Contact State
        self.pub_contact()
        # Body odometry (ground truth)
        self.pub_base_odom()
        # Foot-frame sign diagnostic (no-op unless CORGI_FOOT_DEBUG=1)
        self.log_foot_frame()
        # Full-configuration probe (no-op unless CORGI_JOINT_PROBE=1, S280)
        self.log_joint_probe()
        # Torque decomposition (no-op unless CORGI_TORQUE_DEBUG=1)
        self.log_torque_terms()
        # G_Joint load probe (no-op unless CORGI_G_JOINT_PROBE=1)
        self.log_g_joint()
        # FSM
        self.pub_fsm()
        
        self.loop_counter += 1