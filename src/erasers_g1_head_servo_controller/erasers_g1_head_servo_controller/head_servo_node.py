#!/usr/bin/env python3

import math
import os
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler
from std_srvs.srv import Trigger
from erasers_g1_interfaces.srv import MoveServo


PROTOCOL_VERSION = 2.0

ADDR_OPERATING_MODE = 11
ADDR_CURRENT_LIMIT = 38
ADDR_MAX_POSITION_LIMIT = 48
ADDR_MIN_POSITION_LIMIT = 52
ADDR_TORQUE_ENABLE = 64
ADDR_HARDWARE_ERROR_STATUS = 70
ADDR_POSITION_D_GAIN = 80
ADDR_POSITION_I_GAIN = 82
ADDR_POSITION_P_GAIN = 84
ADDR_GOAL_CURRENT = 102
ADDR_PROFILE_VELOCITY = 112
ADDR_GOAL_POSITION = 116
ADDR_MOVING = 122
ADDR_PRESENT_CURRENT = 126
ADDR_PRESENT_POSITION = 132

OPERATING_MODE_POSITION = 3
OPERATING_MODE_CURRENT_BASED_POSITION = 5
TORQUE_OFF = 0
TORQUE_ON = 1

# XL330 Hardware Error Status bits (Address 70)
# Ref: https://emanual.robotis.com/docs/en/dxl/x/xl330-m288/#hardware-error-status70
HW_ERR_INPUT_VOLTAGE = 0x01
HW_ERR_OVERHEATING = 0x04
HW_ERR_ELECTRICAL_SHOCK = 0x10
HW_ERR_OVERLOAD = 0x20

PULSE_PER_REV = 4096
RAD_PER_PULSE = 2.0 * math.pi / PULSE_PER_REV
# XL330 Profile Velocity unit: 0.229 rev/min = 0.229 * 2*pi / 60 rad/s
RAD_PER_SEC_PER_VEL_UNIT = 0.229 * 2.0 * math.pi / 60.0
MIN_POSITION_PULSE = 0
MAX_POSITION_PULSE = PULSE_PER_REV - 1
MIN_EXTENDED_PULSE = -1048575
MAX_EXTENDED_PULSE = 1048575
RECONNECT_PERIOD_SEC = 1.0
HEALTH_CHECK_PERIOD_SEC = 1.0

PAN_JOINT_NAME = 'xl330_joint'
TILT_JOINT_NAME = 'd455_joint'


class HeadServoNode(Node):
    def __init__(self):
        super().__init__('head_servo_node')

        self.declare_parameter('dx_path', '/dev/ttyCH341USB0')
        self.declare_parameter('baudrate', 1000000)
        self.declare_parameter('pan_id', 1)
        self.declare_parameter('tilt_id', 2)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter(
            'operating_mode', OPERATING_MODE_CURRENT_BASED_POSITION)
        self.declare_parameter('calibration_mode', 'auto')
        self.declare_parameter('calibration_file', '')
        self.declare_parameter('normal_current_limit_mA', 600)
        self.declare_parameter('pan_current_limit_mA', 950)
        self.declare_parameter('tilt_current_limit_mA', 700)
        self.declare_parameter('pan_p_gain', 800)
        self.declare_parameter('pan_i_gain', 120)
        self.declare_parameter('pan_d_gain', 400)
        self.declare_parameter('tilt_p_gain', 600)
        self.declare_parameter('tilt_i_gain', 50)
        self.declare_parameter('tilt_d_gain', 300)
        self.declare_parameter('auto_calibrate', True)
        self.declare_parameter('calib_velocity', 60)
        self.declare_parameter('calib_step_pulse', 8)
        self.declare_parameter('calib_current_limit_mA', 160)
        self.declare_parameter('calib_current_threshold_mA', 125)
        self.declare_parameter('calib_stall_count_threshold', 3)
        self.declare_parameter('calib_backoff_pulse', 25)
        self.declare_parameter('calib_timeout_sec', 10.0)
        self.declare_parameter('pan_zero', 4021)
        self.declare_parameter('tilt_zero', 34)
        self.declare_parameter('pan_zero_rad', -0.8727)
        self.declare_parameter('tilt_zero_rad', -1.5010)
        self.declare_parameter('pan_min_rad', -0.7)
        self.declare_parameter('pan_max_rad', 0.7)
        self.declare_parameter('tilt_min_rad', -1.57)
        self.declare_parameter('tilt_max_rad', 1.1)
        self.declare_parameter('pan_dir', -1)
        self.declare_parameter('tilt_dir', 1)
        self.declare_parameter('profile_velocity', 1000)
        self.declare_parameter('move_profile_velocity', 80)

        self.dx_path = self.get_parameter('dx_path').value
        self.baudrate = int(self.get_parameter('baudrate').value)
        self.pan_id = int(self.get_parameter('pan_id').value)
        self.tilt_id = int(self.get_parameter('tilt_id').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        self.operating_mode = self._normalize_operating_mode(
            int(self.get_parameter('operating_mode').value))
        self.calibration_mode = self._normalize_calibration_mode(
            str(self.get_parameter('calibration_mode').value))
        self.calibration_file = str(
            self.get_parameter('calibration_file').value).strip()
        self.normal_current_limit_mA = max(
            100, int(self.get_parameter('normal_current_limit_mA').value))
        self.pan_current_limit_mA = max(
            100, int(self.get_parameter('pan_current_limit_mA').value))
        self.tilt_current_limit_mA = max(
            100, int(self.get_parameter('tilt_current_limit_mA').value))
        self.pan_p_gain = max(0, int(self.get_parameter('pan_p_gain').value))
        self.pan_i_gain = max(0, int(self.get_parameter('pan_i_gain').value))
        self.pan_d_gain = max(0, int(self.get_parameter('pan_d_gain').value))
        self.tilt_p_gain = max(0, int(self.get_parameter('tilt_p_gain').value))
        self.tilt_i_gain = max(0, int(self.get_parameter('tilt_i_gain').value))
        self.tilt_d_gain = max(0, int(self.get_parameter('tilt_d_gain').value))
        self.auto_calibrate = (
            bool(self.get_parameter('auto_calibrate').value)
            and self.calibration_mode == 'auto'
        )
        self.calib_velocity = max(10, int(self.get_parameter('calib_velocity').value))
        self.calib_step_pulse = max(1, int(self.get_parameter('calib_step_pulse').value))
        self.calib_current_limit_mA = max(50, int(self.get_parameter('calib_current_limit_mA').value))
        self.calib_current_threshold_mA = max(40, int(self.get_parameter('calib_current_threshold_mA').value))
        self.calib_stall_count_threshold = max(1, int(self.get_parameter('calib_stall_count_threshold').value))
        self.calib_backoff_pulse = max(5, int(self.get_parameter('calib_backoff_pulse').value))
        self.calib_timeout_sec = max(1.0, float(self.get_parameter('calib_timeout_sec').value))
        self.pan_zero = int(self.get_parameter('pan_zero').value)
        self.tilt_zero = int(self.get_parameter('tilt_zero').value)
        self.pan_zero_rad = float(self.get_parameter('pan_zero_rad').value)
        self.tilt_zero_rad = float(self.get_parameter('tilt_zero_rad').value)
        self.pan_min_rad = float(self.get_parameter('pan_min_rad').value)
        self.pan_max_rad = float(self.get_parameter('pan_max_rad').value)
        self.tilt_min_rad = float(self.get_parameter('tilt_min_rad').value)
        self.tilt_max_rad = float(self.get_parameter('tilt_max_rad').value)
        self.pan_dir = self._normalize_direction(
            int(self.get_parameter('pan_dir').value), 'pan_dir')
        self.tilt_dir = self._normalize_direction(
            int(self.get_parameter('tilt_dir').value), 'tilt_dir')
        self.profile_velocity = max(
            0, int(self.get_parameter('profile_velocity').value))
        self.move_profile_velocity = max(
            10, int(self.get_parameter('move_profile_velocity').value))

        if self.calibration_file:
            self._load_calibration_file(self.calibration_file)

        if publish_rate <= 0.0:
            self.get_logger().warn(
                f'Invalid publish_rate={publish_rate}; using 10.0 Hz')
            publish_rate = 10.0

        self.port_handler = PortHandler(self.dx_path)
        self.packet_handler = PacketHandler(PROTOCOL_VERSION)
        self.port_open = False
        self.is_connected = False
        self.last_connect_attempt = 0.0
        self.last_pan_goal_pulse = None
        self.last_tilt_goal_pulse = None
        self.last_present_pan_pulse = None
        self.last_present_tilt_pulse = None
        self.last_pan_profile_vel = None
        self.last_tilt_profile_vel = None
        self.last_pan_health_check = 0.0
        self.last_tilt_health_check = 0.0
        self.is_calibrating = False

        self.joint_state_pub = self.create_publisher(
            JointState, '/joint_states', 10)
        self.create_subscription(
            JointState,
            '/head_joints_control',
            self._joint_command_callback,
            10)
        self.create_subscription(
            JointState,
            '/upper_joints_control',
            self._joint_command_callback,
            10)
        self.create_service(
            MoveServo, '/move_servo', self._move_servo_callback)
        self.create_service(
            Trigger, '/calibrate_head', self._calibrate_head_service_callback)
        self.create_service(
            Trigger, '/calibrate_head_pan', self._calibrate_head_pan_service_callback)
        self.create_service(
            Trigger, '/calibrate_head_tilt', self._calibrate_head_tilt_service_callback)
        self.create_service(
            Trigger, '/calibrate_head_manual', self._calibrate_head_manual_service_callback)

        self.get_logger().info(
            'head_servo_node configured: '
            f'dx_path={self.dx_path}, baudrate={self.baudrate}, '
            f'pan_id={self.pan_id}, tilt_id={self.tilt_id}, '
            f'operating_mode={self.operating_mode}, '
            f'calibration_mode={self.calibration_mode}, '
            f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}')
        self._connect(force=True)
        if self.is_connected and self.auto_calibrate:
            if self._is_current_based_mode():
                self._run_auto_calibration()
            else:
                self.get_logger().warn(
                    'Auto calibration requires operating_mode=5 '
                    '(Current-based Position Control). Skipping auto calibration '
                    'and using manual zero offsets '
                    f'(pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}).')

        # キャリブレーション完了後にタイマーを開始 (パケット競合防止)
        self.create_timer(1.0 / publish_rate, self._timer_callback)

    def _normalize_direction(self, value: int, name: str) -> int:
        if value not in (-1, 1):
            normalized = 1 if value >= 0 else -1
            self.get_logger().warn(
                f'{name} must be 1 or -1; '
                f'using {normalized} instead of {value}')
            return normalized
        return value

    def _normalize_operating_mode(self, value: int) -> int:
        if value not in (
            OPERATING_MODE_POSITION,
            OPERATING_MODE_CURRENT_BASED_POSITION,
        ):
            self.get_logger().warn(
                f'operating_mode must be 3 or 5; '
                f'using {OPERATING_MODE_CURRENT_BASED_POSITION} instead of {value}')
            return OPERATING_MODE_CURRENT_BASED_POSITION
        return value

    def _normalize_calibration_mode(self, value: str) -> str:
        normalized = value.strip().lower()
        if normalized not in ('auto', 'manual'):
            self.get_logger().warn(
                f"calibration_mode must be 'auto' or 'manual'; "
                f"using 'auto' instead of {value!r}")
            return 'auto'
        return normalized

    def _is_current_based_mode(self) -> bool:
        return self.operating_mode == OPERATING_MODE_CURRENT_BASED_POSITION

    def _clamp_pulse(self, pulse: int) -> int:
        if self._is_current_based_mode():
            low, high = MIN_EXTENDED_PULSE, MAX_EXTENDED_PULSE
        else:
            low, high = MIN_POSITION_PULSE, MAX_POSITION_PULSE
        clamped = max(low, min(high, int(pulse)))
        if clamped != int(pulse):
            self.get_logger().warn(
                f'Pulse {pulse} clipped to [{low}, {high}] for '
                f'operating_mode={self.operating_mode}: {clamped}')
        return clamped

    def _load_calibration_file(self, path: str) -> bool:
        resolved = os.path.realpath(os.path.expanduser(path))
        if not os.path.isfile(resolved):
            self.get_logger().warn(
                f'calibration_file not found: {resolved}; '
                f'using parameter values pan_zero={self.pan_zero}, '
                f'tilt_zero={self.tilt_zero}')
            return False
        loaded = {}
        try:
            with open(resolved, 'r', encoding='utf-8') as f:
                for raw_line in f:
                    line = raw_line.strip()
                    if not line or line.startswith('#') or '=' not in line:
                        continue
                    key, val = (part.strip() for part in line.split('=', 1))
                    if key in ('pan_zero', 'tilt_zero'):
                        loaded[key] = int(val)
        except Exception as exc:
            self.get_logger().warn(
                f'Failed to load calibration_file {resolved}: {exc}; '
                f'using parameter values pan_zero={self.pan_zero}, '
                f'tilt_zero={self.tilt_zero}')
            return False

        if 'pan_zero' in loaded:
            self.pan_zero = loaded['pan_zero']
        if 'tilt_zero' in loaded:
            self.tilt_zero = loaded['tilt_zero']
        self.get_logger().info(
            f'Loaded calibration_file {resolved}: '
            f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}')
        return True

    def _save_calibration_file(self, path: str) -> bool:
        resolved = os.path.abspath(os.path.expanduser(path))
        try:
            parent = os.path.dirname(resolved)
            if parent:
                os.makedirs(parent, exist_ok=True)
            with open(resolved, 'w', encoding='utf-8') as f:
                f.write(f'pan_zero={int(self.pan_zero)}\n')
                f.write(f'tilt_zero={int(self.tilt_zero)}\n')
            self.get_logger().info(
                f'Saved manual calibration to {resolved}: '
                f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}')
            return True
        except Exception as exc:
            self.get_logger().error(
                f'Failed to save calibration_file {resolved}: {exc}')
            return False

    def _connect(self, force: bool = False) -> bool:
        if self.is_connected:
            return True

        now = time.monotonic()
        if (
            not force
            and (now - self.last_connect_attempt) < RECONNECT_PERIOD_SEC
        ):
            return False
        self.last_connect_attempt = now

        self._close_port(disable_torque=False)

        if not self.port_handler.openPort():
            self.get_logger().warn(
                f'Failed to open Dynamixel port: {self.dx_path}')
            return False
        self.port_open = True

        if not self.port_handler.setBaudRate(self.baudrate):
            self.get_logger().warn(f'Failed to set baudrate: {self.baudrate}')
            self._close_port(disable_torque=False)
            return False

        if not self._setup_motor(self.pan_id, 'pan'):
            self._close_port(disable_torque=True)
            return False
        if not self._setup_motor(self.tilt_id, 'tilt'):
            self._close_port(disable_torque=True)
            return False

        self.is_connected = True
        self.get_logger().info(
            f'Dynamixel connected on {self.dx_path} at {self.baudrate} bps')
        return True

    def _recover_hardware_error_if_needed(self, dxl_id: int, label: str) -> None:
        hw_err = self._check_hardware_error(dxl_id)
        if hw_err != 0:
            self.get_logger().warn(
                f'[{label}] Hardware error status 0x{hw_err:02X} detected on ID={dxl_id}. '
                'Rebooting motor to clear shutdown state...')
            self.packet_handler.reboot(self.port_handler, dxl_id)
            time.sleep(0.5)

    def _get_normal_current_limit(self, dxl_id: int) -> int:
        if dxl_id == self.pan_id:
            return self.pan_current_limit_mA
        if dxl_id == self.tilt_id:
            return self.tilt_current_limit_mA
        return self.normal_current_limit_mA

    def _apply_pid_gains(
        self, dxl_id: int, label: str, use_calib_defaults: bool = False
    ) -> bool:
        if use_calib_defaults:
            p_gain, i_gain, d_gain = 400, 0, 0
        elif dxl_id == self.pan_id:
            p_gain, i_gain, d_gain = (
                self.pan_p_gain, self.pan_i_gain, self.pan_d_gain)
        else:
            p_gain, i_gain, d_gain = (
                self.tilt_p_gain, self.tilt_i_gain, self.tilt_d_gain)

        ok_p = self._write2(
            dxl_id, ADDR_POSITION_P_GAIN, p_gain, f'{label} position P gain')
        ok_i = self._write2(
            dxl_id, ADDR_POSITION_I_GAIN, i_gain, f'{label} position I gain')
        ok_d = self._write2(
            dxl_id, ADDR_POSITION_D_GAIN, d_gain, f'{label} position D gain')
        return bool(ok_p and ok_i and ok_d)

    def _check_and_recover_motor(self, dxl_id: int, label: str) -> bool:
        if not self.is_connected:
            return False
        now = time.monotonic()
        if dxl_id == self.pan_id:
            if (now - self.last_pan_health_check) < HEALTH_CHECK_PERIOD_SEC:
                return True
            self.last_pan_health_check = now
        elif dxl_id == self.tilt_id:
            if (now - self.last_tilt_health_check) < HEALTH_CHECK_PERIOD_SEC:
                return True
            self.last_tilt_health_check = now
        hw_err = self._check_hardware_error(dxl_id)
        if hw_err != 0:
            self.get_logger().error(
                f'[{label}] Hardware error 0x{hw_err:02X} detected on ID={dxl_id}. '
                'Performing auto-recovery reboot...')
            self.packet_handler.reboot(self.port_handler, dxl_id)
            time.sleep(0.5)
            return self._setup_motor(dxl_id, label)

        torque_val, res, _ = self.packet_handler.read1ByteTxRx(
            self.port_handler, dxl_id, ADDR_TORQUE_ENABLE)
        if res == COMM_SUCCESS and torque_val == TORQUE_OFF:
            self.get_logger().warn(
                f'[{label}] Torque is disabled on ID={dxl_id}. Re-enabling torque...')
            self._write1(
                dxl_id, ADDR_TORQUE_ENABLE, TORQUE_ON, f'{label} re-enable torque')

        if self._is_current_based_mode():
            expected_cur = self._get_normal_current_limit(dxl_id)
            goal_cur, res_cur, _ = self.packet_handler.read2ByteTxRx(
                self.port_handler, dxl_id, ADDR_GOAL_CURRENT)
            if res_cur == COMM_SUCCESS and goal_cur < expected_cur - 10:
                self.get_logger().warn(
                    f'[{label}] Goal current ({goal_cur} mA) is below normal limit '
                    f'({expected_cur} mA) on ID={dxl_id}. '
                    'Restoring goal current and PID gains...')
                self._write2(
                    dxl_id, ADDR_GOAL_CURRENT, expected_cur,
                    f'{label} restore goal current')
                self._apply_pid_gains(dxl_id, label, use_calib_defaults=False)
        return True

    def _setup_motor(self, dxl_id: int, label: str) -> bool:
        self._recover_hardware_error_if_needed(dxl_id, label)

        if not self._write1(
            dxl_id,
            ADDR_TORQUE_ENABLE,
            TORQUE_OFF,
            f'{label} torque off',
        ):
            return False
        time.sleep(0.02)

        # Operating Mode 3 (Position) または Mode 5 (Current-based Position) を設定
        if not self._write1(
            dxl_id, ADDR_OPERATING_MODE, self.operating_mode,
            f'{label} operating mode {self.operating_mode}'
        ):
            return False
        time.sleep(0.02)

        if not self._is_current_based_mode():
            if not self._ensure_position_limits(dxl_id, label):
                return False

        if self._is_current_based_mode():
            # EEPROM のハードウェア電流上限は 1200mA に設定 (以降は TORQUE_OFF 不要で ADDR_GOAL_CURRENT にて制御)
            target_cur_limit = self._get_normal_current_limit(dxl_id)
            eeprom_cur_limit = max(1200, target_cur_limit)
            if not self._write2(
                dxl_id, ADDR_CURRENT_LIMIT, eeprom_cur_limit,
                f'{label} max current limit'
            ):
                return False
            time.sleep(0.02)

            if not self._write2(
                dxl_id, ADDR_GOAL_CURRENT, target_cur_limit,
                f'{label} goal current'
            ):
                return False
            time.sleep(0.01)

        if not self._apply_pid_gains(dxl_id, label, use_calib_defaults=False):
            return False
        time.sleep(0.01)

        if not self._write4(
            dxl_id, ADDR_PROFILE_VELOCITY, self.move_profile_velocity,
            f'{label} profile velocity'
        ):
            return False
        time.sleep(0.01)

        present_pulse = self._read_position_unchecked(dxl_id, label)
        if present_pulse is None:
            return False
        hold_pulse = self._clamp_pulse(present_pulse)
        if not self._write4(
            dxl_id,
            ADDR_GOAL_POSITION,
            hold_pulse,
            f'{label} hold present position',
        ):
            return False
        time.sleep(0.01)

        if not self._write1(
            dxl_id,
            ADDR_TORQUE_ENABLE,
            TORQUE_ON,
            f'{label} torque on',
        ):
            return False
        time.sleep(0.02)
        if dxl_id == self.pan_id:
            self.last_pan_goal_pulse = None
            self.last_pan_profile_vel = self.move_profile_velocity
        elif dxl_id == self.tilt_id:
            self.last_tilt_goal_pulse = None
            self.last_tilt_profile_vel = self.move_profile_velocity
        return True

    def _ensure_position_limits(self, dxl_id: int, label: str) -> bool:
        """Mode 3 用に EEPROM の Min/Max Position Limit を 0..4095 に保証する。"""
        min_val, min_res, min_err = self.packet_handler.read4ByteTxRx(
            self.port_handler, dxl_id, ADDR_MIN_POSITION_LIMIT)
        max_val, max_res, max_err = self.packet_handler.read4ByteTxRx(
            self.port_handler, dxl_id, ADDR_MAX_POSITION_LIMIT)

        if (
            min_res != COMM_SUCCESS
            or min_err != 0
            or min_val != MIN_POSITION_PULSE
        ):
            self.get_logger().info(
                f'[{label}] Updating EEPROM Min Position Limit '
                f'({min_val} -> {MIN_POSITION_PULSE})')
            if not self._write4(
                dxl_id, ADDR_MIN_POSITION_LIMIT, MIN_POSITION_PULSE,
                f'{label} min position limit'
            ):
                return False
            time.sleep(0.02)

        if (
            max_res != COMM_SUCCESS
            or max_err != 0
            or max_val != MAX_POSITION_PULSE
        ):
            self.get_logger().info(
                f'[{label}] Updating EEPROM Max Position Limit '
                f'({max_val} -> {MAX_POSITION_PULSE})')
            if not self._write4(
                dxl_id, ADDR_MAX_POSITION_LIMIT, MAX_POSITION_PULSE,
                f'{label} max position limit'
            ):
                return False
            time.sleep(0.02)

        return True

    def _write1(
        self,
        dxl_id: int,
        address: int,
        value: int,
        label: str,
    ) -> bool:
        result, error = self.packet_handler.write1ByteTxRx(
            self.port_handler, dxl_id, address, int(value) & 0xFF)
        return self._check_comm(result, error, label)

    def _write2(
        self,
        dxl_id: int,
        address: int,
        value: int,
        label: str,
    ) -> bool:
        result, error = self.packet_handler.write2ByteTxRx(
            self.port_handler, dxl_id, address, int(value) & 0xFFFF)
        return self._check_comm(result, error, label)

    def _write4(
        self,
        dxl_id: int,
        address: int,
        value: int,
        label: str,
    ) -> bool:
        result, error = self.packet_handler.write4ByteTxRx(
            self.port_handler, dxl_id, address, int(value) & 0xFFFFFFFF)
        return self._check_comm(result, error, label)

    def _read_current(self, dxl_id: int):
        value, result, error = self.packet_handler.read2ByteTxRx(
            self.port_handler, dxl_id, ADDR_PRESENT_CURRENT)
        if result != COMM_SUCCESS:
            return None
        return value - 65536 if value > 32767 else value

    def _check_hardware_error(self, dxl_id: int) -> int:
        value, result, _ = self.packet_handler.read1ByteTxRx(
            self.port_handler, dxl_id, ADDR_HARDWARE_ERROR_STATUS)
        return value if result == COMM_SUCCESS else 0

    def _wait_until_reached(
        self,
        dxl_id: int,
        target_pulse: int,
        axis_name: str,
        tolerance_pulse: int = 20,
        timeout_sec: float = 2.0,
    ) -> bool:
        start_time = time.monotonic()
        # Time-based Profile (Drive Mode=4) の場合も考慮し最低限の整定時間を確保しつつ到達判定
        while (time.monotonic() - start_time) < timeout_sec:
            present_pulse = self._read_position_unchecked(dxl_id, axis_name)
            if present_pulse is not None and abs(present_pulse - target_pulse) <= tolerance_pulse:
                time.sleep(0.1)
                return True
            time.sleep(0.04)
        present_pulse = self._read_position_unchecked(dxl_id, axis_name)
        self.get_logger().warn(
            f'[{axis_name}] Wait for target pulse={target_pulse} timed out '
            f'(present={present_pulse})')
        return False

    def _find_stopper_zero(
        self,
        dxl_id: int,
        search_direction: int,
        axis_name: str,
        current_limit_mA: int = None,
        threshold_mA: int = None,
    ):
        self.get_logger().info(
            f'[{axis_name}] Starting collision calibration (ID: {dxl_id})...')

        cur_limit = (
            current_limit_mA
            if current_limit_mA is not None
            else self.calib_current_limit_mA)
        cur_thresh = (
            threshold_mA
            if threshold_mA is not None
            else self.calib_current_threshold_mA)

        zero_pulse = None
        try:
            # 1. トルク ON を維持したまま RAM の Goal Current (102)、PID ゲイン、速度を変更 (脱力・落下防止)
            self._apply_pid_gains(dxl_id, axis_name, use_calib_defaults=True)
            self._write2(
                dxl_id, ADDR_GOAL_CURRENT, cur_limit,
                f'{axis_name} set calib goal current')
            self._write4(
                dxl_id, ADDR_PROFILE_VELOCITY, self.calib_velocity,
                f'{axis_name} set calib velocity')
            time.sleep(0.02)

            start_pulse = self._read_position_unchecked(dxl_id, axis_name)
            if start_pulse is None:
                self.get_logger().error(f'[{axis_name}] Failed to read start position')
                return None

            # インクリメンタル駆動 (20ms ごとに step_pulse 前進)
            current_target = start_pulse
            step_pulse = self.calib_step_pulse
            start_time = time.monotonic()
            stall_count = 0
            last_pulse = start_pulse

            while (time.monotonic() - start_time) < self.calib_timeout_sec:
                current_target += search_direction * step_pulse
                current_target = self._clamp_pulse(current_target)
                self._write4(
                    dxl_id, ADDR_GOAL_POSITION, current_target,
                    f'{axis_name} step target')
                time.sleep(0.02)

                present_pulse = self._read_position_unchecked(dxl_id, axis_name)
                current_mA = self._read_current(dxl_id)
                hw_err = self._check_hardware_error(dxl_id)

                if hw_err != 0:
                    self.get_logger().warn(
                        f'[{axis_name}] Hardware error 0x{hw_err:02X} during calibration')
                    self._setup_motor(dxl_id, axis_name)
                    if present_pulse is not None:
                        zero_pulse = present_pulse
                    break

                if present_pulse is None:
                    continue

                # コリジョン判定:
                # Mode 5 により電流は cur_limit でクランプされるため軸スリップを起こさずに停止する。
                # 電流が cur_thresh 以上、かつ移動量が微小 (<=3 pulse) または追従遅れ (>=30 pulse) で検知。
                step_diff = abs(present_pulse - last_pulse)
                following_err = abs(current_target - present_pulse)
                is_current_high = (
                    current_mA is not None
                    and abs(current_mA) >= cur_thresh)
                is_impeded = (step_diff <= 3) or (following_err >= 30)

                if is_current_high and is_impeded:
                    stall_count += 1
                    if stall_count >= self.calib_stall_count_threshold:
                        zero_pulse = present_pulse
                        self.get_logger().info(
                            f'[{axis_name}] Stopper collision detected at pulse={zero_pulse} '
                            f'(current={current_mA} mA, ferr={following_err}, hw_err=0x{hw_err:02X})')
                        break
                else:
                    stall_count = 0

                last_pulse = present_pulse

            if zero_pulse is None:
                self.get_logger().warn(
                    f'[{axis_name}] Calibration timed out ({self.calib_timeout_sec}s). '
                    f'Keeping previous zero={self.pan_zero if axis_name == "PAN" else self.tilt_zero}')
                return None

            # 2. 安全マージン後退 (ストッパーへの押し付け解除)
            backoff_target = zero_pulse - (search_direction * self.calib_backoff_pulse)
            backoff_target = self._clamp_pulse(backoff_target)
            self._write4(
                dxl_id, ADDR_GOAL_POSITION, backoff_target,
                f'{axis_name} backoff')
            time.sleep(0.15)

        finally:
            # 3. トルク ON を維持したまま通常電流上限・PIDゲイン・通常速度プロファイルへリトライ付きで復帰
            restore_cur = self._get_normal_current_limit(dxl_id)
            for _ in range(3):
                if self._write2(
                    dxl_id, ADDR_GOAL_CURRENT, restore_cur,
                    f'{axis_name} restore goal current'
                ):
                    break
                time.sleep(0.02)
            self._apply_pid_gains(dxl_id, axis_name, use_calib_defaults=False)
            self._write4(
                dxl_id, ADDR_PROFILE_VELOCITY, self.move_profile_velocity,
                f'{axis_name} restore velocity')
            time.sleep(0.02)

        return zero_pulse

    def _run_auto_calibration(
        self,
        calibrate_pan: bool = True,
        calibrate_tilt: bool = True,
    ) -> bool:
        if not self._is_current_based_mode():
            self.get_logger().error(
                'Cannot run auto calibration: operating_mode must be 5 '
                '(Current-based Position Control)')
            return False
        if not self._connect():
            self.get_logger().error('Cannot run calibration: Dynamixel not connected')
            return False

        self.is_calibrating = True
        tilt_ok = True
        pan_ok = True
        try:
            self.get_logger().info(
                '=== Starting Head Servo Auto Calibration Sequence '
                f'(pan={calibrate_pan}, tilt={calibrate_tilt}) ===')

            if calibrate_tilt:
                # 1. TILT 軸探索: 上端ストッパー方向 (search_direction = -1: パルス減少方向 = 上回転)
                tilt_detected = self._find_stopper_zero(
                    self.tilt_id, -1, 'TILT',
                    current_limit_mA=self.calib_current_limit_mA,
                    threshold_mA=self.calib_current_threshold_mA)
                if tilt_detected is not None:
                    self.tilt_zero = tilt_detected
                    self.get_logger().info(f'TILT zero calibrated to pulse={self.tilt_zero}')
                else:
                    tilt_ok = False

            # 2. TILT 軸をセンター (0.0 rad) へ移動し、完了まで待機 (PAN 回転時の干渉回避)
            tilt_home_pulse = self._rad_to_pulse(
                0.0, self.tilt_zero, self.tilt_zero_rad, self.tilt_dir)
            self.get_logger().info(
                f'Moving TILT to home position (0.0 rad, pulse={tilt_home_pulse})...')
            self._command_tilt(0.0, force=True)
            self._wait_until_reached(self.tilt_id, tilt_home_pulse, 'TILT', timeout_sec=2.0)

            if calibrate_pan:
                # 3. PAN 軸探索: 右端ストッパー方向 (search_direction = 1: パルス増加方向 = 右回転)
                pan_detected = self._find_stopper_zero(
                    self.pan_id, 1, 'PAN',
                    current_limit_mA=self.calib_current_limit_mA,
                    threshold_mA=self.calib_current_threshold_mA)
                if pan_detected is not None:
                    self.pan_zero = pan_detected
                    self.get_logger().info(f'PAN zero calibrated to pulse={self.pan_zero}')
                else:
                    pan_ok = False

            # 4. 両軸をセンター (0.0 rad, 0.0 rad / 正面水平) へ移動し、完了まで待機
            pan_home_pulse = self._rad_to_pulse(
                0.0, self.pan_zero, self.pan_zero_rad, self.pan_dir)
            self.get_logger().info(
                f'Moving head to home position (0.0 rad, 0.0 rad -> '
                f'pan_pulse={pan_home_pulse}, tilt_pulse={tilt_home_pulse})...')
            self._command_pan(0.0, force=True)
            self._command_tilt(0.0, force=True)
            self._wait_until_reached(self.pan_id, pan_home_pulse, 'PAN', timeout_sec=2.0)
            self._wait_until_reached(self.tilt_id, tilt_home_pulse, 'TILT', timeout_sec=1.0)
            self.get_logger().info('=== Head Servo Auto Calibration Completed ===')
        finally:
            self.is_calibrating = False
            self._publish_joint_states_now()

        return bool(pan_ok and tilt_ok)

    def _calibrate_head_service_callback(self, request, response):
        ok = self._run_auto_calibration(calibrate_pan=True, calibrate_tilt=True)
        response.success = ok
        response.message = (
            f'Auto calibration (both) {"succeeded" if ok else "failed"}. '
            f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}'
        )
        return response

    def _calibrate_head_pan_service_callback(self, request, response):
        ok = self._run_auto_calibration(calibrate_pan=True, calibrate_tilt=False)
        response.success = ok
        response.message = (
            f'Auto calibration (pan only) {"succeeded" if ok else "failed"}. '
            f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}'
        )
        return response

    def _calibrate_head_tilt_service_callback(self, request, response):
        ok = self._run_auto_calibration(calibrate_pan=False, calibrate_tilt=True)
        response.success = ok
        response.message = (
            f'Auto calibration (tilt only) {"succeeded" if ok else "failed"}. '
            f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}'
        )
        return response

    def _run_manual_calibration(self) -> tuple[bool, str]:
        if not self._connect():
            msg = 'Cannot run manual calibration: Dynamixel not connected'
            self.get_logger().error(msg)
            return False, msg

        self.is_calibrating = True
        try:
            pan_pulse = self._read_position(self.pan_id)
            tilt_pulse = self._read_position(self.tilt_id)
            if pan_pulse is None or tilt_pulse is None:
                msg = 'Failed to read current encoder pulses for manual calibration.'
                self.get_logger().error(msg)
                return False, msg

            self.pan_zero = pan_pulse
            self.tilt_zero = tilt_pulse
            saved_detail = ''
            if self.calibration_file:
                saved = self._save_calibration_file(self.calibration_file)
                saved_detail = (
                    f', saved={self.calibration_file}'
                    if saved else f', save_failed={self.calibration_file}'
                )
            msg = (
                f'Manual calibration succeeded: '
                f'pan_zero={self.pan_zero}, tilt_zero={self.tilt_zero}{saved_detail}'
            )
            self.get_logger().info(msg)
            return True, msg
        finally:
            self.is_calibrating = False
            self._publish_joint_states_now()

    def _calibrate_head_manual_service_callback(self, request, response):
        ok, msg = self._run_manual_calibration()
        response.success = ok
        response.message = msg
        return response

    def _read_position_unchecked(self, dxl_id: int, label: str):
        value, result, error = self.packet_handler.read4ByteTxRx(
            self.port_handler, dxl_id, ADDR_PRESENT_POSITION)
        if not self._check_comm(
            result,
            error,
            f'{label} read present position',
        ):
            return None
        return self._to_signed_32(value)

    def _read_position(self, dxl_id: int):
        if not self.is_connected:
            return None
        value = self._read_position_unchecked(dxl_id, f'id={dxl_id}')
        if value is None:
            self.is_connected = False
            return None
        return value

    def _write_position(self, dxl_id: int, goal_pulse: int) -> bool:
        if not self._connect():
            return False

        goal_pulse = self._clamp_pulse(int(goal_pulse))
        if not self._write4(
            dxl_id, ADDR_GOAL_POSITION, goal_pulse,
            f'write goal position id={dxl_id}'
        ):
            self.is_connected = False
            return False
        return True

    def _check_comm(self, result, error, label: str) -> bool:
        if result != COMM_SUCCESS:
            self.get_logger().error(
                f'[{label}] {self.packet_handler.getTxRxResult(result)}')
            return False
        if error != 0:
            self.get_logger().error(
                f'[{label}] {self.packet_handler.getRxPacketError(error)}')
            return False
        return True

    def _to_signed_32(self, value: int) -> int:
        if value > 0x7FFFFFFF:
            value -= 0x100000000
        return value

    def _pulse_to_rad(
        self,
        pulse: int,
        zero_pulse: int,
        zero_rad: float,
        direction: int,
    ) -> float:
        return ((pulse - zero_pulse) * RAD_PER_PULSE * direction) + zero_rad

    def _rad_to_pulse(
        self,
        rad: float,
        zero_pulse: int,
        zero_rad: float,
        direction: int,
    ) -> int:
        pulse_delta = direction * (rad - zero_rad) / RAD_PER_PULSE
        return int(round(zero_pulse + pulse_delta))

    def _clip_rad(
        self,
        value: float,
        lower: float,
        upper: float,
        axis: str,
    ) -> float:
        clipped = max(lower, min(upper, float(value)))
        if clipped != value:
            self.get_logger().warn(
                f'{axis} command clipped: {value:.4f} -> {clipped:.4f} rad')
        return clipped

    def _apply_profile_velocity(
        self,
        dxl_id: int,
        vel_rad_s: float,
        label: str,
    ) -> None:
        if not self.is_connected:
            return
        if abs(vel_rad_s) > 1e-3:
            vel_unit = int(round(abs(vel_rad_s) / RAD_PER_SEC_PER_VEL_UNIT))
            vel_unit = max(5, min(self.profile_velocity, vel_unit))
        else:
            vel_unit = self.move_profile_velocity

        last_vel = (
            self.last_pan_profile_vel
            if dxl_id == self.pan_id
            else self.last_tilt_profile_vel
        )
        if last_vel is not None and abs(vel_unit - last_vel) <= 2:
            return
        if self._write4(
            dxl_id, ADDR_PROFILE_VELOCITY, vel_unit, f'{label} profile velocity'
        ):
            if dxl_id == self.pan_id:
                self.last_pan_profile_vel = vel_unit
            else:
                self.last_tilt_profile_vel = vel_unit

    def _command_pan(
        self, pan_rad: float, vel_rad_s: float = 0.0, force: bool = True
    ) -> bool:
        self._check_and_recover_motor(self.pan_id, 'pan')
        pan_rad = self._clip_rad(
            pan_rad, self.pan_min_rad, self.pan_max_rad, 'pan')
        pan_pulse = self._rad_to_pulse(
            pan_rad,
            self.pan_zero,
            self.pan_zero_rad,
            self.pan_dir)
        if (
            not force
            and self.last_pan_goal_pulse == pan_pulse
            and self.last_present_pan_pulse is not None
            and abs(self.last_present_pan_pulse - pan_pulse) <= 15
        ):
            return True
        self._apply_profile_velocity(self.pan_id, vel_rad_s, 'pan')
        ok = self._write_position(self.pan_id, pan_pulse)
        if ok:
            self.last_pan_goal_pulse = pan_pulse
        return ok

    def _command_tilt(
        self, tilt_rad: float, vel_rad_s: float = 0.0, force: bool = True
    ) -> bool:
        self._check_and_recover_motor(self.tilt_id, 'tilt')
        tilt_rad = self._clip_rad(
            tilt_rad, self.tilt_min_rad, self.tilt_max_rad, 'tilt')
        tilt_pulse = self._rad_to_pulse(
            tilt_rad,
            self.tilt_zero,
            self.tilt_zero_rad,
            self.tilt_dir)
        if (
            not force
            and self.last_tilt_goal_pulse == tilt_pulse
            and self.last_present_tilt_pulse is not None
            and abs(self.last_present_tilt_pulse - tilt_pulse) <= 15
        ):
            return True
        self._apply_profile_velocity(self.tilt_id, vel_rad_s, 'tilt')
        ok = self._write_position(self.tilt_id, tilt_pulse)
        if ok:
            self.last_tilt_goal_pulse = tilt_pulse
        return ok

    def _joint_command_callback(self, msg: JointState) -> None:
        if self.is_calibrating:
            return
        success = True
        for idx, (name, pos_rad) in enumerate(zip(msg.name, msg.position)):
            vel_rad = (
                msg.velocity[idx]
                if idx < len(msg.velocity) and math.isfinite(msg.velocity[idx])
                else 0.0
            )
            if name == PAN_JOINT_NAME:
                success = self._command_pan(pos_rad, vel_rad, force=False) and success
            elif name == TILT_JOINT_NAME:
                success = self._command_tilt(pos_rad, vel_rad, force=False) and success
        if not success:
            self.get_logger().warn(
                'Failed to apply one or more joint commands')

    def _move_servo_callback(self, request, response):
        if self.is_calibrating:
            response.success = False
            return response
        pan_ok = self._command_pan(request.pan)
        tilt_ok = self._command_tilt(request.tilt)
        response.success = bool(pan_ok and tilt_ok)
        return response

    def _publish_joint_states_now(self) -> None:
        if not self._connect():
            return
        pan_pulse = self._read_position(self.pan_id)
        tilt_pulse = self._read_position(self.tilt_id)
        if pan_pulse is None or tilt_pulse is None:
            return
        self.last_present_pan_pulse = pan_pulse
        self.last_present_tilt_pulse = tilt_pulse

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = [PAN_JOINT_NAME, TILT_JOINT_NAME]
        msg.position = [
            self._pulse_to_rad(
                pan_pulse,
                self.pan_zero,
                self.pan_zero_rad,
                self.pan_dir),
            self._pulse_to_rad(
                tilt_pulse,
                self.tilt_zero,
                self.tilt_zero_rad,
                self.tilt_dir),
        ]
        msg.velocity = [0.0, 0.0]
        self.joint_state_pub.publish(msg)

    def _timer_callback(self) -> None:
        if self.is_calibrating:
            return
        self._publish_joint_states_now()

    def _close_port(self, disable_torque: bool = True) -> None:
        if self.port_open and disable_torque:
            for dxl_id in (self.pan_id, self.tilt_id):
                try:
                    self.packet_handler.write1ByteTxRx(
                        self.port_handler,
                        dxl_id,
                        ADDR_TORQUE_ENABLE,
                        TORQUE_OFF)
                except Exception as exc:
                    self.get_logger().debug(
                        f'Ignoring torque off failure for id={dxl_id}: {exc}')

        if self.port_open:
            try:
                self.port_handler.closePort()
            except Exception as exc:
                self.get_logger().debug(f'Ignoring port close failure: {exc}')

        self.port_open = False
        self.is_connected = False

    def destroy_node(self):
        self._close_port(disable_torque=True)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = HeadServoNode()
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
