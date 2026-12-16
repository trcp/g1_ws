# Copyright (c) 2026 Nakatogawa Laboratory. All rights reserved.

"""HeadServoNode の Mode 3 / Mode 5 対応および手動キャリブレーション機能の単体テスト。"""

import os
import sys
import tempfile
import types
import unittest
from unittest.mock import MagicMock


def _ensure_ros_and_dxl_stubs():
    """ROS 2 や dynamixel_sdk が無い環境向けの最小限スタブを登録する。"""
    if 'rclpy' not in sys.modules:
        rclpy = types.ModuleType('rclpy')
        rclpy.init = MagicMock()
        rclpy.ok = MagicMock(return_value=True)
        rclpy.spin = MagicMock()
        rclpy.shutdown = MagicMock()
        sys.modules['rclpy'] = rclpy

        executors = types.ModuleType('rclpy.executors')
        executors.ExternalShutdownException = type(
            'ExternalShutdownException', (Exception,), {})
        sys.modules['rclpy.executors'] = executors

        rclpy_node = types.ModuleType('rclpy.node')

        class _StubParameter:
            def __init__(self, value):
                self.value = value

        class _StubLogger:
            def info(self, msg):
                pass

            def warn(self, msg):
                pass

            def error(self, msg):
                pass

            def debug(self, msg):
                pass

        class _StubClock:
            def now(self):
                now_mock = MagicMock()
                now_mock.to_msg.return_value = MagicMock()
                return now_mock

        class _StubNode:
            def __init__(self, name):
                self._name = name
                self._params = {}
                self._logger = _StubLogger()
                self._clock = _StubClock()

            def declare_parameter(self, name, default_value):
                self._params.setdefault(name, default_value)

            def get_parameter(self, name):
                return _StubParameter(self._params[name])

            def get_logger(self):
                return self._logger

            def get_clock(self):
                return self._clock

            def create_publisher(self, *args, **kwargs):
                return MagicMock()

            def create_subscription(self, *args, **kwargs):
                return MagicMock()

            def create_service(self, *args, **kwargs):
                return MagicMock()

            def create_timer(self, *args, **kwargs):
                return MagicMock()

            def destroy_node(self):
                pass

        rclpy_node.Node = _StubNode
        sys.modules['rclpy.node'] = rclpy_node

    if 'sensor_msgs.msg' not in sys.modules:
        sensor_msgs = types.ModuleType('sensor_msgs')
        sensor_msgs_msg = types.ModuleType('sensor_msgs.msg')

        class _JointState:
            def __init__(self):
                self.header = MagicMock()
                self.name = []
                self.position = []
                self.velocity = []

        sensor_msgs_msg.JointState = _JointState
        sys.modules['sensor_msgs'] = sensor_msgs
        sys.modules['sensor_msgs.msg'] = sensor_msgs_msg

    if 'std_srvs.srv' not in sys.modules:
        std_srvs = types.ModuleType('std_srvs')
        std_srvs_srv = types.ModuleType('std_srvs.srv')

        class _Trigger:
            class Request:
                pass

            class Response:
                def __init__(self):
                    self.success = False
                    self.message = ''

        std_srvs_srv.Trigger = _Trigger
        sys.modules['std_srvs'] = std_srvs
        sys.modules['std_srvs.srv'] = std_srvs_srv

    if 'erasers_g1_interfaces.srv' not in sys.modules:
        iface = types.ModuleType('erasers_g1_interfaces')
        iface_srv = types.ModuleType('erasers_g1_interfaces.srv')

        class _MoveServo:
            class Request:
                def __init__(self):
                    self.pan = 0.0
                    self.tilt = 0.0

            class Response:
                def __init__(self):
                    self.success = False

        iface_srv.MoveServo = _MoveServo
        sys.modules['erasers_g1_interfaces'] = iface
        sys.modules['erasers_g1_interfaces.srv'] = iface_srv

    if 'dynamixel_sdk' not in sys.modules:
        dxl = types.ModuleType('dynamixel_sdk')
        dxl.COMM_SUCCESS = 0
        dxl.PortHandler = MagicMock()
        dxl.PacketHandler = MagicMock()
        sys.modules['dynamixel_sdk'] = dxl


_ensure_ros_and_dxl_stubs()

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PKG_ROOT not in sys.modules and PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from erasers_g1_head_servo_controller import calibration  # noqa: E402
from erasers_g1_head_servo_controller import head_servo_node  # noqa: E402


def _make_bare_node(operating_mode=5, calibration_mode='auto'):
    """__init__ のハードウェア接続をバイパスして HeadServoNode インスタンスを生成する。"""
    node = head_servo_node.HeadServoNode.__new__(head_servo_node.HeadServoNode)
    node._logger = MagicMock()
    node.get_logger = lambda: node._logger
    node.get_clock = lambda: MagicMock()
    node.dx_path = '/dev/ttyCH341USB0'
    node.baudrate = 1000000
    node.pan_id = 1
    node.tilt_id = 2
    node.operating_mode = operating_mode
    node.calibration_mode = calibration_mode
    node.calibration_file = ''
    node.normal_current_limit_mA = 600
    node.pan_current_limit_mA = 950
    node.tilt_current_limit_mA = 700
    node.pan_p_gain = 800
    node.pan_i_gain = 120
    node.pan_d_gain = 400
    node.tilt_p_gain = 600
    node.tilt_i_gain = 50
    node.tilt_d_gain = 300
    node.auto_calibrate = (calibration_mode == 'auto')
    node.pan_zero = 4021
    node.tilt_zero = 34
    node.pan_zero_rad = -0.8727
    node.tilt_zero_rad = -1.5010
    node.pan_min_rad = -0.7
    node.pan_max_rad = 0.7
    node.tilt_min_rad = -1.57
    node.tilt_max_rad = 1.1
    node.pan_dir = -1
    node.tilt_dir = 1
    node.profile_velocity = 1000
    node.move_profile_velocity = 80
    node.port_handler = MagicMock()
    node.packet_handler = MagicMock()
    node.port_open = True
    node.is_connected = True
    node.last_connect_attempt = 0.0
    node.last_pan_goal_pulse = None
    node.last_tilt_goal_pulse = None
    node.last_present_pan_pulse = None
    node.last_present_tilt_pulse = None
    node.last_pan_profile_vel = None
    node.last_tilt_profile_vel = None
    node.last_pan_health_check = 0.0
    node.last_tilt_health_check = 0.0
    node.is_calibrating = False
    node.joint_state_pub = MagicMock()
    return node


class TestHeadServoModes(unittest.TestCase):
    """Mode 3 / Mode 5 および手動キャリブレーション機能のテスト群。"""

    def test_clamp_pulse_mode3_and_mode5(self):
        """Mode 3 では 0..4095、Mode 5 では拡張範囲にクランプされることを確認する。"""
        node_m3 = _make_bare_node(operating_mode=3)
        self.assertEqual(node_m3._clamp_pulse(-10), 0)
        self.assertEqual(node_m3._clamp_pulse(2048), 2048)
        self.assertEqual(node_m3._clamp_pulse(5000), 4095)

        node_m5 = _make_bare_node(operating_mode=5)
        self.assertEqual(node_m5._clamp_pulse(-10), -10)
        self.assertEqual(node_m5._clamp_pulse(5000), 5000)
        self.assertEqual(node_m5._clamp_pulse(-2000000), -1048575)
        self.assertEqual(node_m5._clamp_pulse(2000000), 1048575)

    def test_setup_motor_skips_current_registers_in_mode3(self):
        """Mode 3 の _setup_motor が電流制限レジスタに書き込まず、EEPROM 範囲を 0..4095 に保証することを確認する。"""
        node = _make_bare_node(operating_mode=3)
        node.packet_handler.read1ByteTxRx.return_value = (0, 0, 0)
        node.packet_handler.read4ByteTxRx.side_effect = [
            (1536, 0, 0),  # ADDR_MIN_POSITION_LIMIT
            (2560, 0, 0),  # ADDR_MAX_POSITION_LIMIT
            (2738, 0, 0),  # ADDR_PRESENT_POSITION
        ]
        node.packet_handler.write1ByteTxRx.return_value = (0, 0)
        node.packet_handler.write2ByteTxRx.return_value = (0, 0)
        node.packet_handler.write4ByteTxRx.return_value = (0, 0)

        ok = node._setup_motor(1, 'pan')
        self.assertTrue(ok)

        written_1byte_addrs = [
            call.args[2] for call in node.packet_handler.write1ByteTxRx.call_args_list
        ]
        written_2byte_addrs = [
            call.args[2] for call in node.packet_handler.write2ByteTxRx.call_args_list
        ]
        written_4byte = [
            (call.args[2], call.args[3])
            for call in node.packet_handler.write4ByteTxRx.call_args_list
        ]
        self.assertIn(head_servo_node.ADDR_OPERATING_MODE, written_1byte_addrs)
        mode_writes = [
            call.args[3]
            for call in node.packet_handler.write1ByteTxRx.call_args_list
            if call.args[2] == head_servo_node.ADDR_OPERATING_MODE
        ]
        self.assertEqual(mode_writes, [3])
        self.assertNotIn(head_servo_node.ADDR_CURRENT_LIMIT, written_2byte_addrs)
        self.assertNotIn(head_servo_node.ADDR_GOAL_CURRENT, written_2byte_addrs)
        self.assertIn((head_servo_node.ADDR_MIN_POSITION_LIMIT, 0), written_4byte)
        self.assertIn((head_servo_node.ADDR_MAX_POSITION_LIMIT, 4095), written_4byte)
        self.assertIn((head_servo_node.ADDR_GOAL_POSITION, 2738), written_4byte)

    def test_setup_motor_mode3_skips_eeprom_write_when_already_full_range(self):
        """EEPROM の Position Limit が既に 0..4095 なら再書き込みしないことを確認する。"""
        node = _make_bare_node(operating_mode=3)
        node.packet_handler.read1ByteTxRx.return_value = (0, 0, 0)
        node.packet_handler.read4ByteTxRx.side_effect = [
            (0, 0, 0),     # ADDR_MIN_POSITION_LIMIT
            (4095, 0, 0),  # ADDR_MAX_POSITION_LIMIT
            (2048, 0, 0),  # ADDR_PRESENT_POSITION
        ]
        node.packet_handler.write1ByteTxRx.return_value = (0, 0)
        node.packet_handler.write2ByteTxRx.return_value = (0, 0)
        node.packet_handler.write4ByteTxRx.return_value = (0, 0)

        self.assertTrue(node._setup_motor(2, 'tilt'))
        written_4byte_addrs = [
            call.args[2] for call in node.packet_handler.write4ByteTxRx.call_args_list
        ]
        self.assertNotIn(head_servo_node.ADDR_MIN_POSITION_LIMIT, written_4byte_addrs)
        self.assertNotIn(head_servo_node.ADDR_MAX_POSITION_LIMIT, written_4byte_addrs)

    def test_setup_motor_writes_current_registers_in_mode5(self):
        """Mode 5 の _setup_motor が電流制限レジスタに書き込むことを確認する。"""
        node = _make_bare_node(operating_mode=5)
        node.packet_handler.read1ByteTxRx.return_value = (0, 0, 0)
        node.packet_handler.read4ByteTxRx.return_value = (2048, 0, 0)
        node.packet_handler.write1ByteTxRx.return_value = (0, 0)
        node.packet_handler.write2ByteTxRx.return_value = (0, 0)
        node.packet_handler.write4ByteTxRx.return_value = (0, 0)

        ok = node._setup_motor(1, 'pan')
        self.assertTrue(ok)

        written_2byte_addrs = [
            call.args[2] for call in node.packet_handler.write2ByteTxRx.call_args_list
        ]
        self.assertIn(head_servo_node.ADDR_CURRENT_LIMIT, written_2byte_addrs)
        self.assertIn(head_servo_node.ADDR_GOAL_CURRENT, written_2byte_addrs)

    def test_check_and_recover_motor_skips_goal_current_in_mode3(self):
        """Mode 3 のヘルスチェックで ADDR_GOAL_CURRENT を監視しないことを確認する。"""
        node = _make_bare_node(operating_mode=3)
        node.packet_handler.read1ByteTxRx.side_effect = [
            (0, 0, 0),
            (1, 0, 0),
        ]
        ok = node._check_and_recover_motor(1, 'pan')
        self.assertTrue(ok)
        node.packet_handler.read2ByteTxRx.assert_not_called()

    def test_auto_calibration_rejected_in_mode3(self):
        """Mode 3 では自動キャリブレーションが実行されず False を返すことを確認する。"""
        node = _make_bare_node(operating_mode=3, calibration_mode='auto')
        self.assertFalse(node._run_auto_calibration())

    def test_load_and_save_calibration_file(self):
        """calibration.txt の保存と読み込み、および手動キャリブレーションサービスを確認する。"""
        with tempfile.TemporaryDirectory() as tmpdir:
            calib_path = os.path.join(tmpdir, 'calibration.txt')
            calibration.save_calibration(calib_path, 1471, -120)

            node = _make_bare_node(operating_mode=3, calibration_mode='manual')
            self.assertTrue(node._load_calibration_file(calib_path))
            self.assertEqual(node.pan_zero, 1471)
            self.assertEqual(node.tilt_zero, -120)

            # 手動キャリブレーションサービス経由で現在値に更新・保存
            node.calibration_file = calib_path
            node.packet_handler.read4ByteTxRx.side_effect = [
                (2100, 0, 0),
                (1800, 0, 0),
                (2100, 0, 0),
                (1800, 0, 0),
            ]
            ok, _ = node._run_manual_calibration()
            self.assertTrue(ok)
            self.assertEqual(node.pan_zero, 2100)
            self.assertEqual(node.tilt_zero, 1800)

            with open(calib_path, 'r', encoding='utf-8') as fp:
                content = fp.read()
            self.assertIn('pan_zero=2100', content)
            self.assertIn('tilt_zero=1800', content)

    def test_to_signed_32(self):
        """32 bit 符号なし値から符号付きパルスへの変換を確認する。"""
        self.assertEqual(calibration.to_signed_32(4294967286), -10)
        self.assertEqual(calibration.to_signed_32(4021), 4021)


if __name__ == '__main__':
    unittest.main()
