#!/usr/bin/env python3
"""頭部 Dynamixel サーボ（パン・チルト）の手動キャリブレーションスクリプト。

トルクを解放した状態で各軸を手動で基準（ストッパー／ゼロ）位置へ移動し、
Enter 押下時のエンコーダ値を読み取って calibration.txt に保存する。
"""

import argparse
import os
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

try:
    from . import calib_config
except ImportError:
    import calib_config


def to_signed_32(value: int) -> int:
    """32 bit 符号なし整数を符号付き整数へ変換する。"""
    if value > 0x7FFFFFFF:
        value -= 0x100000000
    return value


def open_port(device_name: str, baudrate: int) -> tuple[PortHandler, PacketHandler]:
    """シリアルポートを開き、ボーレートを設定する。"""
    port = PortHandler(device_name)
    packet = PacketHandler(calib_config.PROTOCOL_VER)

    if not port.openPort():
        sys.exit(f'[ERROR] Failed to open port: {device_name}')
    if not port.setBaudRate(baudrate):
        port.closePort()
        sys.exit(f'[ERROR] Failed to set baud rate: {baudrate}')

    print(f'Port {device_name} opened at {baudrate} bps')
    return port, packet


def set_torque(
    port: PortHandler,
    packet: PacketHandler,
    dxl_id: int,
    enable: bool,
) -> None:
    """指定 ID のサーボトルクを有効または無効にする。"""
    val = calib_config.TORQUE_ENABLE if enable else calib_config.TORQUE_DISABLE
    result, error = packet.write1ByteTxRx(
        port, dxl_id, calib_config.ADDR_TORQUE_ENABLE, val
    )
    if result != COMM_SUCCESS:
        print(f'[WARN] ID {dxl_id} torque write failed: {packet.getTxRxResult(result)}')
    elif error:
        print(f'[WARN] ID {dxl_id} torque error: {packet.getRxPacketError(error)}')


def set_operating_mode(
    port: PortHandler,
    packet: PacketHandler,
    dxl_id: int,
    operating_mode: int,
) -> None:
    """トルク OFF 状態で Operating Mode (3 または 5) を設定する。"""
    set_torque(port, packet, dxl_id, False)
    time.sleep(0.02)
    result, error = packet.write1ByteTxRx(
        port, dxl_id, calib_config.ADDR_OPERATING_MODE, operating_mode
    )
    if result != COMM_SUCCESS:
        print(
            f'[WARN] ID {dxl_id} operating mode write failed: '
            f'{packet.getTxRxResult(result)}'
        )
    elif error:
        print(
            f'[WARN] ID {dxl_id} operating mode error: '
            f'{packet.getRxPacketError(error)}'
        )
    if operating_mode == calib_config.OPERATING_MODE_POSITION:
        for addr, target, label in (
            (calib_config.ADDR_MIN_POSITION_LIMIT, 0, 'min position limit'),
            (calib_config.ADDR_MAX_POSITION_LIMIT, calib_config.PULSE_PER_REV - 1, 'max position limit'),
        ):
            cur, r_read, e_read = packet.read4ByteTxRx(port, dxl_id, addr)
            if r_read != COMM_SUCCESS or e_read != 0 or cur != target:
                r_wr, e_wr = packet.write4ByteTxRx(port, dxl_id, addr, target)
                if r_wr != COMM_SUCCESS:
                    print(f'[WARN] ID {dxl_id} {label} write failed: {packet.getTxRxResult(r_wr)}')
                elif e_wr:
                    print(f'[WARN] ID {dxl_id} {label} error: {packet.getRxPacketError(e_wr)}')
                time.sleep(0.02)


def read_position(port: PortHandler, packet: PacketHandler, dxl_id: int) -> int:
    """指定 ID の現在位置パルス値を符号付き整数で読み取る。"""
    pos, result, error = packet.read4ByteTxRx(
        port, dxl_id, calib_config.ADDR_PRESENT_POSITION
    )
    if result != COMM_SUCCESS:
        sys.exit(
            f'[ERROR] ID {dxl_id} read position failed: '
            f'{packet.getTxRxResult(result)}'
        )
    if error:
        print(f'[WARN] ID {dxl_id} position error: {packet.getRxPacketError(error)}')
    return to_signed_32(pos)


def calibrate_motor(
    port: PortHandler,
    packet: PacketHandler,
    name: str,
    dxl_id: int,
    hold_sec: float = 1.0,
) -> int:
    """対話形式で単一軸の基準パルスを計測する。"""
    print(f'\n--- {name} (ID {dxl_id}) calibration ---')
    set_torque(port, packet, dxl_id, False)
    print(f'Torque released. Move the {name} motor to its MECHANICAL ZERO position.')
    input('Press Enter when ready...')

    set_torque(port, packet, dxl_id, True)
    time.sleep(max(0.1, hold_sec))
    pos = read_position(port, packet, dxl_id)
    print(
        f'Recorded zero offset: {pos} units '
        f'({pos * calib_config.DEG_PER_UNIT:.2f} deg raw)'
    )
    set_torque(port, packet, dxl_id, False)
    return pos


def save_calibration(calib_file: str, pan_zero: int, tilt_zero: int) -> None:
    """キャリブレーション結果（pan_zero / tilt_zero）をファイルへ保存する。"""
    resolved = os.path.abspath(os.path.expanduser(calib_file))
    parent = os.path.dirname(resolved)
    if parent:
        os.makedirs(parent, exist_ok=True)
    with open(resolved, 'w', encoding='utf-8') as f:
        f.write(f'pan_zero={int(pan_zero)}\n')
        f.write(f'tilt_zero={int(tilt_zero)}\n')
    print(f'\nCalibration saved to {resolved}')
    print(f'  pan_zero  = {pan_zero}')
    print(f'  tilt_zero = {tilt_zero}')


def parse_args(argv=None) -> argparse.Namespace:
    """コマンドライン引数を解析する。"""
    parser = argparse.ArgumentParser(
        description='Manual calibration tool for pan-tilt Dynamixel head.'
    )
    parser.add_argument(
        '--port',
        default=calib_config.DEVICE_NAME,
        help=f'Dynamixel serial port (default: {calib_config.DEVICE_NAME})',
    )
    parser.add_argument(
        '--baudrate',
        type=int,
        default=calib_config.BAUDRATE,
        help=f'Serial baudrate (default: {calib_config.BAUDRATE})',
    )
    parser.add_argument(
        '--pan-id',
        type=int,
        default=calib_config.ID_PAN,
        help=f'Pan motor ID (default: {calib_config.ID_PAN})',
    )
    parser.add_argument(
        '--tilt-id',
        type=int,
        default=calib_config.ID_TILT,
        help=f'Tilt motor ID (default: {calib_config.ID_TILT})',
    )
    parser.add_argument(
        '--operating-mode',
        type=int,
        choices=(
            calib_config.OPERATING_MODE_POSITION,
            calib_config.OPERATING_MODE_CURRENT_BASED_POSITION,
        ),
        default=None,
        help='Optional Operating Mode (3 or 5) to write before calibration.',
    )
    parser.add_argument(
        '--hold-sec',
        type=float,
        default=1.0,
        help='Wait seconds after torque enable before reading encoder (default: 1.0)',
    )
    parser.add_argument(
        '--output',
        default=calib_config.CALIB_FILE,
        help=f'Output calibration file path (default: {calib_config.CALIB_FILE})',
    )
    return parser.parse_args(argv)


def main(argv=None) -> None:
    """手動キャリブレーションを実行する。"""
    args = parse_args(argv)
    print('=== Pan-Tilt Dynamixel Manual Calibration ===')
    port, packet = open_port(args.port, args.baudrate)

    if args.operating_mode is not None:
        set_operating_mode(port, packet, args.pan_id, args.operating_mode)
        set_operating_mode(port, packet, args.tilt_id, args.operating_mode)

    set_torque(port, packet, args.pan_id, False)
    set_torque(port, packet, args.tilt_id, False)

    try:
        pan_zero = calibrate_motor(
            port, packet, 'PAN', args.pan_id, hold_sec=args.hold_sec
        )
        tilt_zero = calibrate_motor(
            port, packet, 'TILT', args.tilt_id, hold_sec=args.hold_sec
        )
        save_calibration(args.output, pan_zero, tilt_zero)
        print('\nCalibration complete. Motors are free.')
    finally:
        port.closePort()


if __name__ == '__main__':
    main()
