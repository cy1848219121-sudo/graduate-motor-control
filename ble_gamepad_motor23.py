#!/usr/bin/env python3
"""通过 BLE 手柄控制电机位置。

手柄数据格式沿用 recv_ble.py:
    byte0-1: X 摇杆 little-endian uint16
    byte2-3: Y 摇杆 little-endian uint16
    byte4:   bit0=摇杆按键 SW, bit1=按键1 BTN1, bit2=按键2 BTN2

默认控制逻辑:
    - 摇杆按键 SW 控制 1 号电机正转
    - 按键1 BTN1 控制 1 号电机反转
    - X 轴对应 2 号电机目标位置 ,换向空隙4.5
    - Y 轴对应 3 号电机目标位置 ,换向空隙4
    - 按键2 BTN2 仅保留并显示状态，不下发动作

程序会把摇杆值映射到 -max-position 到 +max-position 的目标位置，
并记录上一次已下发的目标位置，只在目标变化超过 deadband 时发送
目标位置。2、3 号电机使用 0x0057/0x0058 目标位置寄存器，
直接发送正负目标位置，不再额外写方向寄存器，也不需要按键授权。
没有编码器位置回读时，这是开环位置对应。
"""

from __future__ import annotations

import argparse
import asyncio
import sys
import threading
import time
from dataclasses import dataclass

from motor import DriverCommand, MotorDriverProtocol, format_hex

try:
    from bleak import BleakClient, BleakScanner
except ImportError:  # pragma: no cover
    BleakClient = None
    BleakScanner = None

try:
    from serial import SerialException
except ImportError as exc:  # pragma: no cover
    SerialException = Exception
    SERIAL_IMPORT_ERROR: ImportError | None = exc
else:
    SERIAL_IMPORT_ERROR = None


DEFAULT_DEVICE_NAME = "ESP32_Gamepad"
DEFAULT_CHAR_UUID = "abcd1234-5678-1234-5678-1234567890ab"
DEFAULT_AXIS_MIN = 0
DEFAULT_AXIS_CENTER = 2048
DEFAULT_AXIS_MAX = 4095
DEFAULT_MAX_POSITION_TURNS = 15.0
DEFAULT_SPEED = 1000.0
DEFAULT_DRIVE_SPEED = 8000.0
DEFAULT_DRIVE_TURNS = 30.0
DEFAULT_POSITION_DEADBAND_TURNS = 0.05
SERIAL_FRAME_GAP_SECONDS = 0.03
SEND_INTERVAL_SECONDS = 0.02


@dataclass(frozen=True)
class GamepadState:
    x: int
    y: int
    sw: bool
    btn1: bool
    btn2: bool


@dataclass
class AxisMotorState:
    driver_id: int
    axis_name: str
    protocol: MotorDriverProtocol
    last_position: float = 0.0
    driver_speed: float | None = None
    driver_direction: bool | None = None
    motor_enabled: bool = False


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="通过 BLE 手柄读取 X/Y/按键状态，并控制电机位置。"
    )
    parser.add_argument("--port", help="RS485 串口，例如 /dev/ttyUSB0。省略时交互输入。")
    parser.add_argument("--device-name", default=DEFAULT_DEVICE_NAME, help="BLE 设备名。")
    parser.add_argument("--address", help="BLE MAC 地址；提供后跳过按名称扫描。")
    parser.add_argument("--char-uuid", default=DEFAULT_CHAR_UUID, help="BLE notify 特征 UUID。")
    parser.add_argument("--axis-min", type=int, default=DEFAULT_AXIS_MIN, help="摇杆最小 ADC 值。")
    parser.add_argument("--axis-center", type=int, default=DEFAULT_AXIS_CENTER, help="摇杆中心 ADC 值。")
    parser.add_argument("--axis-max", type=int, default=DEFAULT_AXIS_MAX, help="摇杆最大 ADC 值。")
    parser.add_argument(
        "--max-position",
        type=float,
        default=DEFAULT_MAX_POSITION_TURNS,
        help="摇杆满量程对应的最大位置/圈数，默认 15。",
    )
    parser.add_argument("--speed", type=float, default=DEFAULT_SPEED, help="2、3 号电机速度。")
    parser.add_argument("--drive-speed", type=float, default=DEFAULT_DRIVE_SPEED, help="1 号前进/后退电机速度。")
    parser.add_argument("--drive-turns", type=float, default=DEFAULT_DRIVE_TURNS, help="1 号电机每帧点动圈数。")
    parser.add_argument(
        "--deadband",
        type=float,
        default=DEFAULT_POSITION_DEADBAND_TURNS,
        help="目标位置变化小于该圈数时不下发，默认 0.05。",
    )
    parser.add_argument(
        "--scan-timeout",
        type=float,
        default=5.0,
        help="BLE 扫描超时时间，默认 5 秒。",
    )
    parser.add_argument(
        "--quiet-serial",
        action="store_true",
        help="关闭串口发送/接收十六进制日志。",
    )
    return parser.parse_args()


def parse_gamepad_packet(data: bytearray | bytes) -> GamepadState | None:
    if len(data) != 5:
        print(f"忽略异常 BLE 包: {bytes(data).hex(' ')}", file=sys.stderr)
        return None

    buttons = data[4]
    return GamepadState(
        x=data[0] | (data[1] << 8),
        y=data[2] | (data[3] << 8),
        sw=bool(buttons & 0x01),
        btn1=bool(buttons & 0x02),
        btn2=bool(buttons & 0x04),
    )


def axis_to_position(raw: int, *, axis_min: int, axis_center: int, axis_max: int, max_position: float) -> float:
    """把中心回零的摇杆 ADC 值映射成 signed 目标位置。"""
    if raw >= axis_center:
        span = max(axis_max - axis_center, 1)
        ratio = (raw - axis_center) / span
    else:
        span = max(axis_center - axis_min, 1)
        ratio = -((axis_center - raw) / span)

    ratio = max(-1.0, min(1.0, ratio))
    return ratio * max_position


def receiver(ser, stop_event: threading.Event, *, quiet: bool) -> None:
    while not stop_event.is_set():
        try:
            data = ser.read(1)
        except SerialException as exc:
            print(f"\n串口读取失败: {exc}", file=sys.stderr)
            stop_event.set()
            return

        if not data:
            continue

        frame = bytearray(data)
        while not stop_event.is_set():
            time.sleep(SERIAL_FRAME_GAP_SECONDS)
            waiting = ser.in_waiting
            if waiting <= 0:
                break
            frame.extend(ser.read(waiting))

        if not quiet:
            timestamp = time.strftime("%H:%M:%S")
            print(f"\n[{timestamp}] 收到回传: {format_hex(bytes(frame))}", flush=True)


def send_command(ser, command: DriverCommand, *, quiet: bool) -> None:
    ser.write(command.payload)
    ser.flush()
    if not quiet:
        timestamp = time.strftime("%H:%M:%S")
        print(
            f"[{timestamp}] 已发送 驱动器{command.driver_id} {command.name}: {command.hex}",
            flush=True,
        )
    time.sleep(SEND_INTERVAL_SECONDS)


def send_commands(ser, commands: list[DriverCommand], *, quiet: bool) -> None:
    for command in commands:
        send_command(ser, command, quiet=quiet)
        time.sleep(SERIAL_FRAME_GAP_SECONDS)


def prepare_motor(ser, motor: AxisMotorState, *, speed: float, quiet: bool) -> None:
    send_command(ser, motor.protocol.disable(), quiet=quiet)
    send_commands(ser, motor.protocol.set_speed(speed), quiet=quiet)
    motor.driver_speed = speed
    motor.motor_enabled = False


def move_motor_to_target(
    ser,
    motor: AxisMotorState,
    *,
    target_position: float,
    speed: float,
    deadband: float,
    quiet: bool,
) -> None:
    delta = target_position - motor.last_position
    if abs(delta) < deadband:
        return

    commands: list[DriverCommand] = []
    if motor.driver_speed != speed:
        commands.extend(motor.protocol.set_speed(speed))
        motor.driver_speed = speed

    commands.extend(motor.protocol.set_target_position(target_position))
    if not motor.motor_enabled:
        commands.append(motor.protocol.enable(True))
        motor.motor_enabled = True

    send_commands(ser, commands, quiet=quiet)
    motor.last_position = target_position

    print(
        f"驱动器{motor.driver_id}({motor.axis_name}) "
        f"目标位置 {target_position:.2f}, 变化量 {delta:.2f}",
        flush=True,
    )


def jog_motor(
    ser,
    motor: AxisMotorState,
    *,
    forward: bool,
    speed: float,
    turns: float,
    quiet: bool,
) -> None:
    """按按钮控制 1 号电机持续点动。"""
    commands: list[DriverCommand] = []
    if motor.driver_speed != speed:
        commands.extend(motor.protocol.set_speed(speed))
        motor.driver_speed = speed

    if motor.driver_direction is None or motor.driver_direction != forward:
        commands.append(motor.protocol.set_direction(forward))
        motor.driver_direction = forward

    commands.extend(motor.protocol.set_turns(turns))
    if not motor.motor_enabled:
        commands.append(motor.protocol.enable(True))
        motor.motor_enabled = True

    send_commands(ser, commands, quiet=quiet)
    direction_label = "正转" if forward else "反转"
    print(f"驱动器{motor.driver_id}({motor.axis_name}) {direction_label}: 点动 {turns:.2f}", flush=True)


def stop_jog_motor(ser, motor: AxisMotorState, *, quiet: bool) -> None:
    """按钮松开后停止 1 号点动电机。"""
    if not motor.motor_enabled:
        return

    send_commands(
        ser,
        motor.protocol.set_turns(0.0) + [motor.protocol.disable()],
        quiet=quiet,
    )
    motor.motor_enabled = False
    print(f"驱动器{motor.driver_id}({motor.axis_name}) 已停止。", flush=True)


def handle_drive_motor(ser, state: GamepadState, motor: AxisMotorState, args: argparse.Namespace) -> None:
    if state.sw and state.btn1:
        stop_jog_motor(ser, motor, quiet=args.quiet_serial)
        print("SW 与 BTN1 同时按下，1 号电机已停止以避免方向冲突。", flush=True)
        return

    if state.sw:
        jog_motor(
            ser,
            motor,
            forward=True,
            speed=args.drive_speed,
            turns=args.drive_turns,
            quiet=args.quiet_serial,
        )
        return

    if state.btn1:
        jog_motor(
            ser,
            motor,
            forward=False,
            speed=args.drive_speed,
            turns=args.drive_turns,
            quiet=args.quiet_serial,
        )
        return

    stop_jog_motor(ser, motor, quiet=args.quiet_serial)


def handle_gamepad_state(ser, state: GamepadState, motors: dict[str, AxisMotorState], args: argparse.Namespace) -> None:
    target_x = axis_to_position(
        state.x,
        axis_min=args.axis_min,
        axis_center=args.axis_center,
        axis_max=args.axis_max,
        max_position=args.max_position,
    )
    target_y = axis_to_position(
        state.y,
        axis_min=args.axis_min,
        axis_center=args.axis_center,
        axis_max=args.axis_max,
        max_position=args.max_position,
    )

    if state.btn2:
        print("BTN2 已按下: 当前保留功能，未下发动作。", flush=True)

    handle_drive_motor(ser, state, motors["drive"], args)

    move_motor_to_target(
        ser,
        motors["x"],
        target_position=target_x,
        speed=args.speed,
        deadband=args.deadband,
        quiet=args.quiet_serial,
    )
    move_motor_to_target(
        ser,
        motors["y"],
        target_position=target_y,
        speed=args.speed,
        deadband=args.deadband,
        quiet=args.quiet_serial,
    )


async def find_ble_address(args: argparse.Namespace) -> str | None:
    if args.address:
        return args.address

    if BleakScanner is None:
        print("未安装 bleak，请先执行: pip install bleak", file=sys.stderr)
        return None

    print(f"正在扫描 BLE 设备: {args.device_name}")
    devices = await BleakScanner.discover(timeout=args.scan_timeout)
    target = next((device for device in devices if (device.name or "") == args.device_name), None)
    if target is None:
        print(f"未找到 BLE 设备: {args.device_name}", file=sys.stderr)
        return None
    return target.address


async def ble_control_loop(ser, motors: dict[str, AxisMotorState], args: argparse.Namespace) -> None:
    if BleakClient is None:
        print("未安装 bleak，请先执行: pip install bleak", file=sys.stderr)
        return

    address = await find_ble_address(args)
    if address is None:
        return

    queue: asyncio.Queue[GamepadState] = asyncio.Queue(maxsize=1)

    def handle_notify(_sender, data: bytearray) -> None:
        state = parse_gamepad_packet(data)
        if state is None:
            return
        if queue.full():
            try:
                queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
        queue.put_nowait(state)

    print(f"正在连接 BLE: {address}")
    async with BleakClient(address) as client:
        print(f"BLE 已连接: {client.is_connected}")
        await client.start_notify(args.char_uuid, handle_notify)
        print("开始接收手柄数据。SW=1号正转，BTN1=1号反转，X/Y 直接控制2/3号，BTN2=保留，Ctrl+C 退出。")

        while True:
            state = await queue.get()
            print(
                f"X={state.x:4d} Y={state.y:4d} "
                f"SW={int(state.sw)} BTN1={int(state.btn1)} BTN2={int(state.btn2)}",
                flush=True,
            )
            handle_gamepad_state(ser, state, motors, args)


def main() -> None:
    args = parse_args()
    if BleakClient is None or BleakScanner is None:
        print("未安装 bleak，请先执行: pip install bleak", file=sys.stderr)
        sys.exit(1)
    if SERIAL_IMPORT_ERROR is not None:
        print("未安装 pyserial，请先执行: pip install pyserial", file=sys.stderr)
        sys.exit(1)

    from open_serial import open_serial_port

    motors = {
        "drive": AxisMotorState(1, "DRIVE", MotorDriverProtocol(0x01)),
        "x": AxisMotorState(2, "X", MotorDriverProtocol(0x02)),
        "y": AxisMotorState(3, "Y", MotorDriverProtocol(0x03)),
    }

    try:
        ser = open_serial_port(args.port, timeout=0.2)
    except SerialException as exc:
        print(f"打开串口失败: {exc}", file=sys.stderr)
        sys.exit(1)

    stop_event = threading.Event()
    recv_thread = threading.Thread(
        target=receiver,
        args=(ser, stop_event),
        kwargs={"quiet": args.quiet_serial},
        daemon=True,
    )
    recv_thread.start()

    print(
        f"串口已打开: {ser.port} | {ser.baudrate} bps | "
        f"8 data bits | no parity | 2 stop bits"
    )
    print(
        f"映射: X->驱动器2, Y->驱动器3 | 位置范围 +/-{args.max_position:g} | "
        f"速度 {args.speed:g} | deadband {args.deadband:g}"
    )
    print(
        f"前进/后退: SW->驱动器1正转, BTN1->驱动器1反转 | "
        f"速度 {args.drive_speed:g} | 每帧点动 {args.drive_turns:g}"
    )

    try:
        prepare_motor(ser, motors["drive"], speed=args.drive_speed, quiet=args.quiet_serial)
        for motor in (motors["x"], motors["y"]):
            prepare_motor(ser, motor, speed=args.speed, quiet=args.quiet_serial)
        asyncio.run(ble_control_loop(ser, motors, args))
    except KeyboardInterrupt:
        print("\n用户中断，准备退出。")
    except SerialException as exc:
        print(f"串口发送失败: {exc}", file=sys.stderr)
    finally:
        for motor in motors.values():
            try:
                send_command(ser, motor.protocol.disable(), quiet=args.quiet_serial)
            except SerialException:
                pass
        stop_event.set()
        recv_thread.join(timeout=1)
        if ser.is_open:
            ser.close()
        print("串口已关闭。")


if __name__ == "__main__":
    main()
