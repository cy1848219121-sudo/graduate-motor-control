#!/usr/bin/env python3
"""驱动器键盘点动控制程序。"""

from __future__ import annotations

import os
import select
import sys
import termios
import threading
import time
import tty
from contextlib import contextmanager
from dataclasses import dataclass, field

from motor import DriverCommand, MotorDriverProtocol, format_hex
from open_serial import open_serial_port

try:
    from serial import SerialException
except ImportError:
    print("未安装 pyserial，请先执行: pip install pyserial", file=sys.stderr)
    sys.exit(1)


ARROW_KEY_NAMES = {
    "A": "DOWN",
    "B": "UP",
    "C": "RIGHT",
    "D": "LEFT",
}
JOG_TURNS_PER_CHUNK_FR = 15
JOG_TURNS_PER_CHUNK_DIR = 15
FRAME_GAP_SECONDS = 0.03
SEND_INTERVAL_SECONDS = 0.02
ESC_SEQUENCE_TIMEOUT_SECONDS = 0.1
KEY_RELEASE_TIMEOUT_SECONDS = 0.01
MAX_CONTINUOUS_RUN_SECONDS = 5
DIRECTION_CHANGE_SETTLE_SECONDS = 0.05
DIRECTION_CHANGE_EXTRA_TURNS = 20.0
DIRECTION_CHANGE_COMPENSATION_SPEED = 5000.0
VERBOSE_SERIAL_LOG = True


@dataclass(frozen=True)
class DriverControlConfig:
    driver_id: int
    speed: float
    turns_per_chunk: float
    forward_keys: tuple[str, ...]
    reverse_keys: tuple[str, ...]
    key_hint: str


@dataclass
class DriverControlState:
    active_direction: bool | None = None
    driver_direction: bool | None = None
    driver_speed: float | None = None
    last_key_at: float = 0.0
    motion_started_at: float | None = None
    motor_enabled: bool = False


@dataclass
class DriverController:
    config: DriverControlConfig
    protocol: MotorDriverProtocol
    state: DriverControlState = field(default_factory=DriverControlState)


DRIVER_CONTROLS = (
    DriverControlConfig(
        driver_id=0x01,
        speed=8000.0,
        turns_per_chunk=JOG_TURNS_PER_CHUNK_FR,
        forward_keys=("w", "W"),
        reverse_keys=("s", "S"),
        key_hint="W/S",
    ),
    DriverControlConfig(
        driver_id=0x02,
        speed=1000.0,
        turns_per_chunk=JOG_TURNS_PER_CHUNK_DIR,
        forward_keys=("RIGHT",),
        reverse_keys=("LEFT",),
        key_hint="RIGHT/LEFT",
    ),
    DriverControlConfig(
        driver_id=0x03,
        speed=1000.0,
        turns_per_chunk=JOG_TURNS_PER_CHUNK_DIR,
        forward_keys=("UP",),
        reverse_keys=("DOWN",),
        key_hint="UP/DOWN",
    ),
)


def receiver(ser, stop_event: threading.Event) -> None:
    """持续监听串口，并显示回传数据。"""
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
            time.sleep(FRAME_GAP_SECONDS)
            waiting = ser.in_waiting
            if waiting <= 0:
                break
            frame.extend(ser.read(waiting))

        if VERBOSE_SERIAL_LOG:
            timestamp = time.strftime("%H:%M:%S")
            print(f"\n[{timestamp}] 收到回传: {format_hex(bytes(frame))}", flush=True)


def send_command(ser, command: DriverCommand) -> None:
    """发送单条命令并打印日志。"""
    ser.write(command.payload)
    ser.flush()
    if VERBOSE_SERIAL_LOG:
        timestamp = time.strftime("%H:%M:%S")
        print(
            f"[{timestamp}] 已发送 驱动器{command.driver_id} {command.name}: {command.hex}",
            flush=True,
        )
    time.sleep(SEND_INTERVAL_SECONDS)


def send_commands(ser, commands: list[DriverCommand]) -> None:
    """按顺序发送多条命令。"""
    for command in commands:
        send_command(ser, command)
        time.sleep(FRAME_GAP_SECONDS)


def send_jog_motion(
    ser,
    protocol: MotorDriverProtocol,
    *,
    forward: bool,
    speed: float,
    turns: float,
    driver_direction: bool | None,
    driver_speed: float | None,
    motor_enabled: bool,
) -> tuple[bool, float, bool]:
    """按当前驱动器状态补齐最少命令，只更新必要寄存器。"""
    commands: list[DriverCommand] = []

    if driver_speed is None or driver_speed != speed:
        commands.extend(protocol.set_speed(speed))
        driver_speed = speed

    if driver_direction is None or driver_direction != forward:
        commands.append(protocol.set_direction(forward))
        driver_direction = forward

    commands.extend(protocol.set_turns(turns))

    if not motor_enabled:
        commands.append(protocol.enable(True))
        motor_enabled = True

    send_commands(ser, commands)
    return driver_direction, driver_speed, motor_enabled


def stop_motor(
    ser,
    protocol: MotorDriverProtocol,
    reason: str,
    *,
    zero_turns_first: bool = False,
) -> None:
    """按需先清零圈数，再失能驱动器并打印原因。"""
    if zero_turns_first:
        send_commands(ser, protocol.set_turns(0.0))
    send_command(ser, protocol.disable())
    print(reason, flush=True)


@contextmanager
def raw_keyboard_mode():
    """将终端切换到 raw 模式，便于实时读取按键字节流。"""
    if not sys.stdin.isatty():
        raise RuntimeError("当前标准输入不是终端，无法实时读取键盘按键。")

    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    try:
        tty.setraw(fd)
        termios.tcflush(fd, termios.TCIFLUSH)
        yield fd
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)


def read_char(fd: int) -> str:
    """从终端直接读取一个字节并按 latin-1 解码。"""
    return os.read(fd, 1).decode("latin-1")


def read_single_key(fd: int) -> str:
    """读取一个按键或方向键序列，并归一化成单个标识。"""
    key = read_char(fd)
    if key != "\x1b":
        return key

    ready, _, _ = select.select([sys.stdin], [], [], ESC_SEQUENCE_TIMEOUT_SECONDS)
    if not ready:
        return key

    second = read_char(fd)
    if second not in {"[", "O"}:
        return key + second

    ready, _, _ = select.select([sys.stdin], [], [], ESC_SEQUENCE_TIMEOUT_SECONDS)
    if not ready:
        return key + second

    third = read_char(fd)
    return ARROW_KEY_NAMES.get(third, key + second + third)


def read_key(fd: int, timeout: float) -> str | None:
    """读取最新按键，丢弃之前积压在输入缓冲区里的旧按键。"""
    ready, _, _ = select.select([sys.stdin], [], [], timeout)
    if not ready:
        return None

    latest_key = read_single_key(fd)
    while True:
        ready, _, _ = select.select([sys.stdin], [], [], 0)
        if not ready:
            return latest_key
        latest_key = read_single_key(fd)


def handle_motion_key(
    ser,
    controller: DriverController,
    *,
    desired_direction: bool,
    now: float,
) -> None:
    """处理单个驱动器的点动键事件。"""
    state = controller.state
    config = controller.config
    protocol = controller.protocol
    direction_changed = (
        state.driver_direction is not None
        and state.driver_direction != desired_direction
    )

    if direction_changed and state.motor_enabled:
        direction_label = "正转" if desired_direction else "反转"
        stop_motor(ser, protocol, f"驱动器{config.driver_id} 检测到方向切换，先失能再切到{direction_label}。")
        state.motor_enabled = False
        state.motion_started_at = None
        time.sleep(DIRECTION_CHANGE_SETTLE_SECONDS)

    state.active_direction = desired_direction
    state.last_key_at = now
    if state.motion_started_at is None:
        state.motion_started_at = now

    if now - state.motion_started_at > MAX_CONTINUOUS_RUN_SECONDS:
        stop_motor(
            ser,
            protocol,
            (
                f"驱动器{config.driver_id} 连续运行时间超过安全上限，"
                "已强制失能。请检查编码器线束后重新按键。"
            ),
        )
        state.active_direction = None
        state.motor_enabled = False
        state.motion_started_at = None
        exit(1)

    jog_turns = config.turns_per_chunk
    jog_speed = config.speed
    if direction_changed:
        jog_turns += DIRECTION_CHANGE_EXTRA_TURNS
        jog_speed = DIRECTION_CHANGE_COMPENSATION_SPEED
        print(
            f"驱动器{config.driver_id} 换向补偿: 本次下发 {jog_turns:g} 个单位，"
            f"其中补偿 {DIRECTION_CHANGE_EXTRA_TURNS:g} 个单位，"
            f"补偿速度 {jog_speed:g}。",
            flush=True,
        )

    state.driver_direction, state.driver_speed, state.motor_enabled = send_jog_motion(
        ser,
        protocol,
        forward=desired_direction,
        speed=jog_speed,
        turns=jog_turns,
        driver_direction=state.driver_direction,
        driver_speed=state.driver_speed,
        motor_enabled=state.motor_enabled,
    )


def release_inactive_drivers(ser, controllers: list[DriverController], now: float) -> None:
    """在按键松开或超时后，对对应驱动器执行停止保护。"""
    for controller in controllers:
        state = controller.state
        if state.active_direction is None:
            continue

        key_is_active = now - state.last_key_at <= KEY_RELEASE_TIMEOUT_SECONDS
        if key_is_active:
            continue

        if state.motor_enabled:
            send_commands(ser, controller.protocol.set_turns(0.0))
           # stop_motor(
            #    ser,
           #     controller.protocol,
           #     f"驱动器{controller.config.driver_id} 按键已松开或按键重复超时，已先将转动圈数写 0",
           #     zero_turns_first=True,
          #  )
          #  state.motor_enabled = False
        state.active_direction = None
        state.motion_started_at = None


def build_keymap(controllers: list[DriverController]) -> dict[str, tuple[DriverController, bool]]:
    """构建按键到驱动器和方向的映射。"""
    keymap: dict[str, tuple[DriverController, bool]] = {}
    for controller in controllers:
        for key in controller.config.forward_keys:
            keymap[key] = (controller, True)
        for key in controller.config.reverse_keys:
            keymap[key] = (controller, False)
    return keymap


def control_loop(ser, controllers: list[DriverController], stop_event: threading.Event) -> None:
    """读取键盘按键，控制多个驱动器正反转点动。"""
    keymap = build_keymap(controllers)
    control_summary = " | ".join(
        f"驱动器{controller.config.driver_id}: {controller.config.key_hint}"
        for controller in controllers
    )

    print(f"控制说明: {control_summary}，按 Q 退出。")
    print("安全策略: 每次只下发小圈数点动命令，并带按键失联超时与最大连续运行时间保护。")

    with raw_keyboard_mode() as fd:
        while not stop_event.is_set():
            key = read_key(fd, 0.05)
            now = time.monotonic()

            if key is not None:
                if key in {"q", "Q"}:
                    break
                if key in keymap:
                    controller, desired_direction = keymap[key]
                    handle_motion_key(
                        ser,
                        controller,
                        desired_direction=desired_direction,
                        now=now,
                    )

            release_inactive_drivers(ser, controllers, now)


def main() -> None:
    controllers = [
        DriverController(config=config, protocol=MotorDriverProtocol(config.driver_id))
        for config in DRIVER_CONTROLS
    ]

    try:
        ser = open_serial_port(timeout=0.2)
    except SerialException as exc:
        print(f"打开串口失败: {exc}", file=sys.stderr)
        sys.exit(1)

    stop_event = threading.Event()
    recv_thread = threading.Thread(
        target=receiver,
        args=(ser, stop_event),
        daemon=True,
    )
    recv_thread.start()

    print(
        f"串口已打开: {ser.port} | "
        f"{ser.baudrate} bps | 8 data bits | no parity | 1 stop bit"
    )
    for controller in controllers:
        print(
            f"驱动器{controller.config.driver_id} | "
            f"速度: {controller.config.speed} | "
            f"每次点动圈数: {controller.config.turns_per_chunk} | "
            f"控制键: {controller.config.key_hint}"
        )

    try:
        for controller in controllers:
            send_command(ser, controller.protocol.disable())
            send_commands(ser, controller.protocol.set_speed(controller.config.speed))
            controller.state.driver_speed = controller.config.speed
        control_loop(ser, controllers, stop_event)
    except KeyboardInterrupt:
        print("\n用户中断，准备退出。")
    except (RuntimeError, OSError) as exc:
        print(f"键盘控制初始化失败: {exc}", file=sys.stderr)
    except SerialException as exc:
        print(f"串口发送失败: {exc}", file=sys.stderr)
    finally:
        for controller in controllers:
            try:
                send_command(ser, controller.protocol.disable())
            except SerialException:
                pass
        stop_event.set()
        recv_thread.join(timeout=1)
        if ser.is_open:
            ser.close()
        print("串口已关闭。")


if __name__ == "__main__":
    main()
