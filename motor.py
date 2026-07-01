#!/usr/bin/env python3
"""驱动器 Modbus RTU 指令封装。"""

from __future__ import annotations

import struct
from dataclasses import dataclass


ENABLE_REGISTER = 0x004F
DIRECTION_REGISTER = 0x0050
SPEED_HIGH_REGISTER = 0x0053
SPEED_LOW_REGISTER = 0x0054
TURNS_HIGH_REGISTER = 0x0055
TURNS_LOW_REGISTER = 0x0056
TARGET_POSITION_HIGH_REGISTER = 0x0057
TARGET_POSITION_LOW_REGISTER = 0x0058

WRITE_SINGLE_REGISTER = 0x06


def format_hex(data: bytes) -> str:
    """把字节数据格式化成十六进制字符串。"""
    return " ".join(f"{byte:02X}" for byte in data)


def crc16_modbus(data: bytes) -> int:
    """计算 Modbus RTU CRC16。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(data: bytes) -> bytes:
    """在报文尾部追加低字节在前的 CRC16。"""
    crc = crc16_modbus(data)
    return data + bytes((crc & 0xFF, (crc >> 8) & 0xFF))


def split_float32_to_words(value: float) -> tuple[int, int]:
    """把单精度浮点数拆成高 16 位和低 16 位。"""
    packed = struct.pack(">f", value)
    high_word = int.from_bytes(packed[:2], byteorder="big")
    low_word = int.from_bytes(packed[2:], byteorder="big")
    return high_word, low_word


@dataclass(frozen=True)
class DriverCommand:
    """单条驱动器指令。"""

    driver_id: int
    name: str
    register: int
    value: int
    payload: bytes

    @property
    def hex(self) -> str:
        return format_hex(self.payload)


class MotorDriverProtocol:
    """驱动器协议封装。"""

    def __init__(self, driver_id: int) -> None:
        if not 0 <= driver_id <= 0xFF:
            raise ValueError("driver_id 必须在 0x00 到 0xFF 之间。")
        self.driver_id = driver_id

    def write_register(self, register: int, value: int, name: str | None = None) -> DriverCommand:
        """封装写单个 16 位寄存器的报文。"""
        if not 0 <= register <= 0xFFFF:
            raise ValueError("register 必须在 0x0000 到 0xFFFF 之间。")
        if not 0 <= value <= 0xFFFF:
            raise ValueError("value 必须在 0x0000 到 0xFFFF 之间。")

        frame = bytes(
            (
                self.driver_id,
                WRITE_SINGLE_REGISTER,
                (register >> 8) & 0xFF,
                register & 0xFF,
                (value >> 8) & 0xFF,
                value & 0xFF,
            )
        )
        payload = append_crc(frame)
        return DriverCommand(
            driver_id=self.driver_id,
            name=name or f"write_0x{register:04X}",
            register=register,
            value=value,
            payload=payload,
        )

    def enable(self, enabled: bool = True) -> DriverCommand:
        """使能或关闭驱动器。"""
        return self.write_register(
            ENABLE_REGISTER,
            0x0001 if enabled else 0x0000,
            name="enable" if enabled else "disable",
        )

    def disable(self) -> DriverCommand:
        """失能驱动器。"""
        return self.enable(False)

    def set_direction(self, forward: bool = True) -> DriverCommand:
        """设置方向，1 为正转，0 为反转。"""
        return self.write_register(
            DIRECTION_REGISTER,
            0x0001 if forward else 0x0000,
            name="forward" if forward else "reverse",
        )

    def set_speed(self, speed: float) -> list[DriverCommand]:
        """设置转速，按 float32 拆分到 0x0053 和 0x0054。"""
        high_word, low_word = split_float32_to_words(speed)
        return [
            self.write_register(SPEED_HIGH_REGISTER, high_word, name="speed_high"),
            self.write_register(SPEED_LOW_REGISTER, low_word, name="speed_low"),
        ]

    def set_turns(self, turns: float) -> list[DriverCommand]:
        """设置转动圈数，按 float32 拆分到 0x0055 和 0x0056。"""
        high_word, low_word = split_float32_to_words(turns)
        return [
            self.write_register(TURNS_HIGH_REGISTER, high_word, name="turns_high"),
            self.write_register(TURNS_LOW_REGISTER, low_word, name="turns_low"),
        ]

    def set_target_position(self, position: float) -> list[DriverCommand]:
        """设置目标位置，按 float32 拆分到 0x0057 和 0x0058。"""
        high_word, low_word = split_float32_to_words(position)
        return [
            self.write_register(TARGET_POSITION_HIGH_REGISTER, high_word, name="target_position_high"),
            self.write_register(TARGET_POSITION_LOW_REGISTER, low_word, name="target_position_low"),
        ]

    def build_motion_sequence(
        self,
        *,
        enabled: bool = True,
        forward: bool = True,
        speed: float | None = None,
        turns: float | None = None,
    ) -> list[DriverCommand]:
        """按常用顺序生成一组控制命令。"""
        commands = [self.enable(enabled)]
        if speed is not None:
            commands.extend(self.set_speed(speed))
        commands.append(self.set_direction(forward))
        if turns is not None:
            commands.extend(self.set_turns(turns))
        return commands

    def build_jog_sequence(
        self,
        *,
        forward: bool,
        speed: float,
        turns: float,
    ) -> list[DriverCommand]:
        """生成一组点动命令，先写参数，最后使能。"""
        commands: list[DriverCommand] = []
        commands.append(self.enable(True))
        commands.extend(self.set_speed(speed))
        commands.append(self.set_direction(forward))
        commands.extend(self.set_turns(turns))
        return commands

    def build_target_position_sequence(
        self,
        *,
        speed: float,
        position: float,
    ) -> list[DriverCommand]:
        """生成一组转到目标位置命令，目标位置正负值写入 0x0057 和 0x0058。"""
        commands: list[DriverCommand] = []
        commands.append(self.enable(True))
        commands.extend(self.set_speed(speed))
        commands.extend(self.set_target_position(position))
        return commands
