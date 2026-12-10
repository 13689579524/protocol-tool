"""Protocol model — the single source of truth for a SoC<->MCU protocol.

This schema is transport- and project-agnostic.  It only describes which
frames/commands exist and, for each one, where every field lives (byte offset +
bit position), its type, scale, unit and enum.  Code generators consume this
model and emit per-project code through pluggable Jinja2 templates.

Bit convention (matches OMS/DMS `oms_uart.h`):
  - `bit_start = 0` is the LSB (bit0); bit indices grow towards MSB.
  - A field of `bit_width <= 8` lives inside one byte.
  - A field of `bit_width > 8` (16/32) must have `bit_start == 0` and spans
    `byte_offset .. byte_offset + bit_width/8 - 1`, big-endian by default.
"""
from __future__ import annotations

from enum import Enum
from typing import List, Optional

from pydantic import BaseModel, Field, model_validator


class Direction(str, Enum):
    MCU_TO_SOC = "MCU_TO_SOC"
    SOC_TO_MCU = "SOC_TO_MCU"


class Transport(str, Enum):
    UART = "UART"
    SPI = "SPI"
    CAN = "CAN"


class Checksum(str, Enum):
    NONE = "none"
    SUM8 = "sum8"
    CRC8 = "crc8"
    CRC16 = "crc16"


class FieldType(str, Enum):
    UINT8 = "uint8"
    INT8 = "int8"
    UINT16 = "uint16"
    INT16 = "int16"
    UINT32 = "uint32"
    INT32 = "int32"


class FieldVariant(str, Enum):
    """字段布局变体：None=前后排通用，front/back=仅在该编译期布局下存在。

    对应现有 OMS-MW 的 `#ifdef OMS_CAMERA_POSITION_FRONT / #else` 双布局。"""
    FRONT = "front"
    BACK = "back"


class EnumValue(BaseModel):
    value: str  # e.g. "0x0A" or "3"
    label: str
    desc: str = ""


class ProtoEnum(BaseModel):
    name: str
    desc: str = ""
    values: List[EnumValue] = Field(default_factory=list)


class FrameField(BaseModel):
    name: str
    byte_offset: int = Field(ge=0, description="Data[] byte index, 0-based")
    bit_start: int = Field(default=0, ge=0, le=7, description="bit position, 0 = LSB")
    bit_width: int = Field(default=8, ge=1, le=64)
    type: FieldType = FieldType.UINT8
    scale: float = 1.0
    offset: float = 0.0
    unit: str = ""
    enum_ref: Optional[str] = None
    default: str = ""
    desc: str = ""
    variant: Optional[FieldVariant] = Field(
        default=None,
        description="布局变体：None=通用，front/back=仅在该编译期布局下存在",
    )

    @model_validator(mode="after")
    def _check_bits(self) -> "FrameField":
        if self.bit_width > 8 and self.bit_start != 0:
            raise ValueError(
                f"field '{self.name}': multi-byte field (bit_width={self.bit_width}) "
                f"must start at bit 0"
            )
        if self.bit_width <= 8 and self.bit_start + self.bit_width > 8:
            raise ValueError(
                f"field '{self.name}': bit_start+bit_width exceeds 8 bits"
            )
        return self


class ComposePart(BaseModel):
    """一个组合字段的组成片段：引用同帧某个物理字段，并按 `shift` 位左移后参与按位或。"""
    field: str  # 引用的物理字段名（同帧内）
    shift: int = 0  # 该片段在组合结果中的左移位数


class Composite(BaseModel):
    """组合字段（非连续位域）：由多个物理字段按位组合出更高层的值。

    例如 `dsm_data_value = (dsm_data_hi_nib << 8) | dsm_data_lo_byte`（12 位值，
    高位半字节与低位字节中间隔着 `dsm_data_type` 占用的 4 位，故无法用连续位域表达）。
    仅用于生成 RX 读取宏（MCU → SOC），不参与字节打包。
    """
    name: str
    parts: List[ComposePart] = Field(default_factory=list)
    desc: str = ""


class Frame(BaseModel):
    name: str
    code: str  # hex string, e.g. "0xF0"
    direction: Direction
    period_ms: Optional[int] = None
    desc: str = ""
    fields: List[FrameField] = Field(default_factory=list)
    composites: List[Composite] = Field(default_factory=list)


class FrameMeta(BaseModel):
    name: str
    version: str = "1.0"
    transport: Transport = Transport.UART
    baud: int = 115200
    frame_head: str = "0x02"  # hex string, empty string means none
    frame_tail: str = "0x03"
    checksum: Checksum = Checksum.SUM8
    endian: str = "big"  # big | little
    desc: str = ""


class Protocol(BaseModel):
    meta: FrameMeta
    enums: List[ProtoEnum] = Field(default_factory=list)
    frames: List[Frame] = Field(default_factory=list)

    @model_validator(mode="after")
    def _check(self) -> "Protocol":
        codes = [f.code.lower() for f in self.frames]
        if len(codes) != len(set(codes)):
            raise ValueError("duplicate frame code")
        enum_names = {e.name for e in self.enums}
        for f in self.frames:
            for fld in f.fields:
                if fld.enum_ref and fld.enum_ref not in enum_names:
                    raise ValueError(
                        f"frame '{f.name}' field '{fld.name}' references "
                        f"unknown enum '{fld.enum_ref}'"
                    )
        return self

    def find_frame(self, code: str) -> Optional[Frame]:
        code = code.lower()
        for f in self.frames:
            if f.code.lower() == code:
                return f
        return None


def parse_hex(value: str, default: int = 0) -> int:
    """Parse a hex/int string like '0xF0' or '240' into an int."""
    if value is None or value == "":
        return default
    s = str(value).strip().lower()
    try:
        return int(s, 16) if s.startswith("0x") else int(s, 10)
    except ValueError:
        return default
