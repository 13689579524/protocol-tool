"""补丁式生成器 —— 在字面量复刻基底上，对协议模型「新增」的字节插入代码片段。

用户决策：以现有 OMS-MW 复刻代码为基底（零加工、零差距），仅对协议模型里
「新增」的部分（当前为 WORK_INFO 追加字节，如 Data[6]）自动生成对应代码片段：

  - 头文件 `oms_uart.h`：
      更新 `WORK_INFO_DATA_LEN` + 在 `WorkInfoFrame` 里追加 `dataN` 位域结构体
  - 源文件 `oms_uart.cpp`：
      `workinfo_pack_data()` 追加 `out[N] = ...` 打包
      `SendWorkInfo()` 追加 `frame.dataN.xxx = ...` 填充

新增字节的取值默认填 0 并留 `TODO`（业务来源需用户自行补充）。

关键：基线（现有 Data 字节数）**从复刻头文件动态解析** `WORK_INFO_DATA_LEN`，
插入点用「标志行」定位（checksum 成员 / LOG_INFO / tx 组帧声明）。这样同步回
OMS-MW 后基底已含 Data[6]，下次生成不会重复插入，且可继续追加 Data[7]。

约束：本补丁只处理单字节内字段（`bit_width <= 8`）。无新增字节时输出与复刻
逐字节一致（幂等）。
"""
from __future__ import annotations

import re
from typing import Dict, List

from ..model import Protocol
from . import bitutil

_WORK_INFO_CODE = "0xF0"

# 头文件「标志行」锚点（追加式插入，基底字节数变化后依然唯一）
_HDR_CHECKSUM = "    Uint8 checksum; // 校验和"

# 源文件「标志行」锚点（源文件为 LF）
_CPP_PACK_LOG = '  // LOG_INFO("WORK_INFO sent DATA:'
_CPP_SEND_TX = "  Uint8 tx[WORK_INFO_FRAME_SIZE];"

# WORK_INFO_DATA_LEN 宏（整行，含注释）
_LEN_MACRO_RE = re.compile(r"#define WORK_INFO_DATA_LEN\s+0x[0-9A-Fa-f]+\s+/\*.*?\*/")


def _nl(s: str) -> str:
    """检测文件的换行符（头文件 CRLF / 源文件 LF）。"""
    return "\r\n" if "\r\n" in s else "\n"


def _base_data_len(header: str) -> int:
    """从复刻头文件解析 WORK_INFO_DATA_LEN 基线字节数。"""
    m = re.search(r"#define WORK_INFO_DATA_LEN\s+0x([0-9A-Fa-f]+)", header)
    return int(m.group(1), 16) if m else 6


def _len_macro(new_len: int) -> str:
    return (
        f"#define WORK_INFO_DATA_LEN        0x{new_len:02X}  "
        f"/* Data[0]~Data[{new_len - 1}]，共 {new_len} 字节 */"
    )


def _work_info_new_bytes(proto: Protocol, base_len: int) -> Dict[int, List]:
    """返回 WORK_INFO 帧里 `byte_offset >= 基线` 的字段（按字节分组）。"""
    frame = proto.find_frame(_WORK_INFO_CODE)
    if frame is None:
        return {}
    groups: Dict[int, List] = {}
    for fld in frame.fields:
        if fld.byte_offset >= base_len:
            groups.setdefault(fld.byte_offset, []).append(fld)
    return groups


def _struct_members(byte: int, fields: List) -> List[str]:
    """为某个新增字节生成结构体位域成员行（8 空格缩进，MSB 先）。"""
    fields = sorted(fields, key=lambda f: -f.bit_start)
    if not fields:
        return [f"        Uint8 reserved; // Data[{byte}] 保留"]
    if len(fields) == 1 and fields[0].bit_width == 8 and fields[0].bit_start == 0:
        f = fields[0]
        return [
            f"        {bitutil.c_type(f.type)} {bitutil.field_ident(f)}; "
            f"// Data[{byte}]：{f.desc or f.name}"
        ]
    lines = []
    for f in fields:
        hi = f.bit_start + f.bit_width - 1
        rng = f"bit{hi}" if hi == f.bit_start else f"bit{hi}~bit{f.bit_start}"
        lines.append(
            f"        {bitutil.c_type(f.type)} {bitutil.field_ident(f)} : {f.bit_width}; "
            f"// {rng}：{f.desc or f.name}"
        )
    return lines


def _pack_expr(data_ident: str, byte: int, fields: List) -> str:
    """生成 `out[N] = (Uint8)(...);` 右侧表达式（LSB 先按位或）。"""
    if not fields:
        return "0"
    # 单整字节字段：直接取值，外层统一 (Uint8)
    if len(fields) == 1 and fields[0].bit_width == 8 and fields[0].bit_start == 0:
        return f"f->{data_ident}.{bitutil.field_ident(fields[0])}"
    parts = []
    for f in sorted(fields, key=lambda f: f.bit_start):
        ident = bitutil.field_ident(f)
        mask = (1 << f.bit_width) - 1
        parts.append(
            f"(Uint8)((f->{data_ident}.{ident} & 0x{mask:X}) << {f.bit_start})"
        )
    return " | ".join(parts)


def _send_fills(data_ident: str, byte: int, fields: List) -> List[str]:
    """生成 SendWorkInfo 里对新增字节各字段的填充行（2 空格缩进）。"""
    lines = []
    for f in sorted(fields, key=lambda f: f.bit_start):
        ident = bitutil.field_ident(f)
        lines.append(
            f"  frame.{data_ident}.{ident} = 0; /* TODO: Data[{byte}] {f.desc or f.name} 值来源 */"
        )
    if not fields:
        lines.append(f"  /* Data[{byte}] 保留，固定 0 */")
    return lines


def apply_patches(proto: Protocol, files: List[Dict[str, str]]) -> List[Dict[str, str]]:
    """对复刻输出应用补丁，返回（可能修改过的）文件列表。

    无新增字节时原样返回，输出与复刻逐字节一致（幂等）。
    """
    header = next(f for f in files if f["path"].endswith("oms_uart.h"))
    source = next(f for f in files if f["path"].endswith("oms_uart.cpp"))

    base_len = _base_data_len(header["content"])
    groups = _work_info_new_bytes(proto, base_len)
    if not groups:
        return files

    frame = proto.find_frame(_WORK_INFO_CODE)
    new_len = max(base_len, bitutil.frame_data_len(frame)) if frame else base_len

    h = header["content"]
    c = source["content"]
    h_nl = _nl(h)

    # 1) 头文件：更新 WORK_INFO_DATA_LEN 宏（整行，含注释）
    h, n = _LEN_MACRO_RE.subn(_len_macro(new_len), h, count=1)
    assert n == 1, "WORK_INFO_DATA_LEN 宏锚点不唯一"

    # 2) 头文件：在 checksum 成员之前追加 dataN 结构体
    struct_blocks = []
    for byte in sorted(groups):
        members = h_nl.join(_struct_members(byte, groups[byte]))
        struct_blocks.append(f"    struct {{{h_nl}{members}{h_nl}    }} data{byte};")
    assert h.count(_HDR_CHECKSUM) == 1, "checksum 成员锚点不唯一"
    h = h.replace(_HDR_CHECKSUM, h_nl.join(struct_blocks) + h_nl + _HDR_CHECKSUM, 1)

    # 3) 源文件：workinfo_pack_data 在 LOG_INFO 之前追加 out[N]
    pack_lines = []
    for byte in sorted(groups):
        expr = _pack_expr(f"data{byte}", byte, groups[byte])
        pack_lines.append(f"  out[{byte}] = (Uint8)({expr}); /* Data[{byte}] */")
    assert c.count(_CPP_PACK_LOG) == 1, "workinfo_pack_data LOG_INFO 锚点不唯一"
    c = c.replace(_CPP_PACK_LOG, "\n".join(pack_lines) + "\n" + _CPP_PACK_LOG, 1)

    # 4) 源文件：SendWorkInfo 在 tx 组帧声明之前追加 frame.dataN 填充
    send_lines = []
    for byte in sorted(groups):
        send_lines.extend(_send_fills(f"data{byte}", byte, groups[byte]))
    assert c.count(_CPP_SEND_TX) == 1, "SendWorkInfo tx 声明锚点不唯一"
    c = c.replace(_CPP_SEND_TX, "\n".join(send_lines) + "\n\n" + _CPP_SEND_TX, 1)

    header["content"] = h
    source["content"] = c
    return files
