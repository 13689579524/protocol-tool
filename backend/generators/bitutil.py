"""Bit-level helpers for the OMS-MW legacy generator.

Reproduces the existing OMS-MW `oms_uart.h` / `oms_uart.cpp` style:

  - custom integer typedefs (`Uint8` / `Sint8` / ...), not `<stdint.h>`
  - a packed frame struct whose payload is expressed as C bitfields
    (declared MSB-first, for documentation only — actual (un)pack never relies
    on bitfield layout, it uses explicit byte/bit shifts, matching
    `workinfo_pack_data()` / `RX_XXX(b)` in the production code)
  - `union { uchar Buf[]; XxxFrame data; }` for MCU->SOC receive frames
  - `RX_XXX(b)` macros reading `(b).Buf[i]`
  - `#ifdef OMS_CAMERA_POSITION_FRONT / #else` dual layouts via `variant`

`bit_start = 0` is the LSB (bit0); bit indices grow towards the MSB.
"""
from __future__ import annotations

import re
from typing import Callable, List, Tuple

from ..model import FrameField, FieldType

C_TYPES = {
    FieldType.UINT8: "Uint8",
    FieldType.INT8: "Sint8",
    FieldType.UINT16: "Uint16",
    FieldType.INT16: "Sint16",
    FieldType.UINT32: "Uint32",
    FieldType.INT32: "Sint32",
}

STDINT_TYPES = {
    FieldType.UINT8: "uint8_t",
    FieldType.INT8: "int8_t",
    FieldType.UINT16: "uint16_t",
    FieldType.INT16: "int16_t",
    FieldType.UINT32: "uint32_t",
    FieldType.INT32: "int32_t",
}

SIGNED = {FieldType.INT8, FieldType.INT16, FieldType.INT32}

# Emitted verbatim at the top of the generated header, mirroring oms_uart.h.
TYPEDEFS = [
    "typedef unsigned char Uint8;",
    "typedef signed char Sint8;",
    "typedef unsigned short Uint16;",
    "typedef signed short Sint16;",
    "typedef unsigned int Uint32;",
    "typedef signed int Sint32;",
    "typedef unsigned long long Uint64;",
    "typedef unsigned char uchar;",
]


def c_type(ftype) -> str:
    return C_TYPES.get(ftype, "Uint8")


def stdint_type(ftype) -> str:
    return STDINT_TYPES.get(ftype, "uint8_t")


def mask(bit_width: int) -> int:
    return (1 << bit_width) - 1


def is_multibyte(f: FrameField) -> bool:
    return f.bit_width > 8


def field_ctype(f: FrameField) -> str:
    """C type of the logical value held by this field (for OMS-MW typedefs)."""
    return c_type(f.type)


def field_stdint(f: FrameField) -> str:
    """Standard <stdint.h> C type of the logical value held by this field."""
    return stdint_type(f.type)


def variant_of(f: FrameField) -> str:
    return f.variant.value if f.variant else ""


def frame_data_len(f) -> int:
    """Total Data[] bytes a frame occupies (max end offset across fields)."""
    if not f.fields:
        return 0
    return max(fld.byte_offset + (fld.bit_width + 7) // 8 for fld in f.fields)


def has_head(meta) -> bool:
    return bool(meta.frame_head and str(meta.frame_head).strip())


def has_tail(meta) -> bool:
    return bool(meta.frame_tail and str(meta.frame_tail).strip())


def checksum_len(meta) -> int:
    mode = meta.checksum.value if hasattr(meta.checksum, "value") else str(meta.checksum)
    if mode == "none":
        return 0
    if mode == "crc16":
        return 2
    return 1


def frame_overhead(meta) -> int:
    """Non-Data[] bytes per frame: [Head] + Length + Code + [Checksum] + [Tail]."""
    return (1 if has_head(meta) else 0) + 2 + checksum_len(meta) + (1 if has_tail(meta) else 0)


# --------------------------------------------------------------------------
# Shared naming helpers (guaranteed valid C identifiers)
# --------------------------------------------------------------------------

def sanitize_ident(s: str) -> str:
    s = str(s).strip()
    s = s.replace("0x", "").replace("0X", "")
    s = re.sub(r"[^0-9A-Za-z_]", "_", s)
    if not s:
        s = "0"
    return s.upper()


def c_ident(s: str, fallback: str = "item") -> str:
    """Normalize an arbitrary name into a valid C identifier (preserving case)."""
    cleaned = re.sub(r"[^0-9A-Za-z_]", "_", str(s).strip())
    cleaned = re.sub(r"_+", "_", cleaned).strip("_")
    if not cleaned:
        cleaned = fallback
    if cleaned[0].isdigit():
        cleaned = "_" + cleaned
    return cleaned


def frame_ident(f) -> str:
    return c_ident(f.name, f"frame_{sanitize_ident(f.code)}")


def frame_upper(f) -> str:
    return frame_ident(f).upper()


def frame_lower(f) -> str:
    return frame_ident(f).lower()


def field_ident(fld: FrameField) -> str:
    return c_ident(fld.name, f"field_{fld.byte_offset}_{fld.bit_start}")


def enum_ident(e) -> str:
    return c_ident(e.name, "enum")


def code_hex(code: str) -> str:
    c = code.strip()
    if c.lower().startswith("0x"):
        return "0x" + c[2:].upper()
    return "0x" + c.upper()


def enum_member(enum_name: str, value: str) -> str:
    return f"{c_ident(enum_name, 'ENUM').upper()}_{sanitize_ident(value)}"


def frame_guard(proto_name: str) -> str:
    return "PROTOCOL_" + c_ident(proto_name, "DEFAULT").upper() + "_H"


def frame_struct_name(f) -> str:
    """Packed frame struct tag: e.g. VehicleInfoFrame (matches WorkInfoFrame)."""
    return to_camel(frame_ident(f)) + "Frame"


def frame_union_name(f) -> str:
    return to_camel(frame_ident(f)) + "Frm_U"


def is_rx(f) -> bool:
    """Frame is MCU -> SOC (received by SoC; needs union + RX macros)."""
    return f.direction.value == "MCU_TO_SOC"


def is_tx(f) -> bool:
    """Frame is SOC -> MCU (sent by SoC; needs pack + SendXXX)."""
    return f.direction.value == "SOC_TO_MCU"


def hex_byte(n: int) -> str:
    """Format an int as a 0x-prefixed two-digit hex literal, e.g. 0x06."""
    return f"0x{n & 0xFF:02X}"


def to_camel(s: str) -> str:
    """`WORK_INFO` -> `WorkInfo`, `NEW_SDK_ACK` -> `NewSdkAck`."""
    parts = re.split(r"[^0-9A-Za-z]+", c_ident(s))
    return "".join(p[:1].upper() + p[1:].lower() for p in parts if p)


# --------------------------------------------------------------------------
# Bitfield units & variant guard helpers
# --------------------------------------------------------------------------

def _split_suffix(i: int, nbytes: int, endian: str = "big") -> str:
    if endian == "little":
        if i == 0:
            return "_low"
        if i == nbytes - 1:
            return "_high"
        return f"_b{i}"
    if i == 0:
        return "_high"
    if i == nbytes - 1:
        return "_low"
    return f"_b{nbytes - 1 - i}"


def ordered_units(f, endian: str = "big") -> List[dict]:
    """Expand every field into byte-aligned bitfield units, sorted by
    (byte_offset asc, bit_start desc) — the order they are declared.

    Each unit: {member, width, byte_offset, bit_start, ctype, variant, desc}.
    A 16-bit field becomes two `Uint8 xxx_high : 8; Uint8 xxx_low : 8;` units,
    matching the existing `SPEED_HIGH` / `SPEED_LOW` split.
    """
    units = []
    for fld in f.fields:
        var = variant_of(fld)
        fname = field_ident(fld)
        if fld.bit_width > 8:
            nbytes = (fld.bit_width + 7) // 8
            for i in range(nbytes):
                units.append({
                    "member": fname + _split_suffix(i, nbytes, endian),
                    "width": 8,
                    "byte_offset": fld.byte_offset + i,
                    "bit_start": 0,
                    "ctype": "Uint8",
                    "variant": var,
                    "desc": fld.desc,
                })
        else:
            units.append({
                "member": fname,
                "width": fld.bit_width,
                "byte_offset": fld.byte_offset,
                "bit_start": fld.bit_start,
                "ctype": field_ctype(fld) if fld.bit_width == 8 else "Uint8",
                "variant": var,
                "desc": fld.desc,
            })
    units.sort(key=lambda u: (u["byte_offset"], -u["bit_start"]))
    return units


def with_ifdef_guards(groups: List[tuple]) -> List[Tuple[str, list, str]]:
    """Attach balanced (open_directive, items, close_directive) to variant groups.

    Handles all combinations: common-only, front+back, front-only, and back-only.
    """
    variants = {v for v, _ in groups}
    has_front = "front" in variants
    has_back = "back" in variants
    out: List[Tuple[str, list, str]] = []
    for v, items in groups:
        if v == "front":
            open_d = "#ifdef OMS_CAMERA_POSITION_FRONT"
            close_d = "" if has_back else "#endif"
        elif v == "back":
            open_d = "#else" if has_front else "#ifndef OMS_CAMERA_POSITION_FRONT"
            close_d = "#endif"
        else:
            open_d = ""
            close_d = ""
        out.append((open_d, items, close_d))
    return out


def field_groups(f, endian: str = "big") -> List[Tuple[str, list, str]]:
    """[(open_directive, [units], close_directive), ...] preserving byte order.

    Contiguous common units stay unguarded; each contiguous span of
    `front`/`back` units is grouped into `front` then `back` and wrapped with
    balanced `#ifdef` / `#ifndef` / `#else` / `#endif` directives.
    """
    units = ordered_units(f, endian)
    result: List[Tuple[str, list, str]] = []
    idx = 0
    n = len(units)
    while idx < n:
        if units[idx]["variant"] == "":
            common_run = []
            while idx < n and units[idx]["variant"] == "":
                common_run.append(units[idx])
                idx += 1
            result.append(("", common_run, ""))
        else:
            front_run = []
            back_run = []
            while idx < n and units[idx]["variant"] != "":
                if units[idx]["variant"] == "front":
                    front_run.append(units[idx])
                else:
                    back_run.append(units[idx])
                idx += 1
            span = []
            if front_run:
                span.append(("front", front_run))
            if back_run:
                span.append(("back", back_run))
            result.extend(with_ifdef_guards(span))
    return result


# --------------------------------------------------------------------------
# RX macros & field extraction (MCU -> SOC / generic unpack)
# --------------------------------------------------------------------------

def rx_macro_name(f: FrameField) -> str:
    return "RX_" + field_ident(f).upper()


def _oms_uint_for_bits(bit_width: int) -> str:
    if bit_width <= 16:
        return "Uint16"
    if bit_width <= 32:
        return "Uint32"
    return "Uint64"


def _stdint_uint_for_bits(bit_width: int) -> str:
    if bit_width <= 16:
        return "uint16_t"
    if bit_width <= 32:
        return "uint32_t"
    return "uint64_t"


def _extract_expr(
    f: FrameField,
    access: Callable[[int], str],
    ctype_fn: Callable[[FieldType], str],
    uint_cast_fn: Callable[[int], str],
    endian: str = "big",
) -> str:
    o, w, s = f.byte_offset, f.bit_width, f.bit_start
    if w == 8:
        expr = access(o)
    elif w > 8:
        nbytes = (w + 7) // 8
        ucast = uint_cast_fn(w)
        parts = []
        if endian == "little":
            for i in range(nbytes - 1, -1, -1):
                shift = 8 * i
                parts.append(f"({ucast}){access(o + i)} << {shift}" if shift else access(o + i))
        else:
            for i in range(nbytes):
                shift = 8 * (nbytes - 1 - i)
                parts.append(f"({ucast}){access(o + i)} << {shift}" if shift else access(o + i))
        expr = "(" + " | ".join(f"({p})" if "<<" in p else p for p in parts) + ")"
    else:  # 1..7 bits
        raw = f"(({access(o)} >> {s}) & 0x{mask(w):X})"
        if f.type in SIGNED:
            sign_bit = 1 << (w - 1)
            return f"({ctype_fn(f.type)})(({raw} ^ 0x{sign_bit:X}) - 0x{sign_bit:X})"
        return raw
    if f.type in SIGNED:
        expr = f"({ctype_fn(f.type)})({expr})"
    return expr


def rx_macro_body(f: FrameField, buf: str = "b", endian: str = "big") -> str:
    """Macro body extracting the raw field value from `(b).Buf[]`."""
    return _extract_expr(
        f,
        access=lambda idx: f"({buf}).Buf[{idx}]",
        ctype_fn=c_type,
        uint_cast_fn=_oms_uint_for_bits,
        endian=endian,
    )


def extract_expr(f: FrameField, buf: str = "b", endian: str = "big") -> str:
    """Expression extracting the raw field value from `uint8_t` array `buf[]`."""
    return _extract_expr(
        f,
        access=lambda idx: f"({buf})[{idx}]",
        ctype_fn=stdint_type,
        uint_cast_fn=_stdint_uint_for_bits,
        endian=endian,
    )


def compose_body(c, frame, macro_prefix: str = "RX_") -> str:
    """C expression for a composite RX macro: `(RX_A(b) << s) | RX_B(b) | ...`."""
    terms = []
    for part in c.parts:
        sub = next((x for x in frame.fields if x.name == part.field), None)
        if sub is None:
            continue
        base = f"{macro_prefix}{field_ident(sub).upper()}(b)"
        terms.append(f"(({base}) << {part.shift})" if part.shift else base)
    if not terms:
        return "0"
    if len(terms) == 1:
        return terms[0]
    return "(" + " | ".join(terms) + ")"


def spi_compose_body(c, frame) -> str:
    return compose_body(c, frame, macro_prefix=f"GET_{frame_upper(frame)}_")


# --------------------------------------------------------------------------
# Packing (SOC -> MCU transmit frames): explicit shifts, never bitfield layout
# --------------------------------------------------------------------------

def pack_stmt(unit: dict, out: str = "out", frame_var: str = "f") -> str:
    """One C statement writing a bitfield unit's value into `out[]`."""
    b, s, w = unit["byte_offset"], unit["bit_start"], unit["width"]
    member = f"{frame_var}->{unit['member']}"
    if w == 8:
        return f"({out})[{b}] = (Uint8)({member});"
    m = mask(w)
    return (
        f"({out})[{b}] = (Uint8)((({out})[{b}] & ~0x{m << s:X}U) "
        f"| ((({member}) & 0x{m:X}) << {s}));"
    )


def pack_stmts_for(
    f, out: str = "out", frame_var: str = "f", endian: str = "big"
) -> List[Tuple[str, list, str]]:
    """[(open_directive, [stmt, ...], close_directive), ...] for payload bytes."""
    groups = field_groups(f, endian)
    return [
        (open_d, [pack_stmt(u, out, frame_var) for u in units], close_d)
        for open_d, units, close_d in groups
    ]


def pack_stmts(
    fld: FrameField, out: str = "data", val_expr: str = "in->field", endian: str = "big"
) -> List[str]:
    """C statements packing a full FrameField (including 16/32-bit) into `uint8_t *out`."""
    o, w, s = fld.byte_offset, fld.bit_width, fld.bit_start
    if w == 8:
        return [f"({out})[{o}] = (uint8_t)({val_expr});"]
    if w < 8:
        m = mask(w)
        return [
            f"({out})[{o}] = (uint8_t)((({out})[{o}] & ~0x{m << s:X}U) "
            f"| (((uint8_t)({val_expr}) & 0x{m:X}U) << {s}));"
        ]
    nbytes = (w + 7) // 8
    ucast = _stdint_uint_for_bits(w)
    stmts = []
    for i in range(nbytes):
        shift = 8 * i if endian == "little" else 8 * (nbytes - 1 - i)
        if shift:
            stmts.append(
                f"({out})[{o + i}] = (uint8_t)((({ucast})({val_expr}) >> {shift}) & 0xFFU);"
            )
        else:
            stmts.append(
                f"({out})[{o + i}] = (uint8_t)(({ucast})({val_expr}) & 0xFFU);"
            )
    return stmts


def rx_groups(f) -> List[Tuple[str, list, str]]:
    """[(open_directive, [fields], close_directive), ...] for RX macro emission."""
    common = [x for x in f.fields if not variant_of(x)]
    front = [x for x in f.fields if variant_of(x) == "front"]
    back = [x for x in f.fields if variant_of(x) == "back"]
    groups = []
    if common:
        groups.append(("", common))
    if front:
        groups.append(("front", front))
    if back:
        groups.append(("back", back))
    return with_ifdef_guards(groups)
