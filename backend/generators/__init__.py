"""Code generators — render a Protocol model into source files via Jinja2.

Template sets are pluggable per project: each directory under `templates/`
is one project's output convention.  The OMS set (`templates/oms`) targets the
existing OMS-MW / DMS-MW UART protocol style.
"""
from __future__ import annotations

from pathlib import Path
from typing import Dict, List

from jinja2 import Environment, FileSystemLoader

from ..model import Protocol
from . import bitutil

_TEMPLATE_DIR = Path(__file__).resolve().parent / "templates"

# Per-project template manifest: template file -> output file name.
# Adding a project = adding a directory under templates/ + one entry here.
PROJECT_TEMPLATES: Dict[str, List[tuple]] = {
    # OMS 走「字面量复刻」：直接复制现有 oms_uart.h / oms_uart.cpp（见 render_protocol
    # 的 oms 分支，委托给 replica.render_replica），不走 Jinja2 通用生成。此 value 仅为占位。
    "oms": [],
    "spi": [
        ("protocol.h.jinja2", "protocol.h"),
        ("protocol.c.jinja2", "protocol.c"),
    ],
}


def _make_env() -> Environment:
    env = Environment(
        loader=FileSystemLoader(str(_TEMPLATE_DIR)),
        trim_blocks=True,
        lstrip_blocks=True,
    )
    for name in (
        "c_type",
        "stdint_type",
        "mask",
        "is_multibyte",
        "field_ctype",
        "field_stdint",
        "variant_of",
        "frame_data_len",
        "has_head",
        "has_tail",
        "checksum_len",
        "frame_overhead",
        "ordered_units",
        "with_ifdef_guards",
        "field_groups",
        "rx_macro_name",
        "rx_macro_body",
        "extract_expr",
        "compose_body",
        "spi_compose_body",
        "pack_stmt",
        "pack_stmts_for",
        "pack_stmts",
        "sanitize_ident",
        "c_ident",
        "frame_ident",
        "frame_upper",
        "frame_lower",
        "field_ident",
        "enum_ident",
        "code_hex",
        "enum_member",
        "frame_guard",
        "frame_struct_name",
        "frame_union_name",
        "to_camel",
        "is_rx",
        "is_tx",
        "hex_byte",
        "rx_groups",
    ):
        env.globals[name] = getattr(bitutil, name)
    return env


def render_protocol(proto: Protocol, project: str = "oms") -> List[Dict[str, str]]:
    """Render a protocol into a list of {path, content} files."""
    if project not in PROJECT_TEMPLATES:
        raise ValueError(f"unknown template project '{project}'")
    if project == "oms":
        # OMS 走「字面量复刻 + 补丁」：以现有 oms_uart.h / oms_uart.cpp 为基底
        # （零加工、零差距），仅对协议模型里新增的字节（如 WORK_INFO 追加 Data[6]）
        # 插入对应代码片段。无新增时输出与复刻逐字节一致。
        from .patch import apply_patches
        from .replica import render_replica

        return apply_patches(proto, render_replica())
    env = _make_env()
    max_data_len = max((bitutil.frame_data_len(f) for f in proto.frames), default=0)
    overhead = bitutil.frame_overhead(proto.meta)
    has_head = bitutil.has_head(proto.meta)
    has_tail = bitutil.has_tail(proto.meta)
    csum_mode = proto.meta.checksum.value
    csum_len = bitutil.checksum_len(proto.meta)
    off_len = 1 if has_head else 0
    off_cmd = off_len + 1
    off_data = off_cmd + 1
    ctx = {
        "meta": proto.meta,
        "enums": proto.enums,
        "frames": proto.frames,
        "guard": bitutil.frame_guard(proto.meta.name),
        "typedefs": bitutil.TYPEDEFS,
        "endian": proto.meta.endian,
        "has_head": has_head,
        "has_tail": has_tail,
        "csum_mode": csum_mode,
        "csum_len": csum_len,
        "off_len": off_len,
        "off_cmd": off_cmd,
        "off_data": off_data,
        "frame_overhead": overhead,
        "max_data_len": max_data_len,
        "max_frame_len": overhead + max_data_len,
    }
    files = []
    for tpl, out_name in PROJECT_TEMPLATES[project]:
        t = env.get_template(f"{project}/{tpl}")
        files.append({"path": f"generated/{project}/{out_name}", "content": t.render(**ctx)})
    return files
