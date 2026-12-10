"""OMS-MW 精确复刻生成器 —— 直接复制现有代码（零加工、零差距）。

用户决策：生成器「直接复制」现有 OMS-MW 的 `oms_uart.h` 与 `oms_uart.cpp` 完整内容，
作为生成输出，保证与现有代码 100% 逐字节一致（含 CRLF/LF、tab/空格、中文 UTF-8
注释、不规则命名），可直接 diff/覆盖回工程。

- `build_resources()`：把 OMS-MW 源码文件**完整复制**固化为本地资源；固化后协议
  工具不再依赖 OMS-MW 源码路径。
- `render_replica()`：读取固化副本原样输出（不做切片、不做胶水、不做删减）。
"""
from __future__ import annotations

from pathlib import Path
from typing import List

_REPLICA_DIR = Path(__file__).resolve().parent / "templates" / "oms" / "replica"

# OMS-MW 源码根（仅 build_resources 使用）
OMS_MW_ROOT = Path("/workspace/OAX4600_linux/addons/app/user_make/OMS-MW")

# 资源名 -> 源码相对路径（完整文件，原样复制）
FULL_FILES = [
    ("oms_uart.h", "include/oms_uart.h"),
    ("oms_uart.cpp", "src/oms_uart.cpp"),
]


def build_resources() -> List[Path]:
    """把 OMS-MW 源码文件完整复制固化为本地资源。返回写入的文件路径列表。"""
    _REPLICA_DIR.mkdir(parents=True, exist_ok=True)
    written: List[Path] = []
    for name, src in FULL_FILES:
        p = _REPLICA_DIR / name
        p.write_bytes((OMS_MW_ROOT / src).read_bytes())
        written.append(p)
    return written


def render_replica() -> List[dict]:
    """读取固化副本，原样输出（与现有 OMS-MW 文件逐字节一致）。"""
    files: List[dict] = []
    for name, _ in FULL_FILES:
        data = (_REPLICA_DIR / name).read_bytes()
        files.append({"path": f"generated/oms/{name}", "content": data.decode("utf-8")})
    return files


if __name__ == "__main__":
    for p in build_resources():
        print("built", p)
    for f in render_replica():
        print("render", f["path"], len(f["content"]), "chars")
