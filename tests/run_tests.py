#!/usr/bin/env python3
"""端到端主路径回归测试。

验证 `render_protocol(proto, project=...)` 的主路径行为：

- `project="oms"` 走「字面量复刻 + 补丁」：输出 `generated/oms/oms_uart.h` 与
  `oms_uart.cpp` 两个文件（现有 OMS-MW 代码的完整复制，含 `SendWorkInfo` 等全部
  实现，不再是通用 stub），并对协议模型里新增的字节（如 WORK_INFO Data[6]）
  插入对应代码片段。
- `project="spi"` 仍走 Jinja2 通用生成，输出 `protocol.h` / `protocol.c`。
- 未知项目抛出 `ValueError`。

Run: python3 tests/run_tests.py
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from backend.generators import PROJECT_TEMPLATES, render_protocol  # noqa: E402
from backend.generators.replica import FULL_FILES  # noqa: E402
from backend.importers import json_io  # noqa: E402


def main() -> int:
    fails = 0
    proto = json_io.load_protocol(ROOT / "examples" / "oms_protocol_v14.json")

    # 1) 项目清单：oms + spi 均可用
    projects = set(PROJECT_TEMPLATES.keys())
    if projects != {"oms", "spi"}:
        print("FAIL: projects =", projects)
        fails += 1

    # 2) OMS 走「复刻 + 补丁」主路径：输出 2 个文件，含 Data[6] 补丁
    oms = {f["path"]: f["content"] for f in render_protocol(proto, "oms")}
    expect_paths = {f"generated/oms/{name}" for name, _ in FULL_FILES}
    if set(oms) != expect_paths:
        print("FAIL: oms paths =", sorted(oms))
        fails += 1
    hdr = oms.get("generated/oms/oms_uart.h", "")
    cpp = oms.get("generated/oms/oms_uart.cpp", "")
    for label, ok in (
        ("头文件 data6 结构体", "Uint8 test; // Data[6]：测试" in hdr),
        ("源文件 out[6] 打包", "out[6] = (Uint8)(f->data6.test);" in cpp),
    ):
        print(f"  {'OK' if ok else 'FAIL'}: {label}")
        if not ok:
            fails += 1

    # 3) SendWorkInfo 必须是完整实现（复刻），而非通用 stub
    if "int SendWorkInfo(int uartFd)" not in cpp:
        print("FAIL: 缺少 SendWorkInfo 完整实现")
        fails += 1
    else:
        print("  OK: SendWorkInfo 完整实现已包含")

    # 4) SPI 仍走 Jinja2 通用生成
    spi = render_protocol(proto, "spi")
    spi_paths = {f["path"] for f in spi}
    if spi_paths != {"generated/spi/protocol.h", "generated/spi/protocol.c"}:
        print("FAIL: spi paths =", sorted(spi_paths))
        fails += 1
    else:
        print("  OK: spi 通用生成 protocol.h / protocol.c")

    # 5) 未知项目抛 ValueError
    try:
        render_protocol(proto, "nope")
        print("FAIL: 未知项目未抛 ValueError")
        fails += 1
    except ValueError:
        print("  OK: 未知项目抛 ValueError")

    print("RESULT:", "FAIL" if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())
