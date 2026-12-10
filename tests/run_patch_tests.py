#!/usr/bin/env python3
"""补丁式生成回归测试。

验证 `patch.apply_patches()` 在字面量复刻基底上的行为：

- 幂等：无新增字节时，输出与 `render_replica()` 逐字节一致；
- 新增字节（WORK_INFO 追加 Data[6]）时，头文件更新 `WORK_INFO_DATA_LEN` 并追加
  `data6` 位域结构体，源文件在 `workinfo_pack_data()` 追加 `out[6]` 打包、
  `SendWorkInfo()` 追加 `frame.data6` 填充；
- 补丁只改动插入点，`#endif` 不重复、原有代码不被破坏。

Run: python3 tests/run_patch_tests.py
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from backend.generators import render_protocol  # noqa: E402
from backend.generators.patch import apply_patches  # noqa: E402
from backend.generators.replica import render_replica  # noqa: E402
from backend.importers import json_io  # noqa: E402


def main() -> int:
    fails = 0
    proto = json_io.load_protocol(ROOT / "examples" / "oms_protocol_v14.json")
    rep = {f["path"]: f["content"].encode("utf-8") for f in render_replica()}

    # 1) 幂等：去掉 Data[6] 后，补丁输出与复刻逐字节一致
    work = proto.find_frame("0xF0")
    saved = [f for f in work.fields if f.byte_offset < 6]
    work.fields = saved
    no_add = apply_patches(proto, render_replica())
    idem = all(
        f["content"].encode("utf-8") == rep[f["path"]]
        for f in no_add
    )
    print("  幂等(无新增字节时 == 复刻):", "OK" if idem else "FAIL")
    if not idem:
        fails += 1

    # 2) 恢复 Data[6]，走主路径 render_protocol，验证插入
    proto = json_io.load_protocol(ROOT / "examples" / "oms_protocol_v14.json")
    files = {f["path"]: f["content"] for f in render_protocol(proto, "oms")}
    h = files["generated/oms/oms_uart.h"]
    c = files["generated/oms/oms_uart.cpp"]

    checks = {
        "头文件 WORK_INFO_DATA_LEN=0x07": "0x07  /* Data[0]~Data[6]，共 7 字节 */" in h,
        "头文件 data6 结构体": "Uint8 test; // Data[6]：测试" in h,
        "源文件 out[6] 打包": "out[6] = (Uint8)(f->data6.test); /* Data[6] */" in c,
        "源文件 SendWorkInfo 填充": "frame.data6.test = 0; /* TODO: Data[6] 测试 值来源 */" in c,
        "源文件 #endif 不重复": c.count("#endif\n  out[6]") == 1,
    }
    for label, ok in checks.items():
        print(f"  {label}:", "OK" if ok else "FAIL")
        if not ok:
            fails += 1

    # 3) 补丁后除插入点外，原有内容仍与复刻一致（去掉新增片段后 == 复刻）
    h_base = rep["generated/oms/oms_uart.h"].decode("utf-8")
    c_base = rep["generated/oms/oms_uart.cpp"].decode("utf-8")
    # data6 结构体块应从补丁后的头文件中移除后与基底一致
    h_rebuilt = h.replace(
        "\r\n    struct {\r\n        Uint8 test; // Data[6]：测试\r\n    } data6;", ""
    ).replace("0x07  /* Data[0]~Data[6]，共 7 字节 */", "0x06  /* Data[0]~Data[5]，共 6 字节 */")
    hdr_ok = h_rebuilt == h_base
    print("  补丁移除后头文件 == 复刻:", "OK" if hdr_ok else "FAIL")
    if not hdr_ok:
        fails += 1

    print("RESULT:", "FAIL" if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())
