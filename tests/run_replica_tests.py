#!/usr/bin/env python3
"""精确复刻（直接复制）回归测试。

验证 `render_replica()` 输出与 OMS-MW 现有源码**逐字节一致**（完整文件，含
CRLF/LF、tab/空格、中文注释、不规则命名）。生成 = 现有代码的原样复制，零差距。
Run: python3 tests/run_replica_tests.py
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from backend.generators.replica import (  # noqa: E402
    OMS_MW_ROOT,
    FULL_FILES,
    render_replica,
)


def main() -> int:
    fails = 0
    files = {f["path"]: f["content"].encode("utf-8") for f in render_replica()}

    for name, src in FULL_FILES:
        got = files[f"generated/oms/{name}"]
        exp = (OMS_MW_ROOT / src).read_bytes()
        if got != exp:
            print(f"MISMATCH: {name} ({len(got)} vs {len(exp)} bytes)")
            fails += 1
        else:
            print(f"  OK: {name} == {src} ({len(got)} bytes, 逐字节一致)")

    print("RESULT:", "FAIL" if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())
