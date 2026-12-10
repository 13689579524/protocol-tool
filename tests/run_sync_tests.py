#!/usr/bin/env python3
"""同步到 OMS-MW 工程的回归测试（隔离：用临时目录 mock，不触碰真实工程）。"""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import backend.generators.replica as replica  # noqa: E402
from backend.importers import json_io  # noqa: E402
from backend.main import sync_to_project  # noqa: E402


def main() -> int:
    fails = 0
    proto = json_io.load_protocol(ROOT / "examples" / "oms_protocol_v14.json")

    real_root = replica.OMS_MW_ROOT
    real_rep = replica._REPLICA_DIR
    full = dict(replica.FULL_FILES)

    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        mw_root = tmp / "OMS-MW"
        rep_dir = tmp / "replica"
        rep_dir.mkdir()

        # 模拟当前工程（无 data6）与固化副本
        for name, src in replica.FULL_FILES:
            (mw_root / src).parent.mkdir(parents=True, exist_ok=True)
            (mw_root / src).write_bytes((real_root / src).read_bytes())
            (rep_dir / name).write_bytes((real_rep / name).read_bytes())

        with mock.patch.object(replica, "OMS_MW_ROOT", mw_root), \
             mock.patch.object(replica, "_REPLICA_DIR", rep_dir):
            res = sync_to_project(proto.model_dump(mode="json"), project="oms")

        ok = res.get("ok") is True
        print("  sync ok:", "OK" if ok else "FAIL")
        if not ok:
            fails += 1

        hdr = (mw_root / "include/oms_uart.h").read_text(encoding="utf-8")
        cpp = (mw_root / "src/oms_uart.cpp").read_text(encoding="utf-8")
        checks = {
            "工程头文件含 data6": "Uint8 test; // Data[6]：测试" in hdr,
            "工程源文件含 out[6]": "out[6] = (Uint8)(f->data6.test);" in cpp,
            "备份 .bak 存在": (mw_root / "include/oms_uart.h.bak").exists()
            and (mw_root / "src/oms_uart.cpp.bak").exists(),
            "固化副本已同步 data6": "Uint8 test; // Data[6]：测试"
            in (rep_dir / "oms_uart.h").read_text(encoding="utf-8"),
        }
        for label, passed in checks.items():
            print(f"  {label}:", "OK" if passed else "FAIL")
            if not passed:
                fails += 1

        # 备份应保留原始（无 data6）内容
        bak_hdr = (mw_root / "include/oms_uart.h.bak").read_text(encoding="utf-8")
        no_data6_in_bak = "Uint8 test; // Data[6]：测试" not in bak_hdr
        print("  备份保留原始内容(无 data6):", "OK" if no_data6_in_bak else "FAIL")
        if not no_data6_in_bak:
            fails += 1

    print("RESULT:", "FAIL" if fails else "PASS")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())
