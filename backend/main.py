"""FastAPI entry point for the SoC<->MCU protocol tool."""
from __future__ import annotations

import os
from pathlib import Path

from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from .importers import json_io, processon
from .importers.image import extract_from_image, extract_from_text
from .llm import LLMConfig
from .model import Protocol

BASE_DIR = Path(__file__).resolve().parent.parent
FRONTEND_DIR = BASE_DIR / "frontend"
EXAMPLES_DIR = BASE_DIR / "examples"

app = FastAPI(title="SoC-MCU 协议代码生成工具")

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


class UrlImportRequest(BaseModel):
    url: str


@app.get("/api/health")
def health():
    return {"ok": True, "llm_configured": LLMConfig().is_configured()}


@app.get("/api/protocol")
def get_protocol():
    sample = EXAMPLES_DIR / "oms_protocol_v14.json"
    if sample.exists():
        return json_io.load_protocol(sample).model_dump(mode="json")
    raise HTTPException(status_code=404, detail="no protocol loaded")


@app.post("/api/protocol/validate")
def validate_protocol(payload: dict):
    try:
        proto = Protocol.model_validate(payload)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=400, detail=str(exc))
    return {"ok": True, "frames": len(proto.frames), "fields": sum(len(f.fields) for f in proto.frames)}


@app.post("/api/import/url")
def import_url(req: UrlImportRequest):
    """Fetch a URL (best-effort text) then AI-extract the protocol model."""
    cfg = LLMConfig()
    if not cfg.is_configured():
        raise HTTPException(status_code=400, detail="未配置 LLM_API_KEY")
    try:
        text = processon.fetch_text(req.url)
        proto = extract_from_text(text, cfg)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=502, detail=f"导入失败: {exc}")
    return proto.model_dump(mode="json")


@app.post("/api/import/image")
async def import_image(file: UploadFile = File(...)):
    """Upload a protocol PNG/JPG and AI-extract the model."""
    cfg = LLMConfig()
    if not cfg.is_configured():
        raise HTTPException(status_code=400, detail="未配置 LLM_API_KEY")
    data = await file.read()
    try:
        proto = extract_from_image(data, cfg)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=502, detail=f"提取失败: {exc}")
    return proto.model_dump(mode="json")


@app.get("/api/projects")
def list_projects():
    from .generators import PROJECT_TEMPLATES

    return {"projects": list(PROJECT_TEMPLATES.keys())}


@app.post("/api/generate")
def generate(payload: dict, project: str = "oms"):
    """Generate code from a protocol model (Phase 3/4)."""
    try:
        proto = Protocol.model_validate(payload)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=400, detail=str(exc))
    from .generators import PROJECT_TEMPLATES, render_protocol

    if project not in PROJECT_TEMPLATES:
        raise HTTPException(status_code=400, detail=f"未知模板项目: {project}")

    try:
        files = render_protocol(proto, project=project)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=500, detail=f"生成失败: {exc}")
    return {"files": files}


@app.post("/api/sync")
def sync_to_project(payload: dict, project: str = "oms"):
    """生成代码并同步写回 OMS-MW 工程（覆盖 include/oms_uart.h + src/oms_uart.cpp）。

    写回前把原文件备份为同目录 `<name>.bak`，写回后更新复刻固化副本，保持
    「复刻副本 == OMS-MW 源码」。
    """
    try:
        proto = Protocol.model_validate(payload)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=400, detail=str(exc))
    from .generators import PROJECT_TEMPLATES, render_protocol

    if project not in PROJECT_TEMPLATES:
        raise HTTPException(status_code=400, detail=f"未知模板项目: {project}")
    if project != "oms":
        raise HTTPException(status_code=400, detail="仅 oms 项目支持同步到 OMS-MW 工程")

    try:
        files = render_protocol(proto, project=project)
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(status_code=500, detail=f"生成失败: {exc}")

    from .generators.replica import FULL_FILES, OMS_MW_ROOT, build_resources

    by_name = {f["path"].split("/")[-1]: f["content"] for f in files}
    synced = []
    for name, src_rel in FULL_FILES:
        if name not in by_name:
            continue
        dst = OMS_MW_ROOT / src_rel
        bak = dst.with_name(dst.name + ".bak")
        if dst.exists():
            bak.write_bytes(dst.read_bytes())
        dst.write_bytes(by_name[name].encode("utf-8"))
        synced.append(
            {"file": src_rel, "bytes": len(by_name[name].encode("utf-8")), "backup": str(bak)}
        )
    # 同步后更新复刻固化副本，保证下次生成的基底与工程一致（不会重复补丁）
    build_resources()
    return {"ok": True, "synced": synced}


# --- static frontend (served by the backend, no Node build step) ---
@app.get("/")
def index():
    index_file = FRONTEND_DIR / "index.html"
    if index_file.exists():
        return FileResponse(
            index_file,
            headers={"Cache-Control": "no-store, no-cache, must-revalidate"},
        )
    return JSONResponse({"detail": "frontend not built", "status": "ok"})


if FRONTEND_DIR.exists():
    app.mount("/static", StaticFiles(directory=FRONTEND_DIR), name="static")


if __name__ == "__main__":
    import uvicorn

    uvicorn.run("backend.main:app", host="127.0.0.1", port=8000, reload=True)
