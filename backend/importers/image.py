"""Turn a protocol image or a fetched document text into a Protocol model."""
from __future__ import annotations

import json
import re

from ..llm import LLMConfig, image_to_text, text_to_json
from ..model import Protocol
from ..prompts import EXTRACT_PROMPT


def _parse_llm_json(text: str) -> Protocol:
    """Extract the first JSON object from an LLM reply and validate it."""
    text = text.strip()
    # strip ```json ... ``` fences if the model ignored instructions
    m = re.search(r"\{.*\}", text, flags=re.S)
    if not m:
        raise ValueError("LLM 未返回 JSON，无法解析")
    data = json.loads(m.group(0))
    return Protocol.model_validate(data)


def extract_from_image(image_bytes: bytes, cfg: LLMConfig) -> Protocol:
    if not cfg.is_configured():
        raise ValueError("未配置 LLM_API_KEY，无法使用 AI 视觉提取")
    text = image_to_text(cfg, image_bytes, EXTRACT_PROMPT)
    return _parse_llm_json(text)


def extract_from_text(document_text: str, cfg: LLMConfig) -> Protocol:
    if not cfg.is_configured():
        raise ValueError("未配置 LLM_API_KEY，无法使用 AI 提取")
    text = text_to_json(cfg, document_text, EXTRACT_PROMPT)
    return _parse_llm_json(text)
