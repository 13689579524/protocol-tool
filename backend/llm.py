"""Configurable multimodal LLM client (OpenAI-compatible chat completions).

The extraction step (diagram/image -> structured protocol model) is the one
place the tool needs an LLM.  The endpoint/model/key are configurable so it
works with OpenAI, Anthropic-compatible gateways and most domestic providers
that expose an OpenAI-compatible `/chat/completions`.

Config is read from environment variables (never hard-coded):

  LLM_BASE_URL   default https://api.openai.com/v1
  LLM_API_KEY    required for AI import
  LLM_MODEL      default gpt-4o
"""
from __future__ import annotations

import base64
import os
from typing import Any, Dict, List, Optional

import requests


class LLMConfig:
    def __init__(
        self,
        base_url: Optional[str] = None,
        api_key: Optional[str] = None,
        model: Optional[str] = None,
    ):
        self.base_url = (
            base_url
            or os.environ.get("LLM_BASE_URL")
            or "https://api.openai.com/v1"
        ).rstrip("/")
        self.api_key = api_key or os.environ.get("LLM_API_KEY") or ""
        self.model = model or os.environ.get("LLM_MODEL") or "gpt-4o"

    def is_configured(self) -> bool:
        return bool(self.api_key)


def _chat(
    cfg: LLMConfig, messages: List[Dict[str, Any]], max_tokens: int = 16384
) -> str:
    resp = requests.post(
        f"{cfg.base_url}/chat/completions",
        headers={
            "Authorization": f"Bearer {cfg.api_key}",
            "Content-Type": "application/json",
        },
        json={
            "model": cfg.model,
            "messages": messages,
            "temperature": 0.0,
            "max_tokens": max_tokens,
        },
        timeout=180,
    )
    resp.raise_for_status()
    data = resp.json()
    return data["choices"][0]["message"]["content"]


def image_to_text(cfg: LLMConfig, image_bytes: bytes, prompt: str) -> str:
    """Send an image (PNG/JPG) plus a prompt to a multimodal model."""
    b64 = base64.b64encode(image_bytes).decode("ascii")
    messages = [
        {
            "role": "user",
            "content": [
                {"type": "text", "text": prompt},
                {
                    "type": "image_url",
                    "image_url": {"url": f"data:image/png;base64,{b64}"},
                },
            ],
        }
    ]
    return _chat(cfg, messages)


def text_to_json(cfg: LLMConfig, text: str, prompt: str) -> str:
    """Send raw text (e.g. a fetched ProcessOn page) plus a prompt."""
    messages = [{"role": "user", "content": f"{prompt}\n\n--- DOCUMENT ---\n{text}"}]
    return _chat(cfg, messages)
