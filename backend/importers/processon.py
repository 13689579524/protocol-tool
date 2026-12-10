"""Fetch a ProcessOn embed/share page and extract readable text.

ProcessOn renders diagram content into the page.  Most embed/share pages ship
the text server-side (for SEO) so a plain GET + tag-strip usually suffices; if a
specific page is fully JS-rendered the backend should fall back to the AI path
on a screenshot instead.
"""
from __future__ import annotations

import re

import requests

HEADERS = {
    "User-Agent": (
        "Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 "
        "(KHTML, like Gecko) Chrome/120.0 Safari/537.36"
    )
}


def fetch_html(url: str) -> str:
    resp = requests.get(url, headers=HEADERS, timeout=30)
    resp.raise_for_status()
    return resp.text


def html_to_text(html: str) -> str:
    # drop script/style
    text = re.sub(r"<(script|style)[^>]*>.*?</\1>", " ", html, flags=re.S | re.I)
    # drop tags
    text = re.sub(r"<[^>]+>", " ", text)
    # unescape common entities
    text = (
        text.replace("&nbsp;", " ")
        .replace("&amp;", "&")
        .replace("&lt;", "<")
        .replace("&gt;", ">")
        .replace("&quot;", '"')
        .replace("&#39;", "'")
    )
    text = re.sub(r"\s+", " ", text).strip()
    return text


def fetch_text(url: str) -> str:
    return html_to_text(fetch_html(url))
