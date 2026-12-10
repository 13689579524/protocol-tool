"""Load / dump a Protocol from/to JSON files."""
from __future__ import annotations

import json
from pathlib import Path

from ..model import Protocol


def load_protocol(path) -> Protocol:
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    return Protocol.model_validate(data)


def dump_protocol(proto: Protocol) -> str:
    return json.dumps(
        proto.model_dump(mode="json"), ensure_ascii=False, indent=2
    )


def save_protocol(proto: Protocol, path) -> None:
    Path(path).write_text(dump_protocol(proto), encoding="utf-8")
