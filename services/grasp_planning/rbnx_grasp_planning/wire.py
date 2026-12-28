"""Deployment YAML and legacy MCP response encoding."""
import asyncio
import json
from pathlib import Path

import yaml


def dumps(data):
    return json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def load_yaml(path):
    with Path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected a mapping in {path}")
    return data


async def respond(response_type, fn, *args):
    try:
        result = await asyncio.to_thread(fn, *args)
        return response_type(ok=True, message="", result_json=dumps(result))
    except Exception as exc:
        return response_type(ok=False, message=str(exc), result_json="{}")
