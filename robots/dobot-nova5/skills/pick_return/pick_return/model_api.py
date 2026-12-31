# SPDX-License-Identifier: MulanPSL-2.0
"""Request one structured RGB decision from the same API used by Pilot."""
import base64
import json
import os
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from urllib.request import HTTPRedirectHandler, ProxyHandler, Request, build_opener


class _NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        # Never forward the API key to a redirected endpoint.
        return None


def credentials():
    base = os.environ.get("VLM_BASE_URL", "").rstrip("/")
    key = os.environ.get("VLM_API_KEY", "")
    if not base or not key:
        raise RuntimeError("Set VLM_BASE_URL and VLM_API_KEY before running")
    if any(not 0x21 <= ord(char) <= 0x7E for char in key):
        raise RuntimeError("VLM_API_KEY contains invalid header characters") from None
    url = urlsplit(base)
    local = url.hostname in ("127.0.0.1", "::1", "localhost")
    if (not url.hostname or url.username is not None or url.query or url.fragment
            or url.port == 0 or any(ch.isspace() for ch in base)
            or not (url.scheme == "https" or (url.scheme == "http" and local))):
        raise ValueError("Use an HTTPS model endpoint or HTTP on loopback")
    model = os.environ.get("VLM_MODEL", "gpt-6-astra")
    if not model or not model.isprintable() or model != model.strip():
        raise ValueError("Set VLM_MODEL to a non-empty, printable model name without leading or trailing whitespace")
    return base, key, local, model


def _unique_fields(pairs):
    # The default JSON decoder silently keeps the last conflicting decision.
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise ValueError("Model API returned duplicate fields")
    return obj


def decide(images, schema_path, prompt, log_path):
    base, key, local, model = credentials()
    content = [{"type": "text", "text": prompt}]
    for image in images:
        data = base64.b64encode(Path(image).read_bytes()).decode("ascii")
        content.append({"type": "image_url", "image_url": {
            "url": f"data:image/png;base64,{data}", "detail": "high"}})
    schema = json.loads(Path(schema_path).read_text(encoding="utf-8"))
    body = {
        "model": model,
        "reasoning_effort": os.environ.get("VLM_REASONING_EFFORT", "high"),
        "messages": [{"role": "user", "content": content}],
        "response_format": {"type": "json_schema", "json_schema": {
            "name": "nova5_decision", "strict": False, "schema": schema}},
    }
    opener = build_opener(_NoRedirect(), ProxyHandler({})) if local else build_opener(_NoRedirect())
    for attempt in range(2):
        request = Request(base + "/chat/completions", data=json.dumps(body).encode(),
                          headers={"Authorization": "Bearer " + key,
                                   "Content-Type": "application/json",
                                   "User-Agent": "Robonix-Nova5/1.0",
                                   "Accept": "application/json"})
        try:
            with opener.open(request, timeout=180) as response:
                limit = 1024 * 1024
                payload = response.read(limit + 1)
                if len(payload) > limit:
                    raise ValueError("Model API response exceeded 1 MiB")
                result = json.loads(payload, object_pairs_hook=_unique_fields)
            break
        except HTTPError as error:
            if attempt == 0 and error.code in (400, 422):
                body["response_format"] = {"type": "json_object"}
                continue
            raise RuntimeError(f"Model API returned HTTP {error.code}") from error
        except URLError as error:
            raise RuntimeError(f"Model API connection failed: {error.reason}") from error
    choices = result["choices"]
    if (len(choices) != 1 or choices[0].get("finish_reason", "stop") != "stop"
            or choices[0]["message"].get("refusal") or result.get("error")):
        raise ValueError("Model API returned an incomplete or ambiguous response")
    answer = choices[0]["message"]["content"]
    if isinstance(answer, list):
        answer = "".join(part["text"] for part in answer)
    decision = json.loads(answer, object_pairs_hook=_unique_fields)
    if not isinstance(decision, dict) or decision.get("decision") not in ("proceed", "abort"):
        raise ValueError("Model API returned an invalid decision")
    if schema.get("additionalProperties") is False and decision.keys() - schema["properties"].keys():
        raise ValueError("Model API returned unexpected decision fields")
    log_path.write_text(json.dumps({"model": model, "decision": decision,
                                    "usage": result.get("usage")}, ensure_ascii=False, indent=2))
    return decision
