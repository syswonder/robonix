"""VLM helpers — image description and question answering.

Reuses the deployment model catalog when configured, else VLM_BASE_URL /
VLM_API_KEY / VLM_MODEL. Falls back to a template-based summary when the
model is unavailable.

Image saving is handled by ``RememberPipeline`` — when ``image_base64``
appears in ``kv``, the remember pipeline saves it to
``data/images/{node_id}/`` via ``ImageStore`` and populates
``MemoryNode.image_refs``.
"""

from __future__ import annotations

import base64
import logging
import os
from pathlib import Path
from typing import List, Optional

from robonix_api.llm import (
    CompletionRequest,
    Image,
    ModelSpec,
    Requirements,
    api_key_for,
    complete,
    explicit_env_set,
    resolve_first_usable,
)

from ..storage.image_store import _DEFAULT_IMAGE_ROOT
from .types import ObjectCoord

log = logging.getLogger("scribe_mem")

# ── VLM config (reuses Pilot's env vars) ───────────────────────────────────

def _vlm_config() -> dict:
    """VLM endpoint; an explicit endpoint wins over the catalog."""
    if not explicit_env_set("VLM_BASE_URL"):
        target = resolve_first_usable(
            Requirements(features=("vision",), max_output_tokens=256)
        )
        if target is not None:
            return {
                "base_url": target.base_url,
                "api_key": api_key_for(target),
                "model": target.model,
                "protocol": target.protocol,
                "requires_key": target.api_key_env is not None,
            }
    return {
        "base_url": (os.environ.get("VLM_BASE_URL")
                     or os.environ.get("OPENAI_BASE_URL") or "").strip(),
        "api_key": (os.environ.get("VLM_API_KEY")
                    or os.environ.get("OPENAI_API_KEY") or "").strip(),
        "model": (os.environ.get("VLM_MODEL")
                  or os.environ.get("OPENAI_MODEL") or "gpt-4.1").strip(),
        "protocol": "openai-chat",
        "requires_key": True,
    }


def _vlm_available() -> bool:
    cfg = _vlm_config()
    return bool(cfg["base_url"]) and (
        bool(cfg["api_key"]) or not cfg["requires_key"]
    )


# ── VLM image description ──────────────────────────────────────────────────

_VLM_PROMPT = (
    "You are a visual observer for an embodied robot. "
    "Describe the scene in one concise English sentence. "
    "Mention the key objects, their positions relative to each other, "
    "and the type of room or area visible. "
    "Detected objects: {objects}. "
    "Reply with ONLY the description sentence, no extra text."
)


async def _vlm_describe(
    image_bytes: bytes,
    objects: List[ObjectCoord],
) -> Optional[str]:
    """Send image + object list to VLM, return a one-line scene description.

    Returns None when VLM is unavailable or on any failure.
    The caller falls back to template-based summary.
    """
    cfg = _vlm_config()
    if not cfg["base_url"] or (cfg["requires_key"] and not cfg["api_key"]):
        return None

    img_b64 = base64.b64encode(image_bytes).decode("ascii")
    obj_labels = ", ".join(o.label for o in objects if o.label) or "unknown"
    prompt = _VLM_PROMPT.format(objects=obj_labels)
    target = ModelSpec(
        id="explicit",
        provider="",
        base_url=cfg["base_url"],
        model=cfg["model"],
        protocol=cfg["protocol"],
    )
    try:
        completion = await complete(
            target,
            CompletionRequest(
                prompt=prompt,
                images=(Image(img_b64, "image/png"),),
                temperature=0.0,
                max_output_tokens=128,
                timeout=30.0,
            ),
            consumer="memory",
            operation="observe",
            api_key=cfg["api_key"],
        )
        result = completion.text.strip().strip('"').strip("'")
        log.info("vlm_describe: %s", result[:200])
        return result
    except Exception as e:  # noqa: BLE001
        log.warning("observe: VLM call failed: %s: %s", type(e).__name__, e)
        return None


# ── VLM QA over stored images + memory context ─────────────────────────────

_VLM_QA_PROMPT = (
    "You are answering questions about scenes an embodied robot observed "
    "during its patrol. Below are:\n"
    "  1. Memory context — what the robot recorded at each observation "
    "(object labels, spatial positions, scene type, summary).\n"
    "  2. Images — the camera frames captured at those observations.\n"
    "\n"
    "Use BOTH the memory context AND the images to answer the user's "
    "question. Be concise — one or two sentences. "
    "If the answer is not determinable from the provided information, say so."
)


async def vlm_answer_question(
    query: str,
    image_paths: List[str],
    node_contexts: List[str] | None = None,
    image_root: str = "",
) -> Optional[str]:
    """Send user query + node context + stored images to VLM, return answer.

    Called by the search pipeline when ``vlm_qa=True`` and matching
    nodes carry ``image_refs``.  The VLM receives:
      - The user's question
      - Memory node context (summary, tags, objects, spatial)
      - The actual image files loaded from disk

    Returns None when VLM is unavailable or on any failure.
    """
    cfg = _vlm_config()
    if not cfg["base_url"] or (cfg["requires_key"] and not cfg["api_key"]):
        return None

    # Load images from disk
    images: list[Image] = []
    root = Path(image_root) if image_root else Path(_DEFAULT_IMAGE_ROOT).parent.parent

    for rel_path in image_paths[:3]:  # cap at 3 images to stay within context
        abs_path = root / rel_path
        if not abs_path.exists():
            log.debug("vlm_qa: image not found: %s", abs_path)
            continue
        try:
            img_bytes = abs_path.read_bytes()
            img_b64 = base64.b64encode(img_bytes).decode("ascii")
            # Detect format from extension: .jpg → jpeg, .png → png
            suffix = abs_path.suffix.lower()
            mime = "image/jpeg" if suffix in (".jpg", ".jpeg") else "image/png"
            images.append(Image(img_b64, mime))
        except Exception as e:
            log.warning("vlm_qa: failed to read image %s: %s", abs_path, e)

    # Build text prompt with memory context + user question
    text_prompt = _VLM_QA_PROMPT
    if node_contexts:
        text_prompt += "\n\nMemory context from the knowledge graph:\n"
        for i, ctx in enumerate(node_contexts, 1):
            text_prompt += f"\n  [{i}] {ctx}"
    text_prompt += f"\n\nUser question: {query}"

    # If no images, still try to answer from memory context alone
    if not images and not node_contexts:
        log.debug("vlm_qa: no images and no context")
        return None

    target = ModelSpec(
        id="explicit",
        provider="",
        base_url=cfg["base_url"],
        model=cfg["model"],
        protocol=cfg["protocol"],
    )
    try:
        completion = await complete(
            target,
            CompletionRequest(
                prompt=text_prompt,
                images=tuple(images),
                temperature=0.0,
                max_output_tokens=256,
                timeout=30.0,
            ),
            consumer="memory",
            operation="answer",
            api_key=cfg["api_key"],
        )
        answer = completion.text.strip()
        log.info("vlm_qa: answer → %s", answer[:300])
        return answer
    except Exception as e:
        log.warning("vlm_qa: VLM call failed: %s: %s", type(e).__name__, e)
        return None


# ── Summary fallback ───────────────────────────────────────────────────────

def _template_summary(objects: List[ObjectCoord], scene_type: str) -> str:
    """Template-based summary when VLM is unavailable."""
    labels = [o.label for o in objects if o.label]
    obj_str = ", ".join(labels) if labels else "surroundings"
    loc = scene_type.replace("_", " ") if scene_type else "current area"
    return f"observed {obj_str} in the {loc}"


