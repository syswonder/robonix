# SPDX-License-Identifier: MulanPSL-2.0
import hashlib
import os
import sqlite3

import numpy as np

from scene_service import text_embedding_cache
from scene_service.text_embedding_cache import TextEmbeddingCache


def _encode(prompts: list[str]) -> np.ndarray:
    rows = []
    for prompt in prompts:
        digest = hashlib.sha256(prompt.encode("utf-8")).digest()
        vector = np.frombuffer(digest[:16], dtype=np.uint32).astype(np.float32) + 1
        rows.append(vector / np.linalg.norm(vector))
    return np.stack(rows)


def test_cache_reuses_normalized_features_and_preserves_prompt_order(tmp_path):
    cache = TextEmbeddingCache(tmp_path / "embeddings.sqlite3", "weights-a")
    calls = []

    def encode(prompts):
        calls.append(list(prompts))
        return _encode(prompts)

    cold = cache.encode(["chair", "box", "chair"], encode)
    assert calls == [["chair", "box"]]
    np.testing.assert_allclose(np.linalg.norm(cold, axis=1), 1.0, atol=1e-6)
    np.testing.assert_array_equal(cold[0], cold[2])

    def unexpected_encode(_prompts):
        raise AssertionError("a warm cache hit should not call the encoder")

    warm = cache.encode(["box", "chair"], unexpected_encode)
    np.testing.assert_array_equal(warm, cold[[1, 0]])
    cache.close()


def test_cache_key_tracks_exact_prompt_and_weight_fingerprint(tmp_path):
    path = tmp_path / "embeddings.sqlite3"
    calls = []

    def encode(prompts):
        calls.extend(prompts)
        return _encode(prompts)

    first = TextEmbeddingCache(path, "weights-a")
    first.encode(["chair"], encode)
    first.encode(["chair"], encode)
    first.encode(["chair."], encode)
    first.close()

    second_weight = TextEmbeddingCache(path, "weights-b")
    second_weight.encode(["chair"], encode)
    second_weight.close()

    assert calls == ["chair", "chair.", "chair"]
    with sqlite3.connect(path) as connection:
        rows = connection.execute(
            "SELECT weight_sha256, prompt_sha256 FROM text_embeddings"
        ).fetchall()
    assert len(rows) == 3
    assert {weight for weight, _ in rows} == {"weights-a", "weights-b"}


def test_factory_fingerprints_weights_once_and_invalidates_changed_weights(
    tmp_path, monkeypatch
):
    weights = tmp_path / "ViT-B-32.pt"
    weights.write_bytes(b"first weights")
    monkeypatch.setattr(
        text_embedding_cache, "_CACHE_PATH", tmp_path / "scene" / "embeddings.sqlite3"
    )

    first = text_embedding_cache.get_text_embedding_cache(weights)
    assert first is not None
    assert text_embedding_cache.get_text_embedding_cache(weights) is first

    weights.write_bytes(b"second weights are different")
    current_time = weights.stat().st_mtime_ns + 1_000_000
    os.utime(weights, ns=(current_time, current_time))
    second = text_embedding_cache.get_text_embedding_cache(weights)

    assert second is not None
    assert second is not first
    assert second.weight_sha256 != first.weight_sha256
    first.close()
    second.close()
