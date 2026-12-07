# SPDX-License-Identifier: MulanPSL-2.0
"""Persistent per-prompt cache for normalized CLIP text features."""
from __future__ import annotations

import hashlib
import logging
import os
import sqlite3
import threading
from pathlib import Path
from typing import Callable, Sequence

import numpy as np

log = logging.getLogger(__name__)

_CACHE_PATH = Path.home() / ".robonix" / "scene" / "text-embeddings.sqlite3"
_FINGERPRINT_LOCK = threading.Lock()
_FINGERPRINTS: dict[tuple[str, int, int], str] = {}
_INSTANCES_LOCK = threading.Lock()
_INSTANCES: dict[tuple[str, str], "TextEmbeddingCache"] = {}


def _weight_fingerprint(weights_path: Path) -> str:
    stat = weights_path.stat()
    signature = (str(weights_path), stat.st_size, stat.st_mtime_ns)
    with _FINGERPRINT_LOCK:
        fingerprint = _FINGERPRINTS.get(signature)
        if fingerprint is not None:
            return fingerprint

        digest = hashlib.sha256()
        with weights_path.open("rb") as weights_file:
            for chunk in iter(lambda: weights_file.read(1024 * 1024), b""):
                digest.update(chunk)
        fingerprint = digest.hexdigest()
        _FINGERPRINTS[signature] = fingerprint
        return fingerprint


class TextEmbeddingCache:
    """Store normalized vectors using the weight and exact prompt as identity."""

    def __init__(self, path: Path, weight_sha256: str) -> None:
        self.path = path
        self.weight_sha256 = weight_sha256
        self._lock = threading.RLock()
        self._connection = sqlite3.connect(
            str(path), timeout=5.0, check_same_thread=False
        )
        self._connection.execute("PRAGMA busy_timeout=5000")
        self._connection.execute("PRAGMA journal_mode=WAL")
        self._connection.execute("PRAGMA synchronous=NORMAL")
        self._connection.execute(
            """
            CREATE TABLE IF NOT EXISTS text_embeddings (
                weight_sha256 TEXT NOT NULL,
                prompt_sha256 TEXT NOT NULL,
                dimension INTEGER NOT NULL,
                vector BLOB NOT NULL,
                PRIMARY KEY (weight_sha256, prompt_sha256)
            )
            """
        )
        self._connection.commit()
        self._warned_read = False
        self._warned_write = False

    def encode(
        self,
        prompts: Sequence[str],
        encode_missing: Callable[[list[str]], np.ndarray],
    ) -> np.ndarray:
        """Return normalized vectors in input order, encoding only cache misses."""
        prompt_list = list(prompts)
        if not prompt_list:
            return np.empty((0, 0), dtype=np.float32)

        prompt_hashes: list[str] = []
        unique_prompts: dict[str, str] = {}
        for prompt in prompt_list:
            if not isinstance(prompt, str):
                raise TypeError("CLIP prompts must be strings")
            prompt_hash = hashlib.sha256(prompt.encode("utf-8")).hexdigest()
            prompt_hashes.append(prompt_hash)
            unique_prompts.setdefault(prompt_hash, prompt)

        vectors = self._read(unique_prompts)
        missing_hashes = [key for key in unique_prompts if key not in vectors]
        cache_hits = len(unique_prompts) - len(missing_hashes)
        if missing_hashes:
            missing_prompts = [unique_prompts[key] for key in missing_hashes]
            features = np.asarray(encode_missing(missing_prompts), dtype=np.float32)
            if features.ndim != 2 or features.shape[0] != len(missing_prompts):
                raise ValueError(
                    "CLIP encoder must return one feature row per missing prompt"
                )
            self._validate_normalized(features)
            for index, prompt_hash in enumerate(missing_hashes):
                vectors[prompt_hash] = features[index].copy()
            self._write(missing_hashes, features)

        log.info(
            "[scene-text-cache] %d/%d unique prompts hit (%d input prompts)",
            cache_hits,
            len(unique_prompts),
            len(prompt_list),
        )
        return np.stack([vectors[key] for key in prompt_hashes]).astype(
            np.float32, copy=False
        )

    @staticmethod
    def _validate_normalized(features: np.ndarray) -> None:
        if not np.isfinite(features).all():
            raise ValueError("CLIP encoder returned a non-finite feature")
        norms = np.linalg.norm(features, axis=1)
        if not np.allclose(norms, 1.0, rtol=1e-4, atol=1e-4):
            raise ValueError("CLIP encoder must return L2-normalized features")

    def _read(self, unique_prompts: dict[str, str]) -> dict[str, np.ndarray]:
        vectors: dict[str, np.ndarray] = {}
        keys = list(unique_prompts)
        with self._lock:
            try:
                for start in range(0, len(keys), 500):
                    batch = keys[start : start + 500]
                    placeholders = ",".join("?" for _ in batch)
                    rows = self._connection.execute(
                        f"SELECT prompt_sha256, dimension, vector "
                        f"FROM text_embeddings WHERE weight_sha256=? "
                        f"AND prompt_sha256 IN ({placeholders})",
                        [self.weight_sha256, *batch],
                    )
                    for prompt_sha256, dimension, blob in rows:
                        try:
                            vector = np.frombuffer(blob, dtype=np.float32)
                        except (TypeError, ValueError):
                            continue
                        if vector.size != dimension:
                            continue
                        vector = vector.copy()
                        if not self._is_normalized(vector):
                            continue
                        vectors[prompt_sha256] = vector
            except sqlite3.Error as error:
                if not self._warned_read:
                    log.warning("[scene-text-cache] read failed: %s", error)
                    self._warned_read = True
                vectors.clear()
        return vectors

    def _write(self, prompt_hashes: list[str], features: np.ndarray) -> None:
        rows = [
            (
                self.weight_sha256,
                prompt_sha256,
                int(features.shape[1]),
                features[index].tobytes(),
            )
            for index, prompt_sha256 in enumerate(prompt_hashes)
        ]
        with self._lock:
            try:
                self._connection.executemany(
                    "INSERT OR REPLACE INTO text_embeddings "
                    "(weight_sha256, prompt_sha256, dimension, vector) "
                    "VALUES (?, ?, ?, ?)",
                    rows,
                )
                self._connection.commit()
            except sqlite3.Error as error:
                if not self._warned_write:
                    log.warning("[scene-text-cache] write failed: %s", error)
                    self._warned_write = True

    @staticmethod
    def _is_normalized(vector: np.ndarray) -> bool:
        return bool(
            vector.ndim == 1
            and np.isfinite(vector).all()
            and np.isclose(np.linalg.norm(vector), 1.0, rtol=1e-4, atol=1e-4)
        )

    def close(self) -> None:
        with self._lock:
            self._connection.close()


def get_text_embedding_cache(
    weights_path: str | os.PathLike | None,
) -> TextEmbeddingCache | None:
    """Get the process-wide cache for this local CLIP checkpoint."""
    if not weights_path:
        return None
    path = Path(weights_path).expanduser()
    try:
        resolved_path = path.resolve(strict=True)
        fingerprint = _weight_fingerprint(resolved_path)
    except OSError as error:
        log.debug("[scene-text-cache] weights unavailable for fingerprint: %s", error)
        return None

    cache_path = _CACHE_PATH
    key = (str(cache_path), fingerprint)
    with _INSTANCES_LOCK:
        cache = _INSTANCES.get(key)
        if cache is not None:
            return cache
        try:
            cache_path.parent.mkdir(parents=True, exist_ok=True)
            cache = TextEmbeddingCache(cache_path, fingerprint)
        except (OSError, sqlite3.Error) as error:
            log.warning("[scene-text-cache] disabled: %s", error)
            return None
        _INSTANCES[key] = cache
        log.info(
            "[scene-text-cache] using %s for CLIP weights %s",
            cache_path,
            fingerprint[:16],
        )
        return cache
