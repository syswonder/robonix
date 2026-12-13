from __future__ import annotations

import hashlib
import ipaddress
import re
import json
from dataclasses import dataclass
from typing import Literal
from urllib.parse import quote, unquote
from uuid import UUID

import httpx
from fastapi import HTTPException
from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

from .link_store import LinkStore

SEGMENT = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9_.-]{0,126}[a-zA-Z0-9]|[a-zA-Z0-9]")


def upstream_base(value: str) -> str:
    value = value.strip()
    if "://" not in value:
        value = "http://" + value
    try:
        url = httpx.URL(value)
    except httpx.InvalidURL as exc:
        raise ValueError("Invalid upstream URL") from exc
    if (url.scheme not in {"http", "https"} or not url.host or url.userinfo
            or url.query or url.fragment or not safe_path(url.path)):
        raise ValueError("Expected an HTTP upstream base URL")
    return str(url).rstrip("/") + "/"


def upstream_endpoint(value: str, schemes: set[str]) -> str:
    try:
        url = httpx.URL(value)
    except httpx.InvalidURL as exc:
        raise ValueError("Invalid upstream URL") from exc
    if (url.scheme not in schemes or not url.host or url.userinfo or url.query
            or url.fragment or not safe_path(url.path)):
        raise ValueError(f"Expected an upstream URL using {', '.join(sorted(schemes))}")
    if "tcp" in schemes and url.scheme == "tcp" and url.port is None:
        raise ValueError("A TCP upstream URL requires a port")
    return str(url)


def safe_path(path: str) -> bool:
    decoded = unquote(path)
    return (
        "\\" not in decoded
        and not any(ord(char) < 32 for char in decoded)
        and all(part not in {".", ".."} for part in decoded.split("/"))
    )


class LinkInput(BaseModel):
    title: str = Field(min_length=1, max_length=160)
    kind: str = "http"
    upstream_url: str
    webrtc_url: str | None = None
    direct_url: str | None = None
    tags: list[str] = Field(default_factory=list, max_length=20)

    @model_validator(mode="after")
    def validate_kind(self):
        if self.kind not in {"http", "video", "desktop"}:
            raise ValueError("Link kind must be http, video, or desktop")
        if self.direct_url:
            self.direct_url = upstream_base(self.direct_url)
        if self.webrtc_url:
            self.webrtc_url = upstream_endpoint(self.webrtc_url, {"http", "https"})
        return self

    @field_validator("upstream_url")
    @classmethod
    def normalize(cls, value: str, info) -> str:
        kind = info.data.get("kind", "http")
        if kind == "video":
            return upstream_endpoint(value, {"rtsp", "rtsps"})
        if kind == "desktop":
            return upstream_endpoint(value, {"tcp"})
        return upstream_base(value)


class FixedLink(LinkInput):
    owner_id: str
    name: str
    provider_id: str | None = None
    source: Literal["package", "deployment"] = "deployment"

    @field_validator("owner_id", "name")
    @classmethod
    def valid_segment(cls, value: str) -> str:
        if not SEGMENT.fullmatch(value) or ".." in value:
            raise ValueError("Invalid link key")
        return value


class LinkTarget(BaseModel):
    title: str = Field(min_length=1, max_length=160)
    upstream_url: str
    methods: set[Literal["GET", "HEAD", "OPTIONS", "POST", "PUT", "PATCH", "DELETE"]] = Field(
        default_factory=lambda: {"GET", "HEAD", "OPTIONS"}
    )
    websocket: bool = False

    @field_validator("upstream_url")
    @classmethod
    def normalize(cls, value: str) -> str:
        return upstream_base(value)


class ManualLink(BaseModel):
    model_config = ConfigDict(extra="forbid")
    title: str = Field(min_length=1, max_length=160)
    url: str | None = Field(None, max_length=2048)
    target_url: str | None = Field(None, max_length=2048)
    path: str = Field("/", max_length=1024)

    @field_validator("target_url")
    @classmethod
    def normalize_target_url(cls, value: str | None) -> str | None:
        return upstream_base(value) if value else None

    @model_validator(mode="after")
    def validate_destination(self):
        if sum(bool(value) for value in (self.url, self.target_url)) != 1:
            raise ValueError("Choose a direct URL or a proxy target")
        if self.url:
            try:
                url = httpx.URL(self.url)
            except httpx.InvalidURL as exc:
                raise ValueError("Invalid HTTP(S) URL") from exc
            if url.scheme not in {"http", "https"} or not url.host or url.userinfo:
                raise ValueError("Expected an HTTP(S) URL without credentials")
            if self.path != "/":
                raise ValueError("A direct Link takes its path from the URL")
        elif (not self.path.startswith("/") or self.path.startswith("//") or not safe_path(self.path)
              or any(char in self.path for char in ("?", "#", "%"))):
            raise ValueError("Expected a path within the proxy target")
        return self


class LinkPatch(BaseModel):
    model_config = ConfigDict(extra="forbid")
    enabled: bool | None = None
    link: ManualLink | None = None

    @model_validator(mode="after")
    def validate_operation(self):
        if (self.enabled is None) == (self.link is None):
            raise ValueError("Supply enabled or link")
        return self


@dataclass
class Entry:
    key: tuple[str, str]
    data: LinkInput
    source: str
    version: str
    enabled: bool = True
    provider_id: str | None = None
    direct_only: bool = False
    path: str = "/"
    target: LinkTarget | None = None

    @property
    def panel_path(self) -> str:
        return f"/panels/{self.key[0]}/{self.key[1]}/"

    @property
    def proxy_prefix(self) -> str:
        return self.panel_path.rstrip("/")

    def public(self, gateway_host: str, status: str) -> dict:
        result = dict(id="/".join(self.key), title=self.data.title, tags=self.data.tags, kind=self.data.kind,
                      source=self.source, version=self.version, enabled=self.enabled, status=status,
                      actions=["edit", "delete"] if self.source == "manual"
                      else ["disable" if self.enabled else "enable"])
        if self.source == "manual":
            result["path"] = self.path
            if self.target:
                result["target_url"] = self.target.upstream_url
                result["panel_path"] = self.panel_path + quote(self.path.lstrip("/"), safe="/")
                result["panel_root"] = True
        if not self.direct_only and self.source != "manual":
            result["panel_path"] = self.panel_path
            if self.data.kind == "http" and httpx.URL(self.data.upstream_url).path == "/":
                result["panel_root"] = True
        if self.data.kind == "http" and (self.source != "manual" or self.direct_only):
            direct = httpx.URL(self.data.direct_url or self.data.upstream_url)
            if not self.data.direct_url and gateway_host:
                try:
                    address = ipaddress.ip_address(direct.host)
                    local = address.is_loopback or address.is_unspecified
                except ValueError:
                    local = direct.host == "localhost"
                if local:
                    direct = direct.copy_with(host=gateway_host)
            result["direct_url"] = str(direct)
        if self.data.kind == "video":
            result["media_path"] = f"/api/v1/media/{self.key[0]}/{self.key[1]}/whep"
        elif self.data.kind == "desktop":
            result["desktop_path"] = f"/api/v1/desktop/{self.key[0]}/{self.key[1]}/ws"
        return result


MANUAL_OWNER = "studio-manual"


class LinkRegistry:
    def __init__(self, config):
        self.media_available = None
        self.store = LinkStore()
        self.deployment_id = self.store.deployment_id
        self.fixed = {(link.owner_id, link.name): link for link in config.fixed_links}
        self.active_providers: set[str] | None = None
        self.discovery_ok = lambda: True

    def set_active_providers(self, provider_ids: set[str]) -> None:
        self.active_providers = provider_ids

    @property
    def can_manage(self) -> bool:
        return True

    def require_management(self, deployment: str | None = None) -> None:
        if deployment is not None and deployment != self.deployment_id:
            raise HTTPException(409, "Gateway deployment changed; refresh the directory")

    def _state(self):
        return self.store.read()

    def _entry(self, key, state):
        owner, name = key
        if owner == MANUAL_OWNER:
            record = state["manual"].get(name)
            if not record or record.get("deleted"):
                return None
            link = ManualLink.model_validate(record["link"])
            target = None
            if link.target_url:
                target = LinkTarget(
                    title=link.title,
                    upstream_url=link.target_url,
                    methods={"GET", "HEAD", "OPTIONS", "POST", "PUT", "PATCH", "DELETE"},
                    websocket=True,
                )
            # Direct entries never send a request from Gateway.
            base = target.upstream_url if target else "http://localhost/"
            data = LinkInput(title=link.title, upstream_url=base)
            if link.url:
                data.direct_url = link.url
            return Entry(key, data, "manual", str(record["revision"]),
                         direct_only=bool(link.url), path=link.path, target=target)
        link = self.fixed.get(key)
        if link is None:
            return None
        overlay = state["managed"].get(self._managed_id(link), {})
        fingerprint = hashlib.sha256(link.model_dump_json().encode()).hexdigest()[:16]
        version = f"{fingerprint}-{overlay.get('revision', 0)}"
        return Entry(key, link, link.source, version, enabled=overlay.get("enabled", True),
                     provider_id=link.provider_id)

    @staticmethod
    def _managed_id(link):
        return json.dumps([link.source, link.owner_id, link.provider_id, link.name], separators=(",", ":"))

    def status(self, entry):
        if not entry.enabled:
            return "disabled"
        if entry.provider_id:
            if self.active_providers is None:
                return "unconfirmed"
            if not self.discovery_ok():
                return "unconfirmed"
            if entry.provider_id not in self.active_providers:
                return "unavailable"
        if entry.data.kind == "video" and self.media_available and not self.media_available(entry.data):
            return "unavailable"
        return "available"

    def live(self, key: tuple[str, str]) -> Entry | None:
        entry = self._entry(key, self._state())
        if not entry or not entry.enabled or entry.direct_only:
            return None
        if entry.provider_id and entry.provider_id not in (self.active_providers or ()):
            return None
        return entry

    def directory(self, host: str, *, include_disabled: bool = False) -> list[dict]:
        state = self._state()
        keys = sorted((*self.fixed, *((MANUAL_OWNER, name) for name in state["manual"])))
        results = []
        for key in keys:
            entry = self._entry(key, state)
            if entry and (include_disabled or entry.enabled) and (
                    entry.source == "manual" or not entry.provider_id
                    or entry.provider_id in (self.active_providers or ())):
                results.append(entry.public(host, self.status(entry)))
        return results

    def create(self, request_id: UUID, link: ManualLink) -> Entry:
        name = str(request_id)
        key = (MANUAL_OWNER, name)
        payload = link.model_dump()
        with self.store.edit() as state:
            record = state["manual"].get(name)
            if record:
                if record.get("deleted") or record["created"] != payload:
                    raise HTTPException(409, "This Link request ID has already been used")
            else:
                state["manual"][name] = {"link": payload, "created": payload, "revision": 1}
            return self._entry(key, state)

    def _current(self, key, version, state):
        entry = self._entry(key, state)
        if not entry:
            raise HTTPException(404, "Link not found")
        if version != f'"{entry.version}"':
            raise HTTPException(412, "Link changed; refresh the directory")
        return entry

    def patch(self, key, version, patch: LinkPatch) -> Entry:
        with self.store.edit() as state:
            entry = self._current(key, version, state)
            if entry.source == "manual":
                if patch.link is None:
                    raise HTTPException(409, "Edit or delete a manual Link")
                record = state["manual"][key[1]]
                record["link"] = patch.link.model_dump()
                record["revision"] += 1
            else:
                if patch.enabled is None:
                    raise HTTPException(409, "Change this Link's definition at its source")
                overlay = state["managed"].setdefault(self._managed_id(entry.data), {"revision": 0})
                overlay.update(enabled=patch.enabled, revision=overlay["revision"] + 1)
            return self._entry(key, state)

    def delete(self, key, version) -> None:
        with self.store.edit() as state:
            entry = self._current(key, version, state)
            if entry.source != "manual":
                raise HTTPException(409, "Disable a managed Link")
            # Keep a tombstone so a retried create cannot resurrect a deletion.
            state["manual"][key[1]] = {"deleted": True}
