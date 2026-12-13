import os
import re
from ipaddress import ip_address
from pathlib import Path
from typing import Annotated

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, PrivateAttr, model_validator

from .link_registry import MANUAL_OWNER, FixedLink

Positive = Annotated[FiniteFloat, Field(gt=0)]


def read_gateway_authorization() -> bytes | None:
    path = os.environ.get("ROBONIX_GATEWAY_TOKEN_FILE")
    if path is None:
        return None
    try:
        token = Path(path).read_bytes().rstrip(b"\r\n")
    except OSError as exc:
        raise ValueError("Cannot read ROBONIX_GATEWAY_TOKEN_FILE") from exc
    if not re.fullmatch(rb"[0-9a-fA-F]{64}", token):
        raise ValueError("ROBONIX_GATEWAY_TOKEN_FILE must contain a 64-character hex token")
    return b"Bearer " + token


class Limits(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid")

    linear_x_max_mps: Positive
    linear_y_max_mps: Annotated[FiniteFloat, Field(ge=0)]
    angular_z_max_rad_s: Positive


class MoveLimits(BaseModel):
    model_config = ConfigDict(strict=True, extra="forbid")

    forward_m: Positive
    rotate_deg: Positive


class FieldDisplayHint(BaseModel):
    model_config = ConfigDict(extra="forbid")

    label: str = ""
    unit: str = ""
    chart: str = ""


class GatewayConfig(BaseModel):
    model_config = ConfigDict(extra="forbid")

    host: str = "127.0.0.1"
    port: int = Field(default=7870, ge=1, le=65535)
    fixed_links: list[FixedLink] = Field(default_factory=list)
    field_display: dict[str, dict[str, FieldDisplayHint]] = Field(default_factory=dict)
    read_only_contracts: set[str] = Field(default_factory=set)
    media_enabled: bool = False
    mediamtx_binary: str = "mediamtx"
    ffmpeg_binary: str = "ffmpeg"
    media_signaling_base: str = "http://127.0.0.1:8889"
    media_rtsp_port: int = Field(default=8554, ge=1, le=65535)
    media_signaling_port: int = Field(default=8889, ge=1, le=65535)
    media_api_port: int = Field(default=9997, ge=1, le=65535)
    media_bind_host: str = "127.0.0.1"
    media_rtp_port: int = Field(default=8000, ge=1, le=65535)
    media_rtcp_port: int = Field(default=8001, ge=1, le=65535)
    media_rtmp_port: int = Field(default=1935, ge=1, le=65535)
    media_hls_port: int = Field(default=8888, ge=1, le=65535)
    media_srt_port: int = Field(default=8890, ge=1, le=65535)
    media_advertise_hosts: list[str] = Field(default_factory=list)
    media_udp_port_min: int = Field(default=8200, ge=1024, le=65534)
    discovery_interval_s: Positive = 1
    discovery_timeout_s: Positive = 1
    query_timeout_s: Positive = 5
    action_timeout_s: Positive = 30
    max_active_executions: int = Field(default=16, ge=1, le=128)
    source_idle_ttl_s: Positive = 15
    # Stream tuning: camera_fps / camera_quality are the defaults used when a
    # client does not ask; the *_max values bound per-stream ?fps=/?quality=.
    camera_fps: Positive = 10
    camera_fps_max: Positive = 30
    camera_quality: int = Field(default=80, ge=1, le=100)
    camera_quality_max: int = Field(default=95, ge=1, le=100)
    max_streams: int = Field(default=16, ge=1)
    command_timeout_s: float = Field(default=0.5, ge=0.2, le=2.0)
    controllers: dict[str, Limits] = Field(default_factory=dict)
    move_limits: dict[str, MoveLimits] = Field(default_factory=dict)
    _authorization: bytes | None = PrivateAttr(default_factory=read_gateway_authorization)

    @property
    def authorization(self) -> bytes | None:
        return self._authorization

    @model_validator(mode="after")
    def require_token_for_external_listener(self):
        try:
            loopback = ip_address(self.host).is_loopback
        except ValueError:
            loopback = False
        if not loopback and self.authorization is None:
            raise ValueError("A non-loopback Gateway listener requires ROBONIX_GATEWAY_TOKEN_FILE")
        return self

    @model_validator(mode="after")
    def unique_links(self):
        if any(link.owner_id == MANUAL_OWNER for link in self.fixed_links):
            raise ValueError(f"{MANUAL_OWNER} is reserved for Studio")
        keys = [(link.owner_id, link.name) for link in self.fixed_links]
        if len(keys) != len(set(keys)):
            duplicates = sorted(key for key in set(keys) if keys.count(key) > 1)
            raise ValueError(f"Duplicate fixed Link declaration(s): {duplicates}")
        return self
