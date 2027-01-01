# SPDX-License-Identifier: MulanPSL-2.0
"""MCP service and standard Robonix lifecycle entry point."""
import logging
import time

from robonix_api import Err, Ok, Service, scribe_logger
from verifier_mcp import Verify_Request, Verify_Response

from . import camera, core, vlm
from .directory import CameraDirectory

log = logging.getLogger("vlm_verifier")
ATLAS = CameraDirectory()

service = Service(id="vlm_verifier", namespace="robonix/service/verifier")
CAMERAS = camera.CameraPool(lambda: ATLAS, service.id)
_config = None
_local_model = None
_before_images = {}
MAX_PENDING_CALLS = 64
MAX_PENDING_BYTES = 64 * 1024 * 1024
BEFORE_TTL = 3600


def _reset():
    global _config, _local_model
    _config = None
    _before_images.clear()
    if _local_model is not None:
        _local_model.close()
        _local_model = None


@service.on_init
def init(cfg: dict):
    """Load the local backend only when explicitly selected."""
    global _config, _local_model
    _reset()
    try:
        config = vlm.VlmConfig.parse(cfg.get("vlm"))
        if config.backend == "local":
            from .singvl.inference import SingVL

            _local_model = SingVL(config.model_path, config.optimization)
            log.info("Local SingVL optimization=%s", _local_model.optimization)
    except (ValueError, TypeError, RuntimeError, ImportError, OSError) as exc:
        return Err(str(exc))
    _config = config
    return Ok()


@service.mcp("robonix/service/verifier/verify")
async def verify(req: Verify_Request) -> Verify_Response:
    """Capture before execution or verify the completed action with both images."""
    config, local_model = _config, _local_model
    if config is None:
        raise RuntimeError("VLM Verifier is not initialized")
    request = core.parse_envelope(req.args_json)
    phase = request.get("phase")
    if config.backend == "local":
        from .singvl.inference import MAX_CAMERAS

        if len(core.camera_provider_ids(request["verifier_args"])) > MAX_CAMERAS:
            raise ValueError("SingVL supports at most two cameras with before/after frames")
    if phase not in ("before", "after"):
        raise ValueError("phase must be before or after")

    async def observe(provider_id):
        jpeg = await CAMERAS.capture(provider_id)
        try:
            path = camera.save_verification_frame(f"{req.call_id}:{phase}:{provider_id}", jpeg)
        except OSError as exc:
            log.warning("call_id=%r could not save verification frame (%s)",
                        req.call_id, type(exc).__name__)
        else:
            log.info("call_id=%r verification frame saved: %s", req.call_id, path)
        return jpeg

    async def evaluate(envelope, images):
        now = time.monotonic()
        for call_id, (created, _, _) in list(_before_images.items()):
            if now - created >= BEFORE_TTL:
                del _before_images[call_id]
        context = {k: v for k, v in envelope.items() if k not in ("phase", "target_output")}
        if phase == "before":
            if req.call_id in _before_images:
                raise ValueError("duplicate before image call_id")
            size = sum(len(frame) for frame in images.values())
            if size > MAX_PENDING_BYTES:
                raise ValueError("before images exceed cache byte limit")
            pending_size = sum(len(frame) for _, _, frames in _before_images.values() for frame in frames.values())
            while _before_images and (len(_before_images) >= MAX_PENDING_CALLS or pending_size + size > MAX_PENDING_BYTES):
                _, _, oldest = _before_images.pop(next(iter(_before_images)))
                pending_size -= sum(len(frame) for frame in oldest.values())
            _before_images[req.call_id] = (now, context, images)
            return {"passed": True, "detail": "Before image captured; result not yet verified."}
        _, before_context, before = _before_images.pop(req.call_id)
        if context != before_context:
            raise ValueError("before image context mismatch")
        return await vlm.judge(config, envelope, before, images, local_model=local_model)

    result = await core.verify(req.call_id, req.args_json, observe, evaluate)
    return Verify_Response(**result)


@service.on_shutdown
def shutdown():
    """Release the shared camera subscriptions and their Atlas channels."""
    _reset()
    CAMERAS.close()
    return Ok()


def main():
    from robonix_api.ros import RosBackend

    scribe_logger.install_stdlib_bridge("vlm_verifier")
    try:
        service.run()
    finally:
        RosBackend.get().shutdown()


if __name__ == "__main__":
    main()
