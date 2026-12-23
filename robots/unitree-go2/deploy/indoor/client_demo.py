"""Drive the real Robonix Client WebSocket endpoints only in demo.sh's network."""

import asyncio
import json
import os
import sys
import time
import wave
from pathlib import Path

from room import require_isolation
from websockets.asyncio.client import connect

SETTINGS = {
    "robotHost": "127.0.0.1", "atlasPort": 50051, "sessionId": "go2-indoor-demo",
    "micNodeId": "audio_client_bridge", "speakerNodeId": "audio_client_bridge",
    "asrNodeId": "speech", "language": "zh-CN",
}


async def submit(text, path="task", cancel=False, quiet=False):
    if not quiet:
        print("Client ·", text or path, flush=True)
    async with connect("ws://127.0.0.1:7860/ws/" + path, proxy=None) as ws:
        await ws.send(json.dumps({"text": text, "settings": SETTINGS}))
        result = None
        async for raw in ws:
            item = json.loads(raw)
            print(json.dumps(item, ensure_ascii=False), file=events, flush=True)
            if item["type"] in ("error", "bridge_busy"):
                raise RuntimeError(item)
            if item["type"] == "done":
                break
            event = item.get("event", {})
            if event.get("kind") == "error":
                raise RuntimeError(event)
            if event.get("kind") == "asr_final":
                print("ASR ·", event["text"], flush=True)
            pilot = event.get("pilot") or event
            if pilot.get("finalText"):
                result = pilot["finalText"]
                if not quiet:
                    print(result, flush=True)
            message = (pilot.get("status") or {}).get("message", "")
            if cancel and message.startswith("正在前往"):
                cancel = False
                await asyncio.sleep(1)
                await submit("", "abort")
        if not result:
            raise RuntimeError(f"Missing final message for {text!r}. See client-events.jsonl.")
        return result


async def submit_wav(path, **kwargs):
    """Provide PCM at the Client microphone boundary, without accessing a device."""
    with wave.open(str(path), "rb") as wav:
        if (wav.getframerate(), wav.getnchannels(), wav.getsampwidth()) != (16000, 1, 2):
            raise ValueError(f"Expected 16 kHz mono PCM16 in {path}")

        # The pinned Client's own audio server consumes a committed stream
        # exactly once. The regular bridge, VAD, ASR and Pilot stay in use.
        async with connect("ws://127.0.0.1:60000/inject_mic", proxy=None) as mic:
            while data := wav.readframes(16000):
                await mic.send(data)
            await mic.send(json.dumps({"clear": True, "commit": True}))
            reply = json.loads(await mic.recv())
            if not reply.get("ok") or not reply.get("frames"):
                raise ValueError(f"No samples received from {path}")
        return await submit("", "voice", **kwargs)


async def main():
    end = time.monotonic() + 65
    while True:
        try:
            result = await submit("有哪些地点", quiet=True)
            if "转角" in result:
                print(result, flush=True)
                break
        except (OSError, RuntimeError):
            if time.monotonic() >= end:
                raise
        if time.monotonic() >= end:
            raise TimeoutError("Client or indoor Pilot not ready")
        await asyncio.sleep(1)

    if "--ready" in sys.argv:
        return

    folder = os.environ.get("GO2_DEMO_VOICE_DIR")
    if folder and not any((Path(folder) / f"{n}.wav").is_file() for n in ("single", "stations", "through")):
        raise ValueError("Use single.wav, stations.wav or through.wav in GO2_DEMO_VOICE_DIR")

    async def check(text, match, *, sample=None, **kwargs):
        if folder and sample and (path := Path(folder) / (sample + ".wav")).is_file():
            print(f"Voice test · {sample}.wav")
            result = await submit_wav(path, **kwargs)
        else:
            result = await submit(text, **kwargs)
        if match not in result:
            raise RuntimeError(f"{text} → {result}")

    await check("去入口然后去未知地点", "没认出")
    await check("预览经过入口和转角，最后到房间", "仅预览")
    await check("依次去入口、转角和房间", "已取消导航", cancel=True)
    await check("去目标点一", "已到达终点目标点一", sample="single")
    await check("依次去大厅、电梯和房间", "已依次到达大厅、电梯、房间", sample="stations")
    await check("经过电梯和入口，最后回到起点", "已到达终点起点", sample="through")


if __name__ == "__main__":
    require_isolation()
    with Path("client-events.jsonl").open("x") as events:
        asyncio.run(main())
