# SPDX-License-Identifier: MulanPSL-2.0
"""One private request pipe and namespace per Pilot session."""
import base64
import contextlib
import io
import json
import os
import signal
import traceback

# Native libraries and subprocesses must not share the protocol descriptors.
requests = os.fdopen(os.dup(0), "rb")
responses = os.fdopen(os.dup(1), "wb")
with open(os.devnull, "r+b") as devnull:
    os.dup2(devnull.fileno(), 0)
    os.dup2(devnull.fileno(), 1)
signal.signal(signal.SIGINT, signal.default_int_handler)


def send(message):
    responses.write(json.dumps(message).encode() + b"\n")
    responses.flush()


class Capture(io.TextIOBase):
    def __init__(self, stream):
        self.stream = stream

    def write(self, text):
        send([self.stream, text])
        return len(text)


def display(image):
    """Attach the last displayed PIL image to this step."""
    data = io.BytesIO()
    image.save(data, format="PNG")
    # Base64 adds a third, and gRPC accepts 4 MiB per message by default.
    if data.tell() > 2 * 1024 * 1024:
        raise ValueError("Image exceeds 2 MiB. Resize before display.")
    result["image_base64"] = base64.b64encode(data.getvalue()).decode("ascii")


namespace = {"__name__": "__main__", "display": display}
for line in requests:
    result = {}
    stdout, stderr = Capture("stdout"), Capture("stderr")
    with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
        try:
            step = json.loads(line)
            exec(compile(step["code"], step["filename"], "exec"), namespace)
        except BaseException as exc:
            result["interrupted"] = isinstance(exc, KeyboardInterrupt)
            traceback.print_exc(file=stderr)
            result["error"] = "".join(traceback.format_exception_only(type(exc), exc)).strip()
    send(result)
