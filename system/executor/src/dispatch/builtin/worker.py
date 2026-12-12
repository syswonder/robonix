# SPDX-License-Identifier: MulanPSL-2.0
"""One private request pipe and namespace per Pilot session."""
import base64
import contextlib
import importlib.util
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
        for offset in range(0, len(text), 8192):
            send([self.stream, text[offset:offset + 8192]])
        return len(text)


def display(image):
    """Attach the last displayed PIL image to this step."""
    data = io.BytesIO()
    image.save(data, format="PNG")
    if data.tell() > 2 * 1024 * 1024:
        raise ValueError("Image exceeds 2 MiB. Resize before display.")
    result["image_base64"] = base64.b64encode(data.getvalue()).decode("ascii")


def new_namespace():
    values = {"__name__": "__main__", "display": display}
    if importlib.util.find_spec("code_tools"):
        import code_tools
        values.update(code_tools=code_tools, robot=code_tools.robot,
                      image_editor=code_tools.image_editor)
    return values


namespace = None
for line in requests:
    result = {}
    stdout, stderr = Capture("stdout"), Capture("stderr")
    with contextlib.redirect_stdout(stdout), contextlib.redirect_stderr(stderr):
        try:
            if namespace is None:
                namespace = new_namespace()
            step = json.loads(line)
            filename = step.get("path", "<run_python>")
            exec(compile(step["code"], filename, "exec"), namespace, namespace)
        except BaseException as exc:
            result["interrupted"] = isinstance(exc, KeyboardInterrupt)
            result["error"] = traceback.format_exc(limit=8)[-4096:]
    send(result)
