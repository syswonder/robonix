# SPDX-License-Identifier: MulanPSL-2.0
"""Feed reference samples from the integration test into the daemon's reader pipe."""

import select
import socket
import sys

with socket.create_connection(("127.0.0.1", int(sys.argv[1])), timeout=5) as source:
    source.settimeout(None)
    print('{"ready":true}', flush=True)
    while True:
        ready, _, _ = select.select([source, sys.stdin], [], [])
        if sys.stdin in ready:
            break
        frame = source.recv(4096)
        if not frame:
            break
        sys.stdout.buffer.write(frame)
        sys.stdout.buffer.flush()
