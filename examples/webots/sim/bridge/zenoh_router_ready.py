#!/usr/bin/env python3
# Exit 0 when something accepts a TCP connection on 127.0.0.1:<port>
# (default 7447, the rmw_zenohd listen port) within 0.2s. entrypoint.sh
# calls this in its router readiness loop instead of nc/curl, which the
# sim image may not carry; python3 is always present in a ROS image.
import socket
import sys


def main() -> int:
    try:
        port = int(sys.argv[1]) if len(sys.argv) > 1 else 7447
        with socket.create_connection(("127.0.0.1", port), timeout=0.2):
            return 0
    except ValueError:
        sys.exit(f"zenoh_router_ready: bad port {sys.argv[1]!r}")
    except OSError:
        return 1


if __name__ == "__main__":
    sys.exit(main())
