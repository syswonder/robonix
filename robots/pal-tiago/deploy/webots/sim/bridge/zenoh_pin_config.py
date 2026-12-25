#!/usr/bin/env python3
# Pin the /tmp copies of the rmw_zenoh_cpp config templates for split
# deployment. The session path is part of a contract: compose.yaml sets
# ZENOH_SESSION_CONFIG_URI to it at container level so `docker exec`'d
# drivers pick it up too.
#
# Replaces locate fields by FIRST occurrence in the pristine ROS template
# (scouting.multicast owns the first `enabled: false` and the only
# `interface: "auto"`); entrypoint.sh re-copies the template before each
# call, which keeps that invariant. Every replace asserts it matched, so a
# template layout change fails loudly instead of half-pinning silently.
# The session rewrite pins mode/listen/scouting; the router rewrite pins
# scouting only (its listen stays at the image default, all-interfaces).
#
# Usage:
#   zenoh_pin_config.py session <listen-endpoint> <mode> <scout-iface>
#   zenoh_pin_config.py router <scout-iface>
import re
import sys

# Same fixed paths entrypoint.sh exports via the ZENOH_*_CONFIG_URI vars.
SESSION_CONFIG = "/tmp/robonix_session_config.json5"
ROUTER_CONFIG = "/tmp/robonix_router_config.json5"


def read_config(path: str) -> str:
    try:
        with open(path) as f:
            return f.read()
    except OSError as e:
        sys.exit(f"zenoh_pin_config: cannot read {path}: {e}")


def write_config(path: str, src: str) -> None:
    try:
        with open(path, "w") as f:
            f.write(src)
    except OSError as e:
        sys.exit(f"zenoh_pin_config: cannot write {path}: {e}")


def replace_once(src: str, pattern: str, repl: str, label: str) -> str:
    # lambda repl: re.sub would otherwise treat '\' in user data as escapes.
    out, count = re.subn(pattern, lambda _: repl, src, count=1)
    if count != 1:
        sys.exit(f"zenoh_pin_config: template drift: {label} not found")
    return out


def pin_session(listen: str, mode: str, iface: str) -> None:
    src = read_config(SESSION_CONFIG)
    src = replace_once(src, r'(?m)^  mode: "[^"]*",', f'  mode: "{mode}",', "session mode")
    src = replace_once(src, r'endpoints: \[\s*"tcp/localhost:0"\s*\]',
                       f'endpoints: ["{listen}"]', "listen endpoints")
    src = replace_once(src, r'interface: "auto"', f'interface: "{iface}"', "scouting interface")
    src = replace_once(src, r'enabled: false,', 'enabled: true,', "scouting enabled")
    write_config(SESSION_CONFIG, src)
    print(f"session config: mode={mode} listen={listen} scouting_iface={iface}")


def pin_router(iface: str) -> None:
    src = read_config(ROUTER_CONFIG)
    src = replace_once(src, r'interface: "auto"', f'interface: "{iface}"', "scouting interface")
    src = replace_once(src, r'enabled: false,', 'enabled: true,', "scouting enabled")
    write_config(ROUTER_CONFIG, src)
    print(f"router config: scouting_iface={iface} enabled=true (listen kept default)")


def main() -> int:
    argv = sys.argv[1:]
    if len(argv) == 4 and argv[0] == "session":
        pin_session(argv[1], argv[2], argv[3])
    elif len(argv) == 2 and argv[0] == "router":
        pin_router(argv[1])
    else:
        print("usage: zenoh_pin_config.py session <listen-endpoint> <mode> <scout-iface>\n"
              "       zenoh_pin_config.py router <scout-iface>", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
