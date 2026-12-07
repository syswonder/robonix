#!/usr/bin/env python3
# Print the name of the network interface owning the IPv4 address of a zenoh
# listen endpoint (e.g. "tcp/192.168.1.5:7447"). entrypoint.sh uses it to pin
# multicast scouting: that config field takes an interface NAME, not an
# address, and the IP -> name mapping lives only in the kernel, so we walk
# every interface via SIOCGIFADDR (0x8915) and compare. Pure stdlib because
# the sim image may lack iproute2. Exit 1 = no interface owns the address,
# exit 2 = unparseable endpoint; the caller falls back to the image-default
# zenoh config on any nonzero exit.
import fcntl
import socket
import struct
import sys


def main() -> int:
    if len(sys.argv) != 2:
        print(f"usage: {sys.argv[0]} <listen endpoint, e.g. tcp/192.168.1.5:7447>", file=sys.stderr)
        return 2
    try:
        ip = sys.argv[1].split("tcp/")[1].rsplit(":", 1)[0]
        socket.inet_aton(ip)
    except (IndexError, OSError):
        print(f"cannot parse an IPv4 address from endpoint {sys.argv[1]!r}", file=sys.stderr)
        return 2
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    for _, name in socket.if_nameindex():
        try:
            raw = fcntl.ioctl(probe.fileno(), 0x8915, struct.pack("256s", name[:15].encode()))
            if socket.inet_ntoa(raw[20:24]) == ip:
                print(name)
                return 0
        except OSError:
            pass
    print(f"no interface owns {ip}", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
