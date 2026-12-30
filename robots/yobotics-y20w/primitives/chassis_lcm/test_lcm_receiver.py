#!/usr/bin/env python3

from chassis_lcm.lcm_types.navigationtmp import navigationtmp


LCM_URL = "udpm://239.255.76.67:7667?ttl=1"
CHANNEL = "NAV_CONTROL"


def callback(channel, data):
    msg = navigationtmp.decode(data)

    print(
        f"channel={channel} "
        f"velocity={msg.velocity} "
        f"yaw_velocity={msg.yaw_velocity} "
        f"yaw_cmd={msg.yaw_cmd} "
        f"state={msg.state}",
        flush=True,
    )


def main():
    import lcm

    lc = lcm.LCM(LCM_URL)
    lc.subscribe(CHANNEL, callback)
    print(f"Listening on {CHANNEL}, url={LCM_URL}", flush=True)
    while True:
        lc.handle()


if __name__ == "__main__":
    main()
