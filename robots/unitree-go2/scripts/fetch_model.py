#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Fetch only the pinned model files. Reuse verified files on offline builds."""
import hashlib
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1] / "urdf"
REVISION = "d96d8f63ae17a7108d4f7229c00ef875ba7129c9"
REPOSITORY = "unitreerobotics/unitree_ros"
URL = f"https://raw.githubusercontent.com/{REPOSITORY}/{REVISION}"
SHA256 = {
    "dae/base.dae": "e52bebbb5c7ff1f6aedee620c9b5b349f6e965360ecc63a9bb743eeff2d0be64",
    "dae/calf.dae": "29872fa1a435b92bc2b395fdfa7f0aee26101db3c494681896bd4ef24ee7883c",
    "dae/calf_mirror.dae": "79c66be7ed06760bd5001c067a1fb0ac517f639d8b1a5f89be471903b3f359e1",
    "dae/foot.dae": "ffbd95fd641866ce9bd277aa249b92dafc9148d70131fa2c52709a35ce5b710b",
    "dae/hip.dae": "8735e10617afe252cef0844c1d139d15bc6d4c653660d742fea9fe05c2704d8f",
    "dae/thigh.dae": "a622381ae308897ff143b8bbf02f075457c342b22984205040424a5a983246fa",
    "dae/thigh_mirror.dae": "c7bae0b0565c2aa4b7cc15a538d795e9153e0f10c821cc18429e92693172bdc6",
}


def fetch(name, digest):
    target = ROOT / name
    if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == digest:
        return
    remote = f"robots/go2_description/{name}"
    target.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=target.parent) as tmp:
        with urlopen(f"{URL}/{remote}", timeout=60) as response:
            payload = response.read()
        if hashlib.sha256(payload).hexdigest() != digest:
            raise ValueError(f"Unexpected model file at {remote}")
        staged = Path(tmp) / target.name
        staged.write_bytes(payload)
        staged.replace(target)


if __name__ == "__main__":
    for name, digest in SHA256.items():
        fetch(name, digest)
    print(f"Verified {len(SHA256)} files from {REPOSITORY} at {REVISION}")
