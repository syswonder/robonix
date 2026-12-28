#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Fetch only the pinned model files. Reuse verified files on offline builds."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from urllib.request import urlopen

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1] / "rbnx-build/native/vendor-model/go2w"
LOCK = dict(line.split("=", 1) for line in (HERE / "deps.lock").read_text().splitlines() if "=" in line)
REVISION = LOCK["GO2W_MODEL_REVISION"]
REPOSITORY = LOCK["GO2W_MODEL_REPOSITORY"]
URL = f"https://raw.githubusercontent.com/{REPOSITORY}/{REVISION}"
SHA256 = {
    "dae/base.dae": "e52bebbb5c7ff1f6aedee620c9b5b349f6e965360ecc63a9bb743eeff2d0be64",
    "dae/calf.stl": "2aee434b80da010deebb11c8538d593f7901a169cc34916350902746e591437e",
    "dae/calf_mirror.stl": "528b471bfc60b6e72dbb162b34eefebced994bea82aaf58eda91f090219cd911",
    "dae/foot.dae": "ffbd95fd641866ce9bd277aa249b92dafc9148d70131fa2c52709a35ce5b710b",
    "dae/hip.dae": "8735e10617afe252cef0844c1d139d15bc6d4c653660d742fea9fe05c2704d8f",
    "dae/left_wheel.dae": "94c877cf441ac8b24680e63a36be04cf9666ed9b91fe1fd724ff266363df1721",
    "dae/right_wheel.dae": "e415eeda878f19d75e795ed56656afa40588654bcea24445b02d965f6cfd7bc9",
    "dae/thigh.dae": "a622381ae308897ff143b8bbf02f075457c342b22984205040424a5a983246fa",
    "dae/thigh_mirror.dae": "c7bae0b0565c2aa4b7cc15a538d795e9153e0f10c821cc18429e92693172bdc6",
    "urdf/go2w_description.urdf": "f5940cbef9be28b76c075a94ed535c9c8c22c89a79b54ec8c854dc9f023c1ab8",
    "LICENSE.unitree": "84aac59fd3246e3ddc49d1387644e8fcf43b0def4f0b9fe687f372e90446df2d",
}


def fetch(name, digest):
    target = ROOT / name
    if target.is_file() and hashlib.sha256(target.read_bytes()).hexdigest() == digest:
        return
    remote = "LICENSE" if name == "LICENSE.unitree" else f"robots/go2w_description/{name}"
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
    provenance = {
        "repository": REPOSITORY, "revision": REVISION, "license": "BSD-3-Clause",
        "robot_variant": "go2w", "model_geometry_physically_measured": False,
        "files": [{"path": name, "sha256": digest, "bytes": (ROOT / name).stat().st_size}
                  for name, digest in SHA256.items()],
    }
    (ROOT / "source.json").write_text(json.dumps(provenance, indent=2) + "\n")
    print(f"Verified {len(SHA256)} files from {REPOSITORY} at {REVISION}")
