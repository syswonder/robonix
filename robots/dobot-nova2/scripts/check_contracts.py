"""Check Nova2's local IDLs and generated interfaces against a Robonix checkout."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile
import tomllib

from google.protobuf.descriptor_pb2 import FileDescriptorSet


ROOT = Path(__file__).resolve().parents[1] / "primitives"
DEVICES = {"arm": "nova2_arm", "camera": "orbbec_camera", "gripper": "tg9801_gripper"}
ARM = ["info", "state", "get_state", "end_pose_stamped", "solve_ik", "enable", "stop"]
ARM += [name + suffix for name in ("move_joints", "move_pose", "execute_trajectory")
        for suffix in ("", "/status", "/cancel")]
CONTRACTS = {"arm": ARM, "camera": ["capture", "snapshot"], "gripper": ["get_state"]}


def index(directory):
    contracts = {}
    for file in directory.rglob("*.toml"):
        data = tomllib.loads(file.read_text())
        if "contract" not in data:
            continue
        name = data["contract"]["id"]
        if name in contracts:
            raise SystemExit(f"Duplicate contract: {name} under {directory}")
        contracts[name] = data
    return contracts


def descriptors(directory, tmp):
    out = tmp / "schema.pb"
    subprocess.run([sys.executable, "-m", "grpc_tools.protoc", "-I", str(directory),
                    "--include_imports", f"--descriptor_set_out={out}",
                    "robonix_contracts.proto"], check=True)
    definitions = {}
    for file in FileDescriptorSet.FromString(out.read_bytes()).file:
        for obj in [*file.service, *file.message_type, *file.enum_type]:
            definitions[f".{file.package}.{obj.name}"] = obj
    return definitions


def check_wire(standard, local, name, checked):
    if name in checked:
        return
    if name not in standard or standard[name] != local.get(name):
        raise SystemExit(f"Wire descriptor mismatch: {name}")
    checked.add(name)
    obj = standard[name]
    for method in getattr(obj, "method", ()):
        check_wire(standard, local, method.input_type, checked)
        check_wire(standard, local, method.output_type, checked)
    for field in getattr(obj, "field", ()):
        if field.type_name:
            check_wire(standard, local, field.type_name, checked)


def verify_hand(cap, tmp, upstream, standard):
    # The gripper-only deployment mirrors this contract without advertising a hand.
    mirror = ROOT.parent / "contracts/hand"
    contract = "robonix/primitive/hand/get_state"
    if index(mirror).get(contract) != upstream[contract]:
        raise SystemExit(f"Contract mismatch: {contract}")
    for local in (mirror / "lib").rglob("*.*"):
        if local.read_bytes() != (cap / local.relative_to(mirror)).read_bytes():
            raise SystemExit(f"Hand IDL mismatch: {local}")
    out = tmp / "hand"
    subprocess.run([cap.parent / "target/debug/robonix-codegen", "-I", mirror / "lib",
                    "--contracts", mirror, "--lang", "proto", "-o", out], check=True)
    checked = set()
    check_wire(standard, descriptors(out, tmp), ".robonix.contracts.RobonixPrimitiveHandGetState", checked)
    print(f"hand: 1 contract, {len(checked)} wire definitions OK")


def verify(repo, tmp):
    cap = repo / "capabilities"
    upstream = index(cap / "primitive")
    proto = tmp / "proto"
    subprocess.run([repo / "target/debug/robonix-codegen", "-I", cap / "lib",
                    "--contracts", cap, "--lang", "proto", "-o", proto], check=True)
    standard = descriptors(proto, tmp)
    verify_hand(cap, tmp, upstream, standard)
    for device, actions in CONTRACTS.items():
        package = ROOT / DEVICES[device]
        local = index(package / "capabilities")
        wire = descriptors(package / "rbnx-build/proto-staging", tmp)
        checked = set()
        for action in actions:
            name = f"robonix/primitive/{device}/{action}"
            if name not in upstream or upstream[name] != local.get(name):
                raise SystemExit(f"Contract mismatch: {name}")
            idl = upstream[name]["contract"]["idl"]
            # Standard geometry messages come from the SDK, not the local mirror.
            if idl.startswith(device + "/"):
                if (cap / "lib" / idl).read_bytes() != (package / "capabilities/lib" / idl).read_bytes():
                    raise SystemExit(f"IDL mismatch: {idl}")
            service = "".join(part.capitalize() for part in name.replace("/", "_").split("_"))
            check_wire(standard, wire, ".robonix.contracts." + service, checked)
        if device == "arm":
            state = Path("lib/arm/msg/ArmState.msg")
            if (cap / state).read_bytes() != (package / "capabilities" / state).read_bytes():
                raise SystemExit(f"IDL mismatch: {state}")
        print(f"{device}: {len(actions)} contracts, {len(checked)} wire definitions OK")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("robonix", type=Path, help="Robonix repository with a debug codegen build")
    with tempfile.TemporaryDirectory() as scratch:
        verify(parser.parse_args().robonix.resolve(), Path(scratch))
