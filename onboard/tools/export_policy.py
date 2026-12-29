"""Turn a MicroSocCat model pack into policy files for the C++ program, one per role.

    python onboard/tools/export_policy.py PACK_FOLDER OUT_FOLDER        (pip install -e ".[policy]" first)

The pack (pack.json and its ONNX files) comes from `runtime/soccat.py pack` in MicroSocCat. Each .scpol file holds
everything the robot needs to run that policy, plus recorded inputs with the answers ONNX Runtime gave here, which
`soccat-policy check` replays on the robot.
"""
import argparse
import hashlib
import json
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

MAGIC, FORMAT, NAME_BYTES, CHECKS = b"SCPOLICY", 1, 32, 256
LAYERS = (68, 512, 256, 128, 16)
JOINTS = LAYERS[-1]
# docs/obs_contract.md in soccat_rl, and src/contract.hpp here
CONTRACT = [["base_ang_vel", 3], ["projected_gravity", 3], ["joint_pos", 16], ["joint_vel", 16], ["actions", 16],
            ["twist", 3], ["head_pose", 2], ["posture", 1], ["body_pose", 6], ["gait_clock", 2]]
SIT_INDEX = 59


class ExportError(Exception):
    pass


def network(data: bytes) -> tuple[np.ndarray, np.ndarray, list[tuple[np.ndarray, np.ndarray]]]:
    """Mean, scale and (weights, bias) per layer. Refuses any graph but scaling, then linear layers with ELU between."""
    import onnx
    from onnx import numpy_helper

    graph = onnx.load_from_string(data).graph
    const = {i.name: numpy_helper.to_array(i) for i in graph.initializer}
    want = ["Sub", "Div"] + ["Gemm", "Elu"] * (len(LAYERS) - 2) + ["Gemm"]
    if [n.op_type for n in graph.node] != want:
        raise ExportError(f"its layers are {[n.op_type for n in graph.node]}, expected {want}")
    found, value = [], graph.input[0].name
    for node in graph.node:
        attrs = {a.name: onnx.helper.get_attribute_value(a) for a in node.attribute}
        plain = {"Gemm": {"alpha": 1.0, "beta": 1.0, "transA": 0, "transB": 1}, "Elu": {"alpha": 1.0}}.get(node.op_type, {})
        if node.input[0] != value or {**plain, **attrs} != plain or (node.op_type == "Gemm" and attrs.get("transB") != 1):
            raise ExportError(f"unexpected {node.op_type} layer {node.name!r}")
        value = node.output[0]
        found.append([const[name] for name in node.input[1:]])
    if value != graph.output[0].name:
        raise ExportError("its output is not the last layer")
    (mean,), (scale,) = found[:2]
    layers = [(w, b) for w, b in found[2::2]]
    if mean.shape != (1, LAYERS[0]) or scale.shape != mean.shape:
        raise ExportError(f"its input scaling is {mean.shape} and {scale.shape}, expected {(1, LAYERS[0])}")
    mean, scale = mean.ravel(), scale.ravel()
    for (w, b), n_in, n_out in zip(layers, LAYERS, LAYERS[1:]):
        if w.shape != (n_out, n_in) or b.shape != (n_out,):
            raise ExportError(f"a layer is {w.shape}, expected {(n_out, n_in)}")
    return mean, scale, layers


def recorded(data: bytes, mean: np.ndarray, scale: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Inputs spread as widely as the ones the policy was trained on, and ONNX Runtime's answers."""
    import onnxruntime as ort

    x = (mean + 1.5 * scale * np.random.default_rng(0).normal(size=(CHECKS, LAYERS[0]))).astype("<f4")
    session = ort.InferenceSession(data, providers=["CPUExecutionProvider"])
    name = session.get_inputs()[0].name
    return x, np.concatenate([session.run(None, {name: row[None]})[0] for row in x])


def export(pack: Path, meta: dict, file: str) -> bytes:
    data, spec, robot = (pack / file).read_bytes(), meta["policies"][file], meta["robot"]
    sha = hashlib.sha256(data)
    if sha.hexdigest() != spec["sha256"]:
        raise ExportError("its checksum does not match pack.json")
    if [list(block) for block in spec["obs"]] != CONTRACT:
        raise ExportError(f"its inputs are {spec['obs']}, not the 68 of soccat_rl's docs/obs_contract.md")
    if spec.get("sit_index", SIT_INDEX) != SIT_INDEX:
        raise ExportError(f"its sit flag is input {spec['sit_index']}, not {SIT_INDEX}")
    joints = robot["joints"]
    if len(joints) != JOINTS:
        raise ExportError(f"the robot has {len(joints)} joints, not {JOINTS}")
    mean, scale, layers = network(data)
    mirror = spec.get("mirror") or {"obs": range(LAYERS[0]), "obs_sign": [1] * LAYERS[0],
                                    "joints": range(JOINTS), "joint_sign": [1] * JOINTS}

    def f32(v):
        return np.asarray(v, "<f4").tobytes()

    def u32(*v):
        return np.asarray(v, "<u4").tobytes()

    out = [sha.digest(), u32(robot["control_hz"]), f32(robot["xl330_p_gain"])]
    for j in joints:
        name = j["name"].encode()
        if len(name) >= NAME_BYTES:
            raise ExportError(f"joint name {j['name']!r} is too long")
        out.append(name.ljust(NAME_BYTES, b"\0"))
    out += [u32(*(j["servo"] for j in joints)), *(f32([j[k] for j in joints]) for k in ("default", "min", "max"))]
    out += [struct.pack("<d", spec["gait_period_s"]),
            u32("sit_index" in spec, bool(spec.get("gets_up_unasked")), bool(spec.get("mirror")))]
    out += [f32(spec["limits"][k]) for k in ("vx", "vy", "wz")]
    out += [u32(*mirror["obs"]), f32(mirror["obs_sign"]), u32(*mirror["joints"]), f32(mirror["joint_sign"])]
    out += [f32(mean), f32(scale)]
    for w, b in layers:
        out += [u32(*w.shape[::-1]), f32(w), f32(b)]
    x, y = recorded(data, mean, scale)
    out += [u32(len(x)), f32(x), f32(y)]
    body = b"".join(out)
    return MAGIC + struct.pack("<3I", FORMAT, len(body), zlib.crc32(body)) + body


def export_pack(pack: Path, out: Path) -> dict[str, Path]:
    meta = json.loads((pack / "pack.json").read_text())
    if meta.get("format") != 1:
        raise ExportError(f"pack format {meta.get('format')}, this tool reads 1")
    out.mkdir(parents=True, exist_ok=True)
    written = {}
    for role, file in meta["roles"].items():
        try:
            content = export(pack, meta, file)
        except ExportError as e:
            raise ExportError(f"{role} ({file}): {e}") from None
        written[role] = out / f"{role}.scpol"
        written[role].write_bytes(content)
    return written


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("pack", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    try:
        for path in export_pack(a.pack, a.out).values():
            print(f"{path}  {path.stat().st_size / 1e6:.2f} MB")
    except (ExportError, OSError) as e:
        sys.exit(f"export_policy: {e}")


if __name__ == "__main__":
    main()
