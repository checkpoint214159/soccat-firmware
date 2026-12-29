"""A model pack of the right shape with made-up networks. Needs onnx."""
import hashlib
import json
import math
from pathlib import Path

import export_policy as ex
import numpy as np
import onnx
from soccat_firmware.servos import JOINTS

ROLES = ("main", "stairs", "kick")


def fake_onnx(path: Path, seed: int, inputs=ex.LAYERS[0]):
    rng = np.random.default_rng(seed)
    h, sizes = onnx.helper, (inputs, *ex.LAYERS[1:])
    const = {"mean": rng.normal(0, 0.3, (1, inputs)), "scale": rng.uniform(0.2, 2, (1, inputs))}
    nodes, value = [h.make_node("Sub", ["obs", "mean"], ["sub"]), h.make_node("Div", ["sub", "scale"], ["v0"])], "v0"
    for i, (a, b) in enumerate(zip(sizes, sizes[1:])):
        const[f"w{i}"], const[f"b{i}"] = rng.normal(0, 1.2 / math.sqrt(a), (b, a)), rng.normal(0, 0.1, b)
        nodes.append(h.make_node("Gemm", [value, f"w{i}", f"b{i}"], [f"g{i}"], transB=1))
        value = f"g{i}"
        if i < len(sizes) - 2:
            nodes.append(h.make_node("Elu", [value], [f"e{i}"]))
            value = f"e{i}"
    F = onnx.TensorProto.FLOAT
    graph = h.make_graph(nodes, "fake", [h.make_tensor_value_info("obs", F, [1, inputs])],
                         [h.make_tensor_value_info(value, F, [1, ex.JOINTS])],
                         [onnx.numpy_helper.from_array(v.astype(np.float32), k) for k, v in const.items()])
    onnx.save(h.make_model(graph, opset_imports=[h.make_opsetid("", 18)], ir_version=10), path)


def fake_pack(folder: Path) -> Path:
    """Main can sit, get up and be mirrored; stairs and kick can do none of it."""
    folder.mkdir()
    rng, policies = np.random.default_rng(1), {}
    for seed, role in enumerate(ROLES):
        file = folder / f"{role}.onnx"
        fake_onnx(file, seed)
        policies[file.name] = {"sha256": hashlib.sha256(file.read_bytes()).hexdigest(), "obs": ex.CONTRACT, "gait_period_s": 0.62,
                               "limits": {"vx": [-0.15, 0.25], "vy": [-0.1, 0.1], "wz": [-0.85, 0.85]}}

    def mirror(n):
        order = np.arange(n).reshape(-1, 2)[:, ::-1].ravel()          # neighbours swap: its own inverse
        return order.tolist(), np.repeat(rng.choice([-1, 1], n // 2), 2).tolist()
    (obs, obs_sign), (joints, joint_sign) = mirror(ex.LAYERS[0]), mirror(ex.JOINTS)
    policies["main.onnx"] |= {"sit_index": 59, "gets_up_unasked": True,
                              "mirror": {"obs": obs, "obs_sign": obs_sign, "joints": joints, "joint_sign": joint_sign}}
    robot = {"version": "fake", "control_hz": 50, "xl330_p_gain": 400.0,
             "joints": [{"name": JOINTS[i + 1].name, "servo": 16 - i, "default": round(0.1 * math.sin(i), 3), "min": -1.5, "max": 1.5}
                        for i in range(ex.JOINTS)]}
    (folder / "pack.json").write_text(json.dumps(
        {"format": 1, "robot": robot, "name": "fake", "version": "1", "roles": {r: f"{r}.onnx" for r in ROLES}, "policies": policies}))
    return folder
