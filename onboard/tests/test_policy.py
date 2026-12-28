"""pip install -e ".[policy,test]" && pytest onboard/tests        (needs cmake and a C++20 compiler)

By default the C++ is tested on made-up networks of the right shape, since the trained ones are not in this
repository. MICROSOCCAT=/path/to/MicroSocCat also compares it with the trained v1.5 models and that repository's
own Python runtime; run that from soccat_rl's environment, which building a model pack needs, and set SOCCAT_RL
if the soccat_rl submodule is not checked out. SOCCAT_POLICY=/path/to/soccat-policy tests that program instead of
building one, and SOCCAT_POLICY_RUNNER=qemu-aarch64-static runs it through an emulator.
"""
import hashlib
import json
import math
import os
import shlex
import shutil
import struct
import subprocess
import sys
import zlib
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
onnx = pytest.importorskip("onnx")
ort = pytest.importorskip("onnxruntime")

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "tools"), str(HERE.parents[1])]
import export_policy as ex  # noqa: E402
from soccat_firmware.servos import JOINTS  # noqa: E402

TOL = 1e-4  # rad
STEPS = 500
MODELS = ("main", "stairs", "kick", "copy", "walk-quiet", "sit-crouch", "get-up")
MICROSOCCAT = os.environ.get("MICROSOCCAT")


@pytest.fixture(scope="session")
def program(tmp_path_factory):
    path = os.environ.get("SOCCAT_POLICY")
    if not path:
        if not shutil.which("cmake"):
            pytest.skip("cmake is not installed")
        build = tmp_path_factory.mktemp("build")
        subprocess.run(["cmake", "-S", HERE.parent, "-B", build], check=True, capture_output=True)
        subprocess.run(["cmake", "--build", build, "-j"], check=True, capture_output=True)
        path = build / "soccat-policy"
    return [*shlex.split(os.environ.get("SOCCAT_POLICY_RUNNER", "")), str(path)]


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
    """Main can sit and be mirrored; stairs can do neither."""
    folder.mkdir()
    rng, policies = np.random.default_rng(1), {}
    for seed, role in enumerate(("main", "stairs")):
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
    robot = {"control_hz": 50, "xl330_p_gain": 400.0,
             "joints": [{"name": f"joint_{i}", "servo": 16 - i, "default": round(0.1 * math.sin(i), 3), "min": -1.5, "max": 1.5}
                        for i in range(ex.JOINTS)]}
    (folder / "pack.json").write_text(json.dumps(
        {"format": 1, "robot": robot, "roles": {"main": "main.onnx", "stairs": "stairs.onnx"}, "policies": policies}))
    return folder


@pytest.fixture(scope="session")
def pack(tmp_path_factory):
    return fake_pack(tmp_path_factory.mktemp("pack") / "pack")


@pytest.fixture(scope="session")
def exported(pack, tmp_path_factory):
    return ex.export_pack(pack, tmp_path_factory.mktemp("out"))


def steps(seed=0, n=STEPS) -> np.ndarray:
    """gyro 3, gravity 3, joint positions 16, joint speeds 16, twist 3, sit, mirrored, reset."""
    rng = np.random.default_rng(seed)
    r = np.zeros((n, 44), np.float32)
    r[:, 0:3] = rng.normal(0, 1, (n, 3))
    g = rng.normal(0, 0.3, (n, 3)) + [0, 0, -1]
    r[:, 3:6] = g / np.linalg.norm(g, axis=1, keepdims=True)
    r[:, 6:22], r[:, 22:38] = rng.normal(0, 0.4, (n, 16)), rng.normal(0, 3, (n, 16))
    hold = np.arange(n) // 25                                          # commands last half a second
    r[:, 38:41] = (rng.uniform(-1, 1, (n, 3)) * [0.2, 0.1, 0.85])[hold]
    r[:, 41], r[:, 42] = hold % 5 == 4, hold % 3 == 2
    r[n // 2, 43] = 1
    return r


def replay(program, file, records) -> np.ndarray:
    out = subprocess.run([*program, "replay", str(file)], input=records.tobytes(), capture_output=True, check=True).stdout
    return np.frombuffer(out, np.float32).reshape(-1, ex.JOINTS)


def expected(pack: Path, role: str, records) -> np.ndarray:
    """The same steps through ONNX Runtime, following soccat_rl's docs/obs_contract.md."""
    meta = json.loads((pack / "pack.json").read_text())
    file = meta["roles"][role]
    spec, session = meta["policies"][file], ort.InferenceSession(str(pack / file), providers=["CPUExecutionProvider"])
    default = np.array([j["default"] for j in meta["robot"]["joints"]], np.float32)
    last, phase, out = np.zeros(16, np.float32), 0.0, []
    for r in records:
        if r[43]:
            last, phase = np.zeros(16, np.float32), 0.0
        clock = [math.sin(2 * math.pi * phase), math.cos(2 * math.pi * phase)]
        x = np.concatenate([r[0:6], r[6:22] - default, r[22:38], last, r[38:41], [0, 0], [r[41] if "sit_index" in spec else 0],
                            np.zeros(6), clock]).astype(np.float32)
        m = spec.get("mirror") if r[42] else None
        if m:
            x = (x[m["obs"]] * m["obs_sign"]).astype(np.float32)
        last = session.run(None, {session.get_inputs()[0].name: x[None]})[0][0]
        if m:
            last = (last[m["joints"]] * m["joint_sign"]).astype(np.float32)
        phase = (phase + 0.02 / spec["gait_period_s"]) % 1.0
        out.append(last)
    return np.array(out)


@pytest.mark.parametrize("role", ["main", "stairs"])
def test_matches_onnx_runtime_step_by_step(program, pack, exported, role):
    r = steps()
    want = expected(pack, role, r)
    assert np.abs(want).max() > 0.1
    assert np.abs(replay(program, exported[role], r) - want).max() < TOL


def test_mirror_and_sit_only_where_the_model_has_them(program, exported):
    for column in (41, 42):
        a = steps(n=20)
        a[:, 41:44] = 0
        b = a.copy()
        b[:, column] = 1
        assert np.abs(replay(program, exported["main"], a) - replay(program, exported["main"], b)).max() > 1e-3
        assert np.array_equal(replay(program, exported["stairs"], a), replay(program, exported["stairs"], b))


@pytest.mark.parametrize("bad", [math.nan, math.inf, -math.inf])
def test_a_bad_number_is_reported_and_leaves_no_trace(program, exported, bad):
    r = steps(n=40)
    r[:, 43] = 0
    want = replay(program, exported["main"], r)
    broken = np.insert(r, 20, r[20], axis=0)
    broken[20, 10] = bad
    got = replay(program, exported["main"], broken)
    assert np.isnan(got[20]).all()
    assert np.array_equal(np.delete(got, 20, axis=0), want)


# -- files ---------------------------------------------------------------------------------------------------
def check(program, file):
    p = subprocess.run([*program, "check", str(file)], capture_output=True, text=True)
    return p.returncode, p.stdout + p.stderr


def rewrite(content: bytes, change) -> bytes:
    """Change the body and make its size and checksum right again."""
    body = bytearray(content[20:])
    change(body)
    return content[:12] + struct.pack("<2I", len(body), zlib.crc32(body)) + bytes(body)


def test_check_replays_the_recorded_answers(program, exported, tmp_path):
    assert "answers  ok" in check(program, exported["main"])[1]          # not the exit code: that also covers this machine's speed

    def wrong_answer(body):
        body[-4:] = struct.pack("<f", struct.unpack("<f", body[-4:])[0] + 0.01)
    f = tmp_path / "wrong.scpol"
    f.write_bytes(rewrite(exported["main"].read_bytes(), wrong_answer))
    code, text = check(program, f)
    assert code == 1 and "answers  FAIL" in text


def test_damaged_files_are_refused(program, exported, tmp_path):
    good = exported["main"].read_bytes()

    def refused(content):
        f = tmp_path / "bad.scpol"
        f.write_bytes(content)
        code, text = check(program, f)
        assert code == 1
        return text
    flipped = bytearray(good)
    flipped[400_000] ^= 1
    assert "checksum" in refused(bytes(flipped))
    assert "cut short" in refused(good[:-1])
    assert "extra data" in refused(good + b"\0")
    assert "not a SoCCat policy file" in refused(b"")
    assert "not a SoCCat policy file" in refused(b"x" * 1000)
    assert "format 2" in refused(good[:8] + struct.pack("<I", 2) + good[12:])
    assert "cut short" in refused(rewrite(good, lambda b: b.__delitem__(slice(-4, None))))
    ids = 32 + 8 + 16 * ex.NAME_BYTES
    assert "share a servo ID" in refused(rewrite(good, lambda b: b.__setitem__(slice(ids, ids + 4), b[ids + 4:ids + 8])))
    assert "not finite" in refused(rewrite(good, lambda b: b.__setitem__(slice(-4, None), struct.pack("<f", math.nan))))
    assert check(program, tmp_path / "none.scpol")[0] == 1


def test_export_refuses_what_the_robot_cannot_run(tmp_path):
    def refusal(name, change):
        p = fake_pack(tmp_path / name)
        meta = json.loads((p / "pack.json").read_text())
        change(meta["policies"]["main.onnx"], p / "main.onnx")
        (p / "pack.json").write_text(json.dumps(meta))
        with pytest.raises(ex.ExportError) as e:
            ex.export_pack(p, tmp_path / "out")
        return str(e.value)

    def other_network(edit):
        def change(spec, file):
            edit(file)
            spec["sha256"] = hashlib.sha256(file.read_bytes()).hexdigest()
        return change

    def leaky(file):
        m = onnx.load(file)
        next(n for n in m.graph.node if n.op_type == "Elu").attribute.append(onnx.helper.make_attribute("alpha", 0.5))
        onnx.save(m, file)
    assert "checksum" in refusal("a", lambda s, f: f.write_bytes(b"x"))
    assert "not the 68" in refusal("b", lambda s, f: s.__setitem__("obs", [["twist", 68]]))
    assert "input scaling" in refusal("c", other_network(lambda f: fake_onnx(f, 0, inputs=69)))
    assert "unexpected Elu" in refusal("d", other_network(leaky))


# -- the trained models and the Python runtime, both in MicroSocCat ----------------------------------------------------
@pytest.mark.skipif(not MICROSOCCAT, reason="set MICROSOCCAT to a checkout of clear-nus/MicroSocCat")
@pytest.mark.parametrize("name", MODELS)
def test_trained_models_match_the_python_runtime(program, tmp_path, monkeypatch, name):
    root = Path(MICROSOCCAT)
    monkeypatch.syspath_prepend(str(root / "runtime"))
    import soccat
    from soccat_runtime.pack import Pack

    pack = soccat.build_pack(tmp_path / "pack", name, {"main": root / f"policies/soccat-v15/{name}.onnx"})
    file = ex.export_pack(pack, tmp_path / "out")["main"]
    reference = Pack(pack)
    assert dict(zip(reference.servo_ids, reference.joints)) == {j.id: j.name for j in JOINTS.values()}
    policy, r, want = reference.policies["main"], steps(), []
    assert (policy.mirror is not None) == (name == "main")
    for row in r:
        if row[43]:
            policy.reset()
        policy.mirrored = bool(row[42])
        want.append(policy.act(row[0:3], row[3:6], row[6:22] - reference.default, row[22:38], row[38:41], sit=bool(row[41]),
                               dt=1 / reference.hz))
    assert np.abs(replay(program, file, r) - np.array(want)).max() < TOL
    assert "answers  ok" in check(program, file)[1]
