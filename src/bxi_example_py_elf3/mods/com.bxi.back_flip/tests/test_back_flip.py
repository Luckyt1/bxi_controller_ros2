"""Offline checks against the shipped motion, ONNX policy, and real Mod loader."""

from pathlib import Path
import os
import shutil
import time
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from bxi_example_py_elf3.framework.inference import InferenceFrame
from bxi_example_py_elf3.framework.joints import JointStateBuffer
from bxi_example_py_elf3.framework.runtime.controller import RobotControlFramework
from bxi_example_py_elf3.framework.runtime.mod_loader import load_mod_runtime
from bxi_example_py_elf3.framework.runtime.state_builder import build_robot_states
from bxi_example_py_elf3.framework.runtime.state_machine import RemoteEventAdapter


MOD_ROOT = Path(__file__).resolve().parents[1]
MOD_ID = "com.bxi.back_flip"
STATE = f"{MOD_ID}/back_flip"
NORMAL = "com.bxi.basic_actions/normal"
ZERO = "com.bxi.basic_actions/zero_torque"


def package_share():
    configured = os.environ.get("ELF3_PACKAGE_SHARE")
    if configured:
        return Path(configured).resolve()
    from ament_index_python.packages import get_package_share_directory

    return Path(get_package_share_directory("bxi_example_py_elf3"))


class OfflineContext:
    # Exercise the actual preheater's reset/non-advancing inference contract.
    preheat_model = RobotControlFramework.preheat_model

    def __init__(self, policy):
        self.dt = 0.02
        self.current_cmd_vel = np.zeros(3, dtype=np.float32)
        self.robot_layout = policy.joint_contract.observation
        joints = JointStateBuffer(self.robot_layout)
        joints.position[:] = policy.motioninputpos[40]
        joints.velocity[:] = policy.motioninputvel[40]
        self.inference_frame = InferenceFrame(
            joints.view,
            policy.motionquat[40, 0].copy(),
            np.zeros(3, dtype=np.float32),
            command=self.current_cmd_vel,
        )
        self.requests = []
        self.outputs = 0

    def set_motor_target(self, frame):
        assert frame.layout == self.robot_layout
        for name in ("qpos", "vel", "kp", "kd", "torque"):
            values = getattr(frame, name)
            assert values.shape == (29,)
            assert values.dtype == np.float32
            assert np.isfinite(values).all()
        np.testing.assert_array_equal(frame.vel, 0)
        np.testing.assert_array_equal(frame.torque, 0)
        self.outputs += 1

    def request_state(self, name, **kwargs):
        self.requests.append((name, kwargs))
        return True


@pytest.mark.parametrize("placement", ("source", "mods", "mods/private_git_mods"))
def test_load_relocate_and_replay(tmp_path, placement):
    """Relocation preserves loading, lazy resources, playback and completion."""
    root = MOD_ROOT
    if placement != "source":
        root = tmp_path / placement / MOD_ID
        shutil.copytree(MOD_ROOT, root, ignore=shutil.ignore_patterns("__pycache__"))

    package = package_share()
    config = yaml.safe_load((package / "config/elf3_state_machine.yaml").read_text())
    runtime = load_mod_runtime(
        config,
        built_in_root=root,
        extra_roots=(package / "mods/com.bxi.basic_actions",),
    )
    try:
        assert {mod.id for mod in runtime.mods} == {MOD_ID, "com.bxi.basic_actions"}
        states = build_robot_states(runtime.config, runtime.state_factories)
        state = states[STATE]
        assert state.manifest["label"] == "后空翻"
        assert state.manifest["confirm"] is True
        assert state.manifest["confirm_message"]
        assert state.manifest["group"] == "Advanced"

        adapter = RemoteEventAdapter(runtime.config["remote_events"])
        assert f"{MOD_ID}/activate" in adapter.extract_events(SimpleNamespace(btn_10=1))
        configured_states = runtime.config["states"]
        entry = configured_states[NORMAL]["transitions"]["on_event"][f"{MOD_ID}/activate"]
        assert entry["to"] == STATE
        exit_route = configured_states[STATE]["transitions"]["on_event"][ZERO]
        assert exit_route == {"to": ZERO, "transition": "instant"}

        (resource,) = state.required_resources
        assert resource.status == "unloaded"
        resource.request()
        deadline = time.monotonic() + 15.0
        while resource.status == "loading" and time.monotonic() < deadline:
            time.sleep(0.01)
        assert resource.status == "ready", resource.error
        policy = resource.get()
        assert Path(policy.motion_npz_path) == (root / "assets/back_flip.npz").resolve()
        assert int(policy.motion["fps"][0]) == 50
        assert policy.motioninputpos.shape == (175, 29)

        ctx = OfflineContext(policy)
        state.on_prepare(ctx, states[NORMAL])
        state.on_enter(ctx)
        assert policy._frame == 40
        checkpoint = policy._previous_action.copy()
        for _ in range(2):
            ctx.set_motor_target(state.sample_running_frame(ctx, ctx.dt, advance=False))
        assert policy._frame == 40
        np.testing.assert_array_equal(policy._previous_action, checkpoint)
        state.on_update(ctx, ctx.dt)
        assert policy._frame == 41
        assert not ctx.requests

        state.on_prepare(ctx, states[NORMAL])
        state.on_enter(ctx)
        assert policy._frame == 40
        np.testing.assert_array_equal(policy._previous_action, 0)
        ctx.outputs = 0
        for _ in range(175):
            state.on_update(ctx, ctx.dt)
            if ctx.requests:
                break
        assert ctx.outputs == 105  # Frames 40..144; final 30 frames reserved for blending.
        assert ctx.requests == [(NORMAL, {
            "trigger": "back_flip_finished",
            "transition": {
                "profile": "dual_running_blend",
                "duration": 0.45,
                "curve": "linear",
                "sample_from": True,
            },
        })]
        for _ in range(int(np.ceil(0.45 / ctx.dt))):
            assert policy._frame < policy.motioninputpos.shape[0]
            ctx.set_motor_target(state.sample_running_frame(ctx, ctx.dt, advance=True))
        assert policy._frame == 168
    finally:
        runtime.close()
