"""Depth walking ported from bxi_elf3_ws_lite/models/depth.py.

The models use ELF3's 29 named Isaac joints. Camera input
is a clockwise-rotated 48 x 36 projection in metres; see this Mod's README.
"""

from __future__ import annotations

import numpy as np
from scipy.ndimage import convolve1d

from bxi_example_py_elf3.framework.inference import (
    HistoryBuffer,
    InferenceFrame,
    InferenceRuntime,
    JointPolicy,
    ModelSpec,
    PolicyJointContract,
    PolicyOutput,
    default_runtime,
)
from bxi_example_py_elf3.framework.mod_api.geometry import get_gravity_orientation
from bxi_example_py_elf3.policies.joints import ELF3_ISAAC_PARAMETERS


class HumanoidGaitDepthPolicyIsaaclab(JointPolicy):
    """50 Hz proprioception with the latest selected 20 Hz depth frame."""

    joint_contract = PolicyJointContract(
        observation=ELF3_ISAAC_PARAMETERS.layout,
        action=ELF3_ISAAC_PARAMETERS.layout,
    )
    depth_h, depth_w = 36, 48
    depth_range = (0.2, 2.0)
    _COMMAND_MIN = np.array([0.0, -0.5, -1.57], dtype=np.float32)
    _COMMAND_MAX = np.array([0.8, 0.5, 1.57], dtype=np.float32)

    def __init__(
        self,
        model: str | ModelSpec,
        *,
        crop_rows: tuple[int, int] = (12, 48),
        runtime: InferenceRuntime | None = None,
        backend: str = "auto",
    ) -> None:
        super().__init__()
        if (len(crop_rows) != 2
                or any(isinstance(row, bool) or not isinstance(row, (int, np.integer))
                       for row in crop_rows)
                or not 0 <= crop_rows[0] < crop_rows[1] <= self.depth_w):
            raise ValueError(f"crop_rows must select nonempty integer rows within [0,{self.depth_w})")
        self.crop_rows = tuple(crop_rows)
        self.depth_shape = (crop_rows[1] - crop_rows[0], self.depth_h)
        self._parameters = ELF3_ISAAC_PARAMETERS
        spec = model if isinstance(model, ModelSpec) else ModelSpec.portable_onnx(
            model,
            input_names=("obs_history", "depth_data"),
            output_names=("actions",),
        )
        self._backend = (runtime or default_runtime()).open_backend(spec, backend=backend)
        try:
            self._validate_model()
            self._history = HistoryBuffer(10, 96)
            self._single_obs = np.zeros(96, dtype=np.float32)
            self._obs = np.zeros((1, 960), dtype=np.float32)
            self._depth_input = np.zeros((1, *self.depth_shape), dtype=np.float32)
            self._cached_depth = np.zeros(self.depth_shape, dtype=np.float32)
            self._previous_action = np.zeros(29, dtype=np.float32)
            self._target = np.zeros(29, dtype=np.float32)
            self._inputs = {"obs_history": self._obs, "depth_data": self._depth_input}
            kernel = np.exp(-0.5 * np.arange(-1, 2, dtype=np.float64) ** 2)
            self._gaussian_kernel = kernel / kernel.sum()
            self.reset()
            # Resource loading runs off the control loop. Do not manufacture
            # measured history or previous actions during backend warmup.
            self._backend.warmup(self._inputs, runs=3)
        except Exception:
            self._backend.close()
            raise

    def _validate_model(self) -> None:
        if set(self._backend.input_names) != {"obs_history", "depth_data"}:
            raise ValueError("Depth policy requires only obs_history and depth_data")
        contracts = (
            ("obs_history", self._backend.input_shape("obs_history"), (960,)),
            ("depth_data", self._backend.input_shape("depth_data"), self.depth_shape),
            ("actions", self._backend.output_shape("actions"), (29,)),
        )
        for name, shape, expected in contracts:
            if (len(shape) != len(expected) + 1 or tuple(shape[1:]) != expected
                    or isinstance(shape[0], (int, np.integer)) and shape[0] != 1):
                raise ValueError(
                    f"Depth policy {name} shape must be [batch, {expected}], "
                    f"got {shape} (crop_rows={self.crop_rows})"
                )

    def reset(self, frame: InferenceFrame | None = None) -> None:
        self._history.clear()
        self._previous_action.fill(0.0)
        self._obs.fill(0.0)
        self._depth_input.fill(0.0)
        self._cached_depth.fill(0.0)
        self._depth_ready = False
        self._last_depth_frame_id = None
        np.copyto(self._target, self._parameters.default_position)
        self.publish_output(self._target, self._parameters.kp, self._parameters.kd)

    def preprocess_depth(self, depth_image: object) -> np.ndarray:
        image = np.asarray(depth_image, dtype=np.float32)
        if (image.shape != (self.depth_h, self.depth_w)
                or not np.isfinite(image).all() or np.any(image < 0.0)):
            raise ValueError("Expected finite nonnegative depth (36, 48) in metres")
        image = np.flip(image.T, axis=0)
        # Match the source's sigma=1 Gaussian and BORDER_REFLECT_101 edges.
        image = convolve1d(image, self._gaussian_kernel, axis=0, mode="mirror")
        image = convolve1d(image, self._gaussian_kernel, axis=1, mode="mirror")
        minimum, maximum = self.depth_range
        image = (np.clip(image, minimum, maximum) - minimum) / (maximum - minimum)
        image = (image - 0.5)[self.crop_rows[0]:self.crop_rows[1], :]
        return np.ascontiguousarray(image, dtype=np.float32)

    @staticmethod
    def _vector(value: object, size: int, name: str) -> np.ndarray:
        array = np.asarray(value, dtype=np.float32)
        if array.shape != (size,) or not np.isfinite(array).all():
            raise ValueError(f"{name} must contain {size} finite values")
        return array

    def step(
        self, frame: InferenceFrame, dt: float, *, advance: bool = True
    ) -> PolicyOutput:
        joints = self.bind_joints(frame)
        q = self._vector(joints.position, 29, "joint position")
        dq = self._vector(joints.velocity, 29, "joint velocity")
        quat = self._vector(frame.quat_wxyz, 4, "quaternion")
        omega = self._vector(frame.angular_velocity, 3, "angular velocity")
        command = self._vector(frame.command, 3, "command")
        norm = np.linalg.norm(quat)
        if not np.isfinite(norm) or norm < 1e-6:
            raise ValueError("Depth policy received invalid quaternion norm")
        if frame.depth is None:
            raise ValueError("Depth policy requires a fresh camera sample")

        obs = self._single_obs
        obs[:3] = omega
        obs[3:6] = get_gravity_orientation(quat / norm)
        np.clip(command, self._COMMAND_MIN, self._COMMAND_MAX, out=obs[6:9])
        np.subtract(q, self._parameters.default_position, out=obs[9:38])
        obs[38:67] = dq
        obs[67:96] = self._previous_action
        np.clip(obs, -100.0, 100.0, out=obs)
        if self._history.initialized:
            self._history.preview_append_into(obs, self._obs)
        else:
            self._obs.reshape(10, 96)[:] = obs

        changed = (not self._depth_ready or frame.depth_frame_id is None
                   or frame.depth_frame_id != self._last_depth_frame_id)
        depth = self.preprocess_depth(frame.depth) if changed else self._cached_depth
        self._depth_input[0] = depth
        result = self._backend.run(self._inputs)
        action = np.asarray(result["actions"], dtype=np.float32)
        if action.shape != (1, 29) or not np.isfinite(action).all():
            raise ValueError("Depth model returned invalid actions; expected finite [1,29]")
        action = np.clip(action[0], -100.0, 100.0)
        np.multiply(action, self._parameters.action_scale, out=self._target)
        self._target += self._parameters.default_position

        # A preview or failed inference never changes the committed timeline.
        if advance:
            if self._history.initialized:
                self._history.append(obs)
            else:
                self._history.fill(obs)
            np.copyto(self._previous_action, action)
            if changed:
                np.copyto(self._cached_depth, depth)
                self._last_depth_frame_id = frame.depth_frame_id
                self._depth_ready = True
        return self.publish_output(self._target)

    def close(self) -> None:
        self._backend.close()
