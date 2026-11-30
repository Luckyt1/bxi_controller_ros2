"""Camera-gated locomotion and its explicitly released zero-speed fallback."""

from __future__ import annotations

from dataclasses import replace
import math
import re
from typing import TYPE_CHECKING

import numpy as np

from bxi_example_py_elf3.framework.mod_api import (
    EntryFrameProvider,
    MotorFrame,
    ResourceHandle,
    RobotControlContext,
    RobotControlState,
    RunningFrameProvider,
    StateBehavior,
)

from .depth_camera import DepthCameraInput

if TYPE_CHECKING:
    from bxi_example_py_elf3.framework.inference import InferenceFrame
    from bxi_example_py_elf3.policies import HumanoidGaitPolicyLiteIsaaclab
    from .depth import HumanoidGaitDepthPolicyIsaaclab


HOLD_STATE = "com.bxi.normal_depth/depth_hold"
ZERO_TORQUE_STATE = "com.bxi.basic_actions/zero_torque"


def _zero_torque_frame(ctx: RobotControlContext) -> MotorFrame:
    frame = MotorFrame.empty(ctx.robot_layout)
    np.copyto(frame.qpos, ctx.robot_joints.position, casting="same_kind")
    previous = ctx.last_motor_frame
    if previous.layout == ctx.robot_layout:
        np.copyto(frame.qpos, previous.qpos, where=~np.isfinite(frame.qpos))
    np.nan_to_num(frame.qpos, copy=False, nan=0.0, posinf=0.0, neginf=0.0)
    for values in (frame.kp, frame.kd, frame.vel, frame.torque):
        values.fill(0.0)
    return frame


def _enter_zero_torque(ctx: RobotControlContext) -> None:
    ctx.current_cmd_vel.fill(0.0)
    frame = _zero_torque_frame(ctx)
    ctx.set_motor_target(frame)
    ctx.request_state(ZERO_TORQUE_STATE, trigger="safety", transition="instant")


def _validate_body(frame: InferenceFrame) -> None:
    for values in (frame.joints.position, frame.joints.velocity,
                   frame.quat_wxyz, frame.angular_velocity):
        if not np.isfinite(values).all():
            raise ValueError("non-finite robot observation")
    if np.asarray(frame.quat_wxyz).shape != (4,):
        raise ValueError("invalid robot quaternion")
    with np.errstate(over="ignore", invalid="ignore"):
        norm = float(np.linalg.norm(frame.quat_wxyz))
    if not math.isfinite(norm) or norm < 1e-6:
        raise ValueError("invalid robot quaternion")


def _validate_target(target) -> None:
    if not all(np.isfinite(values).all() for values in (target.position, target.kp, target.kd)):
        raise ValueError("non-finite gait target")


class NormalDepthState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    def __init__(
        self,
        name: str,
        state_id: int,
        policy: ResourceHandle[HumanoidGaitDepthPolicyIsaaclab],
        normal_policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
        *,
        camera_name: str = "body_depth_camera",
        hardware_camera_name: str = "",
        depth_timeout_s: float = 0.5,
        uint16_scale: float = 0.001,
    ) -> None:
        super().__init__(name, state_id, resources=(policy, normal_policy))
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", camera_name):
            raise ValueError("camera_name must be one ROS topic name component")
        if hardware_camera_name and not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", hardware_camera_name):
            raise ValueError("hardware_camera_name must be one ROS topic name component")
        if not math.isfinite(depth_timeout_s) or depth_timeout_s <= 0:
            raise ValueError("depth_timeout_s must be finite and positive")
        if not math.isfinite(uint16_scale) or uint16_scale <= 0:
            raise ValueError("uint16_scale must be finite and positive")
        self._policy = policy
        self._normal_policy = normal_policy
        self._camera_name = camera_name
        self._hardware_camera_name = hardware_camera_name
        self._depth_timeout_s = depth_timeout_s
        self._uint16_scale = uint16_scale
        self._camera: DepthCameraInput | None = None
        self._ros_node = None
        self._subscriptions: list[object] = []
        self._callback_group = None
        self._unavailable_reason = "ROS depth input has not been bound"
        self._fault_reason: str | None = None
        self._fallback_prepared = False
        self._fallback_failed_reason: str | None = None

    def on_bind(self, ctx: RobotControlContext) -> None:
        try:
            from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            from sensor_msgs.msg import CameraInfo, Image

            node = ctx.ros_node
            prefix = node.get_parameter("/topic_prefix").value.strip("/")
            if prefix not in {"simulation", "hardware"}:
                raise ValueError("/topic_prefix must be simulation/ or hardware/")
            camera = DepthCameraInput(
                timeout_s=self._depth_timeout_s,
                uint16_scale=self._uint16_scale,
                inpaint=prefix == "hardware",
            )
            self._ros_node = node
            self._callback_group = MutuallyExclusiveCallbackGroup()
            qos = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            camera_name = self._camera_name
            if prefix == "hardware" and self._hardware_camera_name:
                camera_name = self._hardware_camera_name
            root = f"/{prefix}/{camera_name}/depth"
            for message_type, suffix, callback in (
                (CameraInfo, "camera_info", camera.camera_info_callback),
                (Image, "image_rect_raw", camera.image_callback),
            ):
                self._subscriptions.append(
                    node.create_subscription(
                        message_type,
                        f"{root}/{suffix}",
                        callback,
                        qos,
                        callback_group=self._callback_group,
                    )
                )
            self._camera = camera
            self._unavailable_reason = "waiting for fresh calibrated depth"
            self.logger.info(f"visual walking depth input: {root}/image_rect_raw")
        except Exception as exc:
            self.on_unbind(ctx)
            self._unavailable_reason = f"ROS depth input unavailable: {exc}"
            self.logger.warning(self._unavailable_reason)

    def on_unbind(self, ctx: RobotControlContext) -> None:
        self.on_exit(ctx)
        node = self._ros_node
        subscriptions, self._subscriptions = self._subscriptions, []
        self._ros_node = None
        self._camera = None
        self._callback_group = None
        if node is not None:
            for subscription in subscriptions:
                node.destroy_subscription(subscription)

    @property
    def unavailable_reason(self) -> str:
        camera = self._camera
        if camera is None:
            return self._unavailable_reason
        return camera.last_error or "no fresh calibrated depth frame"

    def is_available(self, ctx: RobotControlContext) -> bool:
        return self._camera is not None and self._camera.sample(advance=False) is not None

    def process_cmd_vel(self, ctx: RobotControlContext, command: np.ndarray) -> np.ndarray:
        np.nan_to_num(command, copy=False, nan=0.0, posinf=0.0, neginf=0.0)
        np.clip(command, (0.0, -0.5, -1.57), (0.8, 0.5, 1.57), out=command)
        return command

    def _depth_frame(self, ctx: RobotControlContext, *, advance: bool) -> InferenceFrame:
        _validate_body(ctx.inference_frame)
        sample = None if self._camera is None else self._camera.sample(advance=advance)
        if sample is None:
            raise RuntimeError(self.unavailable_reason)
        depth, frame_id = sample
        return replace(
            ctx.inference_frame,
            command=self.get_cmd_vel(ctx),
            depth=depth,
            depth_frame_id=frame_id,
        )

    def on_prepare(
        self, ctx: RobotControlContext, from_state: StateBehavior[RobotControlContext]
    ) -> None:
        self._fault_reason = None
        self._fallback_prepared = False
        self._fallback_failed_reason = None
        if self._camera is not None:
            self._camera.reset_policy_sampling()
        try:
            frame = self._depth_frame(ctx, advance=False)
            policy = self._policy.get()
            policy.reset(frame)
            output = policy.step(frame, ctx.dt, advance=False)
            _validate_target(output.joints)
        except Exception as exc:
            self._fault_reason = f"visual policy preparation failed: {exc}"
            self.logger.warning(
                f"{self._fault_reason}; zero-speed gait locked until operator selection"
            )
            self._prepare_zero_gait(ctx)

    def on_enter(self, ctx: RobotControlContext) -> None:
        if self._fault_reason is not None:
            self._enter_hold(ctx, self._fault_reason)

    def on_exit(self, ctx: RobotControlContext) -> None:
        if self._camera is not None:
            self._camera.reset_policy_sampling()
        self._fallback_prepared = False

    def on_prepare_cancel(
        self, ctx: RobotControlContext, from_state: StateBehavior[RobotControlContext]
    ) -> None:
        self.on_exit(ctx)

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        if self._fallback_failed_reason is not None:
            return _zero_torque_frame(ctx)
        policy = self._normal_policy if self._fault_reason else self._policy
        return self._motor_frame_from_target(ctx, policy.get().output.joints)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        frame = self._depth_frame(ctx, advance=advance)
        output = self._policy.get().step(frame, dt, advance=advance)
        _validate_target(output.joints)
        return self._motor_frame_from_target(ctx, output.joints)

    def _prepare_zero_gait(self, ctx: RobotControlContext) -> MotorFrame:
        self._cmd_vel_buffer.fill(0.0)
        self._publish_cmd_vel(ctx, self._cmd_vel_buffer)
        if self._fallback_failed_reason is not None:
            return _zero_torque_frame(ctx)
        try:
            _validate_body(ctx.inference_frame)
            policy = self._normal_policy.get()
            if not self._fallback_prepared:
                policy.reset(ctx.inference_frame)
                self._fallback_prepared = True
            output = policy.step(ctx.inference_frame, ctx.dt, advance=False)
            _validate_target(output.joints)
            return self._motor_frame_from_target(ctx, output.joints)
        except Exception as exc:
            self._fallback_failed_reason = f"zero-speed gait unavailable: {exc}"
            self.logger.error(self._fallback_failed_reason)
            return _zero_torque_frame(ctx)

    def _enter_hold(self, ctx: RobotControlContext, reason: str) -> None:
        if self._fault_reason is None:
            self.logger.warning(f"{reason}; zero-speed gait locked until operator selection")
        self._fault_reason = reason
        # Instant requests change state synchronously, but do not emit a motor
        # frame or call the new state's update in this cycle. Replace the old
        # walking target before requesting the locked zero-speed state.
        self._apply_frame(ctx, self._prepare_zero_gait(ctx))
        target = ZERO_TORQUE_STATE if self._fallback_failed_reason else HOLD_STATE
        ctx.request_state(target, trigger="depth_fault", transition="instant")

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        if ctx.is_orientation_unsafe(ctx.current_quat_xyzw):
            _enter_zero_torque(ctx)
            return
        if self._fault_reason is not None:
            self._enter_hold(ctx, self._fault_reason)
            return
        try:
            frame = self.sample_running_frame(ctx, dt, advance=True)
        except Exception as exc:
            self._enter_hold(ctx, f"visual walking stopped: {exc}")
            return
        self._apply_frame(ctx, frame)


class DepthHoldState(RobotControlState, EntryFrameProvider, RunningFrameProvider):
    """Keep the ordinary gait at zero speed until an explicit mode event."""

    def __init__(
        self, name: str, state_id: int,
        policy: ResourceHandle[HumanoidGaitPolicyLiteIsaaclab],
    ) -> None:
        super().__init__(name, state_id, resources=(policy,))
        self._policy = policy
        self._safety_fault: str | None = None

    def get_cmd_vel(self, ctx: RobotControlContext) -> np.ndarray:
        self._cmd_vel_buffer.fill(0.0)
        return self._publish_cmd_vel(ctx, self._cmd_vel_buffer)

    def on_prepare(
        self, ctx: RobotControlContext, from_state: StateBehavior[RobotControlContext]
    ) -> None:
        self._safety_fault = None
        try:
            _validate_body(ctx.inference_frame)
            policy = self._policy.get()
            ctx.preheat_model(policy, command=self.get_cmd_vel(ctx))
            _validate_target(policy.output.joints)
        except Exception as exc:
            self._safety_fault = f"zero-speed gait unavailable: {exc}"
            self.logger.error(self._safety_fault)

    def on_enter(self, ctx: RobotControlContext) -> None:
        if self._safety_fault is not None:
            _enter_zero_torque(ctx)

    def get_entry_frame(self, ctx: RobotControlContext) -> MotorFrame:
        if self._safety_fault is not None:
            return _zero_torque_frame(ctx)
        return self._motor_frame_from_target(ctx, self._policy.get().output.joints)

    def sample_running_frame(
        self, ctx: RobotControlContext, dt: float, *, advance: bool
    ) -> MotorFrame:
        _validate_body(ctx.inference_frame)
        self.get_cmd_vel(ctx)
        output = self._policy.get().step(ctx.inference_frame, dt, advance=advance)
        _validate_target(output.joints)
        return self._motor_frame_from_target(ctx, output.joints)

    def on_update(self, ctx: RobotControlContext, dt: float) -> None:
        if self._safety_fault is not None or ctx.is_orientation_unsafe(ctx.current_quat_xyzw):
            _enter_zero_torque(ctx)
            return
        try:
            frame = self.sample_running_frame(ctx, dt, advance=True)
        except Exception as exc:
            self._safety_fault = f"zero-speed gait unavailable: {exc}"
            self.logger.error(self._safety_fault)
            _enter_zero_torque(ctx)
            return
        self._apply_frame(ctx, frame)
