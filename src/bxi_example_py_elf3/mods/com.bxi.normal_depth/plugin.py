from functools import partial

from bxi_example_py_elf3.framework.mod_api import (
    ModDefinition,
    ModLoadContext,
    ResourceKey,
    ResourceLoadContext,
    StateBuildContext,
)
from bxi_example_py_elf3.policies import HumanoidGaitPolicyLiteIsaaclab

from .depth import HumanoidGaitDepthPolicyIsaaclab
from .state import DepthHoldState, NormalDepthState


DEPTH_POLICY = ResourceKey[HumanoidGaitDepthPolicyIsaaclab](
    "com.bxi.normal_depth/policy"
)
MODEL_CROPS = {
    "g1_25": (12, 48),
    "3624": (24, 48),
    "3624_final": (24, 48),
}
NORMAL_POLICY = ResourceKey[HumanoidGaitPolicyLiteIsaaclab](
    "com.bxi.basic_actions/normal_policy"
)


def _load_policy(
    context: ResourceLoadContext, *, model: str, crop_rows: tuple[int, int]
) -> HumanoidGaitDepthPolicyIsaaclab:
    return HumanoidGaitDepthPolicyIsaaclab(
        str(context.asset(f"assets/{model}.onnx")), crop_rows=crop_rows
    )


def create_mod(context: ModLoadContext) -> ModDefinition:
    depth_policies = {}
    for model, crop_rows in MODEL_CROPS.items():
        key = DEPTH_POLICY
        if model != "g1_25":
            key = ResourceKey[HumanoidGaitDepthPolicyIsaaclab](f"{DEPTH_POLICY.id}/{model}")
        context.register_resource(
            key, partial(_load_policy, model=model, crop_rows=crop_rows), policy="on_demand"
        )
        depth_policies[model] = context.resource(key)
    normal_policy = context.resource(NORMAL_POLICY)

    def create_normal_depth(state: StateBuildContext) -> NormalDepthState:
        model = state.string_param("model", "3624_final")
        if model not in depth_policies:
            raise ValueError(f"state '{state.name}' model must be one of {', '.join(depth_policies)}")
        return NormalDepthState(
            state.name,
            state.state_id,
            depth_policies[model],
            normal_policy,
            camera_name=state.string_param("camera_name", "body_depth_camera"),
            hardware_camera_name=state.string_param("hardware_camera_name", ""),
            depth_timeout_s=state.float_param("depth_timeout_s", 0.5),
            uint16_scale=state.float_param("uint16_scale", 0.001),
        )

    return ModDefinition(
        state_factories={
            "normal_depth": create_normal_depth,
            "depth_hold": lambda state: DepthHoldState(
                state.name, state.state_id, normal_policy
            ),
        }
    )
