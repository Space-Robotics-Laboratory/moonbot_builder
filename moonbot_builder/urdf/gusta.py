from typing import Any, Dict, List

from .base import Arm, UrdfModule

#: Module-global default mesh resolution for :class:`GustaArmV3`, mirroring
#: ``hero_urdf.DEFAULT_MESH_TYPE``. ``False`` = the full "pretty" high-poly set
#: (``meshes/moonbotg_v3_updated``); ``True`` = the lighter "optimized" low-poly
#: set (``meshes/moonbotg_v3_optimized``). Set it once
#: (``gusta_urdf.DEFAULT_OPTIMIZED_MESH = True``) to switch every ``MgArmV3``
#: without passing ``optimized_mesh=`` to each arm. Read at construction time.
DEFAULT_OPTIMIZED_MESH: bool = False


class GustaRobot(UrdfModule):
    ros_package = "gusta_assets_py"

    def __init__(self, limb_number: int):
        super().__init__(limb_number)
        self.name += "mg"
        self.joint_list: List[str] = []

    def compile_kwarg(self) -> Dict[str, Any]:
        default = super().compile_kwarg()
        default.update(
            {
                "joint_list": self.joint_list,
            }
        )
        return default


class GustaArm(Arm, GustaRobot):
    def __init__(self, limb_number: int, reverse: bool = False):
        super().__init__(limb_number)
        self.joint_list: List[str] = [
            "joint1",
            "joint2",
            "joint3",
            "joint4",
        ]
        if reverse:
            self.joint_list.reverse()


class GustaArmV3(GustaArm):
    full_mesh_path = "meshes/moonbotg_v3_updated/"
    optimized_mesh_path = "meshes/moonbotg_v3_optimized/"
    package_relative_mesh_path = optimized_mesh_path
    jinja_file = "g_armv3_updated.jinja.urdf"
    mesh_extension = "STL"
    _gripper_joint_type: str

    def __init__(
        self,
        limb_number: int,
        reverse: bool = False,
        enable_gripper: bool = False,
        optimized_mesh: bool | None = None,
    ):
        # None -> module-global default (mirrors hero's _mesh_type/DEFAULT_MESH_TYPE).
        if optimized_mesh is None:
            optimized_mesh = DEFAULT_OPTIMIZED_MESH
        self.package_relative_mesh_path = (
            self.optimized_mesh_path if optimized_mesh else self.full_mesh_path
        )
        super().__init__(limb_number, reverse=reverse)
        self.name += f"v3-{limb_number}"
        if enable_gripper:
            self._gripper_joint_type = "prismatic"
        else:
            self._gripper_joint_type = "fixed"

    def compile_kwarg(self) -> Dict[str, Any]:
        kwargs = super().compile_kwarg()
        kwargs.update({"grip_joint_type": self._gripper_joint_type})
        return kwargs
