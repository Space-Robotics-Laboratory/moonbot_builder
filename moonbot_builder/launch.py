import argparse
import sys
from pprint import pprint
from subprocess import Popen, TimeoutExpired
from tempfile import NamedTemporaryFile

import ujson

import moonbot_builder.urdf.hero as hero_urdf
from moonbot_builder.assemblies.chain import chain
from moonbot_builder.assemblies.dragon import dragon
from moonbot_builder.assemblies.minimal import minimal
from moonbot_builder.assemblies.parallel import mega_palet
from moonbot_builder.assemblies.tricycle import tricycle
from moonbot_builder.assemblies.triple_dragon import triple_dragon
from moonbot_builder.assemblies.vehicle import vehicle, mini_vehicle
from moonbot_builder.modules.base import RobotModule
from moonbot_builder.modules.gusta import MgArmV3
from moonbot_builder.modules.hero import (
    MhArmV1,
    MhArmV2,
    MhArmV3,
    MhBody,
    MhWheelV1,
    MhWheelV2,
    MhWheelV3,
)
from moonbot_builder.urdf.hero import MESH_TYPE


def build_commands(modules: list[RobotModule], sim: bool = False) -> list[list[str]]:
    cmds = []
    for m in modules:
        for node in m.get_lvl1():
            cmd = m.executable + [
                "--ms-lvl1-json",
                node.ms_params.to_json(),
                "--ms-additional-json",
                ujson.dumps(node.other_params),
            ]
            if sim:
                # Drive the ms_newton_sim node over /joint_command + /joint_states
                # instead of each lvl1 node's lvl0 loopback. Start the sim node
                # separately (e.g. `pixi run -e newton triple_dragon_sim`).
                cmd.append("--sim")
            cmds.append(cmd)
    return cmds


def run_all(cmds: list[list[str]]) -> None:
    procs = [Popen(cmd, text=True) for cmd in cmds]
    try:
        for p in procs:
            p.wait()
    except KeyboardInterrupt:
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(timeout=5)
            except TimeoutExpired:
                p.kill()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--rerun", action="store_true")
    parser.add_argument("--fox", action="store_true")
    parser.add_argument(
        "--sim",
        action="store_true",
        help="Drive the ms_newton_sim node (/joint_command + /joint_states) "
        "instead of each lvl1 node's lvl0 loopback. Run the sim node separately.",
    )
    parser.add_argument(
        "--backend",
        choices=["pyzeros", "rclpy"],
        default="pyzeros",
        help="Transport for the spawned lvl1 nodes.",
    )
    args = parser.parse_args()

    hero_urdf.DEFAULT_MESH_TYPE = MESH_TYPE.OPTI
    try:
        import moonbot_builder.urdf.gusta as gusta_urdf
        gusta_urdf.DEFAULT_OPTIMIZED_MESH = True
    except:
        pass
    

    modules = mega_palet(50)
    # modules = minimal(MhArmV1(1), MhWheelV1(1))
    # modules = vehicle(MhWheelV1(1), MgArmV3(1), MhWheelV1(2))
    # modules = mini_vehicle(MhWheelV1(1), MgArmV3(1), MhWheelV1(2))
    # modules = chain(MgArmV3(1))
    # modules = chain([MgArmV3(1), MgArmV3(2)])
    # modules = chain(
    #     [m(k) for k in range(3) for m in [MgArmV3, MhArmV1, MhArmV2, MhArmV3] ]
    # )
    # modules = dragon(MhArmV1(1), MhWheelV1(1), MhArmV3(1), MhWheelV3(1))
    # modules = triple_dragon(
    #     MhWheelV2(1),
    #     MhArmV2(1),
    #     MhWheelV2(2),
    #     MhArmV2(2),
    #     MhWheelV2(3),
    # )
    # modules = tricycle(
    #     MhWheelV1(1),
    #     MhWheelV1(2),
    #     MhWheelV1(3),
    #     MhArmV2(1),
    #     MhArmV2(2),
    #     MhArmV2(3),
    #     MhBody(1),
    #     manipulator=MhArmV1(1),
    # )

    if args.backend == "rclpy":
        for m in modules:
            if "ms_pyzeros_bridge.lvl1_exec" in m.executable:
                m.executable = [
                    sys.executable,
                    "-m",
                    "ms_afor_ros_bridge.lvl1_exec",
                ]

    if args.rerun or args.fox:
        urdf = modules[0].compile_urdf()
        cmds = []
        if args.rerun:
            cmds.append(
                [sys.executable, "-m", "ms_pyzeros_bridge.rerun_viz", "--urdf", urdf]
            )
        if args.fox:
            cmds.append(
                [sys.executable, "-m", "ms_pyzeros_bridge.foxglove_viz", "--urdf", urdf]
            )
        run_all(cmds)
    else:
        run_all(build_commands(modules, sim=args.sim))
