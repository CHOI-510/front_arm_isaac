"""Exclusive MoveIt test using robot1 already authored in the team USD."""
import argparse
from pathlib import Path

from isaacsim import SimulationApp


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--usd', type=Path, required=True)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    if not args.usd.is_file():
        parser.error(f'USD unavailable: {args.usd}')

    app = SimulationApp({'headless': args.headless})
    try:
        import omni.graph.core as og
        from isaacsim.core.api import World
        from isaacsim.core.utils.extensions import enable_extension
        from isaacsim.core.utils.stage import get_current_stage, open_stage
        from pxr import Sdf, Usd, UsdPhysics

        enable_extension('isaacsim.ros2.bridge')
        app.update()
        if not open_stage(str(args.usd.resolve())):
            raise RuntimeError(f'Failed to open {args.usd}')
        stage = get_current_stage()
        robot = stage.GetPrimAtPath('/World/robot1')
        if not robot:
            raise RuntimeError('USD must contain /World/robot1')
        roots = [prim.GetPath() for prim in Usd.PrimRange(robot)
                 if prim.HasAPI(UsdPhysics.ArticulationRootAPI)]
        if len(roots) != 1:
            raise RuntimeError(f'Expected one robot1 articulation root, got {roots}')
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            # Exclusive test. Disable authored ROS/control graphs and do not start ArmLink.
            for prim in list(stage.Traverse()):
                if prim.IsValid() and prim.IsActive() and prim.GetTypeName() == 'OmniGraph':
                    prim.SetActive(False)
            add_joint_graph(og, Sdf, roots[0])
        world = World(physics_dt=1 / 240, rendering_dt=1 / 60)
        world.reset()
        world.play()
        while app.is_running():
            world.step(render=True)
    finally:
        app.close()


def add_joint_graph(og, sdf, root):
    bridge = 'isaacsim.ros2.bridge'
    core = 'isaacsim.core.nodes'
    keys = og.Controller.Keys
    og.Controller.edit({'graph_path': '/World/MoveItRobot1', 'evaluator_name': 'execution'}, {
        keys.CREATE_NODES: [
            ('Tick', 'omni.graph.action.OnPlaybackTick'),
            ('Time', f'{core}.IsaacReadSimulationTime'),
            ('Clock', f'{bridge}.ROS2PublishClock'),
            ('State', f'{bridge}.ROS2PublishJointState'),
            ('Command', f'{bridge}.ROS2SubscribeJointState'),
            ('Arm', f'{core}.IsaacArticulationController'),
        ],
        keys.CONNECT: [
            *((f'Tick.outputs:tick', f'{node}.inputs:execIn')
              for node in ('Clock', 'State', 'Command')),
            ('Command.outputs:execOut', 'Arm.inputs:execIn'),
            ('Command.outputs:jointNames', 'Arm.inputs:jointNames'),
            ('Command.outputs:positionCommand', 'Arm.inputs:positionCommand'),
            ('Time.outputs:simulationTime', 'Clock.inputs:timeStamp'),
            ('Time.outputs:simulationTime', 'State.inputs:timeStamp'),
        ],
        keys.SET_VALUES: [
            ('Clock.inputs:topicName', '/clock'),
            ('State.inputs:targetPrim', [sdf.Path(str(root))]),
            ('State.inputs:topicName', '/robot1/joint_states'),
            ('Command.inputs:topicName', '/robot1/joint_command'),
            ('Arm.inputs:robotPath', str(root)),
        ],
    })


if __name__ == '__main__':
    main()
