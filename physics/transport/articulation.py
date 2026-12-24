"""물리 엔진에서 로봇 관절의 각도와 변위를 읽고 제어한다."""
import math
import numpy as np


class ArmRig:
    def __init__(self, base, profile):
        from isaacsim.core.experimental.prims import Articulation
        self.view = Articulation(base)
        self.profile = profile
        self.names = list(self.view.dof_names)
        self.rest = profile["rest"]
        self.indices = [self.names.index(j) for j in self.rest]
        self.target = dict(self.rest)
        self.target.update(profile.get("initial_joints",{}))
        self.max_force=dict(zip(self.names,map(float,self.view.get_dof_max_efforts().numpy()[0])))
        values = list(self.target.values())
        self.view.set_dof_positions([values], dof_indices=self.indices)
        self.apply()

    def force_limit(self, name, requested):
        cap=self.max_force[name]
        self.view.set_dof_max_efforts([min(cap,requested) if requested else cap],dof_indices=[self.names.index(name)])

    def apply(self):
        self.view.set_dof_position_targets([list(self.target.values())], dof_indices=self.indices)

    def read(self):
        values=self.view.get_dof_positions().numpy()[0]
        state=dict(zip(self.names,map(float,values)))
        for side in ("left_", "right_"):
            if side+"gripper_joint1" in state:
                state[side+"gripper"] = state[side+"gripper_joint1"]-state[side+"gripper_joint2"]
        return state

    def at_transport(self, state):
        return all(abs(state[n]-v)<.055 for n,v in self.rest.items() if "finger" not in n and "gripper" not in n)
