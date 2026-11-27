from dataclasses import dataclass
import numpy as np
from mpc.robot_dynamics import step


@dataclass
class Robot:
    state: np.ndarray
    dt: float

    def apply(self, control):
        self.state = step(self.state, control, self.dt)
        return self.state.copy()
