"""SabanaHerons strategy layer, adapted from the SabanaHerons2026 RL runtime ideas.

- coordinator: role election (striker / open_support / off_ball_support / defender / wing)
  with frame hysteresis and EMA-smoothed coordination targets, like the merged-brain v5
  role coordinator (Config/NeuralNets/RLPolicy/ppo_team_hsl2026_v5_merged.json).
- gates: stateful shoot / pass gates with enter-hold hysteresis and arm frames, like
  Src/Libs/RL/PPOSkillGate.cpp, but with Booster K1 distances and no neural network:
  the gate decides shoot / pass / dribble deterministically.
"""

from .coordinator import Assignment, RoleCoordinator
from .gates import Decision, SkillGates

__all__ = ["Assignment", "Decision", "RoleCoordinator", "SkillGates"]
