# Task X: get the lift ready for Task B.
# Resets the lift (lowers it to the force sensor to find the bottom), then
# lifts it to the height Task A ends at (RETURN_LIFT_HEIGHT in taskA.py,
# 2000). The robot doesn't drive.
#
# Use it in practice to run Task B again without running Task A first:
# run X, then load the part, then run B.

from utilities.lift import reset_lift_safely, lift_to_height
from tasks.taskA import RETURN_LIFT_HEIGHT


async def task():
    await reset_lift_safely()
    await lift_to_height(RETURN_LIFT_HEIGHT)
