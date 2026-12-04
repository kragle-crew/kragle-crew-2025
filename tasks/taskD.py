# Task D: the left side of the field, in one run.
#   1. The seed bomb - the model in the middle-left of the field, close to
#      the left home area. (The original Task D's first challenge.)
#   2. The tree (see tree.py - it used to be Task E). The robot goes STRAIGHT from the
#      seed bomb to the spot where Task E turns toward the tree - no going
#      back home in between - then does the tree exactly like Task E, and
#      drives home. TREE_AFTER = False skips the tree.
#
# A position tracker adds up every mm the robot drives in the direction the
# gyro says, so it knows where it is. Spots are in mm from where the robot
# stops on the RED line (x = right, y = forward). It prints GOTO / POS lines.
#
# (The root arm model at the top-left was dropped - that code is in git
# history, commit 4ba5f84, if it's ever needed.)
#
# Turns: positive = right, negative = left (gyro headings, 0 = the way the
# robot faced at the start).
# Drives: positive = forward, negative = backward (mm).

from pybricks.tools import multitask
from init import robot
from utilities.lift import reset_lift, lift_to_height
from utilities.run_helpers import wait_for_gyro, Position
# The tree (it used to be Task E), and its gyro heading keeper.
from tasks.tree import find_red, tree_from_turn_spot, headings, TREE_OUT_MM

# True = go on and do Task E's tree after the seed bomb.
# False = just the seed bomb, then home.
TREE_AFTER = True

# --- The seed bomb ---
SEED_TURN = 58         # turn right this much toward the seed bomb
SEED_DRIVE_MM = 340    # then drive in this far...
SEED_SPEED = 400       # ...at this speed (mm/s; was 800, the original 1000)
SEED_LIFT = 2000       # ...while lifting the arm to here (was 1800)
SEED_BACK_MM = 150     # afterwards, back straight out this far

position = Position(headings)


async def task():
  headings.start()                      # heading 0 = the way it faces now
  robot.use_gyro(await wait_for_gyro())
  normal_settings = robot.settings()
  try:
    await run_d()
  finally:
    # Put things back so the other tasks drive exactly like before.
    robot.settings(*normal_settings)
    robot.use_gyro(False)


async def run_d():
  # Drive forward to the RED line (the position tracker starts here).
  already = await find_red()
  robot.settings(straight_speed=SEED_SPEED, turn_rate=90)
  await reset_lift()
  position.start()                      # the RED line stop is (0, 0)
  # Keep track of where the robot is while it does everything else.
  await multitask(after_red(already), position.keep_track(), race=True)


async def after_red(already):
  # ---- The seed bomb ----
  await headings.turn_to(SEED_TURN)     # right
  headings.check("seed_turn", SEED_TURN)
  # Drive in while lifting the arm.
  await multitask(
    lift_to_height(SEED_LIFT),
    robot.straight(SEED_DRIVE_MM)
  )
  # Back straight out.
  await robot.straight(-SEED_BACK_MM)

  if not TREE_AFTER:
    # ---- Home ----
    await lift_to_height(0)
    await position.go_to("home", 0, -already, speed=400)
    return

  # ---- Straight to the tree ----
  # Drive to the spot where Task E turns toward the tree (straight ahead of
  # the RED line stop), lowering the arm on the way.
  robot.settings(straight_speed=200)
  await multitask(
    position.go_to("to_tree", 0, TREE_OUT_MM - already, next_heading=0),
    lift_to_height(0)
  )
  await headings.turn_to(0)             # face forward, like Task E does here
  # The tree (the same code as Task E).
  await tree_from_turn_spot()

  # ---- Home ----
  # Back to the start spot in home (behind the RED line stop).
  await position.go_to("home", 0, -already, next_heading=0)
