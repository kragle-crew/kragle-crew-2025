# The tree: lift it and rock it so the seed falls off. Starts on the LEFT
# side of the field. (This was Task E. Task D does the tree now, after the
# seed bomb, using tree_from_turn_spot() and find_red() from here.
# task() below still runs the tree on its own, but it isn't on the menu.)
#
# Turns use the gyro (exact headings, 0 = the way the robot faced at the
# start; right = positive). Drives steer to keep their heading.
# Drives: positive = forward, negative = backward (mm).
#
# The black and white stripes on the mat: the drives to the tree write
# down where each color sensor crossed a BLACK stripe (STRIPES lines in the
# log) - see drive_watching_stripes().

from pybricks.parameters import Color

from pybricks.tools import multitask, wait
from init import robot, lift, pressure, colorRight, colorLeft
from utilities.lift import reset_lift, lift_to_height
from utilities.readings import get
from utilities.run_helpers import (wait_for_gyro, HeadingChecker, print_csv)

headings = HeadingChecker()

# Reflection (0 = black, 100 = white) that counts as a black stripe, and
# what counts as white again after it.
BLACK_BELOW = 25
WHITE_ABOVE = 50


async def drive_watching_stripes(name, distance, speed, band_mm=0,
                                 extra_mm=0):
  """Drive `distance` mm forward at `speed`, holding the gyro heading, and
  write down every black stripe each color sensor crosses.

  band_mm (and extra_mm): instead of driving the full distance, stop
  extra_mm after the END of the first black stripe the RIGHT sensor sees
  that is at least band_mm long (a wide band, not a thin stripe). If it
  never sees one, it drives the normal distance.
  Prints:  STRIPES,<name>,<R or L>,<start-end of each black stripe, mm>
           STRIPE_STOP,<name>,<mm where the band ended, -1 = not seen>,
                       <mm driven>"""
  start = robot.distance()
  stripes = {"R": [], "L": []}
  on_black = {"R": False, "L": False}
  stop_at = distance
  found = -1
  normal_settings = robot.settings()
  robot.settings(straight_speed=speed)   # the last bit goes at this speed too
  robot.drive(speed, 0)
  while True:
    driven = robot.distance() - start
    # Hand the last bit to robot.straight() so it stops exactly.
    if driven >= stop_at - 40:
      break
    for side, sensor in (("R", colorRight), ("L", colorLeft)):
      light = await get(sensor.reflection())
      if not on_black[side] and light < BLACK_BELOW:
        on_black[side] = True
        stripes[side].append([round(driven), round(driven)])
      elif on_black[side] and light > WHITE_ABOVE:
        on_black[side] = False
        stripes[side][-1][1] = round(driven)
        black_start = stripes[side][-1][0]
        if (side == "R" and band_mm and found < 0
            and driven - black_start >= band_mm):
          # The end of the wide band: stop extra_mm from here.
          found = round(driven)
          stop_at = driven + extra_mm
    await wait(5)
  await robot.straight(stop_at - (robot.distance() - start))
  robot.settings(*normal_settings)
  for side in ("R", "L"):
    print_csv("STRIPES", name, side,
              " ".join(str(a) + "-" + str(b) for a, b in stripes[side]))
  if band_mm:
    print_csv("STRIPE_STOP", name, found, round(robot.distance() - start))


async def find_red():
  """Drive forward slowly until the right color sensor sees RED (the edge
  of the left home area), and stop. Returns how far it drove (mm)."""
  start = robot.distance()
  robot.drive(100,0)
  while await colorRight.color() != Color.RED:
    print(await colorRight.color())
  robot.brake()
  return robot.distance() - start


async def run_e():
  # ---- Start: same as Task D ----
  already = await find_red()
  await do_tree(already)


async def do_tree(already):
  """The tree, starting with the robot stopped on the RED line, facing
  heading 0. already = how far it drove from its start spot in home to
  the RED line. Ends back at that start spot. (Task D uses this too.)"""
  robot.settings(straight_speed=200, turn_rate=60)   # slower (was 400)

  # ---- Drive to the tree ----
  # 720 mm forward OVERALL - counting the drive to the RED line. (690 was
  # about 3 cm short - taskE-runs-2, run 1.) The lift resets on the way.
  #
  # Stopping on a stripe was tried and is OFF: the right sensor doesn't
  # always cross the same stripes (taskE-runs-3, run 1 missed the wide band
  # and stopped on a later one, 11 cm too far). The STRIPES lines still show
  # where each run really was: the thin stripe at about 280 mm and the wide
  # band at about 386-451 = the normal spot. Seen about 90 mm LATER (like
  # runs 2 and 3 of taskE-runs-2) = the robot started or slid about 9 cm
  # further back - check how it is placed in home.
  print("drove", already, "mm to RED - now", TREE_OUT_MM - already, "more")
  out_start = robot.distance()
  await multitask(
    drive_watching_stripes("out", TREE_OUT_MM - already, 200),
    reset_lift()
  )
  # For the drive home: back to the start spot, not just the RED line.
  out_mm = robot.distance() - out_start + already
  await tree_from_turn_spot()

  # ---- Home: the same way we came, backward ----
  robot.settings(straight_speed=200)
  await headings.turn_to(0)             # face the way we started
  await robot.straight(-out_mm)         # back to the start spot in home


# Where the robot turns toward the tree, in mm from the RED line stop
# (x = right, y = forward): straight ahead. TREE_OUT_MM = 720 is measured
# from the START spot, so subtract the drive to the RED line.
TREE_OUT_MM = 720


async def tree_from_turn_spot():
  """The tree itself: from the turn spot (facing forward), turn toward the
  tree, drive in, lift it, rock it, lower the lift and back out to the
  turn spot again. (Task D uses this too.)"""
  robot.settings(straight_speed=200, turn_rate=60)
  # Turn right, toward the tree. 55 worked from the normal spot. (47 was
  # tried after a run that started 9 cm back - from the normal spot it
  # aims about 10 cm too far left.)
  await headings.turn_to(55)
  headings.check("E_turn", 55)
  # Into the tree, slowly. Was 195 - it didn't get far enough in to lift
  # the tree base all the way (taskE-runs-1). (210 caught the arm.)
  await drive_watching_stripes("in", 205, 100)

  # ---- Lift the tree ----
  await lift_to_height(2000)

  # ---- Rock the tree gently so the seed falls off ----
  # While holding the tree up, the robot turns a little left and right,
  # then rocks forward and back. The turns add up to 0 and the drives add
  # up to 0, so it ends where it started.
  #   Seed still not falling?  bigger turns (6) or drives (25), or faster.
  #   Too rough?               smaller numbers, or slower.
  normal_settings = robot.settings()
  robot.settings(turn_rate=40, straight_speed=50)   # slow = gentle
  # More rocks = more lines. Keep them in pairs (-12, 12 or -15, 15).
  # Side to side: was 4 rocks of 8 degrees - the seed didn't fall
  # (taskD-runs-1), so 5 rocks of 12 degrees.
  await robot.turn(-6)
  await robot.turn(12)
  await robot.turn(-12)
  await robot.turn(12)
  await robot.turn(-12)
  await robot.turn(12)
  await robot.turn(-12)
  await robot.turn(12)
  await robot.turn(-12)
  await robot.turn(12)
  await robot.turn(-6)                  # back to facing the tree
  await robot.straight(-15)
  await robot.straight(15)
  await robot.straight(-15)
  await robot.straight(15)
  await robot.straight(-15)
  await robot.straight(15)
  await robot.straight(-15)
  await robot.straight(15)
  robot.settings(*normal_settings)      # normal speeds again

  # ---- Bump the tree so the seed falls ----
  # With the tree still lifted: back up a little and drive back in
  # quickly, twice.
  #   Seed still not falling?  bigger drives (60) or faster (400).
  normal_settings = robot.settings()
  robot.settings(straight_speed=300)
  await robot.straight(-40)
  await robot.straight(40)
  await robot.straight(-40)
  await robot.straight(40)
  robot.settings(*normal_settings)

  # ---- Back out of the tree, and lower the lift ----
  # Back up FIRST, then lower the lift (taskD-runs-2), then back out the
  # rest of the way. 60 + 145 = 205, the same as the drive in - if you
  # change the drive in above, change these to match.
  robot.settings(straight_speed=100)    # slowly back out from the tree
  await robot.straight(-60)
  await lift_to_height(0)
  await robot.straight(-145)


async def task():
  headings.start()                      # heading 0 = the way it faces now
  gyro_on = await wait_for_gyro()
  robot.use_gyro(gyro_on)
  normal_settings = robot.settings()
  try:
    await run_e()
  finally:
    # Put things back so the other tasks drive exactly like before.
    robot.settings(*normal_settings)
    robot.use_gyro(False)
