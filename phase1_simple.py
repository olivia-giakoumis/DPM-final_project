"""
ECSE 211 Final Project - Phase 1 (mapping), built from the lab code.

  Lab 1  ultrasonic       -> side wall check at each tile + bang-bang wall follow
  Lab 2  grid lines       -> square_up_on_line: creep until each wheel's sensor
                             sees the line, then fix heading and x or y
  Lab 3  odometry          -> update_odometer
  Lab 4  turns             -> execute_turn

Mapping, at each tile centre of the street (one tile wide, no branches):
  ultrasonic side wall -> drive forward; bump -> try the other side; bump = dead end
  ultrasonic side open -> turn around and check the other side:
                          wall -> the street turns toward the open side
                          open -> we left the street (exit tile)
Then retrace the path home, face +y and save street_map.json.

Run:
  python3 phase1_simple.py 1,3 1,2 2,-1 3,-1   full Phase 1 (s1 s2 d1 d2), start at origin facing +y

Tests (place the robot in the CENTRE of a tile, facing +y):
  python3 phase1_simple.py sensors     print every sensor (check thresholds)
  python3 phase1_simple.py turn 90     turn to a heading, print the result
  python3 phase1_simple.py drive 2     drive 2 tiles forward (lines ON)
  python3 phase1_simple.py nolines 2   drive 2 tiles forward (lines OFF) - compare!
  python3 phase1_simple.py wall        read the side ultrasonic like the mapping does
  python3 phase1_simple.py square      drive a 1-tile square, should end where it started

Simulator: python3 sim_phase1.py

Coordinates: tile (i, j) has its lower-left corner at intersection (i, j).
Odometry in cm. Heading: 0 = +y, 90 = +x, increasing clockwise.
"""

from utils.brick import (
    Motor, EV3ColorSensor, NXTColorSensor, EV3UltrasonicSensor, TouchSensor,
    reset_brick, wait_ready_sensors
)
from collections import deque
import json
import math
import re
import sys
import time

# ---------------------------------------------------------------------------
# Switches for debugging
# ---------------------------------------------------------------------------
DEBUG = True             # print every line squared and every bump
USE_LINES = True         # Lab 2 grid-line correction
USE_WALL_FOLLOW = True   # Lab 1 bang-bang along side walls

# ---------------------------------------------------------------------------
# Constants - measure these on the robot
# ---------------------------------------------------------------------------
RADIUS = 2.13            # wheel radius (cm)
TRACK_WIDTH = 14.5       # distance between the wheels (cm)
MOTOR_DIR = -1           # motors mounted backwards: negative dps = forward
TILE = 30.48

COLOR_OFFSET = 3.0       # axle -> color sensors, forward (cm)
BUMPER_OFFSET = 14.0     # axle -> front of the touch sensor (cm)
US_SIDE = -1             # ultrasonic faces: -1 = left, +1 = right
US_SIDE_OFFSET = 8.0     # axle -> ultrasonic face, sideways (cm)

LEFT_THRESHOLD = 25      # EV3 left:  get_red()   below this = black (lab 2)
RIGHT_THRESHOLD = 4      # NXT right: get_value() below this = black (lab 2)
WALL_THRESHOLD = TILE - US_SIDE_OFFSET   # ~22 cm: closer than this = wall
BAND_CENTER = TILE / 2 - US_SIDE_OFFSET  # ~7 cm to the wall when centred (lab 1)
BAND_WIDTH = 1.5         # cm
WALL_STEER = 4           # deg to aim away from / toward the wall

DRIVE_DPS = 450          # cruise speed (~17 cm/s)
SLOW_DPS = 80            # last 6 cm of a move
CREEP_DPS = 150          # creeping onto a grid line (lab 2 used 60)
APPROACH_MARGIN = 4.0    # cm before a line where we start creeping (lab 2: 6)
HEADING_KP = 5.0         # dps of steering per degree of heading error
TIME_LIMIT = 108         # s; stop mapping when time so far + trip home passes this

MIN_X, MAX_X = -1, 7     # tiles on the map
MIN_Y, MAX_Y = -1, 3
MAP_FILE = "street_map.json"

DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}

# ---------------------------------------------------------------------------
# Hardware and state
# ---------------------------------------------------------------------------
leftmotor = Motor("A")
rightmotor = Motor("B")
left_color = EV3ColorSensor(1)       # EV3 on the left (lab 2)
right_color = NXTColorSensor(2)      # NXT on the right (lab 2)
us_sensor = EV3UltrasonicSensor(3)
touch_sensor = TouchSensor(4)
wait_ready_sensors()
leftmotor.reset_encoder()
rightmotor.reset_encoder()

START = time.time()
x, y, theta = 0.0, 0.0, 0.0
prev_left_encoder = prev_right_encoder = 0
trail = []               # every tile we drove through (all known to be free)


def log(message):
    """Every print shows the time and where the robot thinks it is."""
    print(f"[{time.time() - START:5.1f}s] x={x:6.1f} y={y:6.1f} th={theta:5.1f} | {message}")


# ---------------------------------------------------------------------------
# Motors and odometry (labs 3 and 4)
# ---------------------------------------------------------------------------
def set_wheels(left_dps, right_dps):
    leftmotor.set_dps(MOTOR_DIR * left_dps)
    rightmotor.set_dps(MOTOR_DIR * right_dps)


def stop_motors():
    leftmotor.set_dps(0)
    rightmotor.set_dps(0)


def update_odometer():
    global x, y, theta, prev_left_encoder, prev_right_encoder
    left = MOTOR_DIR * leftmotor.get_encoder()
    right = MOTOR_DIR * rightmotor.get_encoder()
    d_left = (left - prev_left_encoder) / 360 * 2 * math.pi * RADIUS
    d_right = (right - prev_right_encoder) / 360 * 2 * math.pi * RADIUS
    prev_left_encoder, prev_right_encoder = left, right

    d_theta = (d_left - d_right) / TRACK_WIDTH
    d_dist = (d_left + d_right) / 2
    mid = math.radians(theta) + d_theta / 2
    x += d_dist * math.sin(mid)
    y += d_dist * math.cos(mid)
    theta = (theta + math.degrees(d_theta)) % 360


def get_shortest_angle(target_heading, current_heading):
    return (target_heading - current_heading + 180) % 360 - 180


def execute_turn(target_heading):
    """Turn in place, slowing down near the target (lab 4)."""
    target_heading %= 360
    start = time.time()
    update_odometer()
    delta = get_shortest_angle(target_heading, theta)
    while abs(delta) > 1.5 and time.time() - start < 6:
        if bumped():                       # front caught a box: back off a bit
            set_wheels(-100, -100)
            time.sleep(0.3)
            update_odometer()
        speed = 280 if abs(delta) > 30 else 100 if abs(delta) > 10 else 40
        if delta > 0:
            set_wheels(speed, -speed)      # clockwise
        else:
            set_wheels(-speed, speed)
        time.sleep(0.01)
        update_odometer()
        delta = get_shortest_angle(target_heading, theta)
    stop_motors()
    time.sleep(0.1)
    update_odometer()


# ---------------------------------------------------------------------------
# Sensors
# ---------------------------------------------------------------------------
def first_value(v):
    """Some sensors return a list: use the first number."""
    if isinstance(v, (list, tuple)):
        v = v[0] if v else None
    return v


def left_value():
    return first_value(left_color.get_red())


def right_value():
    return first_value(right_color.get_value())


def left_on_line():
    v = left_value()
    return v is not None and v < LEFT_THRESHOLD


def right_on_line():
    v = right_value()
    return v is not None and v < RIGHT_THRESHOLD


def bumped():
    return bool(touch_sensor.is_pressed())


def read_us():
    """Median of 5 ultrasonic readings in cm (lab 1), 255 if no echo."""
    values = []
    for _ in range(5):
        value = us_sensor.get_cm()
        if value is not None and 0 < value < 255:
            values.append(value)
        time.sleep(0.03)
    return sorted(values)[len(values) // 2] if values else 255.0


# ---------------------------------------------------------------------------
# Odometry correction
# ---------------------------------------------------------------------------
def snap_to_line(heading, offset):
    """
    A point `offset` cm ahead of the axle is on a grid line. Grid lines are
    at multiples of TILE, so set x (or y) so that point sits on the nearest one.
    """
    global x, y
    dx, dy = DIRS[heading]
    sign = dx or dy
    pos = x if dx else y
    point = pos + sign * offset
    line = round(point / TILE) * TILE
    if abs(line - point) > 8:
        log(f"  no grid line near {point:.1f} - not corrected")
        return
    if dx:
        x = line - sign * offset
    else:
        y = line - sign * offset
    if DEBUG:
        log(f"  {'x' if dx else 'y'} corrected by {line - point:+.1f} cm (line at {line:.1f})")


def square_up_on_line():
    """
    Lab 2: creep forward until BOTH sensors have seen the line; each wheel
    stops on its own. Returns True if both found it.
    """
    set_wheels(CREEP_DPS, CREEP_DPS)
    left_done = right_done = False
    start = time.time()
    first_seen = None
    while not (left_done and right_done):
        update_odometer()
        if not left_done and left_on_line():
            leftmotor.set_dps(0)
            left_done = True
        if not right_done and right_on_line():
            rightmotor.set_dps(0)
            right_done = True
        if (left_done or right_done) and first_seen is None:
            first_seen = time.time()
        if first_seen and time.time() - first_seen > 2.0:
            log(f"  only the {'LEFT' if left_done else 'RIGHT'} sensor saw the line")
            break
        if time.time() - start > 3.0 or bumped():
            log("  no line found while creeping")
            break
        time.sleep(0.01)
    stop_motors()
    update_odometer()
    return left_done and right_done


def correct_on_line(heading):
    """Square up on the line just ahead, then fix heading and x or y."""
    global theta
    if square_up_on_line():
        if DEBUG:
            log(f"  line: heading {theta:.1f} -> {heading}")
        theta = float(heading)
        snap_to_line(heading, COLOR_OFFSET)


# ---------------------------------------------------------------------------
# Driving
# ---------------------------------------------------------------------------
def wall_aim(heading):
    """Lab 1 bang-bang: aim a few degrees away from / toward the side wall."""
    distance = us_sensor.get_cm()
    if not USE_WALL_FOLLOW or not distance or distance >= WALL_THRESHOLD:
        return heading                               # no wall beside us
    if distance < BAND_CENTER - BAND_WIDTH:
        return heading - US_SIDE * WALL_STEER        # too close: steer away
    if distance > BAND_CENTER + BAND_WIDTH:
        return heading + US_SIDE * WALL_STEER        # too far: steer toward
    return heading


def drive_straight(target, heading, backward=False, lines=True):
    """
    Drive along `heading` (0/90/180/270) until x or y reaches `target`.
    Squares up on every grid line it crosses. Returns False on a bump.
    """
    dx, dy = DIRS[heading]
    use_x = dx != 0
    sign = (dx or dy) * (-1 if backward else 1)      # +1: x or y increases
    lines = lines and USE_LINES and not backward
    last_line = None                                 # position of the last line we squared on
    give_up = time.time() + 5 + abs(target - (x if use_x else y)) / 5
    try:
        while time.time() < give_up:
            update_odometer()
            pos = x if use_x else y
            left = (target - pos) * sign             # cm still to go
            if left <= 0:
                return True

            if not backward and bumped():
                log("  BUMP")
                stop_motors()
                time.sleep(0.05)
                update_odometer()
                snap_to_line(heading, BUMPER_OFFSET)  # box faces are on grid lines
                return False

            # Grid line: sensors are `ahead` cm before the next line
            if lines and (last_line is None or abs(pos - last_line) > 8):
                ahead = (-(pos + sign * COLOR_OFFSET) * sign) % TILE
                if (ahead < APPROACH_MARGIN and ahead < left) or left_on_line() or right_on_line():
                    correct_on_line(heading)
                    last_line = x if use_x else y
                    continue

            speed = DRIVE_DPS if left > 6 else SLOW_DPS
            aim = heading if backward else wall_aim(heading)
            steer = max(-50, min(50, HEADING_KP * get_shortest_angle(aim, theta)))
            if backward:
                speed = -speed
            set_wheels(speed + steer, speed - steer)
            time.sleep(0.01)
        log("  move timed out")
        return True
    finally:
        stop_motors()
        time.sleep(0.05)
        update_odometer()


def go_leg(axis, target, lines=True):
    """
    Turn to face along `axis` and drive until x or y = `target`. On a bump,
    back up to the centre of the tile we are on. Returns False on a bump.
    """
    here = x if axis == "x" else y
    if abs(target - here) < 3:
        return True                                  # not worth a turn
    if axis == "x":
        heading = 90 if target > here else 270
    else:
        heading = 0 if target > here else 180
    execute_turn(heading)
    start_tile = tile_at(x, y)
    ok = drive_straight(target, heading, lines=lines)
    if not ok:
        cx, cy = tile_center(tile_at(x, y))
        drive_straight(cx if axis == "x" else cy, heading, backward=True)
    # remember every tile we passed
    tile = start_tile
    while tile != tile_at(x, y) and len(trail) < 500:
        tile = neighbour(tile, heading)
        trail.append(tile)
    return ok


def follow_tiles(tiles):
    """
    Drive through the centres of `tiles`. Each tile must share a row or a
    column with the one before it. Tiles in a straight line are driven in one go.
    """
    tiles = [t for i, t in enumerate(tiles) if i == 0 or t != tiles[i - 1]]
    for i in range(1, len(tiles)):
        a, b = tiles[i - 1], tiles[i]
        c = tiles[i + 1] if i + 1 < len(tiles) else None
        if c and (a[0] == b[0] == c[0] or a[1] == b[1] == c[1]):
            continue                                 # straight through b
        cx, cy = tile_center(b)
        ok = go_leg("y", cy) if a[0] == b[0] else go_leg("x", cx)
        if not ok:
            return False
    return True


# ---------------------------------------------------------------------------
# Grid
# ---------------------------------------------------------------------------
def tile_center(tile):
    return ((tile[0] + 0.5) * TILE, (tile[1] + 0.5) * TILE)


def tile_at(px, py):
    return (math.floor(px / TILE), math.floor(py / TILE))


def in_bounds(tile):
    return MIN_X <= tile[0] <= MAX_X and MIN_Y <= tile[1] <= MAX_Y


def neighbour(tile, heading):
    dx, dy = DIRS[heading % 360]
    return (tile[0] + dx, tile[1] + dy)


def heading_between(a, b):
    for h in DIRS:
        if neighbour(a, h) == tuple(b):
            return h
    raise ValueError(f"{a} and {b} are not next to each other")


def shortest_path(start, goal, boxes=(), only=None):
    """
    Breadth-first search from start to goal around the known boxes (tries
    straight on first). With `only`, use just those tiles.
    """
    queue, seen = deque([[start]]), {start}
    while queue:
        path = queue.popleft()
        if path[-1] == goal:
            return path
        order = list(DIRS)
        if len(path) > 1:
            h = heading_between(path[-2], path[-1])
            order.remove(h)
            order.insert(0, h)
        for h in order:
            n = neighbour(path[-1], h)
            if in_bounds(n) and n not in boxes and n not in seen and (only is None or n in only):
                seen.add(n)
                queue.append(path + [n])
    return None


def street_entrance(s1, s2):
    """The two tiles on each side of the s1-s2 edge: (approach, entry)."""
    (x1, y1), (x2, y2) = s1, s2
    if x1 == x2:
        a, b = (x1 - 1, min(y1, y2)), (x1, min(y1, y2))
    else:
        a, b = (min(x1, x2), y1 - 1), (min(x1, x2), y1)
    if math.hypot(*tile_center(b)) < math.hypot(*tile_center(a)):
        a, b = b, a                                  # approach = closer to the origin
    return a, b


# ---------------------------------------------------------------------------
# Phase 1
# ---------------------------------------------------------------------------
def side_has_wall(tile, facing):
    """Ultrasonic check of the side it faces. The map edge counts as a wall."""
    side = (facing + US_SIDE * 90) % 360
    if not in_bounds(neighbour(tile, side)):
        log(f"  side {side}: map edge -> WALL")
        return True
    distance = read_us()
    wall = distance < WALL_THRESHOLD
    log(f"  side {side}: {distance:.0f} cm -> {'WALL' if wall else 'open'}")
    return wall


def try_move(tile, heading, visited):
    """Drive to the next tile along `heading`. False if it is blocked."""
    nxt = neighbour(tile, heading)
    if not in_bounds(nxt) or nxt in visited:
        return False
    cx, cy = tile_center(nxt)
    return go_leg("y", cy) if heading in (0, 180) else go_leg("x", cx)


def walk_street(approach, heading):
    """
    On `approach` facing the street: map it.
    Returns (street, exit_tile, wrong_side).
    """
    visited = {approach}
    street = []
    if not try_move(approach, heading, visited):
        log("Could not enter the street.")
        return street, None, False
    tile = neighbour(approach, heading)

    while time.time() - START + time_home() < TIME_LIMIT:
        visited.add(tile)
        side = (heading + US_SIDE * 90) % 360        # where the ultrasonic looks
        other = (heading - US_SIDE * 90) % 360
        log(f"Tile {tile}, heading {heading}")

        if side_has_wall(tile, heading):
            if try_move(tile, heading, visited):              # straight on
                street.append({"tile": tile, "walls": {side: True, heading: False, other: True}})
                tile = neighbour(tile, heading)
                continue
            if try_move(tile, other, visited):                # turn away from sensor
                street.append({"tile": tile, "walls": {side: True, heading: True, other: False}})
                tile, heading = neighbour(tile, other), other
                continue
            street.append({"tile": tile, "walls": {side: True, heading: True, other: True}})
            log("Dead end.")
            return street, None, False

        # Sensor side open: turn around and look at the other side
        execute_turn(heading + 180)
        if not side_has_wall(tile, (heading + 180) % 360):
            if not street:
                return street, None, True                     # wrong side of the entrance
            log(f"Left the street at {tile}.")
            return street, tile, False
        street.append({"tile": tile, "walls": {side: False, heading: True, other: True}})
        if not try_move(tile, side, visited):                 # turn toward sensor side
            street[-1]["walls"][side] = True
            log("Dead end.")
            return street, None, False
        tile, heading = neighbour(tile, side), side

    log("Out of time for mapping.")
    return street, None, False


def path_home():
    """Shortest way back to tile (0, 0) using only tiles we already drove on."""
    return shortest_path(tile_at(x, y), (0, 0), only=set(trail) | {(0, 0)}) or [tile_at(x, y)]


def time_home():
    """Rough time (s) to drive path_home(): ~13 cm/s plus ~3 s per turn."""
    path = path_home()
    turns = sum(1 for a, b, c in zip(path, path[1:], path[2:])
                if heading_between(a, b) != heading_between(b, c))
    return len(path) * TILE / 13 + 3 * turns + 8        # + 8 s for the last bit to the origin


def go_to_street(approach, entry):
    """Shortest path to the approach tile. A bump = a box: remember it and replan."""
    boxes = {entry}                                  # don't drive through the street
    for _ in range(6):
        if time.time() - START + time_home() > TIME_LIMIT - 20:
            return False                             # keep time to map something
        here = tile_at(x, y)
        path = shortest_path(here, approach, boxes)
        if path is None:
            return False
        log(f"Path to the street: {path}")
        if follow_tiles(path):
            return True
        box = neighbour(tile_at(x, y), round(theta / 90) % 4 * 90)
        log(f"  box at {box}")
        boxes.add(box)
    return False


def go_home():
    """Drive back to tile (0, 0) over known tiles, then to the origin facing +y."""
    log(f"Going home (estimate {time_home():.0f} s): {path_home()}")
    follow_tiles(path_home())
    go_leg("y", 0)
    go_leg("x", 0, lines=False)                      # along the y = 0 line: no lines
    execute_turn(0)
    log("Home")


def run_phase1(s1, s2, d1, d2):
    global START
    START = time.time()
    approach, entry = street_entrance(s1, s2)
    heading = heading_between(approach, entry)
    log(f"Approach {approach}, entry {entry}, heading {heading}")

    # Origin -> centre of tile (0, 0). The first leg runs along the x = 0 line.
    go_leg("y", TILE / 2, lines=False)
    go_leg("x", TILE / 2)
    trail[:] = [(0, 0)]

    street, exit_tile = [], None
    if go_to_street(approach, entry):
        execute_turn(heading)
        street, exit_tile, wrong_side = walk_street(approach, heading)
        if wrong_side:
            # We are on `entry`; the street is behind us, past `approach`
            log("Street is on the other side - swapping.")
            approach, entry, heading = entry, approach, (heading + 180) % 360
            execute_turn(heading)
            street, exit_tile, _ = walk_street(approach, heading)
    else:
        log("Could not reach the approach tile.")
    go_home()

    street_map = {
        "s1": list(s1), "s2": list(s2), "d1": list(d1), "d2": list(d2),
        "approach_tile": list(approach),
        "entry_tile": list(entry),
        "entry_heading": heading,
        "street": [{"tile": list(s["tile"]),
                    "walls": {str(h): w for h, w in sorted(s["walls"].items())}}
                   for s in street],
        "exit_tile": list(exit_tile) if exit_tile else None,
        "street_length_tiles": len(street),
    }
    with open(MAP_FILE, "w") as f:
        json.dump(street_map, f, indent=2)
    log(f"Street tiles: {[s['tile'] for s in street]}")
    log(f"Exit tile: {exit_tile}")
    log(f"Phase 1 time: {time.time() - START:.1f} s")
    return street_map


# ---------------------------------------------------------------------------
# Tests: run one piece at a time (robot in the centre of a tile, facing +y)
# ---------------------------------------------------------------------------
def run_test(name, arg):
    global x, y
    x, y = tile_center((0, 0))           # so the grid lines are where the code expects
    if name == "sensors":
        while True:
            print(f"L={left_value()} ({'LINE' if left_on_line() else 'floor'}) | "
                  f"R={right_value()} ({'LINE' if right_on_line() else 'floor'}) | "
                  f"US={us_sensor.get_cm()} | touch={bumped()}")
            time.sleep(0.2)
    elif name == "turn":
        execute_turn(float(arg or 90))
        log("turn done")
    elif name in ("drive", "nolines"):
        tiles = int(arg or 1)
        log(f"driving {tiles} tile(s), lines {'ON' if name == 'drive' else 'OFF'}")
        drive_straight(y + tiles * TILE, 0, lines=(name == "drive"))
        log(f"done - measure: the robot should be {tiles * TILE:.1f} cm ahead, facing straight")
    elif name == "wall":
        log(f"side wall check: {read_us():.1f} cm "
            f"(wall if < {WALL_THRESHOLD:.1f}, centred = {BAND_CENTER:.1f})")
    elif name == "square":
        start = (x, y)
        for h, (tx, ty) in zip((0, 90, 180, 270), ((x, y + TILE), (x + TILE, y + TILE),
                                                   (x + TILE, y), (x, y))):
            execute_turn(h)
            drive_straight(ty if h in (0, 180) else tx, h)
        execute_turn(0)
        log(f"square done - odometry error from start: "
            f"{x - start[0]:+.1f}, {y - start[1]:+.1f} cm. Measure the real error too.")
    else:
        sys.exit(f"Unknown test '{name}'. See the top of this file.")


def parse_points(args):
    if not args:
        args = [input(f"{name} (x,y): ") for name in ("s1", "s2", "d1", "d2")]
    nums = [int(n) for n in re.findall(r"-?\d+", " ".join(args))]
    if len(nums) != 8:
        sys.exit("Expected 4 points: s1 s2 d1 d2 (each as x,y)")
    return tuple(tuple(nums[i:i + 2]) for i in range(0, 8, 2))


if __name__ == "__main__":
    try:
        args = sys.argv[1:]
        if args and args[0].isalpha():
            run_test(args[0], args[1] if len(args) > 1 else None)
        else:
            run_phase1(*parse_points(args))
    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        stop_motors()
        reset_brick()
