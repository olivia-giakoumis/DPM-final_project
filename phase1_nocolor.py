"""
ECSE 211 Final Project - Phase 1 (mapping), WITHOUT colour sensors.

1. Go from the origin to the approach tile (y first, then x; x first if blocked).
2. Walk the street one tile at a time. At each tile centre:
     ultrasonic side wall -> go forward; bump -> go to the other side; bump -> dead end
     ultrasonic side open -> turn around: other side wall -> turn toward the open side
                                          other side open -> we left the street
3. Retrace the tiles home, face +y, save street_map.json.

While driving, Lab 1 bang-bang keeps the side wall at ~7 cm. Position comes from
odometry only, corrected when the bumper touches a box (box faces are on grid lines).

Run: python3 phase1_simple.py 1,3 1,2 2,-1 3,-1   (s1 s2 d1 d2)
Heading: 0 = +y, 90 = +x, clockwise. Tile (i, j) has its lower-left corner at (i, j).
"""
from utils.brick import Motor, EV3UltrasonicSensor, TouchSensor, reset_brick, wait_ready_sensors
import json, math, re, sys, time

RADIUS, TRACK_WIDTH, TILE = 2.13, 14.5, 30.48
BUMPER_OFFSET = 14.0     # axle -> touch sensor (cm)
US_SIDE = -1             # ultrasonic on the left (-1) or right (+1)
STREET = 32.0            # measured street width, box face to box face (cm)
US_FACE = 7.5 + 5        # robot centre -> ultrasonic face, sideways: half the 15 cm body + 5 cm (cm)
BAND = STREET / 2 - US_FACE          # side reading when centred: 3.5 cm
WALL = BAND + STREET / 2             # halfway between a wall (3.5) and an open side (~35.5): 19.5 cm
DRIVE_DPS = 100          # driving speed
TURN_DPS = 60            # turning speed (half of this for the last 15 degrees)
ENTRY_CLEARANCE = 6      # cm: turn toward the entrance this far back from the approach tile centre,
                         # so the front clears the entrance corners (set 0 if there is a wall behind)
WALL_GAIN = 3            # degrees of steering per cm away from BAND (max 10)
TIME_LIMIT = 108         # s
MAP_FILE = "street_map.json"
DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}

left_motor, right_motor = Motor("A"), Motor("B")
us, touch = EV3UltrasonicSensor(3), TouchSensor(4)
wait_ready_sensors(True)                         # prints each port, so you can see which one hangs
left_motor.reset_encoder()
right_motor.reset_encoder()

x = y = theta = 0.0
prev_l = prev_r = 0
trail = []               # tiles we drove to, in order (to retrace home)


def center(t): return ((t[0] + 0.5) * TILE, (t[1] + 0.5) * TILE)       # tile -> its centre in cm
def step(t, h): return (t[0] + DIRS[h][0], t[1] + DIRS[h][1])          # next tile in direction h
def on_map(t): return -1 <= t[0] <= 7 and -1 <= t[1] <= 3
def tile_here(): return (math.floor(x / TILE), math.floor(y / TILE))
def angle_to(target): return (target - theta + 180) % 360 - 180       # signed turn to reach target


def wheels(l, r):        # positive = forward (the motors are mounted backwards)
    left_motor.set_dps(-l)
    right_motor.set_dps(-r)


def update_odometer():   # lab 3
    global x, y, theta, prev_l, prev_r
    l, r = -left_motor.get_encoder(), -right_motor.get_encoder()
    dl, dr = (l - prev_l) * math.pi * RADIUS / 180, (r - prev_r) * math.pi * RADIUS / 180
    prev_l, prev_r = l, r
    dtheta = (dl - dr) / TRACK_WIDTH
    mid = math.radians(theta) + dtheta / 2
    x += (dl + dr) / 2 * math.sin(mid)
    y += (dl + dr) / 2 * math.cos(mid)
    theta = (theta + math.degrees(dtheta)) % 360


def turn(target):        # lab 4: turn in place, slower near the target
    end, backoffs = time.time() + 3 + abs(angle_to(target)) / 8, 0     # allow at least 8 deg/s
    while abs(angle_to(target)) > 1.5:
        if time.time() > end:
            print("  turn timed out")
            break
        if touch.is_pressed() and backoffs < 3:     # the front caught a box: back off a bit
            backoffs += 1
            wheels(-100, -100)
            time.sleep(0.3)
        e = angle_to(target)
        s = TURN_DPS if abs(e) > 15 else TURN_DPS / 2
        wheels(s, -s) if e > 0 else wheels(-s, s)
        time.sleep(0.01)
        update_odometer()
    wheels(0, 0)
    time.sleep(0.1)
    update_odometer()


def snap(heading, offset):
    """A point `offset` cm ahead of the axle is on a grid line: move x or y so it is exactly on it."""
    global x, y
    dx, dy = DIRS[heading]
    point = (x if dx else y) + (dx + dy) * offset
    error = round(point / TILE) * TILE - point
    if abs(error) < 8:                       # no line that close: don't trust it
        if dx:
            x += error
        else:
            y += error


def drive(target, heading, backward=False):
    """Drive along `heading` until x or y = target. Returns False on a bump."""
    use_x = heading in (90, 270)
    sign = (1 if heading in (0, 90) else -1) * (-1 if backward else 1)   # +1: x or y goes up
    end = time.time() + 5 + abs(target - (x if use_x else y)) / 2
    ok = True
    last_print = 0
    while time.time() < end:
        update_odometer()
        pos = x if use_x else y
        left = (target - pos) * sign         # cm still to go
        if left <= 0:
            break
        if not backward and touch.is_pressed():
            print(f"  bump at x={x:.1f} y={y:.1f}")
            ok = False
            break

        # Lab 1 wall following: steer toward the side wall if too far, away if too close
        aim = heading
        d = None if backward else us.get_cm()
        if d and d < WALL:
            aim += US_SIDE * max(-10, min(10, WALL_GAIN * (d - BAND)))
        if time.time() - last_print > 0.25:
            print(f"    x={x:6.1f} y={y:6.1f} th={theta:5.1f} | US={d} touch={touch.is_pressed()} aim={aim:.0f}")
            last_print = time.time()
        speed = DRIVE_DPS * (-1 if backward else 1)
        steer = max(-50, min(50, 5 * angle_to(aim)))
        wheels(speed + steer, speed - steer)
        time.sleep(0.01)
    else:
        print("  drive timed out")
    wheels(0, 0)
    time.sleep(0.05)
    update_odometer()
    if not ok:
        snap(heading, BUMPER_OFFSET - (STREET - TILE) / 2)    # the box face is just past a grid line
    return ok


def go(tile, point=None):
    """Turn and drive to the centre of `tile` (or to `point` in cm, same row or column).
    On a bump, back up and return False."""
    cx, cy = point or center(tile)
    use_x = abs(cx - x) > abs(cy - y)
    target = cx if use_x else cy
    if abs(target - (x if use_x else y)) < 3:
        return True                          # already there
    heading = (90 if cx > x else 270) if use_x else (0 if cy > y else 180)
    turn(heading)
    ok = drive(target, heading)
    if not ok:
        drive(center(tile_here())[0 if use_x else 1], heading, backward=True)    # back to a tile centre
    if tile_here() != trail[-1]:             # a tile twice in a row would break go_back()
        trail.append(tile_here())
    return ok


def side_wall(tile, facing):
    """Is there a box on the ultrasonic's side of `tile`? Median of 5 readings. The map edge counts."""
    side = (facing + US_SIDE * 90) % 360
    if not on_map(step(tile, side)):
        return True
    readings = []
    for _ in range(5):
        d = us.get_cm()
        if d and d < 255:
            readings.append(d)
        time.sleep(0.03)
    d = sorted(readings)[len(readings) // 2] if readings else 255
    print(f"  tile {tile} side {side}: readings {readings} -> {d:.0f} cm -> {'WALL' if d < WALL else 'open'}")
    return d < WALL


def go_back():
    """Retrace the trail to its first tile, without stopping on tiles we drive straight through."""
    path = trail[::-1]
    for i in range(1, len(path)):
        a, b, c = path[i - 1], path[i], path[i + 1] if i + 1 < len(path) else None
        if not (c and (a[0] == b[0] == c[0] or a[1] == b[1] == c[1])):
            go(b)


def run_phase1(s1, s2, d1, d2):
    start = time.time()

    # The two tiles beside the s1-s2 edge; the approach tile is the one closer to the origin
    (x1, y1), (x2, y2) = s1, s2
    assert abs(x1 - x2) + abs(y1 - y2) == 1, "s1 and s2 must be next to each other"
    if x1 == x2:                             # vertical edge: tiles left and right of it
        a, b = (x1 - 1, min(y1, y2)), (x1, min(y1, y2))
    else:                                    # horizontal edge: tiles below and above it
        a, b = (min(x1, x2), y1 - 1), (min(x1, x2), y1)
    assert on_map(a) and on_map(b), "the street entrance must be inside the map"
    # Guess: the street is toward the middle of the map, so the approach tile is the one
    # farther from the map centre (tiles x -1..7, y -1..3 -> centre at (3.5, 1.5) tiles).
    # e.g. s1=(1,3) s2=(2,3): approach (1,3), entry (1,2); s1=(1,3) s2=(1,2): approach (0,2), entry (1,2).
    # If the guess is wrong (we bump trying to reach it, or the entry tile has no walls) we swap.
    def from_middle(t): return math.hypot(t[0] + 0.5 - 3.5, t[1] + 0.5 - 1.5)
    guesses = [(a, b), (b, a)] if from_middle(a) >= from_middle(b) else [(b, a), (a, b)]

    def reach(t, e):     # from the centre of (0, 0): y first; if blocked, x first
        # Stop ENTRY_CLEARANCE cm back from t's centre (away from the entry tile e), so the turn
        # into the street happens with room to spare. That shift is along the entry direction,
        # so we still drive straight down the middle of the street afterwards.
        px = center(t)[0] - (e[0] - t[0]) * ENTRY_CLEARANCE
        py = center(t)[1] - (e[1] - t[1]) * ENTRY_CLEARANCE
        for corner in ((center((0, 0))[0], py), (px, center((0, 0))[1])):
            if go(None, corner) and go(t, (px, py)):
                return True
            go_back()
            trail[:] = [(0, 0)]
        return False

    # Origin -> centre of tile (0, 0) -> approach tile
    drive(TILE / 2, 0)
    turn(90)
    drive(TILE / 2, 90)
    trail[:] = [(0, 0)]
    reached = False
    for approach, entry in guesses:
        print(f"trying approach {approach} -> entry {entry}")
        if reach(approach, entry):
            reached = True
            break
        print(f"  could not reach {approach}: the street must be on the other side")
    entry_heading = heading = next(h for h in DIRS if step(approach, h) == entry)
    print(f"approach {approach}, entry {entry}, heading {heading}")

    # Map the street
    street, exit_tile, visited = [], None, {approach}
    swapped = approach != guesses[0][0]      # already tried the other side
    tile = entry if reached and go(entry) else None
    if not tile:
        print("could not reach the street")
    home_per_tile = TILE / (DRIVE_DPS * math.pi * RADIUS / 180) + 5      # s: drive one tile + a turn
    while tile and time.time() - start + home_per_tile * len(trail) + 10 < TIME_LIMIT:
        visited.add(tile)
        side, other = (heading + US_SIDE * 90) % 360, (heading - US_SIDE * 90) % 360
        walls = {side: True, heading: True, other: True}       # set to False for the way we leave
        street.append({"tile": tile, "walls": walls})
        if side_wall(tile, heading):
            ways = [heading, other]          # straight on, else away from the sensor
        else:
            turn(heading + 180)              # look at the other side
            if not side_wall(tile, (heading + 180) % 360):
                street.pop()                 # open on both sides: we left the street
                if not street and not swapped:
                    # The very first tile is open: we guessed the wrong side of s1-s2, and the
                    # street starts at the tile we came from. Go back into it and map from there.
                    print(f"{tile} is open: the street is on the other side of the entrance")
                    swapped = True
                    approach, entry = entry, approach
                    entry_heading = heading = (heading + 180) % 360
                    visited = {approach}
                    if go(entry):
                        tile = entry
                        continue
                    print("could not reach the street")
                    break
                exit_tile = tile if street else None
                print(f"left the street at {tile}")
                break
            ways = [side]                    # the street turns toward the sensor
        for h in ways:
            if on_map(step(tile, h)) and step(tile, h) not in visited and go(step(tile, h)):
                walls[h] = False
                tile, heading = step(tile, h), h
                break
        else:                                # every way is blocked
            print("dead end")
            break
    else:
        if tile:
            print("out of time: going home")

    # Home: retrace to tile (0, 0), then to the origin and face +y
    go_back()
    turn(180)
    drive(0, 180)
    turn(270)
    drive(0, 270)
    turn(0)

    street_map = {"s1": list(s1), "s2": list(s2), "d1": list(d1), "d2": list(d2),
                  "approach_tile": list(approach), "entry_tile": list(entry), "entry_heading": entry_heading,
                  "street": [{"tile": list(s["tile"]), "walls": {str(h): w for h, w in sorted(s["walls"].items())}}
                             for s in street],
                  "exit_tile": list(exit_tile) if exit_tile else None, "street_length_tiles": len(street)}
    with open(MAP_FILE, "w") as f:
        json.dump(street_map, f, indent=2)
    print(f"street {[s['tile'] for s in street]}, exit {exit_tile}, time {time.time() - start:.1f} s")
    return street_map


if __name__ == "__main__":
    try:
        args = " ".join(sys.argv[1:]) or " ".join(input(f"{p} (x,y): ") for p in ("s1", "s2", "d1", "d2"))
        n = [int(v) for v in re.findall(r"-?\d+", args)]
        if len(n) != 8:
            sys.exit("need 4 points: s1 s2 d1 d2, e.g. 1,3 1,2 2,-1 3,-1")
        run_phase1((n[0], n[1]), (n[2], n[3]), (n[4], n[5]), (n[6], n[7]))
    except KeyboardInterrupt:
        print("stopped")
    finally:
        wheels(0, 0)
        reset_brick()
