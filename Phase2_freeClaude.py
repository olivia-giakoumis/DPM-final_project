"""
ECSE 211 Final Project - Phase 2 (snow removal).

Uses street_map.json from Phase 1. Two colour sensors square the robot up on EVERY black grid
line it crosses (both sensors on the line => heading snapped to the axis, position snapped to the
line), so odometry error never builds up and the robot stays centred in the lane.

Per trip:  origin/drop-off -> street entrance -> (conveyor on) drive the street -> drop-off tile ->
           turn the door side toward the bucket -> open door (4th motor) -> close door.
Trips repeat while time allows; at the end the robot returns to the origin facing +y.

Run: python3 phase2_snow_removal.py 1,3 1,2 2,-1 3,-1      (s1 s2 d1 d2, same as Phase 1)

Heading: 0 = +y, 90 = +x, clockwise. Tile (i, j) has its lower-left corner at (i, j).
Grid: x tiles -1..7, y tiles -1..3 (9 x 5 tiles).
"""
from utils.brick import (Motor, EV3UltrasonicSensor, EV3ColorSensor,
                         reset_brick, wait_ready_sensors)
import heapq, json, math, re, sys, time

# ------------------------------------------------------------------ HARDWARE (CHECK THESE)
PORT_LEFT, PORT_RIGHT = "A", "B"        # drive motors (mounted backwards, like Phase 1)
PORT_CONVEYOR, PORT_DOOR = "C", "D"     # front conveyor belt, deposit-box door
PORT_CS_LEFT, PORT_CS_RIGHT = 1, 2      # colour sensors, left / right of the robot
PORT_US = 3                             # ultrasonic (same as Phase 1)
US_SIDE = -1                            # ultrasonic on the left (-1) or right (+1)

RADIUS, TRACK_WIDTH, TILE = 2.13, 14.5, 30.48
SENSOR_AHEAD = 8.0       # cm: axle -> colour sensors, MEASURE THIS
LINE_WIDTH = 1.9         # cm: black tape width
LINE_WINDOW = 4.0        # cm: only look for a line this close to where odometry expects it
BLACK_RATIO = 0.45       # black if brightness < ratio * floor brightness (measured at start)
BLACK_FIXED = 40         # fallback threshold if the floor reading failed

CONVEYOR_DPS = 360       # belt speed; flip the sign if the belt runs the wrong way
DOOR_OPEN_DEG = 90       # door rotation (flip the sign if it opens the wrong way). Closed = start position = 0
DOOR_DPS = 120
DUMP_TIME = 2.0          # s the door stays open
DUMP_WIGGLES = 1         # extra door taps to shake loose stuck pom-poms (0 = none)
DOOR_AT_REAR = True      # True: door/box end is the back of the robot; False: it is the front
DEPOSIT_BACKUP = 8.0     # cm beyond the drop-off tile centre, toward the table edge, before opening

# ------------------------------------------------------------------ SPEEDS / TIMING
DRIVE_DPS = 320          # transit speed (Phase 1's 100 is far too slow for 2 minutes)
STREET_DPS = 220         # while the conveyor is collecting
SQUARE_DPS = 150         # speed while searching for a line
DEPOSIT_DPS = 100
TURN_DPS = 160           # half of this for the last 15 degrees
TURN_COST = 0.6          # planner: cost of a 90 degree turn, in tiles
TIME_LIMIT = 120         # s
MARGIN = 8               # s kept in reserve
SEC_PER_TILE_GUESS = 3.5

# ------------------------------------------------------------------ STREET GEOMETRY (from Phase 1)
STREET = 32.0
US_FACE = 7.5 + 5
BAND = STREET / 2 - US_FACE
WALL = BAND + STREET / 2
WALL_GAIN = 3
USE_WALL_FOLLOW = True   # ultrasonic bang-bang on a mapped side wall inside the street

MAP_FILE = "street_map.json"
DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}

left_motor, right_motor = Motor(PORT_LEFT), Motor(PORT_RIGHT)
conveyor, door_motor = Motor(PORT_CONVEYOR), Motor(PORT_DOOR)
left_cs, right_cs = EV3ColorSensor(PORT_CS_LEFT), EV3ColorSensor(PORT_CS_RIGHT)
us = EV3UltrasonicSensor(PORT_US)
wait_ready_sensors(True)
for m in (left_motor, right_motor, door_motor):
    m.reset_encoder()                    # the door must be CLOSED when the program starts

x = y = theta = 0.0
prev_l = prev_r = 0
floor = [None, None]
blocked, walls = set(), {}
tiles_driven, tile_secs = 0, 0.0
cur = (0, 0)
t_start = time.time()


# ================================================================== basics (from Phase 1)
def center(t): return ((t[0] + 0.5) * TILE, (t[1] + 0.5) * TILE)
def step(t, h): return (t[0] + DIRS[h][0], t[1] + DIRS[h][1])
def on_map(t): return -1 <= t[0] <= 7 and -1 <= t[1] <= 3
def angle_to(target): return (target - theta + 180) % 360 - 180
def axis_pos(h): return x if h in (90, 270) else y
def axis_sign(h): return 1 if h in (0, 90) else -1
def heading_now(): return int(round(theta / 90.0)) % 4 * 90
def left(): return TIME_LIMIT - (time.time() - t_start)
def sec_per_tile(): return tile_secs / tiles_driven if tiles_driven >= 3 else SEC_PER_TILE_GUESS
c

def dir_of(a, b):
    for h in DIRS:
        if step(a, h) == b:
            return h
    raise ValueError(f"{a} and {b} are not neighbours")


def tile_boundary(tile, h):
    """The grid line (cm) crossed when leaving tile in direction h."""
    return {0: (tile[1] + 1) * TILE, 180: tile[1] * TILE,
            90: (tile[0] + 1) * TILE, 270: tile[0] * TILE}[h]


def wheels(l, r):        # positive = forward (motors are mounted backwards)
    left_motor.set_dps(-l)
    right_motor.set_dps(-r)


def update_odometer():
    global x, y, theta, prev_l, prev_r
    l, r = -left_motor.get_encoder(), -right_motor.get_encoder()
    dl, dr = (l - prev_l) * math.pi * RADIUS / 180, (r - prev_r) * math.pi * RADIUS / 180
    prev_l, prev_r = l, r
    dtheta = (dl - dr) / TRACK_WIDTH
    mid = math.radians(theta) + dtheta / 2
    x += (dl + dr) / 2 * math.sin(mid)
    y += (dl + dr) / 2 * math.cos(mid)
    theta = (theta + math.degrees(dtheta)) % 360


def turn(target):
    """Turn in place, slower near the target."""
    end = time.time() + 3 + abs(angle_to(target)) / 8
    while abs(angle_to(target)) > 1.5:
        if time.time() > end:
            print("  turn timed out")
            break
        e = angle_to(target)
        s = TURN_DPS if abs(e) > 15 else TURN_DPS / 2
        wheels(s, -s) if e > 0 else wheels(-s, s)
        time.sleep(0.01)
        update_odometer()
    wheels(0, 0)
    time.sleep(0.1)
    update_odometer()


# ================================================================== colour sensors

# calibrate() sets the baseline, lum() fetches the brightness number, and black(i) makes the black-or-not call.

def lum(cs):
    try:
        rgb = cs.get_rgb()
    except Exception:
        return None
    if not rgb or None in rgb:
        return None
    return sum(rgb) / len(rgb)


def calibrate():
    """Floor brightness under each sensor (the robot starts on plain floor)."""
    for i, cs in enumerate((left_cs, right_cs)):
        vals = []
        for _ in range(15):
            v = lum(cs)
            if v:
                vals.append(v)
            time.sleep(0.03)
        floor[i] = sorted(vals)[len(vals) // 2] if vals else None
    print(f"floor brightness L={floor[0]} R={floor[1]}")
    if any(f is None or f < 2 * BLACK_FIXED for f in floor):
        print("  WARNING: floor reading looks wrong (sensor on a line? not connected?)")


def black(i):
    v = lum((left_cs, right_cs)[i])
    if v is None:
        return False
    limit = floor[i] * BLACK_RATIO if floor[i] else BLACK_FIXED
    return v < limit


# ================================================================== driving
def drive_to(target, heading, speed=None, backward=False, follow=False, stop=True):
    """Drive along heading until x or y reaches target, holding the heading."""
    speed = speed or DRIVE_DPS
    sign = axis_sign(heading) * (-1 if backward else 1)
    end = time.time() + 4 + abs(target - axis_pos(heading)) / 3
    while time.time() < end:
        update_odometer()
        if (target - axis_pos(heading)) * sign <= 0:
            break
        aim = heading
        if follow and not backward:               # Phase 1 wall following on a mapped side wall
            d = us.get_cm()
            if d and d < WALL:
                aim += US_SIDE * max(-10, min(10, WALL_GAIN * (d - BAND)))
        steer = max(-60, min(60, 5 * angle_to(aim)))
        v = -speed if backward else speed
        wheels(v + steer, v - steer)
        time.sleep(0.01)
    else:
        print("  drive timed out")
    if stop:
        wheels(0, 0)
        time.sleep(0.05)
        update_odometer()


def square_on_line(heading, line):
    """Creep forward; each wheel stops when ITS sensor sees black. When both are on the line the
    robot is perpendicular to it: snap theta to the heading and the axle to the line."""
    global x, y, theta
    sign = axis_sign(heading)
    expect = line - sign * (LINE_WIDTH / 2 + SENSOR_AHEAD)   # axle position when sensors reach the line's near edge
    hit, seen = [False, False], [0, 0]
    end = time.time() + 4
    while time.time() < end:
        update_odometer()
        pos = axis_pos(heading)
        for i in (0, 1):
            if not hit[i]:
                seen[i] = seen[i] + 1 if black(i) else 0     # 2 samples in a row: ignore glitches
                hit[i] = seen[i] >= 2
        if hit[0] and hit[1]:
            break
        if (pos - expect) * sign > LINE_WINDOW:               # drove past where the line should be
            break
        steer = 0 if any(hit) else max(-30, min(30, 5 * angle_to(heading)))
        wheels(0 if hit[0] else SQUARE_DPS + steer, 0 if hit[1] else SQUARE_DPS - steer)
        time.sleep(0.01)
    wheels(0, 0)
    time.sleep(0.05)
    update_odometer()
    if any(hit):
        if heading in (90, 270):
            x = expect
        else:
            y = expect
    if all(hit):
        theta = float(heading)
        return True
    print(f"  line at {line:.1f} not squared (hit={hit}); trusting odometry")
    turn(heading)
    return False


def seek_line(heading, line, speed=None, follow=False):
    """Drive up to the window around a line at speed, then square up on it."""
    sign = axis_sign(heading)
    drive_to(line - sign * (SENSOR_AHEAD + LINE_WIDTH / 2 + LINE_WINDOW),
             heading, speed, follow=follow, stop=False)
    return square_on_line(heading, line)


def run(heading, tile, n, follow=False, speed=None):
    """From the centre of `tile`, drive n tiles along heading, squaring on each of the n grid
    lines crossed, and stop on the centre of the n-th tile."""
    global tiles_driven, tile_secs
    t0 = time.time()
    turn(heading)
    sign = axis_sign(heading)
    first = tile_boundary(tile, heading)
    for k in range(n):
        line = first + sign * k * TILE
        seek_line(heading, line, speed, follow)
    drive_to(line + sign * TILE / 2, heading, speed, follow=follow)
    tiles_driven += n
    tile_secs += time.time() - t0


def move_path(path, follow=False, speed=None):
    """Follow a list of neighbouring tiles starting at the current tile; straight stretches
    are driven as one run (no stop on the tiles in between, only at each line)."""
    global cur
    i = 0
    while i < len(path) - 1:
        h = dir_of(path[i], path[i + 1])
        j = i + 1
        while j < len(path) - 1 and dir_of(path[j], path[j + 1]) == h:
            j += 1
        run(h, path[i], j - i, follow, speed)
        cur = path[j]
        i = j


# ================================================================== planning (uses the Phase 1 map)
def plan(src, dst, h0):
    """Cheapest tile path avoiding boxes and the street interior. Returns (cost, [tiles]) or None."""
    if src == dst:
        return 0, [src]
    best, prev = {(src, h0): 0}, {}
    pq, n = [(0, 0, src, h0)], 0
    while pq:
        c, _, t, h = heapq.heappop(pq)
        if c > best.get((t, h), 1e9):
            continue
        if t == dst:
            path, s = [t], (t, h)
            while s in prev:
                s = prev[s]
                path.append(s[0])
            return c, path[::-1]
        for nh in DIRS:
            nt = step(t, nh)
            if not on_map(nt) or (nt in blocked and nt != dst):
                continue
            nc = c + 1 + TURN_COST * abs((nh - h + 180) % 360 - 180) / 90
            if nc < best.get((nt, nh), 1e9):
                best[(nt, nh)] = nc
                prev[(nt, nh)] = (t, h)
                n += 1
                heapq.heappush(pq, (nc, n, nt, nh))
    return None


def wall_follow(a, b, h):
    side = (h + US_SIDE * 90) % 360
    return USE_WALL_FOLLOW and all(walls.get(t, {}).get(side, False) for t in (a, b))


def drop_geometry(d1, d2):
    """Table-edge tile next to the bucket, and the heading that points out over the edge."""
    (x1, y1), (x2, y2) = d1, d2
    if y1 == y2 and y1 <= -1:
        tile, out = (min(x1, x2), -1), 180
    elif y1 == y2 and y1 >= 4:
        tile, out = (min(x1, x2), 3), 0
    elif x1 == x2 and x1 <= -1:
        tile, out = (-1, min(y1, y2)), 270
    elif x1 == x2 and x1 >= 8:
        tile, out = (7, min(y1, y2)), 90
    else:
        raise ValueError("d1 and d2 must be two neighbouring points on the map edge")
    assert on_map(tile), "drop-off tile is outside the map"
    return tile, out


# ================================================================== conveyor / door
def door_goto(deg):
    end = time.time() + 4
    while time.time() < end:
        err = deg - door_motor.get_encoder()
        if abs(err) <= 4:
            break
        door_motor.set_dps(DOOR_DPS if err > 0 else -DOOR_DPS)
        time.sleep(0.01)
    door_motor.set_dps(0)


def dump():
    conveyor.set_dps(0)
    door_goto(DOOR_OPEN_DEG)
    time.sleep(DUMP_TIME)
    for _ in range(DUMP_WIGGLES):
        door_goto(DOOR_OPEN_DEG * 0.6)
        door_goto(DOOR_OPEN_DEG)
        time.sleep(0.5)
    door_goto(0)


def deposit(edge_tile, out):
    """Arrive on the drop-off tile, put the door end over the table edge, open, close."""
    if edge_tile != cur:
        res = plan(cur, edge_tile, heading_now())
        if not res:
            print("no path to the drop-off tile")
            return False
        move_path(res[1])
    inward = (out + 180) % 360
    face = inward if DOOR_AT_REAR else out
    turn(face)
    cx, cy = center(edge_tile)
    centre_axis = cx if out in (90, 270) else cy
    target = centre_axis + axis_sign(out) * DEPOSIT_BACKUP
    drive_to(target, face, DEPOSIT_DPS, backward=DOOR_AT_REAR)
    dump()
    drive_to(centre_axis, inward if DOOR_AT_REAR else inward, DEPOSIT_DPS)   # back to the tile centre
    return True


# ================================================================== trips
def pick_lane(street_tiles, approach, exit_tile, drop):
    """Choose which end of the street to enter. Returns the list of tiles to drive, or None."""
    if exit_tile:
        lanes = [[approach] + street_tiles + [exit_tile],
                 [exit_tile] + street_tiles[::-1] + [approach]]
    else:   # dead end: in and back out the same way (U-turn on the last tile)
        lanes = [[approach] + street_tiles + street_tiles[-2::-1] + [approach]]
    best = None
    for lane in lanes:
        a, b = plan(cur, lane[0], heading_now()), plan(lane[-1], drop, 0)
        if a and b:
            cost = a[0] + len(lane) - 1 + b[0]
            if not best or cost < best[0]:
                best = (cost, lane, a[1])
    return best


def collect_and_deposit(street_tiles, approach, exit_tile, drop, out):
    choice = pick_lane(street_tiles, approach, exit_tile, drop)
    if not choice:
        print("no usable route to the street")
        return False
    _, lane, route = choice
    print(f"lane {lane[0]} -> {lane[-1]}")
    move_path(route)
    conveyor.set_dps(CONVEYOR_DPS)                    # belt on before we enter
    for a, b in zip(lane, lane[1:]):
        h = dir_of(a, b)
        move_path([a, b], follow=wall_follow(a, b, h), speed=STREET_DPS)
    return deposit(drop, out)


def go_home():
    """Back to tile (0, 0), then onto the origin point using the two border lines, facing +y."""
    conveyor.set_dps(0)
    res = plan(cur, (0, 0), heading_now())
    if res:
        move_path(res[1])
    for h in (180, 270):
        turn(h)
        seek_line(h, 0.0)
        drive_to(0.0, h)
    turn(0)


def run_phase2(s1, s2, d1, d2):
    global blocked, walls, t_start, cur
    with open(MAP_FILE) as f:
        m = json.load(f)
    if (tuple(m["s1"]), tuple(m["s2"])) != (tuple(s1), tuple(s2)):
        sys.exit(f"{MAP_FILE} was made for s1={m['s1']} s2={m['s2']}, not {s1} {s2}: run Phase 1 again")
    approach, exit_tile = tuple(m["approach_tile"]), tuple(m["exit_tile"]) if m["exit_tile"] else None
    street_tiles = [tuple(s["tile"]) for s in m["street"]]
    if not street_tiles:
        sys.exit("the map has no street tiles")
    walls = {tuple(s["tile"]): {int(h): w for h, w in s["walls"].items()} for s in m["street"]}
    boxes = {step(t, h) for t, wd in walls.items() for h, w in wd.items() if w}
    blocked = boxes | set(street_tiles)               # plan around the boxes; the street is driven explicitly
    drop, out = drop_geometry(d1, d2)
    print(f"street {street_tiles}, approach {approach}, exit {exit_tile}, drop-off tile {drop} (out={out})")

    calibrate()
    t_start = time.time()

    # origin -> centre of tile (0, 0) (same opening as Phase 1)
    drive_to(TILE / 2, 0)
    turn(90)
    drive_to(TILE / 2, 90)
    cur = (0, 0)

    trips = 0
    while True:
        t_trip = time.time()
        if not collect_and_deposit(street_tiles, approach, exit_tile, drop, out):
            break
        trips += 1
        trip_s = time.time() - t_trip
        home = plan(cur, (0, 0), heading_now())
        home_s = (home[0] if home else 8) * sec_per_tile() + 6
        print(f"trip {trips} took {trip_s:.1f} s, {left():.1f} s left, home needs ~{home_s:.1f} s")
        if left() < trip_s * 1.15 + home_s + MARGIN:
            break
    go_home()
    print(f"done: {trips} trip(s), {time.time() - t_start:.1f} s")


if __name__ == "__main__":
    try:
        args = " ".join(sys.argv[1:]) or " ".join(input(f"{p} (x,y): ") for p in ("s1", "s2", "d1", "d2"))
        n = [int(v) for v in re.findall(r"-?\d+", args)]
        if len(n) != 8:
            sys.exit("need 4 points: s1 s2 d1 d2, e.g. 1,3 1,2 2,-1 3,-1") #ADD S1 S2 D1 D2 HEREEEEEE 
        run_phase2((n[0], n[1]), (n[2], n[3]), (n[4], n[5]), (n[6], n[7]))
    except KeyboardInterrupt:
        print("stopped")
    finally:
        wheels(0, 0)
        conveyor.set_dps(0)
        door_motor.set_dps(0)
        reset_brick()