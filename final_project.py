"""
Snow removal robot. Run: python3 final_project.py 1,3 2,3 2,-1 3,-1   (s1 s2 d1 d2)
Start on (0, 0) facing +y with the trapdoor CLOSED.
Heading: 0 = +y, 90 = +x (clockwise). Positions in cm. Tile (i, j) has its corner at (i, j).

Phase 1: drive to the middle of s1-s2 (y first, then x). Vertical entrance: the street is straight
ahead, drive in. Horizontal entrance: we are parallel to it; if the ultrasonic sees something, the
street is on the ultrasonic's side, so turn that way; otherwise turn the other way.
Map the street one tile at a time, then come back home.
Phase 2 (after Enter): go around the street to the entrance, drive through it with the conveyor
on, go to the drop-off, open the trapdoor over the bucket, come back home.
"""
from utils.brick import Motor, EV3UltrasonicSensor, TouchSensor, reset_brick, wait_ready_sensors
import heapq, math, re, sys, time

RADIUS = 2.0          # wheel radius (cm)
TRACK = 14.0          # distance between the wheels (cm)
TILE = 30.48          # tile size (cm)
FRONT = 22.0          # wheel axle -> front of the robot (cm). MEASURE THIS
SPEED = 120           # driving speed (deg/s)
SWEEP_SPEED = 90      # driving speed while collecting snow (deg/s)
TURN_SPEED = 60       # turning speed (deg/s)
BACKOFF = 3.0         # cm to back up after a bump
US_SIDE = +1          # ultrasonic on the right (+1) or left (-1)
WALL_CM = 20          # ultrasonic below this = wall beside the robot
STREET_CM = 255       # at the entrance: ultrasonic below this = the street is on that side
WALL_TARGET = 7      # ultrasonic reading when centred in the street (cm). MEASURE THIS
KP = 8.0              # wall following (P-type): wheel dps difference per cm off WALL_TARGET
MAX_DELTA = 60        # cap on that wheel speed difference (deg/s)
OPEN_CM = TILE + 5    # no wall for this many cm (and no bump) = out of the street
CONVEYOR_DPS = 200    # flip the sign if the belt runs backwards
DOOR_DPS = 20        # trapdoor speed; flip the sign if it opens the wrong way
DOOR_TIME = 12      # s to open (or close) the trapdoor

OUTSIDE = 3           # tiles outside the map we may drive on to get around the street
OFF_MAP_COST = 3      # extra cost per tile outside the map (only leave it when needed)
PRINT_EVERY = 0.2     # s between sensor printouts while driving

DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}

left, right = Motor("C"), Motor("B")
conveyor, door = Motor("A"), Motor("D")
us, touch = EV3UltrasonicSensor(1), TouchSensor(2)
wait_ready_sensors()
left.reset_encoder()
right.reset_encoder()
x = y = theta = 0.0
prev_l = prev_r = 0
last_print = 0.0


def log(tag, d=None, extra=""):
    """Print the sensor readings and position, at most every PRINT_EVERY seconds."""
    global last_print
    if time.time() - last_print < PRINT_EVERY:
        return
    last_print = time.time()
    d = us.get_cm() if d is None else d
    print(f"[{tag}] us={d} touch={touch.is_pressed()} x={x:.1f} y={y:.1f} theta={theta:.1f} {extra}")


# ------------------------------------------------------------------ moving
def wheels(l, r):                  # positive = forward (motors are mounted backwards)
    left.set_dps(-l)
    right.set_dps(-r)


def odometry():
    global x, y, theta, prev_l, prev_r
    l, r = -left.get_encoder(), -right.get_encoder()
    dl = (l - prev_l) * math.pi * RADIUS / 180
    dr = (r - prev_r) * math.pi * RADIUS / 180
    prev_l, prev_r = l, r
    theta = (theta + math.degrees((dl - dr) / TRACK)) % 360
    x += (dl + dr) / 2 * math.sin(math.radians(theta))
    y += (dl + dr) / 2 * math.cos(math.radians(theta))


def error(target):                 # signed angle from theta to target, in [-180, 180)
    return (target - theta + 180) % 360 - 180


def stop():
    wheels(0, 0)
    time.sleep(0.2)
    odometry()


def turn_to(target):
    while abs(error(target)) > 1:
        s = TURN_SPEED if abs(error(target)) > 10 else TURN_SPEED / 3
        s = s if error(target) > 0 else -s
        wheels(s, -s)
        time.sleep(0.01)
        odometry()
    stop()


def straight(dist):
    """Drive dist cm straight (negative = backwards)."""
    x0, y0 = x, y
    while math.hypot(x - x0, y - y0) < abs(dist):
        wheels(math.copysign(SPEED, dist), math.copysign(SPEED, dist))
        time.sleep(0.01)
        odometry()
    stop()


def go_to(tx, ty, speed=SPEED):
    """Turn toward (tx, ty) and drive to it, holding the heading with odometry.
    On a bump: back up a little and return False."""
    heading = math.degrees(math.atan2(tx - x, ty - y)) % 360
    turn_to(heading)
    while math.hypot(tx - x, ty - y) > 1 and abs(error(math.degrees(math.atan2(tx - x, ty - y)))) < 90:
        if touch.is_pressed():
            print(f"[bump] x={x:.1f} y={y:.1f} theta={theta:.1f}")
            stop()
            straight(-BACKOFF)
            return False
        log("go_to")
        wheels(speed + 3 * error(heading), speed - 3 * error(heading))
        time.sleep(0.01)
        odometry()
    stop()
    return True


def wall_follow(speed=SPEED):
    """P-type wall following: drive forward, wheel speed difference = KP * (d - WALL_TARGET)
    (too far -> steer toward the wall, too close -> steer away). No wall in range -> straight.
    Returns ("bump" or "open", cm driven, tiles where the wall was beside us).
    "open" = drove OPEN_CM without seeing the wall and without a bump."""
    x0, y0, lost_at, tiles, gap = x, y, None, [], []     # gap = tiles driven since the wall was lost
    while True:
        driven = math.hypot(x - x0, y - y0)
        if touch.is_pressed():
            print(f"[bump] x={x:.1f} y={y:.1f} theta={theta:.1f}")
            stop()
            straight(-BACKOFF)
            return "bump", driven, tiles + [t for t in gap if t not in tiles]   # still in the street
        d = us.get_cm()
        if d is not None and d < WALL_CM:
            delta = max(-MAX_DELTA, min(MAX_DELTA, US_SIDE * KP * (d - WALL_TARGET)))
            lost_at = None
            tiles += [t for t in gap if t not in tiles]
            gap = []
            if tile_of(x, y) not in tiles:
                tiles.append(tile_of(x, y))
        else:
            delta = 0
            lost_at = driven if lost_at is None else lost_at
            if tile_of(x, y) not in gap:
                gap.append(tile_of(x, y))
            if driven - lost_at > OPEN_CM:
                stop()
                return "open", driven, tiles
        log("follow", d, f"delta={delta:.1f}")
        wheels(speed + delta, speed - delta)
        time.sleep(0.01)
        odometry()


def traverse(speed=SPEED):
    """Follow the wall through the street, turning on bumps:
    bump + wall beside -> turn away from it, bump + no wall beside -> turn toward it,
    bump again right after a turn -> dead end: undo that turn and face back out the way we came.
    Stops when there is no bump and no wall.
    Returns (street tiles, exit tile or None for a dead end)."""
    street, turn = [], None
    for _ in range(20):
        result, driven, seen = wall_follow(speed)
        street += [t for t in seen if t not in street]
        if result == "open":
            print(f"[street] no bump, no wall -> out at {tile_of(x, y)}")
            return street, tile_of(x, y)
        if driven < TILE / 2 and turn is not None:
            print("[street] bumped again right after turning -> dead end, facing back out")
            turn_to(snap(theta - turn + 180))
            return street, None
        wall = us_cm() < WALL_CM
        turn = -US_SIDE * 90 if wall else US_SIDE * 90
        print(f"[street] bump, wall={wall} -> turning {'right' if turn > 0 else 'left'}")
        turn_to(snap(theta + turn))
    return street, None


def us_cm():
    """Median of 5 ultrasonic readings."""
    readings = sorted((us.get_cm() or 255) for _ in range(5))
    print(f"[us_cm] readings={readings} median={readings[2]}")
    return readings[2]


# ------------------------------------------------------------------ tiles
def snap(a):                       # nearest multiple of 90
    return int(round(a / 90)) * 90 % 360


def tile_of(px, py):
    return (math.floor(px / TILE), math.floor(py / TILE))


def step(tile, h):
    return (tile[0] + DIRS[h][0], tile[1] + DIRS[h][1])


def on_map(tile):
    return -1 <= tile[0] <= 7 and -1 <= tile[1] <= 3


def reachable(tile):               # the map plus OUTSIDE tiles around it
    return -1 - OUTSIDE <= tile[0] <= 7 + OUTSIDE and -1 - OUTSIDE <= tile[1] <= 3 + OUTSIDE


def centre(tile):
    return ((tile[0] + 0.5) * TILE, (tile[1] + 0.5) * TILE)


def plan(start, goals, blocked):
    """Shortest tile path from start to one of goals around blocked. A turn costs half a
    tile so it prefers straight lines (turns are slow). Between equally good paths it moves
    along y first, then x (x moves cost a tiny bit more the earlier they happen)."""
    queue, came, n = [(0, 0, start, None, None)], {}, 0
    while queue:
        cost, _, tile, h, parent = heapq.heappop(queue)
        if (tile, h) in came:
            continue
        came[(tile, h)] = parent
        if tile in goals:
            path, key = [], (tile, h)
            while key:
                path.append(key[0])
                key = came[key]
            return path[::-1]
        for nh in DIRS:
            nt = step(tile, nh)
            if reachable(nt) and nt not in blocked:
                n += 1
                extra = 0.01 / (cost + 1) if nh in (90, 270) else 0   # y before x
                extra += 0 if on_map(nt) else OFF_MAP_COST
                heapq.heappush(queue, (cost + 1 + (0.5 if h not in (None, nh) else 0) + extra,
                                       n, nt, nh, (tile, h)))
    return None


def travel(goals, blocked, street):
    """Drive through tile centres to the closest of goals, one go_to per straight line.
    If the safe path does not exist, only avoid the street itself."""
    start = (math.floor(x / TILE + 0.1), math.floor(y / TILE + 0.1))
    path = plan(start, goals, blocked) or plan(start, goals, set(street))
    if path is None:
        print(f"[travel] no path from {start} to {goals} -> driving straight there")
        path = [start, goals[0]]
    corners = [b for a, b, c in zip(path, path[1:], path[2:])
               if b[0] - a[0] != c[0] - b[0] or b[1] - a[1] != c[1] - b[1]]
    for tile in [path[0]] + corners + [path[-1]]:
        go_to(*centre(tile))


# ------------------------------------------------------------------ phase 1
def phase1(s1, s2):
    mx, my = (s1[0] + s2[0]) / 2 * TILE, (s1[1] + s2[1]) / 2 * TILE   # middle of the entrance
    # Go along y first, then x, to the middle of s1-s2.
    go_to(0, my)
    if mx != 0:
        go_to(mx, my)
    if s1[0] == s2[0] and mx != 0:
        face = snap(theta)                         # vertical entrance: the street is straight ahead,
    else:                                          # no turning here (the nose is inside the street)
        # We are parallel to the entrance. Something on the ultrasonic's side -> the street is there.
        sensor_side = US_SIDE * 90
        face = snap(theta + (sensor_side if us_cm() < STREET_CM else -sensor_side))
    turn_to(face)
    tile = (math.floor((mx + DIRS[face][0] * TILE / 2) / TILE),
            math.floor((my + DIRS[face][1] * TILE / 2) / TILE))
    entry, approach = tile, step(tile, (face + 180) % 360)
    print(f"street is at heading {face}, first tile {entry}")

    street, exit_tile = traverse()
    if exit_tile is None:                          # dead end: already facing out, follow back
        traverse()
    print(f"street {street}, exit {exit_tile}")

    street = [t for t in street if t != approach]  # the axle starts right on the entrance line
    # Home from outside the street, keeping one tile away from it.
    travel([(0, 0), (-1, 0), (0, -1), (-1, -1)], keep_out(street, approach, exit_tile), street)
    go_to(0, 0)
    turn_to(0)
    return street, approach, exit_tile, face


def keep_out(street, approach, exit_tile):
    """The street and every tile touching it (diagonals too), except the way in and out."""
    blocked = {(t[0] + i, t[1] + j) for t in street for i in (-1, 0, 1) for j in (-1, 0, 1)}
    return blocked - {approach, exit_tile}


# ------------------------------------------------------------------ phase 2
def phase2(street, approach, exit_tile, face, d1, d2):
    blocked = keep_out(street, approach, exit_tile)

    # Drop-off: the map tile next to d1-d2, and the heading pointing out of the map (to the bucket).
    i, j = min(d1[0], d2[0]), min(d1[1], d2[1])
    if d1[1] == d2[1]:
        drop, out = ((i, j), 180) if j == -1 else ((i, j - 1), 0)
    else:
        drop, out = ((i, j), 270) if i == -1 else ((i - 1, j), 90)
    blocked.discard(drop)

    # 1. to the entrance, then through the street with the conveyor on
    travel([approach], blocked, street)
    turn_to(face)
    conveyor.set_dps(CONVEYOR_DPS)
    if traverse(SWEEP_SPEED)[1] is None:           # dead end: already facing out, come back
        traverse(SWEEP_SPEED)

    # 2. to the drop-off, turn the back to the bucket, open the trapdoor, close it
    travel([drop], blocked, street)
    time.sleep(1.5)                                # let the belt lift the last pom-poms
    conveyor.set_dps(0)
    turn_to((out + 180) % 360)                     # container is at the back
    door.set_dps(DOOR_DPS)
    time.sleep(DOOR_TIME)
    door.set_dps(0)
    time.sleep(2)                                  # let the snow fall out
    door.set_dps(-DOOR_DPS)
    time.sleep(DOOR_TIME)
    door.set_dps(0)

    # 3. home
    travel([(0, 0), (-1, 0), (0, -1), (-1, -1)], blocked, street)
    go_to(0, 0)
    turn_to(0)


if __name__ == "__main__":
    try:
        n = [int(v) for v in re.findall(r"-?\d+", " ".join(sys.argv[1:]) or input("s1 s2 d1 d2: "))]
        s1, s2, d1, d2 = [(n[k], n[k + 1]) for k in range(0, 8, 2)]
        street, approach, exit_tile, face = phase1(s1, s2)
        input("Waiting for the facilitator. Press Enter to start phase 2...")
        phase2(street, approach, exit_tile, face, d1, d2)
    except KeyboardInterrupt:
        pass
    finally:
        wheels(0, 0)
        conveyor.set_dps(0)
        door.set_dps(0)
        reset_brick()
