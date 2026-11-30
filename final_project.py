"""
Snow removal robot. Run: python3 goto_entrance.py 1,3 2,3 2,-1 3,-1   (s1 s2 d1 d2)
Start on (0, 0) facing +y with the trapdoor CLOSED.
Heading: 0 = +y, 90 = +x (clockwise). Positions in cm. Tile (i, j) has its corner at (i, j).

Phase 1: drive to the middle of s1-s2, arriving parallel to it. If the ultrasonic sees something,
the street is on the ultrasonic's side, so turn that way; otherwise turn the other way.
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
STREET_CM = 100       # at the entrance: ultrasonic below this = the street is on that side
WALL_TARGET = 5       # ultrasonic reading when centred in the street (cm). MEASURE THIS
KP = 2.0              # wall following: degrees of steering per cm off WALL_TARGET
CONVEYOR_DPS = 200    # flip the sign if the belt runs backwards
DOOR_DPS = 20        # trapdoor speed; flip the sign if it opens the wrong way
DOOR_TIME = 12      # s to open (or close) the trapdoor

DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}

left, right = Motor("C"), Motor("B")
conveyor, door = Motor("A"), Motor("D")
us, touch = EV3UltrasonicSensor(1), TouchSensor(2)
wait_ready_sensors()
left.reset_encoder()
right.reset_encoder()
x = y = theta = 0.0
prev_l = prev_r = 0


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


def go_to(tx, ty, follow=False, speed=SPEED):
    """Turn toward (tx, ty) and drive to it. follow=True keeps WALL_TARGET cm from the wall
    on the ultrasonic's side. On a bump: back up a little and return False."""
    heading = math.degrees(math.atan2(tx - x, ty - y)) % 360
    turn_to(heading)
    while math.hypot(tx - x, ty - y) > 1 and abs(error(math.degrees(math.atan2(tx - x, ty - y)))) < 90:
        if touch.is_pressed():
            stop()
            straight(-BACKOFF)
            return False
        aim = heading
        d = us.get_cm() if follow else None
        if d is not None and d < WALL_CM:            # P control: too close -> steer away
            aim -= US_SIDE * max(-15, min(15, KP * (WALL_TARGET - d)))
        wheels(speed + 3 * error(aim), speed - 3 * error(aim))
        time.sleep(0.01)
        odometry()
    stop()
    return True


def us_cm():
    """Median of 5 ultrasonic readings."""
    readings = sorted((us.get_cm() or 255) for _ in range(5))
    return readings[2]


# ------------------------------------------------------------------ tiles
def step(tile, h):
    return (tile[0] + DIRS[h][0], tile[1] + DIRS[h][1])


def on_map(tile):
    return -1 <= tile[0] <= 7 and -1 <= tile[1] <= 3


def centre(tile):
    return ((tile[0] + 0.5) * TILE, (tile[1] + 0.5) * TILE)


def spot(tile, h):
    """Where the axle stops in tile when facing h: the front stays 2 cm short of the far edge."""
    back = TILE / 2 - FRONT - 2
    return (centre(tile)[0] + DIRS[h][0] * back, centre(tile)[1] + DIRS[h][1] * back)


def enter(tile, h):
    """Drive into tile facing h. False if there is a wall (bump) or it is off the map."""
    return on_map(tile) and go_to(*spot(tile, h), follow=True)


def plan(start, goals, blocked):
    """Shortest tile path from start to one of goals around blocked. A turn costs half a
    tile so it prefers straight lines (turns are slow)."""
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
            if on_map(nt) and nt not in blocked:
                n += 1
                heapq.heappush(queue, (cost + 1 + (0.5 if h not in (None, nh) else 0), n, nt, nh, (tile, h)))
    return None


def travel(goals, blocked, street):
    """Drive through tile centres to the closest of goals, one go_to per straight line.
    If the safe path does not exist, only avoid the street itself."""
    start = (math.floor(x / TILE + 0.1), math.floor(y / TILE + 0.1))
    path = plan(start, goals, blocked) or plan(start, goals, set(street))
    corners = [b for a, b, c in zip(path, path[1:], path[2:])
               if b[0] - a[0] != c[0] - b[0] or b[1] - a[1] != c[1] - b[1]]
    for tile in [path[0]] + corners + [path[-1]]:
        go_to(*centre(tile))


# ------------------------------------------------------------------ phase 1
def phase1(s1, s2):
    mx, my = (s1[0] + s2[0]) / 2 * TILE, (s1[1] + s2[1]) / 2 * TILE   # middle of the entrance
    # Arrive at the middle of s1-s2 driving parallel to it, so the street is on our left or right.
    corner = (0, my) if s1[1] == s2[1] else (mx, 0)
    go_to(*corner)
    go_to(mx, my)
    # Something on the ultrasonic's side -> the street is there.
    sensor_side = US_SIDE * 90
    face = (theta + (sensor_side if us_cm() < STREET_CM else -sensor_side)) % 360
    face = round(face / 90) * 90 % 360
    turn_to(face)
    tile = (math.floor((mx + DIRS[face][0] * TILE / 2) / TILE),
            math.floor((my + DIRS[face][1] * TILE / 2) / TILE))
    entry, approach = tile, step(tile, (face + 180) % 360)
    print(f"street is at heading {face}, first tile {entry}")

    # Map one tile at a time:
    #   no bump + wall beside -> keep going          bump + wall beside -> turn away from it
    #   no bump + no wall beside -> out of the street  bump + no wall beside -> turn toward it
    h, street, exit_tile = face, [], None
    enter(tile, h)
    while len(street) < 15:
        wall = us_cm() < WALL_CM
        if enter(step(tile, h), h):
            if not wall:
                exit_tile = tile
                break
            street.append(tile)
            tile = step(tile, h)
            continue
        street.append(tile)
        h = (h - sensor_side if wall else h + sensor_side) % 360
        if not enter(step(tile, h), h):
            break                                  # dead end
        tile = step(tile, h)
    print(f"street {street}, exit {exit_tile}")

    # Back out the way we came, then home the way we came.
    for t in reversed(street):
        go_to(*centre(t), follow=True)
    go_to(mx, my)
    go_to(*corner)
    go_to(0, 0)
    turn_to(0)
    return street, approach, exit_tile


# ------------------------------------------------------------------ phase 2
def phase2(street, approach, exit_tile, d1, d2):
    # Keep away from the street: block the street and every tile touching it (diagonals too).
    blocked = {(t[0] + i, t[1] + j) for t in street for i in (-1, 0, 1) for j in (-1, 0, 1)}
    blocked -= {approach, exit_tile}

    # Drop-off: the map tile next to d1-d2, and the heading pointing out of the map (to the bucket).
    i, j = min(d1[0], d2[0]), min(d1[1], d2[1])
    if d1[1] == d2[1]:
        drop, out = ((i, j), 180) if j == -1 else ((i, j - 1), 0)
    else:
        drop, out = ((i, j), 270) if i == -1 else ((i - 1, j), 90)
    blocked.discard(drop)

    # 1. to the entrance, then through the street with the conveyor on
    travel([approach], blocked, street)
    conveyor.set_dps(CONVEYOR_DPS)
    path = [approach] + street + ([exit_tile] if exit_tile else [])
    for a, b in zip(path, path[1:]):
        h = [k for k, d in DIRS.items() if step(a, k) == b][0]
        go_to(*spot(b, h), follow=True, speed=SWEEP_SPEED)
    if not exit_tile:                              # dead end: come back out
        for t in reversed(path[:-1]):
            go_to(*centre(t), follow=True, speed=SWEEP_SPEED)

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
        street, approach, exit_tile = phase1(s1, s2)
        input("Waiting for the facilitator. Press Enter to start phase 2...")
        phase2(street, approach, exit_tile, d1, d2)
    except KeyboardInterrupt:
        pass
    finally:
        wheels(0, 0)
        conveyor.set_dps(0)
        door.set_dps(0)
        reset_brick()
