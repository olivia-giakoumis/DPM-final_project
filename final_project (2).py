"""
Snow removal robot. Run: python3 final_project.py 1,3 1,2 2,-1 3,-1   (s1 s2 d1 d2)
Optional, once before the demo:  python3 final_project.py --plan   (pre-computes the corner turn)
Start on (0, 0) facing +y with the trapdoor CLOSED.
Heading: 0 = +y, 90 = +x (clockwise). Positions in cm. Tile (i, j) has its corner at (i, j).

Sensors:
  - two colour sensors at the back (left + right): every time they cross a grid line the robot
    squares up on it, which fixes the heading AND the position along the direction of travel.
  - touch sensor at the front: bump = wall ahead.
  - ultrasonic on the right: OFF, except for a moment right after a bump to look right.
    Reading > US_OPEN_CM -> the street continues to the right, turn right; otherwise turn left.

Turning: the robot is almost a tile long, so it cannot spin in place in a 1-tile street without
hitting a box. Corners are taken with a "shuffle turn": rotate 10 deg, drive a few cm forward or
back, rotate again... The sequence is computed (plan_corner) from the robot's size so that the
robot's outline never touches a wall, and cached in corner_plan.json.

Phase 1: drive to a point in front of s1-s2 (y first, then x), face the street (when facing the
street, s1 is on the left and s2 on the right, so the direction is known from s1 and s2), drive in.
Drive straight until a bump, peek right with the ultrasonic, shuffle-turn, repeat. Every tile
the robot drives on is stored as street. Then come back home.
Phase 2 (after Enter): go to the entrance, replay the same corners with the conveyor on (without
touching anything), go to the drop-off, open the trapdoor over the bucket, come back home.
"""
from utils.brick import (Motor, EV3UltrasonicSensor, EV3ColorSensor, NXTColorSensor,
                         TouchSensor, reset_brick, wait_ready_sensors)
import heapq, json, math, os, re, sys, time

RADIUS = 2.0          # wheel radius (cm)
TRACK = 14.0          # distance between the wheels (cm)
TILE = 30.48          # tile size (cm)
SPEED = 300           # driving speed between grid lines (deg/s)
SWEEP_SPEED = 200     # driving speed while collecting snow (deg/s)
TURN_SPEED = 120      # turning speed (deg/s)
BACKOFF = 3.0         # cm to back up after a bump

# ---- robot outline, measured from the middle of the wheel axle. MEASURE THESE, the corner
# ---- turn is computed from them (delete corner_plan.json after changing them)
FRONT = 22.0          # axle -> front of the robot, touch sensor included (cm)
BACK = 6.0            # axle -> back of the robot, colour sensors included (cm)
HALF_WIDTH = 8.0      # centre line -> widest point on the side (cm)
SENSOR_BACK = 5.0     # axle -> colour sensors (cm, they are behind the axle)
SENSOR_HALF_GAP = 4.0 # half the distance between the two colour sensors (cm)

# ---- colour sensors (grid lines)
COLOR_L_PORT = 3      # EV3 colour sensor (left)
COLOR_R_PORT = 4      # NXT colour sensor (right)
# r+g+b below this = black line. One per sensor: the EV3 and NXT sensors give very different
# numbers for the same floor. Run "python3 final_project.py --colours", put each sensor on a
# tile and then on a line, and set each one about halfway between the two numbers it shows.
LINE_BRIGHT_L = 120   # EV3 (left)
LINE_BRIGHT_R = 300   # NXT (right)  MEASURE THIS
LINE_SPEED = 50       # wheel speed while squaring up (deg/s)
NEAR_LINE_SPEED = 120 # slow down to this near a grid line so the sensors cannot miss it
LINE_WINDOW = 6.0     # only trust a line within this many cm of where odometry expects one

# ---- ultrasonic (only used right after a bump)
US_SIDE = +1          # ultrasonic on the right (+1) or left (-1)
US_OPEN_CM = 40       # after a bump: reading > this = open on the sensor side -> turn that way
US_SWITCH_MODE = True # put the sensor in "listen" mode (no pinging) when it is not needed

# ---- end of the street. "edge": the ultrasonic is ONLY used after bumps, so the robot cannot
# see the walls end; it drives until a bump or until its nose is near the table edge.
# "us": also peek right at every grid line; 2 lines in a row with nothing on the right and
# no bump = out of the street (more accurate, but uses the ultrasonic more often).
EXIT_MODE = "edge"
EDGE_MARGIN = 4.0     # exploring: stop when the nose is this close to the table edge (cm)
WHEEL_REACH = 6.0     # any other drive: stop when the wheels are this close to it (the nose
                      # may hang over the edge, e.g. over the bucket)

CORNER_STEP = 10      # degrees per rotation in a shuffle turn
STOP_GAP = 4.0        # phase 2: stop this far before a dead-end wall (cm)
CONVEYOR_DPS = 200    # flip the sign if the belt runs backwards
DOOR_DPS = 20         # trapdoor speed; flip the sign if it opens the wrong way
DOOR_TIME = 12        # s to open (or close) the trapdoor

OUTSIDE = 0           # tiles past the map edge that are still table (0: the map edge is the
                      # table edge). Used by the path planner AND by the edge guard.
OFF_MAP_COST = 3      # extra cost per tile outside the map (only leave it when needed)
PRINT_EVERY = 0.2     # s between sensor printouts while driving
PLAN_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "corner_plan.json")

DIRS = {0: (0, 1), 90: (1, 0), 180: (0, -1), 270: (-1, 0)}

left, right = Motor("C"), Motor("B")
conveyor, door = Motor("A"), Motor("D")
us, touch = EV3UltrasonicSensor(1), TouchSensor(2)

color_l = EV3ColorSensor(COLOR_L_PORT)
color_r = NXTColorSensor(COLOR_R_PORT)
color_l.threshold, color_r.threshold = LINE_BRIGHT_L, LINE_BRIGHT_R
wait_ready_sensors()
left.reset_encoder()
right.reset_encoder()
x = y = theta = 0.0
prev_l = prev_r = 0
last_print = 0.0
last_bump = None      # (x, y, tile the nose hit) of the last bump
door_stop_at = None   # time at which to stop the trapdoor motor (it closes while we drive)
CORNER = None         # the shuffle turn plan (see plan_corner)


def log(tag, extra=""):
    """Print the sensor readings and position, at most every PRINT_EVERY seconds.
    (No ultrasonic here: it stays off while driving.)"""
    global last_print
    if time.time() - last_print < PRINT_EVERY:
        return
    last_print = time.time()
    print(f"[{tag}] colour={brightness(color_l)}/{brightness(color_r)} touch={touch.is_pressed()} "
          f"x={x:.1f} y={y:.1f} theta={theta:.1f} {extra}")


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
    global door_stop_at
    if door_stop_at and time.time() > door_stop_at:
        door.set_dps(0)
        door_stop_at = None


def error(target):                 # signed angle from theta to target, in [-180, 180)
    return (target - theta + 180) % 360 - 180


def stop():
    wheels(0, 0)
    time.sleep(0.2)
    odometry()


def turn_to(target):
    best, t_best = abs(error(target)), time.time()
    while abs(error(target)) > 1:
        s = TURN_SPEED if abs(error(target)) > 4 else TURN_SPEED / 3
        s = s if error(target) > 0 else -s
        wheels(s, -s)
        time.sleep(0.01)
        odometry()
        if abs(error(target)) < best - 0.5:
            best, t_best = abs(error(target)), time.time()
        elif time.time() - t_best > 1.5:            # stuck (pushing on something): give up
            print(f"[turn] stuck at theta={theta:.1f}, wanted {target:.1f}")
            stop()
            return False
    stop()
    return True


def straight(dist):
    """Drive dist cm straight (negative = backwards). Returns False if it was stopped by a bump
    (forward only) or got stuck (not moving, e.g. pushing on a box)."""
    x0, y0 = x, y
    moved, t_moved = 0.0, time.time()
    while math.hypot(x - x0, y - y0) < abs(dist):
        if dist > 0 and touch.is_pressed():
            stop()
            return False
        wheels(math.copysign(SPEED, dist), math.copysign(SPEED, dist))
        time.sleep(0.01)
        odometry()
        if math.hypot(x - x0, y - y0) > moved + 0.3:
            moved, t_moved = math.hypot(x - x0, y - y0), time.time()
        elif time.time() - t_moved > 1.0:
            print(f"[straight] stuck after {moved:.1f} of {dist:.1f} cm")
            stop()
            return False
    stop()
    return True


def bearing(tx, ty):
    return math.degrees(math.atan2(tx - x, ty - y)) % 360


def drive_to(tx, ty, speed=SPEED, heading=None, backwards=False, visited=None, on_line=None,
             edge_reach=WHEEL_REACH):
    """Drive to (tx, ty) (in reverse if backwards). heading=None: turn toward the point first;
    otherwise keep that heading and just drive along it. Squares up on every grid line the
    colour sensors cross. visited: list that collects the tiles the axle drives over.
    on_line(): called after each square-up; a non-empty return value stops the drive.
    edge_reach: stop when the point this far ahead of the axle (behind, in reverse) gets near
    the table edge.
    Returns "arrived", "bump" (after backing up a little), "edge" or what on_line returned."""
    sign = -1 if backwards else 1
    if heading is None:
        if math.hypot(tx - x, ty - y) < 2:
            return "arrived"
        heading = (bearing(tx, ty) + (180 if backwards else 0)) % 360
    if abs(error(heading)) > 2:
        turn_to(heading)
    aligned = abs((heading + 45) % 90 - 45) < 5        # driving along the grid
    armed = True                                        # False while the sensors are on a line
    while True:
        fx, fy = math.sin(math.radians(heading)), math.cos(math.radians(heading))
        remaining = ((tx - x) * fx + (ty - y) * fy) * sign
        if remaining < 0.5:
            break
        if not backwards and touch.is_pressed():
            print(f"[bump] x={x:.1f} y={y:.1f} theta={theta:.1f}")
            stop()
            wall_correct()
            straight(-BACKOFF)
            return "bump"
        if near_edge(sign, edge_reach):
            print(f"[edge] x={x:.1f} y={y:.1f} -> stopping before the table edge")
            stop()
            return "edge"
        on_l, on_r = is_line(color_l), is_line(color_r)
        if aligned and armed and (on_l or on_r) and line_expected():
            square_up(sign)
            armed = False
            if on_line:
                result = on_line()
                if result:
                    stop()
                    return result
        elif not (on_l or on_r):
            armed = True
        # steer back toward the target (at most 10 deg off the heading), slow down near it
        want = heading
        if remaining > 15:
            off = (bearing(tx, ty) + (180 if backwards else 0) - heading + 180) % 360 - 180
            want = heading + max(-10, min(10, off))
        v = sign * max(60, min(speed, remaining * 25,
                               NEAR_LINE_SPEED if aligned and line_ahead(sign) < 3 else speed))
        wheels(v + 3 * error(want), v - 3 * error(want))
        if visited is not None and tile_of(x, y) not in visited:
            visited.append(tile_of(x, y))
        log("drive", f"remaining={remaining:.1f}")
        time.sleep(0.01)
        odometry()
    stop()
    return "arrived"


def go_to(tx, ty, speed=SPEED):
    """Turn toward (tx, ty) and drive to it. On a bump: back up a little and return False."""
    return drive_to(tx, ty, speed) == "arrived"


def near_edge(sign, reach):
    """True if the point reach cm ahead of the axle (behind it, in reverse) is near the edge."""
    fx, fy = math.sin(math.radians(theta)), math.cos(math.radians(theta))
    px, py = x + sign * fx * reach, y + sign * fy * reach
    lo, hx, hy = (-1 - OUTSIDE) * TILE, (8 + OUTSIDE) * TILE, (4 + OUTSIDE) * TILE
    return not (lo + EDGE_MARGIN < px < hx - EDGE_MARGIN and lo + EDGE_MARGIN < py < hy - EDGE_MARGIN)


def wall_correct():
    """Just bumped: the nose is on a tile edge, so we know exactly where the axle is."""
    global x, y, last_bump
    h = snap(theta)
    fx, fy = DIRS[h]
    if abs(error(h)) < 8:
        if fx:
            wall = round((x + fx * FRONT) / TILE) * TILE
            if abs(wall - (x + fx * FRONT)) < 8:
                x = wall - fx * FRONT
        else:
            wall = round((y + fy * FRONT) / TILE) * TILE
            if abs(wall - (y + fy * FRONT)) < 8:
                y = wall - fy * FRONT
    last_bump = (x, y, tile_of(x + fx * (FRONT - 1), y + fy * (FRONT - 1)))


# ------------------------------------------------------------------ colour sensors
def brightness(sensor):
    rgb = sensor.get_rgb()
    if not rgb or None in rgb:
        return None
    return sum(rgb)


def is_line(sensor):
    b = brightness(sensor)
    return b is not None and b < sensor.threshold


def line_expected(window=LINE_WINDOW):
    """Is a grid line (perpendicular to the heading) near the colour sensors? Ignores dirt on
    the tiles, and everything while a sensor could be on a line we drive along (e.g. leaving
    the origin along x = 0), which would square us up crooked."""
    fx, fy = DIRS[snap(theta)]
    s = (x - fx * SENSOR_BACK) if fx else (y - fy * SENSOR_BACK)
    side = y if fx else x
    if abs(side - round(side / TILE) * TILE) < SENSOR_HALF_GAP + 3:
        return False
    return abs(s - round(s / TILE) * TILE) < window


def line_ahead(sign):
    """cm until the colour sensors reach the next grid line in the direction of travel."""
    fx, fy = DIRS[snap(theta)]
    d = sign * (fx + fy)                           # +1 or -1: which way the coordinate grows
    s = (x - fx * SENSOR_BACK) if fx else (y - fy * SENSOR_BACK)
    return (math.ceil(s * d / TILE) * TILE - s * d) % TILE


def square_up(sign):
    """One sensor is on a line: stop that side's wheel and drive the other one until its sensor
    is on the line too. The robot is then square to the line: fix theta, and fix the position
    along the heading (the line is on a multiple of TILE, the sensors SENSOR_BACK behind the axle)."""
    global x, y, theta
    v = sign * LINE_SPEED
    on_l, on_r = is_line(color_l), is_line(color_r)
    t0 = time.time()
    while not (on_l and on_r):
        if time.time() - t0 > 2.5:                  # never found the other side: give up
            stop()
            print("[square] gave up")
            return False
        wheels(0 if on_l else v, 0 if on_r else v)
        time.sleep(0.005)
        odometry()
        on_l = on_l or is_line(color_l)
        on_r = on_r or is_line(color_r)
    stop()
    h = snap(theta)
    fx, fy = DIRS[h]
    theta = float(h)
    if fx:
        x = round((x - fx * SENSOR_BACK) / TILE) * TILE + fx * SENSOR_BACK
    else:
        y = round((y - fy * SENSOR_BACK) / TILE) * TILE + fy * SENSOR_BACK
    print(f"[square] heading={h} x={x:.1f} y={y:.1f}")
    t0 = time.time()                                 # roll off the line
    while (is_line(color_l) or is_line(color_r)) and time.time() - t0 < 1.5:
        wheels(sign * NEAR_LINE_SPEED, sign * NEAR_LINE_SPEED)
        time.sleep(0.01)
        odometry()
    return True


# ------------------------------------------------------------------ ultrasonic
def us_set(active):
    if US_SWITCH_MODE:
        try:
            us.set_mode("cm" if active else "listen")
        except Exception as e:                       # library without modes: just stop reading
            print(f"[us] could not switch mode ({e})")


def us_peek():
    """Turn the ultrasonic on, take the median of 5 readings, turn it off again."""
    us_set(True)
    time.sleep(0.3)                                  # let it wake up
    readings = sorted((us.get_cm() or 255) for _ in range(5))
    us_set(False)
    print(f"[us] readings={readings} median={readings[2]}")
    return readings[2]


# ------------------------------------------------------------------ corner turns
def plan_corner(margin):
    """Shuffle turn for a 90 deg corner, in a local frame: the corner tile is [0,T]x[0,T], the
    robot comes in heading +y (local angle 0) and leaves heading +x (local angle 90). The free
    space is the corner tile, the tile it came from and the tile it leaves to.
    Search: rotate CORNER_STEP degrees in place, then drive straight some cm (forward or back),
    repeat until 90 deg, keeping the robot outline at least margin cm from every wall
    (also while it rotates). A left turn is the mirror image. Returns the plan or None."""
    T, m = TILE, margin

    def free(px, py):
        return ((m <= px <= T - m and -T + m <= py <= T - m) or
                (m <= px <= 2 * T - m and m <= py <= T - m))

    length = FRONT + BACK
    outline = [(-BACK + length * i / 14, side) for i in range(15) for side in (-HALF_WIDTH, HALF_WIDTH)]
    outline += [(end, -HALF_WIDTH + 2 * HALF_WIDTH * i / 6) for i in range(7) for end in (FRONT, -BACK)]

    def fits(px, py, a):
        s, c = math.sin(math.radians(a)), math.cos(math.radians(a))
        return all(free(px + f * s + r * c, py + f * c - r * s) for f, r in outline)

    def sweep(px, py, a0, a1):
        n = max(1, int(abs(a1 - a0) / 2))
        return all(fits(px, py, a0 + (a1 - a0) * i / n) for i in range(n + 1))

    states = {}
    for i in range(int(-T), int(T)):
        if fits(T / 2, i, 0):
            states[(round(T / 2), i)] = (T / 2, float(i), [], float(i))
    a = 0
    while a < 90:
        na = min(90, a + CORNER_STEP)
        s, c = math.sin(math.radians(na)), math.cos(math.radians(na))
        new = {}
        for px, py, steps, y0 in states.values():
            if not sweep(px, py, a, na):
                continue
            for direction in (1, -1):
                for t in range(0 if direction > 0 else -1, direction * 31, direction):
                    qx, qy = px + t * s, py + t * c
                    if not fits(qx, qy, na):
                        break                       # blocked: further is blocked too
                    key = (round(qx), round(qy))
                    if key not in new:
                        new[key] = (qx, qy, steps + [(na, t)], y0)
        if not new:
            return None
        states, a = new, na
    bump_y = T - FRONT - BACKOFF                    # where the robot is after a bump
    px, py, steps, y0 = min(states.values(),
                            key=lambda st: sum(abs(t) for _, t in st[2]) + abs(st[3] - bump_y))
    return {"key": [FRONT, BACK, HALF_WIDTH, CORNER_STEP], "margin": margin,
            "start_y": y0, "steps": steps, "end": [px, py]}


def load_corner_plan():
    """Read the corner plan from corner_plan.json, or compute it (biggest margin that works)."""
    key = [FRONT, BACK, HALF_WIDTH, CORNER_STEP]
    try:
        with open(PLAN_FILE) as f:
            p = json.load(f)
        if p["key"] == key:
            print(f"[corner] loaded plan, margin {p['margin']} cm")
            return p
    except (OSError, ValueError, KeyError):
        pass
    print("[corner] computing the corner turn (only once)...")
    t0 = time.time()
    for margin in (4, 3, 2.5, 2, 1.5, 1, 0.5):
        p = plan_corner(margin)
        if p:
            print(f"[corner] plan found with {margin} cm margin in {time.time() - t0:.0f}s: "
                  f"start {p['start_y']:.0f} cm, steps {p['steps']}")
            try:
                with open(PLAN_FILE, "w") as f:
                    json.dump(p, f)
            except OSError:
                pass
            return p
    print("[corner] NO collision-free turn for this robot size -> turning in place (will touch)")
    return None


def corner_frame(h, s, C):
    """Local corner coordinates -> world, for heading h, turn s (+1 right, -1 left), corner tile C."""
    fx, fy = DIRS[h]
    ox, oy = DIRS[snap(h + 90 * s)]
    cx, cy = centre(C)
    return lambda lx, ly: (cx + (lx - TILE / 2) * ox + (ly - TILE / 2) * fx,
                           cy + (lx - TILE / 2) * oy + (ly - TILE / 2) * fy)


def corner_start(h, s, C):
    if CORNER is None:
        return corner_frame(h, s, C)(TILE / 2, TILE - FRONT - BACKOFF)
    return corner_frame(h, s, C)(TILE / 2, CORNER["start_y"])


def corner_end(h, s, C):
    if CORNER is None:
        return corner_frame(h, s, C)(TILE / 2, TILE - FRONT - BACKOFF)
    return corner_frame(h, s, C)(*CORNER["end"])


def corner_turn(h, s, C, speed=SPEED):
    """Go to the start of the shuffle turn (along the street), then do it.
    Returns False (after undoing what was done) if the touch sensor gets pressed."""
    sx, sy = corner_start(h, s, C)
    behind = ((sx - x) * DIRS[h][0] + (sy - y) * DIRS[h][1]) < 0
    if drive_to(sx, sy, speed, heading=h, backwards=behind) == "bump":
        return False
    if CORNER is None:
        turn_to(snap(h + 90 * s))
        return True
    done = []
    for a, t in CORNER["steps"]:
        ok = turn_to((h + s * a) % 360)
        if ok and t:
            ok = straight(t)
        done.append((a, t))
        if not ok or touch.is_pressed():
            print("[corner] blocked while turning -> undoing")
            if touch.is_pressed():
                straight(-BACKOFF)
            corner_unwind(h, s, done)
            return False
    return True


def corner_unwind(h, s, steps=None):
    """Undo a shuffle turn (the same poses in reverse order): ends at the start, facing h."""
    steps = CORNER["steps"] if steps is None else steps
    for i in range(len(steps) - 1, -1, -1):
        a, t = steps[i]
        if t:
            straight(-t)
        turn_to((h + s * (steps[i - 1][0] if i else 0)) % 360)


def retreat(corners, out_pt, face):
    """Back out of the street the way we came: reverse straight lines, undo the corners, and
    reverse to out_pt facing face."""
    for h, s, C in reversed(corners):
        ex, ey = corner_end(h, s, C)
        drive_to(ex, ey, heading=snap(h + 90 * s), backwards=True)
        if CORNER is None:
            turn_to(h)
        else:
            corner_unwind(h, s)
    drive_to(*out_pt, heading=face, backwards=True)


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


def clear(tile, blocked):          # nothing blocked around it: safe to spin in place here
    return all((tile[0] + i, tile[1] + j) not in blocked for i in (-1, 0, 1) for j in (-1, 0, 1))


def plan(start, goals, blocked, clear_turns=True):
    """Shortest tile path from start to one of goals around blocked. A turn costs half a
    tile so it prefers straight lines (turns are slow). Between equally good paths it moves
    along y first, then x (x moves cost a tiny bit more the earlier they happen).
    clear_turns: only turn on tiles with nothing blocked around them (the robot is long)."""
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
            if not reachable(nt) or nt in blocked:
                continue
            if clear_turns and h not in (None, nh) and not clear(tile, blocked):
                continue
            n += 1
            extra = 0.01 / (cost + 1) if nh in (90, 270) else 0   # y before x
            extra += 0 if on_map(nt) else OFF_MAP_COST
            heapq.heappush(queue, (cost + 1 + (0.5 if h not in (None, nh) else 0) + extra,
                                   n, nt, nh, (tile, h)))
    return None


def travel(goals, blocked, street):
    """Drive through tile centres to the closest of goals, one go_to per straight line.
    Only x / y moves (a long robot driving diagonally clips box corners).
    If the safe path does not exist, relax the rules step by step."""
    goals = [g for g in goals if clear(g, blocked)] or goals   # room to turn at the goal
    gx, gy = round(x / TILE), round(y / TILE)
    if abs(x - gx * TILE) < 4 and abs(y - gy * TILE) < 4:
        # On a grid corner (e.g. the origin): any of the 4 tiles around it can be the start,
        # and spinning here is safe if none of them is blocked.
        starts = [(gx + i, gy + j) for i in (-1, 0) for j in (-1, 0)]
        starts = [t for t in starts if t not in blocked] or starts
    else:
        starts = [(math.floor(x / TILE + 0.1), math.floor(y / TILE + 0.1))]
    path = None
    for rules in ((blocked, True), (blocked, False), (set(street), False)):
        paths = [p for p in (plan(t, goals, rules[0], rules[1]) for t in starts) if p]
        if paths:
            path = min(paths, key=lambda p: len(p) + 0.5 * sum(
                1 for a, b, c in zip(p, p[1:], p[2:]) if b[0] - a[0] != c[0] - b[0]))
            break
    if path is None:
        print(f"[travel] no path from {starts} to {goals} -> driving straight there")
        path = [starts[0], goals[0]]
    print(f"[travel] {path}")
    corners = [b for a, b, c in zip(path, path[1:], path[2:])
               if b[0] - a[0] != c[0] - b[0] or b[1] - a[1] != c[1] - b[1]]
    cx, cy = centre(path[0])                       # get onto the first lane without a diagonal
    if len(path) > 1 and path[1][1] == path[0][1]:
        go_to(x, cy)                               # first leg along x: get onto its row
    else:
        go_to(cx, y)                               # first leg along y: get onto its column
    for tile in corners + [path[-1]]:
        go_to(*centre(tile))


def home(blocked, street):
    travel([(0, 0), (-1, 0), (0, -1), (-1, -1)], blocked, street)
    go_to(0, y)                                    # x / y moves only
    go_to(0, 0)
    turn_to(0)


# ------------------------------------------------------------------ phase 1
def entrance(s1, s2):
    """Facing the street, s1 is on the left and s2 on the right: the street is 90 deg to the
    left of the s1 -> s2 direction. Returns (face, entrance middle, point to turn at, approach tile)."""
    face = snap(math.degrees(math.atan2(s2[0] - s1[0], s2[1] - s1[1])) - 90)
    fx, fy = DIRS[face]
    mx, my = (s1[0] + s2[0]) / 2 * TILE, (s1[1] + s2[1]) / 2 * TILE
    away = math.hypot(max(FRONT, BACK), HALF_WIDTH) + 3      # far enough to spin without hitting
    out_pt = (mx - fx * away, my - fy * away)
    approach = tile_of(mx - fx * TILE / 2, my - fy * TILE / 2)
    return face, (mx, my), out_pt, approach


def entry_corner(face, approach):
    """Entrance on the table edge: no room in front of it, so drive along the edge (the row or
    column of the tile in front of the entrance) and take the entrance like a corner."""
    cx, cy = centre(approach)
    if face in (0, 180):
        h_row = 90 if cx > x else 270
    else:
        h_row = 0 if cy > y else 180
    return h_row, (1 if snap(h_row + 90) == face else -1), approach


def phase1(s1, s2):
    face, mid, out_pt, approach = entrance(s1, s2)
    print(f"street is at heading {face}, entrance {mid}, turning point {out_pt}")
    visited, corners, bumps, opens = [], [], [], [0]
    if reachable(step(approach, (face + 180) % 360)):
        # Go along y first, then x, to the point in front of the entrance, then face the street.
        go_to(x, out_pt[1])
        go_to(*out_pt)
        turn_to(face)
    else:
        print("entrance on the table edge -> coming along the edge, corner turn in")
        cx, cy = centre(approach)
        go_to(x, cy) if face in (0, 180) else go_to(cx, y)
        corners.append(entry_corner(face, approach))
        bumps.append(None)
        corner_turn(*corners[0])
        out_pt = corner_start(*corners[0])
    exit_pt = dead_end = None

    def peek_right():                              # only used with EXIT_MODE = "us"
        opens[0] = opens[0] + 1 if us_peek() > US_OPEN_CM else 0
        return "open" if opens[0] >= 2 else None

    h = face
    for _ in range(25):
        cx, cy = centre(tile_of(x, y))             # drive along the middle of this lane
        fx, fy = DIRS[h]
        tx, ty = (x + fx * 12 * TILE, cy) if fx else (cx, y + fy * 12 * TILE)
        x0, y0 = x, y
        opens[0] = 0
        result = drive_to(tx, ty, heading=h, visited=visited, edge_reach=FRONT,
                          on_line=peek_right if EXIT_MODE == "us" else None)
        driven = math.hypot(x - x0, y - y0)
        if result != "bump":
            exit_pt = (x, y)
            print(f"[street] {result} -> out of the street at {tile_of(x, y)}")
            break
        if last_bump[2] not in visited:
            visited.append(last_bump[2])
        if corners and driven < TILE / 3:          # bumped right after a turn: dead end
            print("[street] bumped right after turning -> dead end")
            dead_end = bumps.pop() or (x, y)       # the wall before that turn is the end
            ph, ps, pc = corners.pop()
            ex, ey = corner_end(ph, ps, pc)
            drive_to(ex, ey, heading=h, backwards=True)
            corner_unwind(ph, ps) if CORNER else turn_to(ph)
            h = ph
            break
        # Bump: peek right for a moment. Open -> turn right, wall -> turn left.
        s = US_SIDE if us_peek() > US_OPEN_CM else -US_SIDE
        print(f"[street] bump -> turning {'right' if s > 0 else 'left'}")
        bump = last_bump
        if not corner_turn(h, s, bump[2]):
            print("[street] could not turn -> dead end")
            dead_end = (bump[0], bump[1])
            break
        corners.append((h, s, bump[2]))
        bumps.append((bump[0], bump[1]))
        h = snap(h + 90 * s)

    exit_tile = tile_of(*exit_pt) if exit_pt else None
    street = [t for t in visited if t not in (approach, exit_tile)]
    blocked = keep_out(street, approach, exit_tile)
    print(f"street {street}, exit {exit_tile}, corners {corners}")
    exit_turn = None
    if exit_pt is None:                            # dead end: back out the way we came
        retreat(corners, out_pt, corners[0][0] if bumps[:1] == [None] else face)
    else:                                          # still between the last boxes: turn out
        exit_turn = (h, exit_side(h, exit_tile, street), exit_tile)
        leave(exit_turn, blocked)

    route = {"face": face, "out_pt": out_pt, "approach": approach, "corners": corners,
             "edge_entry": bumps[:1] == [None],
             "exit_pt": exit_pt, "exit_tile": exit_tile, "exit_turn": exit_turn,
             "dead_end": dead_end}
    # Home from outside the street, keeping one tile away from it.
    home(blocked, street)
    return street, route


def exit_side(h, tile, street):
    """Which way to turn when leaving the street: toward the origin, staying on the map."""
    options = []
    for s in (1, -1):
        o = step(tile, snap(h + 90 * s))
        if on_map(o) and o not in street:
            options.append((abs(o[0]) + abs(o[1]), s))
    return min(options)[1] if options else 1


def leave(exit_turn, blocked, speed=SPEED):
    """Shuffle-turn out of the street end (it is like a corner: boxes on both sides behind us),
    then drive on until no box is near enough to hit when spinning (at most 3 tiles)."""
    h, s, C = exit_turn
    corner_turn(h, s, C, speed)
    nh = snap(h + 90 * s)
    for _ in range(3):
        if clear(tile_of(x, y), blocked):
            break
        nxt = step(tile_of(x, y), nh)
        if not on_map(nxt):
            break
        drive_to(*centre(nxt), speed, heading=nh)


def keep_out(street, approach, exit_tile):
    """The street and every tile touching it (diagonals too), except the way in and out."""
    blocked = {(t[0] + i, t[1] + j) for t in street for i in (-1, 0, 1) for j in (-1, 0, 1)}
    return blocked - {approach, exit_tile}


# ------------------------------------------------------------------ phase 2
def phase2(street, route, d1, d2):
    face, approach, exit_tile = route["face"], route["approach"], route["exit_tile"]
    blocked = keep_out(street, approach, exit_tile)

    # Drop-off: the map tile next to d1-d2, and the heading pointing out of the map (to the bucket).
    i, j = min(d1[0], d2[0]), min(d1[1], d2[1])
    if d1[1] == d2[1]:
        drop, out = ((i, j), 180) if j == -1 else ((i, j - 1), 0)
    else:
        drop, out = ((i, j), 270) if i == -1 else ((i - 1, j), 90)
    blocked.discard(drop)

    # 1. to the entrance
    corners = list(route["corners"])
    if not route["edge_entry"]:                    # 2 tiles in front of it (room to spin)
        approach2 = step(approach, (face + 180) % 360)
        blocked.discard(approach2)
        travel([approach2], blocked, street)
        turn_to(face)
        conveyor.set_dps(CONVEYOR_DPS)
    else:                                          # on the table edge: along the edge, then
        corners.pop(0)                             # corner-turn in (maybe from the other side)
        rows = [d for d in DIRS if d not in (face, (face + 180) % 360)]
        lane = [step(step(approach, d), d) for d in rows]          # 2 tiles to either side
        lane += [step(t, d) for t, d in zip(lane, rows)]           # 3 tiles
        goals = [t for t in lane if on_map(t) and clear(t, blocked)] or \
                [t for t in lane if on_map(t) and t not in blocked]
        travel(goals, blocked, street)
        first = entry_corner(face, approach)
        turn_to(first[0])
        conveyor.set_dps(CONVEYOR_DPS)
        corner_turn(*first, SWEEP_SPEED)
        corners.insert(0, first)
        route = dict(route, corners=corners, out_pt=corner_start(*first))

    # 2. through the street with the conveyor on, replaying the phase-1 corners (no touching)
    h = face
    for ch, s, C in corners[1:] if route["edge_entry"] else corners:
        corner_turn(ch, s, C, SWEEP_SPEED)
        h = snap(ch + 90 * s)
    if route["exit_pt"]:
        drive_to(*route["exit_pt"], SWEEP_SPEED, heading=h)
        leave(route["exit_turn"], blocked, SWEEP_SPEED)
    else:                                          # dead end: to the end, then back out
        dx, dy = route["dead_end"]
        fx, fy = DIRS[h]
        drive_to(dx - fx * STOP_GAP, dy - fy * STOP_GAP, SWEEP_SPEED, heading=h)
        retreat(corners, route["out_pt"], corners[0][0] if route["edge_entry"] else face)

    # 3. to the drop-off, turn the back to the bucket, open the trapdoor, close it
    travel([drop], blocked, street)
    time.sleep(1.5)                                # let the belt lift the last pom-poms
    conveyor.set_dps(0)
    turn_to((out + 180) % 360)                     # container is at the back
    door.set_dps(DOOR_DPS)
    time.sleep(DOOR_TIME)
    door.set_dps(0)
    time.sleep(2)                                  # let the snow fall out
    global door_stop_at
    door.set_dps(-DOOR_DPS)                        # close it while driving home
    door_stop_at = time.time() + DOOR_TIME

    # 4. home
    home(blocked, street)
    while door_stop_at:                            # home before the door is closed: wait
        time.sleep(0.05)
        odometry()


if __name__ == "__main__":
    try:
        us_set(False)                              # ultrasonic off until the first bump
        if "--colours" in sys.argv:                # calibration: print both sensors, Ctrl+C to stop
            while True:
                print(f"left (EV3) {brightness(color_l)}   right (NXT) {brightness(color_r)}")
                time.sleep(0.3)
        CORNER = load_corner_plan()
        if "--plan" in sys.argv:
            sys.exit(0)
        n = [int(v) for v in re.findall(r"-?\d+", " ".join(sys.argv[1:]) or input("s1 s2 d1 d2: "))]
        s1, s2, d1, d2 = [(n[k], n[k + 1]) for k in range(0, 8, 2)]
        street, route = phase1(s1, s2)
        input("Waiting for the facilitator. Press Enter to start phase 2...")
        phase2(street, route, d1, d2)
    except KeyboardInterrupt:
        pass
    finally:
        wheels(0, 0)
        conveyor.set_dps(0)
        door.set_dps(0)
        reset_brick()
