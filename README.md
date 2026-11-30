# ECSE 211 Final Project – Snow Removal Robot

An autonomous robot that maps a city street (Phase 1) and then carries the "snow" (pom-poms) out of it with a conveyor belt and a trapdoor container (Phase 2).

The robot program is **`final_project.py`**.

---

## Hardware

| Part                  | Port | Notes                                                        |
|-----------------------|------|--------------------------------------------------------------|
| Conveyor belt motor   | A    | Lifts the pom-poms into the container                        |
| Right drive motor     | B    | Mounted backwards (negative dps = forward)                   |
| Left drive motor      | C    | Mounted backwards (negative dps = forward)                   |
| Trapdoor motor        | D    | Opens the container's trapdoor. Must be **closed** at start  |
| EV3 ultrasonic sensor | S1   | On the **right side**, measures the wall beside the robot    |
| Touch sensor          | S2   | On the front, a press = wall ahead                           |

If the ultrasonic is on the left side instead, set `US_SIDE = -1`.

---

## Running

The facilitator gives four points: `s1`, `s2` (the street entrance) and `d1`, `d2` (the drop-off). Each point is `x,y` in grid units.

```bash
python3 final_project.py 1,3 2,3 2,-1 3,-1     # s1 s2 d1 d2
python3 final_project.py                       # asks for the points
```

### Demo procedure

1. Put the robot on the origin `(0,0)`, **facing +y**, with the **trapdoor closed** and the container empty.
2. Start the program with the four points.
3. **Phase 1** runs: the robot maps the street and comes back to the origin.
4. The program waits at `Press Enter to start phase 2...`.
5. When the facilitator has added the snow and says go, press **Enter**. Phase 2 runs and ends at the origin.
6. **Ctrl+C** stops everything at any time.

---

## Coordinate system

- 9 × 5 grid of 30.48 cm tiles. Intersections: x ∈ [−1, 8], y ∈ [−1, 4]. `(0,0)` is the lower-left intersection.
- Tile `(i, j)` is the square whose lower-left corner is `(i, j)`.
- Heading: **0° = +y, 90° = +x**, clockwise. Positions are in cm, tracked by odometry only.

---

## Phase 1: mapping

1. **Go to the entrance.** The robot drives an L to the middle of `s1–s2`. Its last leg is **parallel** to the entrance, so the street ends up on its left or right.
2. **Find the street side.** It reads the ultrasonic. If it sees something closer than `STREET_CM`, the street is on the sensor's side and it turns that way. Otherwise it turns the other way (with the sensor on the right: something seen → turn right, nothing → turn left).
3. **Map one tile at a time** (ultrasonic beside, bumper in front):

   | Bumper  | Wall beside (ultrasonic) | Action                          |
   |---------|--------------------------|---------------------------------|
   | no bump | wall                     | keep going                      |
   | bump    | wall                     | turn away from the sensor side  |
   | bump    | no wall                  | turn toward the sensor side     |
   | no bump | no wall                  | out of the street: exit found   |
   | bump after turning | –             | dead end                        |

   While driving in the street, the ultrasonic keeps the robot `WALL_TARGET` cm from the wall with P control.
4. **Come back** through the street tiles in reverse, along the same L, to `(0,0)`, facing +y.

## Phase 2: snow removal

The robot must not touch the walls in this phase.

1. **Stay away from the street.** The street tiles and every tile touching them (diagonals too) are off-limits, except the tile outside the entrance and the exit tile.
2. **Go to the entrance.** A shortest-path search over tile centres goes around the off-limits tiles. A turn costs half a tile, so it prefers straight lines.
3. **Sweep.** Conveyor on, drive through the street at `SWEEP_SPEED` with wall following, stopping where Phase 1 stopped. Go out the exit, or back out of a dead end.
4. **Drop-off.** Drive to the map tile next to `d1–d2`, let the belt run 1.5 s more, stop it, turn the back of the robot to the bucket, open the trapdoor for `DOOR_TIME` s, wait 2 s, close it.
5. **Go home** to `(0,0)` and face +y.

Wall following is only used inside the street. Everywhere else the robot drives on odometry.

---

## Flowcharts

### Program

```mermaid
flowchart TD
  A([Start at 0,0 facing +y]) --> B["Read s1 s2 d1 d2"]
  B --> C["Phase 1: map the street, return home"]
  C --> D[/"Wait for Enter"/]
  D --> E["Phase 2: collect, dump, return home"]
  E --> F([Stop motors, reset brick])
```

### Phase 1

```mermaid
flowchart TD
  A["L-path to middle of s1-s2<br/>(last leg parallel to it)"] --> B{"Ultrasonic sees<br/>something?"}
  B -- Yes --> C["Turn toward the sensor side"]
  B -- No --> D["Turn toward the other side"]
  C --> E["Enter first street tile"]
  D --> E
  E --> F["Read side wall,<br/>try one tile forward"]
  F --> G{"Bump?"}
  G -- "No, wall beside" --> H["Record tile, continue"] --> F
  G -- "No, no wall beside" --> I(["Exit found"])
  G -- Yes --> J["Turn: away from the wall,<br/>or toward the open side"]
  J --> K{"Bump?"}
  K -- No --> F
  K -- Yes --> L(["Dead end"])
  I --> M["Retrace the street, L-path home"]
  L --> M
```

### Phase 2

```mermaid
flowchart TD
  A["Block street + touching tiles"] --> B["Path to the tile outside the entrance"]
  B --> C["Conveyor ON, sweep the street"]
  C --> D{"Exit?"}
  D -- Yes --> E["Leave through the exit"]
  D -- No --> F["Back out of the dead end"]
  E --> G["Path to the drop-off tile"]
  F --> G
  G --> H["Conveyor OFF, back to the bucket"]
  H --> I["Open trapdoor, wait, close"]
  I --> J["Path home, face +y"]
```

---

## Calibration checklist

All constants are at the top of `final_project.py`.

| Constant       | Value    | How to check                                                                 |
|----------------|----------|------------------------------------------------------------------------------|
| `RADIUS`       | 2.0 cm   | Drive 100 cm by odometry, measure the real distance, scale to match.         |
| `TRACK`        | 14.0 cm  | Command a 360° turn: increase if it over-turns, decrease if it under-turns.  |
| `FRONT`        | 22.0 cm  | Measure from the wheel axle to the front of the robot.                       |
| `US_SIDE`      | +1       | +1 = ultrasonic on the right, −1 = left.                                     |
| `WALL_CM`      | 20 cm    | Below this reading there is a wall beside the robot.                         |
| `STREET_CM`    | 100 cm   | At the entrance, below this the street is on the sensor's side. Lower it if the robot picks the wrong side. |
| `WALL_TARGET`  | 5 cm     | The ultrasonic reading when the robot is centred in the street.              |
| `KP`           | 2.0      | Wall-following gain: raise it if the robot drifts, lower it if it wobbles.   |
| `SPEED` / `TURN_SPEED` | 120 / 60 | Raise them if a phase runs close to the 2-minute limit.              |
| `SWEEP_SPEED`  | 90       | Lower it if pom-poms get pushed away instead of picked up.                   |
| `CONVEYOR_DPS` | 200      | The belt must carry pom-poms *up*. Flip the sign if it runs backwards.       |
| `DOOR_DPS`     | 20       | Trapdoor speed. Flip the sign if it opens the wrong way.                     |
| `DOOR_TIME`    | 12 s     | Time to fully open (and close) the trapdoor at `DOOR_DPS`.                   |

---

## Penalties to watch

- The robot must **pause between the phases** and only restart on command (−2).
- Each 5 s over the 2-minute limit in either phase (−1).
- Each wall touch in **Phase 2** (−2). Phase 1 is allowed to touch.

---

## Files

| File                        | Purpose                              |
|-----------------------------|--------------------------------------|
| `final_project.py`          | Robot program (Phase 1 + Phase 2)    |
| `final.py`                  | Older, longer version with color sensors |
| `ECSE211_F26_Project-1.pdf` | Project specification                |
