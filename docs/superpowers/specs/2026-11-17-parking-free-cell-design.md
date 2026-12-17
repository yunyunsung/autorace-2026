# Design: parking into an unknown free cell (mission 4, 2026-11-17)

Status: **draft**. Every number marked *(draft)* is a starting value to be calibrated from rosbags
(section 10). No code has been changed yet.

## 1. Why

Until now `ar_parking` assumed the free cell is always row 1, column 2 (`target_col: 2`).
The organizers announced (2026-11-17) that exactly one cell is left free, all other cells are
blocked by obstacles, and the free cell can be changed by the judges during the competition.
The car must find the free cell by itself. Hard-coding a column is no longer valid.

## 2. Goals / non-goals

- Goal: decide the free column from LiDAR while driving forward, then park with the existing,
  field-tuned forward manoeuvre (shift left, 90° right turn, straight into the cell).
- Goal: keep the tuned behaviour for column 2 unchanged when column 2 is the free cell.
- Non-goal (this round): reversing, a second pass, rear-in parking.
- Non-goal: row 2. See assumption A1.
- Failure: turning into a blocked cell; the column-2 result getting worse than today.

## 3. Facts the design rests on

Frame P (existing): origin = parking start line × corridor centre, x east (driving direction),
y north (left). The pose is the rear-axle centre. "Corridor" = the straight lane that runs along
the top of the cells, from the start line to the closed end (about 2.5 m long, 0.5 m wide).

| Item | Value | Source |
|---|---|---|
| Cell side lines (x in P) | 0.47 / 0.99 / 1.51 / 2.03 m | DXF, `parking_map.hpp` |
| Cell centres (x in P) | col 1: 0.73, col 2: 1.25, col 3: 1.77 m | same |
| Row-1 cell inside | 0.50 × 0.59 m, starts 0.28 m south of corridor centre | same |
| Corridor end | x = 2.51 m | DXF |
| Obstacle | LIMO Pro, 0.32 × 0.22 m, same as the three-lane mission | team lead, 11-17 |
| Planned radius / measured minimum | 0.50 m / 0.447 m | `parking.yaml`, motion_calib 11-10 |
| Goal shift `goal_dx` | −0.08 m (car stops at cell centre with this, column 2) | field run 11-17 |
| Steering latency | 0.20 s | bag cross-correlation |
| Mission activation | about 0.8 m before the start line, at 0.2 m/s | `missions.yaml` |
| LiDAR | 2-D, mounted 0.198 m ahead of the rear axle, `/scan` | `lidar_points.yaml` |

Turn start (rear axle, x in P) = cell centre + `goal_dx` − radius:

| Free column | Turn start | Distance driven after activation | Time at 0.2 m/s |
|---|---|---|---|
| 1 | 0.15 m | ~0.95 m | ~4.5 s |
| 2 | 0.67 m | ~1.5 m | ~7 s |
| 3 | 1.19 m | ~2.0 m | ~10 s |

## 4. Assumptions

- **A1. Only row 1 can be the free cell.** Row 2 can only be reached through the row-1 cell of the
  same column, and the notice says all other cells are blocked. To be confirmed with the organizers.
- **A2. Obstacles are LIMO Pro units** (confirmed by the team lead). The same LiDAR already detects
  them in the three-lane mission.
- **A3. The start line is always seen**, so the pose in P is anchored at the start line
  (team lead decision, 11-17). Runs anchored by the cell-line fallback are only flagged in the log.
- **A4. Row 2 may or may not contain obstacles.** The design must not depend on seeing anything
  behind a free cell.

## 5. Approach (chosen: B)

| | Method | Verdict |
|---|---|---|
| A | Drive to the corridor end, map all cells, reverse past the start line, re-anchor, park | Most certain decision, but ~40 s, needs new reverse control and 3.5 m of driving with no camera reference |
| **B** | Decide per column while driving forward, park directly | **Chosen.** ~10–14 s, reuses the tuned manoeuvre, least new code |
| A as fallback | Reverse and retry only when B could not decide | Deferred; decide after B is field-tested |

Key point of B: each deadline only needs the **next** cell, which is then within about 1.3 m.
The far cells do not have to be judged early.

## 6. Flow

Existing phases are kept (`idle → watch → approach → track → stopping → done / fail`).
New parts are marked **[new]**.

1. **Watch / activate.** Unchanged. The node turns on ~0.8 m before the start line and drives
   straight at 0.2 m/s holding heading with the gyro.
2. **[new] Collect obstacles.** From activation, every LiDAR scan is stored in the raw
   (wheel speed + gyro) frame. Nothing is assigned to cells yet.
3. **Anchor.** Unchanged. The camera fixes the pose in P at the start line and refines it when
   the line is close.
4. **[new] Assign to cells.** Once anchored, the stored scans are moved into P and each column gets
   a state: `blocked`, `free` or `unsure` (section 7). Updated on every scan.
5. **[new] No speed-up before the decision.** Speed stays at 0.2 m/s until the column is decided
   (today the node accelerates to `v_corridor` right after anchoring).
6. **[new] Column-1 deadline** (turn start of column 1 minus latency, x ≈ 0.11 m). Rule in section 8.
7. **[new] Column-2 deadline** (x ≈ 0.63 m). Same rule for columns 2 and 3.
8. **[new] Column-3 deadline** (x ≈ 1.15 m). Enter unless column 3 is `blocked`; otherwise stop.
9. **[new] Build the path for the chosen column**, with the neighbour clearance step (section 9).
10. **Track.** Unchanged: follow the path, correct the pose from the cell lines, last 12 cm at 0.1 m/s.
11. **Front guard.** Unchanged, and now also the final check of the decision: if the chosen cell
    is blocked the car stops before contact.
12. **Stopping / done.** Unchanged.

## 7. Cell state from LiDAR

Use the raw `/scan` (not the cropped point cloud), because beams that do not return matter.

Region per column: the row-1 cell inside, shrunk by `cell_inset` = 0.08 m *(draft)* from each side
line, so that a few cm of pose error does not pull a neighbour's LIMO into this cell. A LIMO
(0.32 × 0.22 m) in a 0.50 × 0.59 m cell always overlaps the shrunk region.

Per column, over the scans taken while the cell centre is within `judge_range` = 1.5 m *(draft)*:

- `hit_ratio` = share of scans with a cluster of at least 3 points inside the region
  (cluster distance 0.08 m, same as the three-lane mission).
- `through_beams` = number of beams that cross the region for at least 0.20 m *(draft)* without
  stopping inside it. A beam that returns from behind the cell and a beam that does not return at
  all both count (assumption A4).
- `seen_scans` = number of scans in which at least one beam crossed the region.

| State | Condition *(draft)* |
|---|---|
| `blocked` | `hit_ratio` ≥ 0.5 and seen in ≥ 2 consecutive scans |
| `free` | `hit_ratio` ≤ 0.1 and `seen_scans` ≥ 10 and `through_beams` > 0 |
| `unsure` | everything else, or LiDAR data older than `scan_timeout` |

"No obstacle drawn on the map" means free, but only if the cell was actually looked through.
A cell that no beam crossed is `unsure`, not `free`.

Typical `unsure` cases: too few points, a box lying on a cell border, an inconsistent count
(two free cells, or none), stale scans.

## 8. Decision rule ("most plausible cell")

The car only moves forward, so the choice is made at each deadline among the cells still ahead.

At the deadline of column *k* (with *k+1* the next column):

1. Column *k* is `free` → enter column *k*.
2. Column *k* is `blocked` → pass.
3. Column *k* is `unsure` → enter only if `hit_ratio(k)` < `hit_ratio(k+1)` and `hit_ratio(k)` < 0.5;
   otherwise pass. Ties go to the column with more `through_beams`.

At the column-3 deadline: enter unless column 3 is `blocked`. If it is `blocked`, stop (`fail`),
which hands over to the mission manager time-out and restart rule.

If LiDAR scans never arrive: **open decision D2**.

Rationale for entering under uncertainty: not parking loses the whole 15 points, while a wrong
entry is stopped by the front guard and costs at most a 1-point collision penalty.

## 9. Path for the chosen column

Same shape as today: straight, shift left by `lane_offset`, 90° right turn of radius
`radius_plan`, straight into the cell. `ParkingMap` already derives the target cell from the
column number, so the map and the cell-line matcher are unchanged.

- **Column 1.** The turn starts 0.15 m after the start line, but the left shift needs
  `shift_len` = 0.30 m, and `ReferencePath::parking` throws in that case. For column 1 the shift
  must start before the start line or be skipped (open decision D3).
- **Neighbour clearance [new].** Computed once, right after the column is decided:
  1. Grow each neighbour box to the minimum LIMO size (only its front face is visible).
  2. Make goal candidates shifted sideways inside the cell, ±0.10 m in 0.02 m steps *(draft)*.
  3. For each candidate, sweep the car rectangle along the path and take the minimum distance
     to the neighbour boxes.
  4. Keep candidates whose stop pose has all four corners at least 0.04 m *(draft)* inside the
     lines; choose the one with the largest minimum distance.
  The cell leaves ±0.14 m sideways, so a shift of up to 0.10 m still scores 15 points.
- `goal_dx` −0.08 m stays. It is verified for column 2 only; check columns 1 and 3 once.

## 10. Calibration and verification plan

Order: rosbag replay first, then simulation, then the car.

**Rosbags needed.** Driving straight through the corridor at 0.2 m/s to just before the closed
end is enough; no parking required.

- Layouts: only column 1 free, only column 2 free, only column 3 free. If possible each with
  and without LIMOs in row 2.
- Topics: raw `/scan`, camera image or the two lane masks, `/odom`, `/imu`, camera info.
- Start at least 1.5 m before the start line.
- Tape-measure note: distance of each LIMO from its cell lines.

**What the bags settle.**

| Question | Output |
|---|---|
| How many points a LIMO in a cell gives, by distance | `hit_ratio` thresholds, `judge_range` |
| How non-returning beams appear in `/scan` | `through_beams` counting |
| Pose error between LiDAR boxes and the map | `cell_inset` |
| Cell-line matching past column 2, with other layouts | matcher gating for column 3 |
| Neighbour box positions vs. tape measure | clearance step margins |

Existing column-2 bags cover the column-1 approach (everything before x = 0.15 m) and, if `/scan`
was recorded, the LiDAR judgement for the column-2 layout. They cannot cover the corridor after
column 2 or other layouts. A slow-zone bag at 0.2 m/s helps only for scan format and low-speed
odometry quality.

**Simulation.** Extend the parking test world with LIMO boxes and a 2-D LiDAR, run the three
layouts with pose error and partial visibility.

**Car.** Column 1 first (tightest deadline), then 3, then 2 as a regression check. Also measure
whether the front guard (0.10 m gap) stops the car before contact when the wrong cell is entered
at 0.2 m/s.

## 11. Open items

| ID | Item | Owner |
|---|---|---|
| D1 | Can row 2 be the free cell? How may obstacle LIMOs be placed inside a cell? | ask organizers |
| D2 | Default when LiDAR scans are missing: enter column 2, or stop | team lead |
| D3 | Column-1 path: start the left shift before the line, or skip it | parking owner, after replay |
| D4 | Re-verify the LiDAR mount values after the camera pitch change (4.4° → 6.5°) | team (in progress) |
| D5 | Reverse-and-retry fallback (approach A) | decide after B field test |
| D6 | Allow speed-up between the decision and the turn | after field test |
