# Parking Into an Unknown Free Cell — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `ar_parking` picks the free row-1 column from LiDAR while driving forward and parks there with the existing forward manoeuvre.

**Architecture:** Three new ROS-free units in `ar_parking_logic`: `CellOccupancy` (scan → per-column state), `decide_column` (deadline rule), `pick_goal_shift` (neighbour clearance). `ParkingMission` gains an `auto_col` mode that follows the corridor centre line until a column is chosen, then rebuilds map + path for it. The node only forwards `/scan`.

**Tech Stack:** C++17, ament_cmake, gtest. No new dependencies.

**Spec:** `docs/superpowers/specs/2026-11-17-parking-free-cell-design.md`

## Global Constraints

- Logic classes know nothing about ROS (team rule). Parameters live in `config/parking.yaml`.
- `auto_col` defaults to `false` in `ParkingConfig` so every existing test runs the legacy path unchanged; `parking.yaml` sets it `true`.
- With `auto_col: false` behaviour is bit-for-bit the old one (`target_col`).
- All thresholds are draft values from the spec; they are parameters, never constants in code.
- Speed stays at `v_approach` (0.2 m/s) until a column is chosen.
- No commits unless the team lead asks (session rule); work on branch `mission4-parking`.

## Decisions taken here (spec open items)

- **D2** no LiDAR scan received by the first deadline → enter `default_col` (parameter, 2).
- **D3** left shift for a chosen column starts at `x0 = min(0, x_turn − shift_len)`; if the car is already past `x0 − 0.04` the path is built with `lane_offset = 0`.
- **Early decision** (refines spec §8): a column is chosen as soon as it is `free` and every earlier column is `blocked`. The deadline rule is the fallback. This keeps the tuned column-2 path (shift starting at the start line).
- **Goal shift** is 0 unless the clearance at 0 is below `clear_ok` (0.05 m), so the tuned column-2 result does not move when neighbours are well placed.
- `goal_dx` (−0.08) compensates overshoot; clearance is evaluated on the path **without** it (where the car really goes), the followed path is built with `goal_dx + shift`.

## Review Focus

1. Pose re-anchored after scans were already assigned → occupancy must be rebuilt from stored scans (Task 4 test `reanchor_rebuilds_occupancy`).
2. LiDAR beams that do not return (`inf`, `0`, `nan`) must count as through-beams, not hits (Task 1 test `no_return_counts_as_through`).
3. Neighbour LIMO standing on a cell line must not block the neighbouring column (Task 1 test `limo_on_border_stays_in_its_cell`).
4. No scans at all → `default_col`, not column 3 by accident (Task 4 test `no_lidar_uses_default_col`).
5. All three columns blocked → stop, never turn (Task 4 test `all_blocked_fails`).

---

### Task 1: `CellOccupancy`

**Files:** Create `include/ar_parking/cell_occupancy.hpp`, `src/cell_occupancy.cpp`, `test/test_cell_occupancy.cpp`; modify `CMakeLists.txt` (library source + test list).

**Interfaces (produces):**

```cpp
struct CellScanParams {
  double lidar_x = 0.198, lidar_y = 0.0, lidar_yaw_deg = -2.0;
  double range_min = 0.05;
  double cell_inset = 0.08, judge_range = 1.5, through_len = 0.20;
  double cluster_dist = 0.08; int min_pts = 3;
  double blocked_ratio = 0.5, free_ratio = 0.1; int free_min_scans = 10, blocked_consec = 2;
};
enum class CellState { kUnsure, kFree, kBlocked };
struct CellStats { int seen_scans = 0, hit_scans = 0, consec_hits = 0, max_consec = 0, through_beams = 0;
  double hit_ratio() const; };   // 0 when seen_scans == 0
struct Box { double x_min, x_max, y_min, y_max; };
class CellOccupancy {
public:
  CellOccupancy(const ParkingMapConfig & map, const CellScanParams & p);
  void reset();
  // rear_axle: pose in P at the scan time. ranges as in LaserScan.
  void add_scan(const Pose2D & rear_axle, const std::vector<float> & ranges, double angle_min, double angle_increment);
  CellState state(int col) const;            // col 1..3
  const CellStats & stats(int col) const;
  bool box(int col, Box & out) const;        // bounds of hit points in P; false if none
  int scans() const;                         // add_scan calls since reset
};
```

Region of column k: x ∈ [side line k + inset, side line k+1 − inset], y ∈ row-1 inside (no inset in y). A scan is "seen" for a column if the lidar is within `judge_range` of the cell centre and ≥ 1 beam crosses the region. A beam is a hit if its end point is inside the region; hits within `cluster_dist` chains of ≥ `min_pts` make the scan a hit scan. A beam is a through-beam if its chord inside the region is ≥ `through_len` and it ends beyond the region or does not return (non-finite or ≤ `range_min`).

- [ ] Tests (ray-cast helper in the test file; LIMO = 0.22 × 0.32 box):
  - `limo_in_cell_is_blocked`: LIMOs in col 1 and 3, 15 scans from x −0.6…0.1 → col 1 `kBlocked`, col 2 `kFree`.
  - `empty_cell_needs_enough_scans`: 5 scans only → col 2 `kUnsure`.
  - `no_return_counts_as_through`: all beams through col 2 are `inf` → `through_beams > 0`, `kFree` after 10 scans.
  - `limo_on_border_stays_in_its_cell`: LIMO centred 0.03 m from the col 1/2 line inside col 1 → col 2 not `kBlocked`.
  - `far_cell_not_judged`: lidar 2.0 m from col 3 centre → `seen_scans == 0`.
  - `box_matches_limo_face`: box x-range within 0.03 m of the LIMO's.
- [ ] Run → fail; implement; run → pass.

### Task 2: `decide_column`

**Files:** Create `include/ar_parking/column_choice.hpp` (header-only), `test/test_column_choice.cpp`; modify `CMakeLists.txt`.

```cpp
enum class ColumnAction { kEnter, kPass, kStop };
// Deadline rule for column col (1..3). Spec §8.
ColumnAction decide_at_deadline(const CellOccupancy & occ, int col, double blocked_ratio);
// Early rule: first column that is kFree with all earlier columns kBlocked; 0 if none.
int early_choice(const CellOccupancy & occ, int first_open_col);
```

- [ ] Tests on a `CellOccupancy` fed by synthetic scans: free→enter; blocked→pass; unsure with lower ratio than next→enter; unsure with higher/equal ratio→pass (tie → more through beams enters); col 3 unsure→enter; col 3 blocked→stop; `early_choice` returns 2 for layout (B, F, ?), 0 for (?, F, B).
- [ ] Fail → implement → pass.

### Task 3: path start of shift + `pick_goal_shift`

**Files:** Modify `include/ar_parking/reference_path.hpp`, `src/reference_path.cpp` (new trailing argument `double shift_x0 = 0.0`: shift runs over `[shift_x0, shift_x0 + shift_len]`; throw if `x_turn < shift_x0 + shift_len`). Create `include/ar_parking/goal_shift.hpp`, `src/goal_shift.cpp`, `test/test_goal_shift.cpp`; extend `test/test_reference_path.cpp`.

```cpp
struct GoalShiftParams { double range = 0.10, step = 0.02, clear_ok = 0.05;
  double limo_x = 0.22, limo_y = 0.32; };
// Minimum distance between the car rectangle swept along path and the boxes (inf if no boxes).
double path_clearance(const ReferencePath & path, const std::vector<Box> & boxes,
  double front, double rear, double half_width);
// Grow an observed box to at least LIMO size (x centred, y extended south from the north face).
Box grow_to_limo(const Box & seen, const GoalShiftParams & p);
// Sideways goal shift [m] for the column in map. 0 if clearance at 0 ≥ clear_ok.
double pick_goal_shift(const ParkingMapConfig & map, const std::vector<Box> & neighbours,
  double radius, double front, double rear, double half_width, double lane_offset, double shift_len,
  double shift_x0, const GoalShiftParams & p);
```

- [ ] Tests: `shift_x0` −0.15 gives y = lane_offset at x = 0.15; default argument reproduces the old points exactly; no neighbours → 0; centred neighbours → 0; west neighbour 0.02 m from the shared line → positive shift, clearance larger than at 0; result always within ±range.
- [ ] Fail → implement → pass.

### Task 4: `ParkingMission` auto-column mode

**Files:** Modify `include/ar_parking/parking_mission.hpp`, `src/parking_mission.cpp`, `test/sim_world.hpp`, `test/test_parking_mission.cpp`.

New `ParkingConfig` fields: `bool auto_col = false; int default_col = 2; CellScanParams scan; GoalShiftParams goal_shift; double scan_timeout = 0.5; int scan_keep = 200;`

New API: `void on_scan(double t, const std::vector<float> & ranges, double angle_min, double angle_increment); int chosen_col() const;` (0 = not chosen) `const CellOccupancy & occupancy() const;`

Behaviour (`auto_col` only):
- From activation, `on_scan` stores (raw pose at t, ranges, angles), at most `scan_keep`. When anchored, each scan goes to `CellOccupancy` with the pose mapped by `corr_`. `anchor_at` resets the occupancy and replays the stored scans.
- `kTrack` before a choice: follow the line y = 0, heading 0 with the existing control law (`k = −k_lat·y − k_head·yaw` at the latency-predicted pose), speed `v_approach`; `max_lat_error` and the front guard apply.
- Each step: `early_choice`; else when `x ≥ centre(k) + goal_dx − radius_plan − vx·latency` for the next open column k run `decide_at_deadline` (`kStop` → `kFail` "no free cell"). If no scan was ever received at the first deadline, or the last one is older than `scan_timeout` → choose `default_col` if still ahead, else the next open column.
- On choice: set `c_.map.target_col`, rebuild `map_`, compute `shift_x0` (decision D3), `pick_goal_shift` from neighbour boxes, rebuild `path_`, re-project, event `"column N chosen (…)"`. From then on the existing tracking code runs unchanged (including `v_corridor`).

`sim_world.hpp`: `SimScan` ray-casts a 360°, 0.5° scan from the true pose against `SynthVision::limos`-style boxes; `run_parking` takes it as an optional argument and calls `on_scan` at 10 Hz; `RunResult` gains `int col`.

- [ ] Tests (each with LIMOs in the two blocked row-1 cells, true-pose cell fit checked against the chosen column's map):
  - `auto_col_parks_in_col1`, `_col2`, `_col3`: `phase == kDone`, `col == k`, `fit.corners_out == 0`.
  - `auto_col_col2_matches_fixed_col2`: final true pose within 0.02 m of the `auto_col = false` run.
  - `no_lidar_uses_default_col`: no scans → col 2.
  - `all_blocked_fails`: three LIMOs → `kFail`, car never turns (|yaw| < 0.2 rad).
  - `reanchor_rebuilds_occupancy`: start line seen late with a 0.3 m wrong fallback prior → still the right column.
  - `no_speed_up_before_choice`: with `v_corridor` 0.35, speed command ≤ `v_approach` while `chosen_col() == 0`.
  - existing tests untouched and green.
- [ ] Fail → implement → pass (whole package test suite).

### Task 5: node, config, docs

**Files:** Modify `src/parking_node.cpp` (declare the new parameters, forward `/scan` to `mission_->on_scan`, log the choice and per-column stats in the status string), `config/parking.yaml` (`auto_col: true`, all draft thresholds with comments), `README.md` (new section: flow, parameters, tuning from bags).

- [ ] Build the package with tests; all green.
- [ ] `parking_replay` does not read scans yet — note it in the README as the next step for bag tuning.
