# SPEC B3 step 0 — scope (v1)

Status: **registered**, 22 Oct 2026, by the commit that adds this file. The rule, the
placements of D1–D23 and the failure rules are fixed from this commit.

Changes from draft 0: D19, D21 and D23 ruled; failure rules combined; the basis's limit,
the coverage ruling, the wall height and a seed check added; relation to SPEC_b3 and
unnumbered observations added; open items cut to three.

This spec records the step 0 scope ruled in chat on 22 Oct 2026 and decides nothing new.
Written 22 Oct 2026 by Claude Code at HEAD `1a550ca`. No other file was edited, no
simulation was run, and no state-changing git was used. Every claim carries `file:line` or
`log:line`; **INFERRED** marks anything concluded rather than read.

## Inputs and short names

- **B3:** `docs/specs/SPEC_b3.md`, registered at `b54d9dc` (B3:3). It is the same file at
  `1a550ca`: `git diff --stat b54d9dc 1a550ca` lists only the 22 Oct handoff.
- **DEF:** `experiments/logs/splice/step0_defects.md` (gitignored), sha256
  `4ea407ce…488c37eb`, written at `b54d9dc` (DEF:1). The D-numbers and DEF's short names
  (FRZ, W, D, S, H0927, H1004, H1010, BAT, ROM, EL, SIM, EXP, PITCH, L/ and the rest) are
  used as DEF:10–31 defines them.
- **Added here:**

| Short | File |
|---|---|
| ES, AM | `ros2_ws/src/nsk_swarm/nsk_engine/engine_server.py`, `…/nsk_engine/agent_manager.py` |
| RN, CM | `ros2_ws/src/nsk_swarm/nsk_swarm/robot_node.py`, `…/nsk_swarm/convergence_monitor.py` |
| PY | `ros2_ws/src/nsk_swarm/config/nsk_swarm_params.yaml` |
| SETUP, TECH | `ros2_ws/src/nsk_swarm/setup.py`, `TECHNICAL.md` |
| MS, RH, BO | `experiments/analysis/map_saturation.py`, `…/run_health.py`, `…/bag_overlap.py` |

- **Not read:** `docs/handoffs/HANDOFF_2026-10-22_b3_registered_step0_inventory.md`,
  added at `1a550ca`. Its §4 is an earlier step 0 proposal, which this ruling replaces
  (chat, 22 Oct).

---

## 1. Rule

Step 0 fixes only a defect that enters the training maps **through the bag** and that **no
later check can catch**. The later checks are G2 (B3 §7), the speed test (B3 §6) and the
runner coverage check (§4.3 here). B3 §4 itself has no coverage check (B3:139–154).

Basis:
- The training maps are offline builds from each run's bag (B3:148–150), and the bag is
  kept (B3:151). A defect in the offline build can therefore be fixed later by rebuilding
  the maps. BAT:142–144 then applies: a rebuilt binary must "re-make the maps rather
  than mixing them".
- G2 and the speed test run only in the knowledge world's layout (B3:202–203, B3:226).
  They cannot catch a defect that shows only in generated rooms.

**Limit on the basis.** Offline-build fixes land before G2. From G2 on, the offline build
is frozen, because G2's maps are test maps (B3:233) and test rooms are opened once
(B3:192–193).

---

## 2. Placement of D1–D23

| ID | Placement | Reason | Sources |
|---|---|---|---|
| D1 | Not fixed (online) | All five B2 runs had it, and G2 runs with it; the coverage check (§4.3) sees its effect in generated rooms, since G2 and the speed test run only in the knowledge layout (§1); an explorer-only fix is unsafe, because of the shared costmap origin (§7, INFERRED) | DEF:85–113; DEF:411–414; W:650–653; B3:173 |
| D2 online | Not fixed | All five B2 runs had it, and G2 runs with it; the coverage check (§4.3) sees its effect in generated rooms, since G2 and the speed test run only in the knowledge layout (§1); see the note below | DEF:116–144; W:964–967 |
| D2 offline | Kept out by workaround | `--extfix` with the pinned binary (§3) | DEF:135–144; BAT:76–91, BAT:146; B3:149 |
| D3 | Kept out by workaround | Relay, online and offline (§3) | DEF:146–165; EL:196–197; BAT:551, BAT:870 |
| D4 online | Recorded only | The parked tail comes after the explorer finishes (INFERRED) | DEF:182–187; DEF:421; H0927:91–92, H0927:174; B3:146 |
| D4 offline | Kept out by workaround | `TRAVEL_GATE` (§3) | DEF:179–186; BAT:148–153, BAT:170 |
| D5 | Kept out by workaround | `DETERMINISTIC`, forced (§3) | DEF:189–205; BAT:120–124, BAT:133 |
| D6 | Recorded only | G2 and the speed test see its effect in the knowledge layout, and the coverage check (§4.3) sees it in generated rooms (§1) | DEF:207–229; B3:208–216, B3:226–231 |
| D7 | Recorded only | Accepted behaviour, never called a defect; the divergence ray set accounts for it | DEF:231–239; D:216 |
| D8 | Recorded only | UNTESTED; frozen as an Article 3 limitation | DEF:241–249; FRZ:602 |
| D9 | Before G2 | Offline-build defect; confirm the cause from the existing extfix maps, then fix | DEF:251–264; H1010:165–167; FRZ:648 |
| D10 | Fixed earlier | `0f48865` | DEF:266–272 |
| D11 | Fixed earlier | `2ba821f` | DEF:274–280 |
| D12 | Step 2 | Explorer behaviour, through the bag; only generated rooms test it, so coverage check and trial | DEF:282–298; B3:93–95 |
| D13 | Step 2 | As D12 | DEF:282–297, DEF:299 |
| D14 | Step 2 | As D12 | DEF:282–297, DEF:300 |
| D15 | Step 2 | As D12 | DEF:282–297, DEF:301 |
| D16 | Step 2 | As D12 | DEF:282–297, DEF:302 |
| D17 | Step 2 | As D12 | DEF:282–297, DEF:303 |
| D18 | Kept out by workaround | Truth poses with scan matching off (§3) | DEF:309–329; B3:142–143 |
| D19 | Step 2 | Ruled: a SIGKILLed relay is a failed offline build, rebuilt from the same bag; step 2 lengthens the stopper's grace | DEF:331–342; ROM:278–280, ROM:305–315; FRZ:649; B3:151–154 |
| D20 | Recorded only | No effect on the measure; for Article 3 | DEF:344–353; D:1605–1606; FRZ:650 |
| D21 | **Step 0**, no code | Enters through the bag as load. No later check can catch it: the draw changes at every engine start, so a heavy draw could fail a speed-test or G2 run for a reason unrelated to what those checks test (INFERRED). Ruled: `seed:=0` from step 2 on | DEF:355–364; H0927:93–97, H0927:213–221; ES:92–96 |
| D22 | Kept out by workaround | The truth file for placement (§3) | DEF:366–372; BAT:115–118; B3:156–171 |
| D23 | Recorded only | No node or launch file loads the YAML, so it changes nothing; not loaded in B3 | SIM:349; PY:1–15; SETUP:22–23; TECH:132 |

### Step 0: D21, ruled 22 Oct

How a run sets the knowledge engine today:
- Every simulator launch starts the engine node, the five robot nodes and the convergence
  monitor, with no condition (SIM:722–725, SIM:787–800, SIM:802–826).
- SIM passes the engine only `num_robots` and `seed` (SIM:455–461). The `seed` argument
  defaults to −1, unseeded (SIM:599–604; ES:50, ES:92–103). The B2 runs logged
  "Seed: unseeded" (L/b2maps_k0_sim.log:18).
- Each agent's dataset index is the engine's own default, `[0, 900, 1800, 2700, 3600]`
  (ES:47), as the B2 runs logged (L/b2maps_k0_sim.log:17). PY:10 holds other values,
  but SIM never passes PY (D23).
- An index beyond the collected graphs wraps around (AM:78–81, AM:88–93), so agent 4's
  3600 lands on position 429 of the 3,171-graph train split (H0927:218–219).
- No launch argument switches the engine off. SIM declares ten arguments (SIM:579–694),
  and `seed` is the only one that reaches the engine (SIM:455–461).

**Why no later check can catch it.** The draw changes at every engine start
(H0927:213–217), so a heavy draw could fail a speed-test or G2 run for a reason unrelated
to what those checks test (INFERRED). k2's heavy draw, 17,212 nodes, raised control-loop
misses to 4.5 per minute against 0.6 (H0927:93–97).

Ruling:
- **Seed.** The corpus runner passes `seed:=0` from step 2 on. ES seeds `random`, `numpy`
  and `torch` before the graphs are drawn, which ES:92–96 says makes their order
  deterministic (ES:97–100). The argument exists (SIM:599–604), so no code changes, and
  step 0 holds no code.
- **Engine off: not chosen.** The engine, robot nodes and monitor start unconditionally
  (SIM:722–725, SIM:787–800, SIM:802–826), and RN and CM wait for the engine's services
  with no way out (RN:314–317; CM:178–180).
- **Indices** stay at the default (ES:47). The 3600-to-429 wrap is recorded, not fixed
  (AM:88–93; H0927:218–219).
- **Draw size.** The first runner test logs each agent's draw size (§4.2).

### D23: `params_file` never used (recorded only, ruled 22 Oct)

- SIM:349 sets `params_file` to `config/nsk_swarm_params.yaml`, and nothing uses it. No
  other line in `ros2_ws/src` or `experiments` names the file, and no node opens it by
  name (grep). SETUP:22–23 installs it, and TECH:132 says it "documents" the parameters.
- Its 13 keys (PY:3–15): `num_robots`, `comm_range`, `share_interval`,
  `service_timeout_sec`, `nsk_base_path`, `checkpoint_path`, `config_path`,
  `dataset_indices`, `world_size`, `walk_speed`, `walk_turn_max`, `monitor_interval`,
  `convergence_threshold`.
- **Ruled: recorded only.** No node or launch file loads the YAML (above), so it changes
  nothing.
- **Not loaded in B3.** Its `dataset_indices` (PY:10) differ from the engine default
  (ES:47), so loading it would change the D21 draw (INFERRED).
- Three keys would touch motion if the file were loaded: `world_size`, `walk_speed` and
  `walk_turn_max` drive the robot node's wander driver (RN:200–202, RN:463, RN:577–578,
  RN:710). Even then they would change nothing in B3 runs (INFERRED): the wander driver
  sends no command while `wander` is false (RN:567–568; SIM:687–694; B3:145), and their
  values equal what SIM passes (PY:11–13; SIM:365–367).
- No key is read by the explorer or its launch file (grep of EXP and EL). None is a
  slam_toolbox parameter (INFERRED from the names).

### Step 2: D12–D17 and D19

- **D12–D17** go through the coverage check (§4.3) and a trial of the runner in the
  narrowest-gap generated rooms, before step 3 (§4.4). A run that fails coverage is
  rerun once; in the trial, a second failure sends the work back to step 0 (§4.5).
- **D19, ruled 22 Oct:** a SIGKILLed relay is a failed offline build, not a failed run.
  The runner rebuilds that map offline from the same bag; it never reruns the simulation
  or drops the room for this, so B3:153–154's rerun and drop do not apply. Step 2 still
  lengthens the stopper's grace, now SIGKILL 10 s after SIGTERM (ROM:278–280,
  ROM:305–315). The sources had no answer (DEF:340–342).

### Before G2: D9

Confirm the cause from the existing extfix maps, then fix. The sources give no cause; DEF
offers an INFERRED one, a far edge that is rounded and so can retreat by a cell
(DEF:259–261). FRZ:648 sends D9 "before the B3 test recordings", and G2's runs are the
first test maps (B3:233).

### Not fixed: D1 and D2 online

All five B2 runs had them (D1: DEF:99–100, INFERRED there; D2 online: DEF:125). G2 runs
with them, because it goes through the corpus runner (B3:226–227), which leaves the
explorer unchanged (B3:173) and runs the online deb (B3:141–144; DEF:143–144). The
coverage check (§4.3) sees their effect in generated rooms, since G2 and the speed test
run only in the knowledge world's layout (§1).

This **departs from** FRZ:647, which puts the explorer and mapper defects "Before the B3
test recordings", and from H1010:337–338, which carries the half-cell reading and extent
truncation as the open online defects. It **matches** B3:173, where the explorer needs no
change, and the online deb in B3 §4.

### Recorded only, fixed earlier, kept out by workarounds

- **Recorded only:** D4 online, D6, D7, D8, D20 and D23, for the reasons in the table.
- **Fixed earlier:** D10 (`0f48865`) and D11 (`2ba821f`).
- **Kept out by workarounds:** D2 offline, D3, D4 offline, D5, D18 and D22 (§3).

---

## 3. Workarounds the runner must keep

| Workaround | Keeps out | What the runner must do | Source |
|---|---|---|---|
| `--extfix` with the pinned binary | D2 offline | Build through `--extfix`, with libtoolbox_common `f7171cb029990f75`; if the binary is rebuilt, re-make the maps | BAT:76–91, BAT:142–146; B3:149 |
| Relay, online and offline | D3 | `free_space_relay:=true` on the explorer (default false); `FREE_SPACE_RELAY=true` offline | EL:196–197; B3:143–144; BAT:551, BAT:870 |
| `TRAVEL_GATE` and `DETERMINISTIC` together | D4 offline, D5 | `DETERMINISTIC` is forced (`DET_MODE=true`); `TRAVEL_GATE` defaults to false and must be set | BAT:120–124, BAT:133, BAT:148–153, BAT:170; B3:149; DEF:415–416 (the pairing, INFERRED there) |
| Truth poses with scan matching off | D18 | `truth_odom_robots:=[K]` (default `[]`) and `scan_matching:=false` (default true); `SCAN_MATCHING=false` offline | SIM:666–668; EL:177–178; BAT:870; B3:142–143 |
| The truth file for placement | D22 | Each stage reads the room's truth file instead of the `08617b2` spawn table | B3:156–171, B3:166; BAT:115–118 |

---

## 4. Handed to later steps

### 4.1 For step 1: wall height

Generated walls keep the knowledge world's 0.3 m height (B3:68, B3:83). The pitched scan
plane reaches 0.2833 m within 8.1 m (DEF:423–425; PITCH:8), about 1.7 cm under the wall
top (INFERRED in DEF:424). Lower walls would let long forward beams pass over (DEF:425,
INFERRED).

### 4.2 D21 in the runner (step 2)

- The corpus runner adds `seed:=0` to B3:141–144's simulator arguments, from step 2 on
  (§2).
- The first runner test logs each agent's draw size. The engine already prints each
  agent's dataset index and node count (AM:103–105; L/b2maps_k0_sim.log:7292–7296), and
  the runner keeps the logs (B3:151).
- **Seed check.** The first runner test also checks that the seed works: two engine
  starts with `seed:=0` must log the same dataset index and node count for every agent
  (AM:103–105). If they differ, D21 goes back to step 0.
- The runner does not load PY (D23, §2).

### 4.3 The runner coverage check (step 2)

B2 has no truth-based coverage measure, and B3 §4 has no coverage check (B3:139–154).
Ruled: step 2 defines a measure against the room's truth and calibrates it on the five
B2 maps before a threshold is set. The five B2 maps are the five cut1200 maps of the
gated extfix corpus, one per run (`experiments/maps/b2maps_k<K>_cut1200_gated_extfix_robot<K>.pgm`,
K = 0–4). The measure and the threshold stay open (§5).

What B2 has:
- **H0927's 99 %** (H0927:174) comes from MS (H0927:106–114), function `milestones`
  (MS:174–180). It is the sim time at which the online map's free area first reaches
  99 % of **its own final value** (MS:295, MS:309). It reads one OccupancyGrid topic from
  the bag (MS:118–152), here `/robot_K/map` (L/b2maps_k0_saturation.log:1), and no world
  or truth file (MS:232–242). A run that never reaches a pocket still reaches 99 % of its
  own final (INFERRED).
- **Timing.** MS reports seconds into the map stream (MS:315–316). H0927's seconds after
  the first command equal the 99 % sim time (k0: sim 494.6 s,
  L/b2maps_k0_saturation.log:11) minus H0927's "Sim at 1st cmd" (k0: 105.850 s,
  H0927:62). All five runs match to rounding, so the subtraction was done outside MS
  (INFERRED).
- **RH's COVERAGE** (RH:29–34, RH:2096–2120) only checks that the true path came within
  the lidar's 8.0 m of an outer wall at least once. It reads the walls through BO's
  `WORLD_SDF`, the knowledge world (BO:41; RH:81–83; RH:494–500).
- **For the new measure:** the truth file lists every wall as a box, but no free area
  (B3:122–125).

### 4.4 The step 2 trial

A trial of the runner in the narrowest-gap generated rooms, before step 3 (B3:43–44). The
gap rule is at least 1.0 m (B3:85), tighter than anything the robots have driven
(B3:93–95). A run that fails coverage is rerun once, and a second failure sends the work
back to step 0 (§4.5).

### 4.5 Coverage failures and dropped rooms (step 2 on)

- A run that fails coverage is rerun once.
- **In the step 2 trial,** a second failure sends the work back to step 0.
- **In corpus runs,** a second failure is a failed stage under B3:153–154 and drops the
  room, reported with its reason. Reasons are reported because drops hide the layouts the
  explorer handles worst.
- Open: the share of dropped rooms that stops the corpus and sends it back to step 0 (§5).

### 4.6 D19 (step 2)

- **Grace.** Step 2 lengthens the stopper's grace, now 10 s from SIGTERM to SIGKILL
  (ROM:278–280). The one case seen is L/b2maps_k4_cut1200_gated_extfix_offline.log:20
  (DEF:333–334).
- **A SIGKILLed relay** is a failed offline build, not a failed run. The runner rebuilds
  that map offline from the same bag, and never reruns the simulation or drops the room
  for it (§2).
- The rebuild uses the same build, so §1's limit holds. Under `DETERMINISTIC` a replay of
  the same bag is byte-identical (DEF:200–202), so the rebuild should give the same map
  plus the relay's summary (INFERRED).

### 4.7 D9 (before G2)

Confirm the cause from the existing extfix maps, then fix (§2). This falls within §1's
limit: the offline build is frozen from G2 on. If D9's fix changes the offline binary,
§3's pinned binary moves with it and the maps are re-made (BAT:142–144).

---

## 5. Open, for ruling

1. **The coverage measure and its pass threshold** (§4.3), calibrated on the five cut1200
   maps of the gated extfix corpus before the threshold is set.
2. **How many trial rooms** (§4.4).
3. **The share of dropped rooms that stops the corpus** and sends it back to step 0
   (§4.5).

---

## 6. Relation to SPEC_b3

| SPEC_b3 | Tension | How this spec settles it |
|---|---|---|
| B3:51–53 | Records nothing for the corpus until step 0 is done, because the robots' defects "would enter the training set". That reason also covers offline-build defects | The rule stands: nothing is recorded before step 0. Step 0 holds only bag defects that no later check catches; offline-build defects are fixed by rebuilding, before G2 (§1) |
| B3:192–193 with B3:233 | Test rooms are opened once, and G2's maps are test maps, so a rebuild after G2 would change test maps after G2 has judged them (INFERRED) | §1's limit: offline-build fixes land before G2, and from G2 on the offline build is frozen |
| B3:41 | Calls step 0 "Explorer and mapper defect fixes" | The title predates the ruling. This spec governs what step 0 contains: D21 only, with no code (§2) |

---

## 7. Unnumbered observations

Recorded from DEF; none has a D-number.

- **Shared costmap origin.** The SLAM map and both costmaps share one origin,
  (−10.862, −10.275) (L/b2maps_k0_explore.log:1235). If Nav2's static layer also reads
  that origin ROS-style, a fix to EXP alone would split explorer and planner by half a
  cell (DEF:411–414, INFERRED there; Nav2 source not read). Cited in D1's row (§2).
- **k4's goals.** Three consecutive `FUTILE_NO_PROGRESS` goals within 0.6 m of each
  other, each blacklisted (L/b2maps_k4_explore.log:1354, 1413, 1451; DEF:419–420). No
  handoff mentions it (DEF:420). k4's last goal was a 25.6 m trip back to a corner
  (L/b2maps_k4_explore.log:1824; DEF:421–422).
- **O10.** The offline tracer turns `-inf` readings into 7.9 m of free space, while the
  live relay leaves them (H1015:149–152; FRZ:600). It touches the divergence ray set, not
  the maps (DEF:163–165).
- **Handoffs outside the repo.** DEF did not cover `HANDOFF_2026-09-29_*` or
  `HANDOFF_phaseB2_schema_entry.md`, which are held outside the repo (DEF:42–45;
  H19:112–113; H20:292).
