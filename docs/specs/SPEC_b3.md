# SPEC B3 — world generator, corpus runs, embedder and merger (v1)

Status: **registered**, 22 Oct 2026, by the commit that adds this file. Predictions P-B1,
P-B2, P-M1, P-M2 and the merger attempts M1–M5 are fixed from this commit.

Changes from draft 0: all rulings closed; all TO READ items answered (TR); absolute
facing direction dropped; speed test rebuilt on the registered predictions; merger
attempts named in advance; corpus runner work listed.

Inputs:
- `HANDOFF_2026-10-20_b2_frozen_b3_corpus_decided.md` (H20)
- `experiments/logs/splice/b3_inventory.md` (`af8a2c05…`) (INV)
- `experiments/logs/splice/b3_spec_inputs.md` (`99909300…`) (IN)
- `docs/specs/B2_FREEZE.md` (`cb3064ce…`) (FRZ)
- `experiments/logs/splice/b3_toread.md` (`e918d371…a949`, at HEAD `4ba0a0b…`) (TR)

---

## 1. Purpose

B3 builds what B4 needs: an embedder trained on our own face graphs instead of FB15k-237,
and a ruling on the merger. One world gives one graph at full coverage (INV §4), so B3
generates many rooms, records full Gazebo runs in them, and trains on the maps those runs
produce.

B3 has two parts:
- **B3a, the embedder.** Retrained on face graphs. Judged by P-B1 and P-B2 (§9).
- **B3b, the merger.** A new design, trained on face graphs. Judged by P-M1 to P-M3 (§10).
  It closes the Article 1 thread: the old merger's graph channel is constant for every
  input, fifteen repairs could not fix it (Article 1, §8), and at run time the trained
  merger is never called (TR Q9).

---

## 2. Order of work

Sequential, one problem at a time.

| Step | What | Depends on |
|---|---|---|
| 0 | Explorer and mapper defect fixes (own spec) | — |
| 1 | Generator, gate G1 (rebuild our room), clearance check (§3.3) | — |
| 2 | Corpus runner (§4), one run end to end, unattended | 1 |
| 3 | Speed test (§6) | 0, 2 |
| 4 | Gate G2 (five runs in the rebuilt room) | 0, 2, 3 |
| 5 | Corpus size chosen from the speed test | 3 |
| 6 | Corpus runs | 4, 5 |
| 7 | B3a: embedder training and judging | 6 |
| 8 | B3b: merger training and judging | 7 |

Steps 1 and 2 can be built before step 0 is finished, but nothing is recorded for the
corpus until step 0 is done: the training maps come from the same robots, so their defects
would enter the training set.

---

## 3. The world generator

### 3.1 Scope (v1)

Generated rooms use only the knowledge world's parts (ruling 20 Oct, option A). Doorways,
odd shapes and curved walls are left out. Widening the scope later is a new spec version,
and it means retraining the embedder and rerunning every result on the narrow set. Room
size and layout are listed for the possible NSK re-scaling.

### 3.2 Fixed parts (from `knowledge_world.sdf`, IN §2)

- **Outer wall:** the same in every room. Four boxes, 20.2 × 0.1 × 0.3 m, centred at
  (0, ±10) and (±10, 0). Inner size 19.9 × 19.9 m; inside corners at (±9.95, ±9.95).
- **Ground plane, lighting, physics block:** copied from the knowledge world, except
  `real_time_factor`, which the runner sets (§6).
- **Start spots:** the five `DOT_POSES` at `08617b2` (IN §3), never moved.
- **Names:** outer walls `wall_*`, inner slabs `maze_*`, as in the knowledge world, so the
  existing stages recognise them (TR Q1).

### 3.3 Inner walls (slabs)

| Rule | Value | Source |
|---|---|---|
| Count | 2 to 6 | ruling 20 Oct |
| Direction | along x or along y only, yaw 0 | ruling 20 Oct |
| Length | 5.0 to 7.0 m, the range of our own slabs | ruling 21 Oct; IN §2 |
| Thickness, height | 0.2 m, 0.3 m | ruling 21 Oct; IN §2 |
| Touching | no slab touches another slab or the outer wall | our room has none (S:78) |
| Minimum gap | 1.0 m between any two walls, outer wall included | ruling 22 Oct |
| Start-spot clearance | 1.0 or 2.0 m, set by the clearance check below | ruling 22 Oct |

- **Reachability.** With no walls touching and every gap at least 1.0 m, all free space
  is connected, so every face can be seen. The generator still checks it on a 0.05 m
  grid, as a guard against bugs.
- **Why 1.0 m gaps.** The robots plan with `robot_radius` 0.11 and `inflation_radius` 0.25
  (IN §4). In a 1.0 m gap the robot's centre has 0.78 m of room ((1.0 − 2 × 0.11)), and
  0.50 m lies outside the inflation on both sides ((1.0 − 2 × 0.25)). Our own room's
  closest pair is 1.9 m apart, so 1.0 m is already tighter than anything the robots have
  driven through.
- **Clearance check (step 1, after G1).** Generate seeds 0–999 at each clearance. Use
  2.0 m unless either holds:
  - more than 10 % of seeds are dropped, or any slab count (2–6) keeps fewer than 150
    rooms;
  - the share of inner-wall length inside the central 10 × 10 m is less than half the
    share at 1.0 m.

  Otherwise use 1.0 m. Log both runs' figures. No simulation; about 5 minutes. 2.0 m is
  the default because it keeps our room's start conditions (nearest wall about 2.0 m).

### 3.4 Sampling

- Each room has an integer seed. Layout = f(seed), deterministic.
- Slabs are drawn one at a time (direction, length, centre), and a draw that breaks a
  rule in §3.3 is rejected and redrawn. A room that cannot be completed in 1,000 draws is
  dropped, and the drop is logged.
- The number of slabs is drawn uniformly from 2 to 6.
- **No duplicates:** a room whose slab set matches an earlier room's within 0.05 m is
  dropped.
- **Yaw guard:** the shared SDF parser keeps only x and y from each pose (TR Q1), so a
  rotated wall would be read as axis-aligned with no error. The generator asserts yaw 0
  on every wall it writes, and the runner re-checks it on the SDF it loads.

### 3.5 Output per room

- `worlds/gen/room_<seed>.sdf`, the world file.
- `worlds/gen/room_<seed>.truth.json`: every wall as a box (centre, size), every true face
  (two ends, outward normal), every inside corner and slab end, the expected counts
  (walls, slabs, inside corners, slab ends), the seed, the generator commit and the sha256
  of the SDF.
- One log line per room: seed, slab count, draws used, sha256.

### 3.6 Gate G1: the generator rebuilds our room

Given our four slabs as a fixed layout, the generator writes a world whose walls match
`knowledge_world.sdf` (`f5fea67f…`) to within 1 mm in centre and size, wall for wall, and
whose truth file lists the same faces, 4 inside corners, 4 slabs and 8 slab ends as the
schema spec's truth (S:71–85). G1 is a unit test; it runs in CI.

---

## 4. The corpus runner

One script runs one room and one exploring robot, end to end, with no one watching.

- **Launch:** the three B2 stages (IN §6): simulator with `headless:=true`,
  `nav_robots:=[K]`, `truth_odom_robots:=[K]`, the room's world file; recorder with
  `EXPLORER=K`; explorer with `scan_matching:=false`, `free_space_relay:=true`, started only
  after the recorder's subscription guard passes.
- **Others parked:** by default, as in B2 (`wander` false).
- **Stop:** 1,200 s of sim time after the first nonzero command, plus 30 s margin. Not the
  B2 two-hour cap.
- **Cut and build:** the final-corpus pipeline (IN §6): cuts at 60, 120, 240 and 1,200 s
  of sim time from the first command, `TRAVEL_GATE=true`, `--extfix`, then graph_walls,
  schema_walls and edges_walls.
- **Per-run record:** bag, logs, the room's seed and truth hash, sim-to-wall ratio, exit
  status of every stage, and the four graphs.
- **Failure:** a run with any failed stage is kept, marked failed, and rerun once. A room
  with a run that fails twice is dropped whole (all five runs), and logged.

### 4.1 Changes needed (TR Q1)

These stages hard-code the knowledge world or the `08617b2` spawn table. Each must take
the room's world file and truth file instead. Behaviour on the knowledge world must not
change; G1's rebuilt room run through the changed stages must give the same results as
before.

| Stage | Hard-coded now | Needs |
|---|---|---|
| Simulator launch | world path, Gazebo world name; reads `DOT_POSES` directly | launch arguments for world path and world name |
| `bag_overlap.py` (used by `fit_world_transform.py`, `check_run_bag.py`, graph_walls A8–A11) | world file and spawn table | world file and truth file as inputs |
| Schema truth | this room's shape: four `wall_*`, rectangular boundary with four corners, free-standing `maze_*`; registered counts; SDF hash | read shape, counts and hash from the truth file |
| Edges F\* table | as schema truth | as schema truth |
| graph_walls `sdf_wall_faces` (GW:298–303, GW:2181–2190) | requires four `wall_*`; asserts this room's face totals | face totals from the truth file |
| fit_world_transform self-check (FWT:189–195, FWT:982) | fits `phaseB_run1` against the loaded walls, expects 96.4 % | run only on the knowledge world; in generated rooms skip it and log the skip |
| Schema and edges judges (SJ:2035–2054, EJ:110–112) | row stem pattern, SDF hash, schema run folder | take the room's truth hash, stem pattern and run folder as inputs; thresholds and counts unchanged |

Stages that read no world and need no change: recorder, explorer, strip and replay,
schema_walls, edges_walls.

---

## 5. Runs per room, test and validation sets

- **Five runs per room**, one per start spot, one robot exploring, as in B2 (ruling
  21 Oct). Each run gives four graphs, one per cut.
- **Placeholder size:** 50 rooms, 250 runs, 1,000 graphs. The real size is chosen after
  the speed test (§2, step 5).
- **Test set:** 10 generated rooms, chosen at random from the seed list before any
  training, plus our own room's five gate-G2 runs (§7). Training never sees them, and
  nothing is tuned on them.
- **Validation:** 5 generated rooms, drawn at random from the seed list after the test
  rooms and before any training (ruling 22 Oct). Used for early stopping, for the weight
  between the two training terms (§9.2), and for judging each merger attempt (§10).
- **Sizes:** test 10 rooms and validation 5 rooms, fixed whatever the corpus size;
  training gets the rest (35 at the placeholder size).
- **Test rooms are opened once** for B3a's final checkpoint and once for B3b's final
  configuration. Nothing is chosen from test results.
- The old 20 B2 maps stay as B2's record; they are not used in B3 training or testing.

---

## 6. Speed test

Runs after step 0 (the fixes), before the corpus size is chosen.

- **Room:** the rebuilt knowledge world (G1's output), so the registered predictions
  apply as written.
- **Runs:** five per speed, one per start spot, one robot exploring, headless; exactly
  the G2 design. Every registered prediction is a count out of 20 maps, 5 cut1200 maps
  or 20/20/40 true elements, and both judges refuse any other row count (TR Q2), so
  fewer runs cannot be judged.
- **Speeds:** `real_time_factor` 1.0, 1.5 and 2.0; 15 runs, about 4 hours.
- **Speed check:** sim time over wall time, from the bags, at least 0.95 of the target
  over the 1,200 s window.
- **Quality check:** each speed's 20 maps go through the registered schema and edges
  predictions, P-S1 to P-S8 and P-E1 to P-E4, thresholds as registered. A speed passes
  if it passes every prediction the 1.0 runs pass. A prediction the 1.0 runs fail is not
  used to judge speed; it is logged and sent back to step 0. The judges are run with the
  rebuilt room's truth hash and run folders (§4.1); thresholds and counts are as
  registered.
- **Result:** the fastest speed that passes both checks sets the time per run, and so the
  corpus size.
- Record: the physics block is named `"1ms"` but steps at 0.01 s (IN §5). Noted, not
  changed.

---

## 7. Gate G2: the pipeline works on our rebuilt room

Five runs in the rebuilt room, one per start spot, at the speed the speed test chose,
through the corpus runner. G2 passes if their 20 maps pass the same registered
predictions the B2 maps passed: P-S1 to P-S8 (schema) and P-E1 to P-E4 (edges), with the
thresholds as registered. Not "the same maps as before": the fixes change how the robots
move, and no two runs are identical. The judges are run with the rebuilt room's truth hash
and run folders (§4.1); thresholds and counts are as registered.

G2's five runs are also our room's test maps (§5).

---

## 8. What the embedder sees

### 8.1 Nodes (faces)

Two values per face, from the map alone (rulings 21 and 22 Oct):

| Feature | Encoding | Source field (edges node, IN §7) |
|---|---|---|
| Length | metres, divided by 19.9 | `L` |
| Closed ends | 0, 1 or 2, divided by 2 | `end_states` |

So `input_dim` = 2. No position and no absolute direction: the robots' maps share
neither origin nor heading (closes E-O1). Direction enters only through the links (§8.2).

**Closed end** (ruling 22 Oct): an end whose state is `occupied`. `unknown` and `free`
are open. `end_states` takes only these three values (TR Q4).

### 8.2 Links

Four kinds, relation ids 0–3:

| Id | Kind | Turn from source face to target face |
|---|---|---|
| 0 | corner, left | facing direction turns +90° |
| 1 | corner, right | facing direction turns −90° |
| 2 | slab | opposite (180°) |
| 3 | facing | opposite (180°) |

- The turn is computed in each map's own frame from the two faces' stored `n_hat`
  (outward normal; `axis` is the side the face looks out of, TR Q3), so it does not
  depend on the start pose.
- The face graph stores each link once, with i < j (TR Q5). The data loader adds the
  reverse direction; a corner link is id 0 one way and id 1 the other.
- Check, run once in the loader's tests: the turn from `n_hat` agrees with the stored
  `near_end` order on every corner of the B2 maps (TR Q5 found 33 of 33).

### 8.3 Freeze items closed here

| Item | Closed by |
|---|---|
| E-O1 (position in features) | §8.1: no position, no absolute direction |
| E-O2 (feature vector, relation ids) | §8.1, §8.2 |
| E-O5 (misaligned or unseen slab ends) | an unseen slab end is an open end (§8.1) |
| O2 (empty bearing histograms) | bearing histograms are not features |
| S-O5 (the "in view" rule) | §8.4 |

### 8.4 The "in view" rule (closes S-O5)

Independent of the map. For each run and cut, replay every recorded scan of the exploring
robot from its true pose (`/model/robot_K/pose`) against the room's true walls (the truth
file), using the recorded ranges' beam angles and the 8.0 m range limit.

- A **face point** is seen if the recorded and replayed ranges agree within
  max(3σ, 0.01 m), σ being the lidar noise standard deviation in the robot model
  (ruling 22 Oct). The stock burger `model.sdf` has gaussian noise, mean 0, σ 0.01 m
  (TR Q6), so the tolerance is 0.03 m.
- An **inside corner** is in view if seen points lie within 0.30 m of the corner on both
  of its faces (ruling 22 Oct).
- A **slab end** is in view if seen points lie on its end face, or within 0.30 m of the
  end on both long faces.
- A **facing pair** is in view if both faces have seen points over at least half their
  overlap.

Recorded, not changed: the schema spec's corner tolerance `tau_c` is 0.2707 m, 0.029 m
under 0.30 m; corner finding itself uses face matching, not a distance (TR Q7).

Found-element rates before cut1200 use the in-view elements as their denominator. The old
offline emulation (S:392–405) is not used.

---

## 9. B3a: training and judging the embedder

### 9.1 Model

KGEmbedder as in Article 1 (INV §3): GATv2, hidden 32, 2 layers, 2 heads, output 32, mean
pool. Changes: `input_dim` 2, `num_relations` 4, and a data loader for face graphs in
place of the hard-coded FB15k-237 loader.

### 9.2 Objective (ruling 21 Oct, option C)

- **Link guessing,** the old method updated: hide some links; predict whether a link
  exists and its kind (4 classes). All maps, all cuts.
- **Same-room rule,** full maps only (ruling 21 Oct): the five 1,200 s maps of a room are
  pulled together and maps of other rooms pushed apart. Partial maps get no same-room
  term, so they stay apart, as B4 needs.
- **Weight** of the same-room term: candidates 0.1, 0.3, 1 and 3. Pick the one with the
  highest same-room nearest-map rate on the validation rooms, among those whose
  validation median similarity rises at every cut (the P-B2 rule). If none rises at
  every cut, B3a fails P-B2 at validation and the result is reported.

### 9.3 Predictions (to register before training)

- **P-B1, same room.** On the 11 test rooms' full maps (55 maps), the nearest other map
  by cosine similarity is from the same room in at least 80 % of cases. Chance is about
  7 % (4 same-room partners among 54).
- **P-B2, partial maps move toward the full ones.** For each test map sequence (55
  sequences of four cuts), take its cosine similarity to the mean of its room's *other*
  four full maps. The median over sequences rises at every step: cut60 < cut120 <
  cut240 < cut1200.

### 9.4 Output

A checkpoint with the embedder's weights, the config, the corpus manifest hash and the
seed, saved under AgentManager's keys: `epoch`, `val_loss`, `autoencoder_state` (TR Q8).
Not under `model_state`, which AgentManager does not read.

Requirement for B4 (TR Q8): AgentManager today cannot load a checkpoint without
`merger_state`; the engine's configure step fails and the `/nsk/*` services never
appear. The B4 spec must change the loader to accept a missing `merger_state` and use
the fixed rule, so B4 can run on B3a alone if B3b fails.

---

## 10. B3b: the merger

- **Design:** cross-attention between the graph's nodes and the embedding, as Article 1
  names for its next step. Trained on the same corpus, after B3a, with B3a's embedder
  frozen. Inputs and loss carried over from Article 1's merger as recorded in TR Q9.
- **Run time today:** the merge is always the fixed 0.7/0.3 average
  (`agent_manager.py:154`); the trained merger is loaded but never called (TR Q9). P-M3
  needs the merger wired into the run-time path; that change belongs to the B4 spec.
- **P-M1, graph channel alive:** at least 8 of 32 output units active, and the output
  differs between graphs (no constant output, as Article 1's collapse had).
- **P-M2, embedding kept:** cos(z\*, z) > 0.90 on the test rooms, the bar Article 1's
  repairs could not reach together with P-M1.
- **P-M3, in B4:** the merger beats the fixed 70/30 rule on B4's convergence measure
  (registered in the B4 spec).

### 10.1 Attempts (ruling 22 Oct, option B; run in order, stop at the first pass)

| Id | Change from previous | Layers | Heads | Residual | Variance term |
|---|---|---|---|---|---|
| M1 | cross-attention, as named in Article 1 | 1 | 2 | fixed z + attn | no |
| M2 | add variance term (std ≥ 1 per unit, per batch) | 1 | 2 | fixed | yes |
| M3 | deeper | 2 | 2 | fixed | yes |
| M4 | learned gate on the residual | 2 | 2 | learned | yes |
| M5 | more heads | 2 | 4 | learned | yes |

- All: seed 0, same epochs and early stopping; each trained once, nothing changed
  between them.
- Each attempt is judged on P-M1 and P-M2 on the **validation** rooms. The first that
  passes both is then judged once on the test rooms.
- If none passes, Article 3 reports the failure and B4 runs with the fixed rule. The
  thread is closed either way.

---

## 11. Open items

**Rulings needed:** none.

**Outside this spec, owed:**
- Article 1 text: check that it states the run-time merge is the fixed 0.7/0.3 average
  and the trained merger is never called (TR Q9).
- The auto-mode allow-list check owed at the start of a fresh session (H20, FRZ); not done
  in the TR session.

**Moved out of B3's blocking path:**
- The face-offset hypothesis (H20 §3.1) no longer sets a noise model, because B3 uses full
  simulation. It stays an Article 3 note, checked from the node positions.

**Deferred to the possible NSK re-scaling:** room size, layout rules, wider room scope.
