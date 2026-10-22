# SPEC B3 step 1 — generator, gate G1, clearance check (v1.1)

Status: **registered** as v1, 22 Oct 2026, at `7f066d9`; v1.1, 22 Oct 2026, by the commit
that makes this change. The rulings of §1, the tests of §3 and the items of §4 marked
"Ruled 22 Oct" are fixed from this commit.

Changes from v1: §1.13 no longer puts the commit in the manifest, which has no commit
column.

Changes from draft 0: C1–C13 ruled; O-a, O-b and O-c ruled; the SDF header carries the seed
only; §4's defaults ruled as proposed, except item 18 (ruled anew) and the three items left
open for step 2.

This spec records the step 1 rulings made in chat on 22 Oct 2026 and decides nothing new.
Written 22 Oct 2026 by Claude Code at HEAD `c41607e`. No other tracked file was edited, no
simulation was run, and no state-changing git was used. Every claim carries `file:line`;
**INFERRED** marks anything concluded rather than read, and **INFERRED (computed)** a figure
computed from the cited files. §4 marks each item "Ruled 22 Oct" or "Open, step 2". The
conflicts found while drafting, and their rulings, are listed in §5.

## Inputs and short names

- **B3:** `docs/specs/SPEC_b3.md`, registered at `b54d9dc` (B3:3).
- **S0:** `docs/specs/SPEC_b3_step0.md`, registered at `c41607e` (S0:3).
- **IN1:** `experiments/logs/splice/step1_inputs.md` (gitignored), sha256
  `5f653c0e…3552d08`, written at `c41607e` (IN1:3). Its short names are used as IN1:15–34
  defines them (SDF, SIM, BO, GW, SJ, EJ, FWT, NAV0…NAV4, CI and the rest). Its open items
  are cited as IN1 §6.1 (items 1–15) and §6.2 (points A–I).
- **Added here:**

| Short | File |
|---|---|
| E | `docs/specs/SPEC_b2_edges.md` |
| SW, EW | `experiments/analysis/schema_walls.py`, `…/edges_walls.py` |
| TSJ, TSW, TEW | `ros2_ws/src/nsk_swarm/test/test_schema_judge.py`, `…/test_schema_walls.py`, `…/test_edges_walls.py` |
| RG | `experiments/gen/room_gen.py` (new in step 1) |
| RT | `experiments/analysis/room_truth.py` (new in step 1) |

---

## 1. Rulings (22 Oct 2026)

### 1.1 Places (IN1 §6.1 items 1, 14)

- Generated files go in a new top-level `worlds/gen/`, as B3:121–122 names it. No top-level
  `worlds/` exists at `c41607e` (`ls`).
- The simulator still reads its world from the package share (SIM:346–347). Step 2 adds
  the world-path launch argument (B3:165).
- Generator: RG. Shared truth function: RT. Neither file nor `experiments/gen/` exists at
  `c41607e` (`ls`).
- G1 and the rule tests go in `ros2_ws/src/nsk_swarm/test/`, the folder CI tests (CI:107).
  They import by repo path, as TSJ:98–106 does (`ANALYSIS`, TSJ:101).
- SW and EW never name RT (C8). `room_truth` and `truth.json` join the forbidden names of
  the existing text checks, TSW:481–484 and TEW:690–693. Neither name appears in SW or EW
  at `c41607e` (grep). Reaching RT through graph_walls is acceptable, as reaching
  `sdf_wall_faces` is today (SW:51; EW:58).

### 1.2 Committed files (IN1 §6.1 item 1)

Committed in `worlds/gen/`:
- the SDF and truth file of the rebuilt room (§1.12), of step 2's trial rooms (§1.10) and of
  every corpus room: training, validation and test;
- `manifest.tsv`: one line per generated or dropped room, with seed, clearance, slab count,
  draws used, SDF sha256, truth sha256, narrowest gap, status and drop reason;
- `clearance_check.tsv` (C5): one line per room of the clearance check, kept or dropped;
- `clearance_check.txt`: the clearance check's summary.

The two clearance files meet B3:111 (each drop logged) and B3:126 (one line per room).
`worlds/` matches no `.gitignore` pattern (`.gitignore`, 22 lines, read in full); the
ignored logs folder is `experiments/logs/` (`.gitignore:8`).

### 1.3 Truth file (IN1 §6.1 item 2; §6.2 B, D)

JSON, Gazebo world frame, metres and radians. It keeps every field B3:122–125 lists: each
wall as a box (centre, size), the true faces (two ends, outward normal), the inside corners,
the slab ends, the expected counts (walls, slabs, inside corners, slab ends), the seed, the
generator commit and the SDF's sha256. It adds:

| Field | Definition or source | Reader it serves |
|---|---|---|
| Five spawn poses (x, y, yaw) | B3:72's `DOT_POSES` at `08617b2`, held as constants in RG with that citation (C3); T19 checks they still equal SIM:134–140 | placement (B3:166; S0:190) |
| Faces of every kind, tagged `boundary`, `long` or `cap` | S:79's 20 are all three tags; S:256's 12 are `boundary` and `long` | SJ (SJ:555); in-view rule (B3:295–296) |
| Outside corners | S:83, S:262 | SJ (SJ:496, SJ:621) |
| Corner-to-face and slab-to-face links | as SJ builds them (SJ:591, SJ:608–609) | SJ; in-view rule (B3:293–296) |
| Facing pairs, with widths and overlaps | §1.3.1 | EJ (EJ:633–675); in-view rule (B3:297–298) |
| Caps and boundary length | EJ:652–660 | EJ |
| GW's box-face totals, by GW's own definition | GW:298–303, GW:2149–2180 | GW `sdf_wall_faces` (B3:169) |
| Narrowest gap | §1.5 | step 2 trial (S0:243); manifest |
| Minimum same-facing gap | as SJ computes it (SJ:610–618) | SJ (SJ:646–648) |
| Clearance used | §1.5 | — |

- One function in RT computes every derived field from the wall boxes. The generator writes
  its output, and readers read the file.
- **Truth hash** (B3:151, B3:171) is the truth file's sha256. The truth file holds the SDF's
  sha256 (B3:124–125).
- **INFERRED (computed)** from GW's definition (GW:2149–2176, `L_MIN` 0.5 at GW:232): a room
  with n slabs has 4(4 + n) box faces, 2(4 + n) long and 4 + 2n inward. For our room
  (n = 4) that is 32, 16 and 12, as GW:298, GW:300 and GW:302 assert.

#### 1.3.1 Facing pairs (O-a)

- **A room's F\*** is E §3.3's cast (E:76–110) at the registered ρ and variant, caps as
  occluders, run on that room's truth (C13). EJ's bounds are "registered in 358650a"
  (EJ:117).
  - **ρ** — E:100–101: "≥ 4 samples at ρ = 0.1, w_min = 0.2." EJ:118:
    `TRUTH_RHO = 0.1          # Q2: truth is cast at the rho the spec writes`.
  - **Variant** — v0.2 (E:1). E:11: "Slab ends are added as occluders (A5)." On truth these
    are the 8 slab end caps (E:81–82). EJ's judged truth casts with caps on (EJ:1266;
    default `caps=True`, EJ:577–578). The caps-off cast is only the v0.1 check (EJ:1427).
  - On our room it must give E's registered 12 pairs and widths (E:151–169): E §5.1's
    table, with v0.2's four widths 0.25 m lower (E:166–169, E:179–180). T14 checks it.
- **Widths** in metres: w_ij = ρ·(|V_ij| + |V_ji|)/2 (E:96–98).
- **Overlap:** the length, in metres, over which the two faces' spans along their shared
  axis overlap. It serves B3 §8.4's "half their overlap" (B3:297–298).

### 1.4 Judges (IN1 §6.2 C)

- SJ and EJ, with their registered counts and thresholds, run only in our room's layout:
  the speed test (B3:202–203, B3:211–216) and G2 (B3:226–231). B3:171's "counts unchanged"
  means those registered counts.
- Truth counts come from the truth file (B3:167).
- So SJ's registered 6.0 m same-facing gap (S:264–265; SJ:505–507, SJ:646–648) places no
  limit on the generator.
- **Found-element rates** before cut1200 (B3:303–304) are computed only where the judges
  run: our room's layout, in the speed test and G2 (C12). No SJ matching runs in generated
  rooms. **INFERRED:** B3 names no other reader of the in-view result (B3:283–304).
- **Check made for the ruling.** No B3 corpus stage names SJ or EJ. The runner builds with
  graph_walls, schema_walls and edges_walls (B3:148–150), and the judges are named only in
  the speed test and G2 (B3:214–216, B3:230–231). graph_walls' A8–A11 validation reads
  world truth and runs unless `--no-validate` is passed (GW:2787–2788, GW:2864–2870); it is
  GW, not SJ or EJ, and B3:166 and B3:169 already cover it.

### 1.5 Geometry (IN1 §6.1 item 5; §6.2 E, F)

- **Gap:** the Euclidean distance between two walls' footprints (their x–y rectangles), for
  every pair that includes at least one slab (C1). Outer wall pairs are exempt; they overlap
  by design (S:71).
- **Clearance:** the Euclidean distance from a start spot to the nearest wall footprint
  (B3:86).
- **Float tolerance only** (C2): a value passes if value ≥ limit − 1e-9 m.
- Our room's 2.00 m (IN1:168–169) still passes 2.0 m. **INFERRED (computed):** 2.9 − 0.9
  evaluates to exactly 2.0 in IEEE double (Python, this session), and the tolerance covers
  a one-ulp miss.
- B3:84's cite of S:78 is a slip: S:78 covers slab pairs only (IN1:389–390). The 1.0 m gap
  rule already forbids touching.

### 1.6 Sampling (IN1 §6.1 item 4; O-b)

- RNG: Python `random.Random(seed)`. Each u is a fresh `rng.random()`, taken in this order:
  1. per room: count = 2 + ⌊5u⌋;
  2. per slab draw:
     1. direction: x if u < 0.5, else y;
     2. length: L = 500 + ⌊201u⌋ cm;
     3. centre x, then centre y: each a whole cm, lo + ⌊(hi − lo + 1)u⌋ over its range.
- Ranges, in cm, with h = L/2: along the slab's axis, ⌈−995 + 100 + h⌉ to
  ⌊995 − 100 − h⌋; across it, −885 to 885. Metres = cm / 100.
- **INFERRED (computed)** check of the ranges: −995 cm is the outer walls' inner face
  (IN1:150–151), 100 cm the gap, and 885 = 995 − 100 − 10, half the 0.2 m thickness. A
  700 cm slab's centre runs −545 to 545 along its axis; a 501 cm slab's runs −644 to 644, its
  ends then 100.5 cm from the outer walls. Our four slabs lie inside these ranges
  (IN1:157–160).
- The 1,000-draw limit (B3:110–111) is per room, rejected draws included.

### 1.7 Duplicates (IN1 §6.1 item 6)

- Two rooms are duplicates if, under one of the square's eight symmetries, some one-to-one
  pairing of their slabs matches direction and has every centre coordinate and length
  within 0.05 m (B3:113–114's tolerance).
- Earlier means lower seed. Our room counts as earliest of all.
- Reason: the embedder sees no direction (B3:248–249), so a rotated copy of a test room
  would leak it into training. Extended (C9): a reflected copy differs only by swapping
  corner ids 0 and 1 (B3:260–261, B3:269), close enough to count as leakage, and the check
  costs nothing. All eight symmetries are kept.
- **INFERRED:** "differs only" holds for the full-coverage face graph. Partial maps also
  differ, because the five start spots (SIM:134–140) are not symmetric under the square's
  symmetries.

### 1.8 Reachability (IN1 §6.1 item 7)

- Grid: 0.05 m over the interior (B3:89–90). **INFERRED (computed):** 398 × 398 cells
  inside ±9.95.
- Free: the cell centre lies at least `robot_radius` from every wall footprint. It is read
  as GW:388–413 does: all five NAV files, stopping if they disagree (C7; GW:398–413). The
  value today is 0.11 (NAV0:167, NAV0:236; IN1:248, IN1:252).
- Flood fill, 4-connected, from robot_0's spot (SIM:135).
- Pass: every free cell and all five spots are reached, and for every face the point
  0.16 m out from its midpoint is reached.

### 1.9 Central share (IN1 §6.1 item 8)

- Each slab's centreline is clipped to |x|, |y| ≤ 5 m. The share is pooled: total inside
  length over total length, across kept rooms (B3:100–101).
- Our room: 22/24 (IN1:170).

### 1.10 Seeds (IN1 §6.1 item 9)

| Seeds | Used for |
|---|---|
| 0–999 | the clearance check at 1.0 and 2.0 m (B3:96–97); step 2's trial rooms, the narrowest-gap kept rooms at the chosen clearance (S0:243) |
| 1000 up | the corpus: the first N kept seeds, N set at step 5 (B3:46, B3:182–183) |

- Test, then validation (B3:184–191): `random.Random(20261022)` shuffles the corpus list;
  the first 10 are test rooms, the next 5 validation rooms.
- A room dropped later is replaced by the next unused kept seed in the same role, and the
  drop is reported (S0:248–255).

### 1.11 Names (IN1 §6.1 item 10)

- Slabs along x are `maze_h<i>`, along y `maze_v<i>`, numbered from 1 by centre x, then
  centre y.
- Our room gives `maze_h1` (−2.5, 3.0), `maze_h2` (2.5, −3.0), `maze_v1` (−4.0, −1.5) and
  `maze_v2` (4.0, 1.5), the names SDF:130–184 uses (INFERRED check against IN1:157–160).
- Outer walls keep `wall_north`, `wall_south`, `wall_east`, `wall_west` (B3:73), which
  GW:2160–2163, SJ:161–162 and RH:125 select by name.

### 1.12 G1 (IN1 §6.1 item 11)

- Layout: our four slabs, fixed (B3:130).
- Output: `worlds/gen/room_knowledge.sdf` and `worlds/gen/room_knowledge.truth.json`, with
  the seed field null. This is the fixed-layout case B3:121–124 does not name (C4; §2).
- Checks:
  1. the same model names as SDF (SDF:70–184);
  2. every wall's centre (x, y, z), size and yaw within 1 mm of SDF, both files read with
     a real XML parser;
  3. BO's parser (BO:472–503) reads the same walls from both files;
  4. the truth file gives S:71–85's counts;
  5. RT on our room equals SJ.truth's output (SJ:554–624);
  6. the spawns equal SIM's `DOT_POSES` (SIM:134–140), through RG's constants and T19 (C3);
  7. our room passes every generator rule at 2.0 m.
- **How it runs** (C11): G1 writes to a temporary folder with the commit passed in, so it
  needs no git. Against the committed `room_knowledge` files it compares everything except
  the truth file's commit field and the truth sha256 in the manifest (§4 item 18).
- Not byte for byte with SDF. **INFERRED:** the rebuilt SDF's sha256 therefore differs from
  `f5fea67f…`, so SJ's registered hash check (SJ:2035–2038) cannot pass on it unchanged.
  B3:214–216 and B3:230–231 already run the judges with the rebuilt room's truth hash.

### 1.13 SDF (IN1 §6.1 items 12, 13)

- Copied from SDF: the physics block (SDF:13–16), the five plugins (SDF:19–30), the lights
  (SDF:33–39) and the ground plane (SDF:41–66).
- Dropped: the stale header (SDF:5–7). A generated header gives the seed only, not the
  commit (ruling 13, changed). The commit stays in the truth file (B3:124), so a room's SDF
  bytes depend only on its seed and the generation rules. The manifest has no commit column
  (§1.2): it binds the commit through the truth sha256, and git records the commit that
  adds each row.
- World name `room_<seed>`, and `room_knowledge` for G1.
- **Accepted** (C6): no generated room is simulated before step 2 adds the world-name
  argument (B3:165); SIM:710 still passes `knowledge_world`. Step 1 runs no simulation.
- Each wall is written in SDF:70–82's pattern, so BO's regex reads it (BO:490–497).
- `real_time_factor` 1.0, as SDF:15.
- For step 2: the runner never edits the hashed SDF. If it sets the speed (B3:70–71,
  B3:208) through a copy, it records the copy's hash too.

### 1.14 Commit field (C11)

- When writing into `worlds/gen/`, the generator records `git rev-parse HEAD` as B3:124's
  generator commit, and refuses to write if its own files differ from HEAD.
- The commit check applies only there. Anywhere else, as in tests, the commit is passed
  in.

### 1.15 Handed to step 2 (IN1 §6.1 item 15; §6.2 G, H)

- Free area for the coverage measure, computed from the boxes (S0:238–239; the measure
  stays open, S0:279–280).
- Every reader of `BO.WORLD_SDF` (IN1:394–397) takes the room's files, or exits with an
  error in a generated room.
- **FWT** (C10): it keeps its `fc050c4` default on the knowledge world (FWT:954;
  B3:159–161). In a generated room the runner passes the truth file and FWT takes the spawns
  from it; without one, it refuses. Step 2's work.

### 1.16 Formatting and determinism (O-c)

- SDF numbers: four decimals.
- JSON: sorted keys, two-space indent, floats rounded to 6 decimals before writing.
- Determinism: the same seed gives the same SDF bytes; the same seed and commit give the
  same truth bytes.
- **INFERRED (computed):** whole-cm values and the fixed sizes (0.1, 0.2, 0.3, 20.2) are
  exact at four decimals. Rounding to 6 decimals moves a value by at most 5e-7 m, inside
  GW's 1e-6 m tolerance on face totals (GW:304).

---

## 2. Relation to SPEC_b3

| Ruling | SPEC_b3 | What the ruling adds |
|---|---|---|
| 1 Places | B3:121–122, B3:133, B3:165 | the top-level folder; the generator and truth-module paths; the test folder; two forbidden names (C8) |
| 2 Committed files | B3:111, B3:126 | which files are committed; the manifest and its columns; per-room clearance lines and the summary (C5) |
| 3 Truth file | B3:72, B3:122–125, B3:151, B3:171 | JSON, frame and units; spawns as `08617b2` constants (C3); tagged faces, outside corners, links, F\* by the registered method, with widths and overlaps (O-a, C13), caps, boundary length, GW totals, gaps, clearance; one function; truth hash defined |
| 4 Judges | B3:167, B3:171, B3:211–216, B3:226–231, B3:303–304 | B3:171's counts read as the registered ones; no limit from SJ's 6.0 m gap; found-element rates only in our layout (C12) |
| 5 Geometry | B3:84–86, B3:104 | Euclidean definitions; gap pairs include a slab (C1); float tolerance 1e-9 (C2); B3:84's cite marked a slip |
| 6 Sampling | B3:108–112 | the RNG; exact draws, order and ranges (O-b); a per-room draw limit |
| 7 Duplicates | B3:113–114 | eight symmetries, reflections included (C9); one-to-one pairing; lower seed first; our room earliest |
| 8 Reachability | B3:88–90 | the free-cell rule, read from all five NAV files (C7); the start cell; 4-connectivity; the pass rule |
| 9 Central share | B3:100–101 | clipping and pooling |
| 10 Seeds | B3:96–97, B3:182–191 | the seed ranges, N, the shuffle seed, replacement |
| 11 Names | B3:73–74 | numbering inside `maze_*` |
| 12 G1 | B3:121–124, B3:128–133 | `room_knowledge.*` with seed null, the fixed-layout case B3:121–124 does not name (C4); seven checks; temporary folder, commit passed in (C11); no byte identity |
| 13 SDF | B3:70–71, B3:115–117, B3:165 | plugins, a header with the seed only, world name, wall pattern, how the speed is set; no simulation before step 2 (C6) |
| 14 Commit | B3:124 | how the commit is read; refusal only when writing into `worlds/gen/` (C11) |
| 15 To step 2 | B3:156–171; S0 §4.3 | free area; the BO readers B3 §4.1 does not list; FWT's default kept, truth-file spawns in generated rooms (C10) |
| 16 Formatting | B3:108 | number formats (O-c); SDF bytes per seed, truth bytes per seed and commit |

---

## 3. Tests to write in step 1

All in `ros2_ws/src/nsk_swarm/test/`, importing RG and RT by repo path (TSJ:98–106). Tests
write to a temporary folder with the commit passed in, so none needs git (C11).

### 3.1 G1

One test per check in §1.12, items 1–7, on `room_knowledge`. Against the committed files it
compares everything except the truth file's commit field and the manifest's truth sha256
(§4 item 18).

### 3.2 One test per rule

| Test | Rule | What it checks |
|---|---|---|
| T1 count | §1.6; B3:80, B3:112 | every kept room has 2 to 6 slabs; count = 2 + ⌊5u⌋ for the room's first u |
| T2 direction, yaw | §1.6; B3:81, B3:115–117 | x if u < 0.5, else y; every slab at yaw 0; the yaw assertion fires on a rotated wall |
| T3 length | §1.6; B3:82 | L = 500 + ⌊201u⌋ cm, so 500 to 700 |
| T4 thickness, height | B3:83; S0:198 | 0.2 m and 0.3 m, z centre 0.15 |
| T5 gap | §1.5; B3:85 | every pair with at least one slab ≥ 1.0 − 1e-9 m; outer wall pairs exempt |
| T6 clearance | §1.5; B3:86 | every spot ≥ c − 1e-9 m; our room passes 2.0 m with robot_1 at 2.00 m |
| T7 centre | §1.6 | whole cm, lo + ⌊(hi − lo + 1)u⌋, inside §1.6's ranges; odd L gives the rounded range |
| T8 draw limit | §1.6; B3:110–111 | a room not completed in 1,000 draws is dropped, with its line in the manifest |
| T9 duplicates | §1.7 | a room matches each of its eight images, reflections included; a shift over 0.05 m does not; the lower seed is kept; our room is earliest |
| T10 reachability | §1.8 | our room passes; a hand-built room with a sealed pocket fails (INFERRED design); disagreeing NAV radii stop it |
| T11 central share | §1.9 | our room gives 22/24 |
| T12 names | §1.11 | our layout gives `maze_h1`, `maze_h2`, `maze_v1`, `maze_v2` |
| T13 seeds | §1.10 | the test and validation lists are reproducible; a replacement takes the next unused kept seed in the same role |
| T14 truth file | §1.3 | every field present; truth hash = the file's sha256; the stored SDF sha256 matches the SDF; for our room, GW's totals as GW:298–303, 8 caps and 19.9 m (EJ:652–660), 20 and 12 faces (S:79, S:256), 16 outside corners (S:83), and F\*'s registered 12 pairs and widths (E:151–169; C13) |
| T15 SDF | §1.13, §1.16 | BO's regex and an XML parser read the same walls; the header gives the seed and no commit; no SDF:5–7 text; world name `room_<seed>`; `real_time_factor` 1.0; four decimals |
| T16 manifest | §1.2 | one line per generated or dropped room, all nine columns |
| T17 commit | §1.14 | writing into `worlds/gen/` is refused when the generator's own files differ from HEAD; writing elsewhere takes the commit passed in |
| T18 names | §1.1 | `room_truth` and `truth.json` added to the name lists at TSW:481–484 and TEW:690–693 |
| T19 spawn drift | §1.3 (C3) | RG's `08617b2` constants equal SIM:134–140 at HEAD; drift fails |
| T20 clearance lines | §1.2 (C5) | `clearance_check.tsv` has one line per seed 0–999 at each clearance, kept or dropped |

### 3.3 Determinism

The same seed gives identical SDF bytes, whatever commit is passed in; the same seed and
commit give identical truth bytes. Both hold in one process and in two fresh ones (§1.16).
**INFERRED:** the second guards against hash-seed or dict-order effects.

---

## 4. Further rulings and open items

Items 3, 7 and 8 were closed by O-a, O-c and C11, and most of item 2 by O-b. Items 2, 4, 5,
6, 9–17, 19 and 20 are ruled as proposed, and item 18 as stated there. Item 1 stays open
for step 2.

1. **From S0 §5** (open for step 2, which designs the coverage check):
   - **a. Coverage measure and threshold** (S0:279–280). **Open, step 2.** Proposal: the
     share of §1.8's free cells that the run's cut1200 map marks free, after placing the
     map by the spawn (S:87–89). Threshold: the lowest of the five B2 cut1200 values
     (S0:219–221), rounded down to a whole percent.
   - **b. Trial rooms** (S0:281). **Open, step 2.** Proposal: the three kept rooms with the
     narrowest gaps at the chosen clearance, five runs each, one per start spot, as a
     corpus room (B3:180–181). That is 15 runs, about the speed test's 4 hours (B3:208,
     INFERRED).
   - **c. Drop share that stops the corpus** (S0:282–283). **Open, step 2.** Proposal: more
     than 10 % of the rooms attempted, the clearance check's bound (B3:98).
2. **Draw details O-b leaves.** **Ruled 22 Oct:** the count's u is not a slab draw
   and does not count toward the 1,000; "draws used" counts slab draws. Each slab draw is
   checked against the gap and clearance rules. Reachability and duplicates are checked once
   the room is complete, and a failure drops the room with its reason.
3. *Closed by O-a* (§1.3.1).
4. **"Every face" in §1.8.** **Ruled 22 Oct:** the 20 tagged faces of §1.3. GW's
   outward box faces lie outside the grid (GW:2126–2129) and are not faces for §1.8.
5. **Duplicate pool.** **Ruled 22 Oct:** each clearance run has its own pool, every
   kept room with a lower seed at the same clearance, plus our room. At the chosen
   clearance, seeds 0–999 therefore come before every corpus seed.
6. **Manifest scope.** **Ruled 22 Oct:** `manifest.tsv` lists the rebuilt room, the
   trial rooms and every seed from 1000 up that the corpus scan reaches, kept or dropped.
   Seeds 0–999 are in `clearance_check.tsv`, so trial rooms appear in both. `manifest.tsv`
   is not the corpus manifest whose hash B3:340 puts in the checkpoint; its sha256 is an
   input to that manifest.
7. *Closed by O-c* (§1.16).
8. *Closed by C11* (§1.12, §1.14).
9. **"Its own files"** in §1.14. **Ruled 22 Oct:** RG, RT, SDF (the fixed parts are
   copied from it), and every repo module RG or RT imports. **INFERRED:** that is EW, SW and
   GW if RT reuses `ew.cast` (EW:322), as EJ does (EJ:602).
10. **G1's yaw tolerance** ("within 1 mm" for an angle). **Ruled 22 Oct:**
    |yaw| ≤ 1e-9 rad, C2's tolerance. Every yaw is written as 0.0000 (§1.16).
11. **RT against SJ.truth.** **Ruled 22 Oct:** compare on SJ.truth's keys: RT's
    `boundary` and `long` faces by name against SJ's 12 (SJ:567–584), the corners
    (SJ:585–592), the slabs (SJ:593–609), the counts (SJ:619–621) and the minimum
    same-facing gap (SJ:610–618), each number within 1e-9. T14 checks RT's added fields.
12. **Model order in the SDF.** BO returns walls in file order (BO:490), and GW and SJ
    inherit it (GW:2150; SJ:568, SJ:594). **Ruled 22 Oct:** SDF's order:
    `ground_plane`, `wall_north`, `wall_south`, `wall_east`, `wall_west` (SDF:42–127),
    then `maze_h<i>` by i, then `maze_v<i>` by i, as SDF:130–184 orders our room.
13. **"Lights."** SDF:33's `<ambient>` is a world element, not a `<light>` (SDF:34–39).
    **Ruled 22 Oct:** copy SDF:32–39 verbatim, `<ambient>` included.
14. **How a reader knows it is in a generated room** (§1.15). **Ruled 22 Oct** (step 2):
    a stage given no world path uses SDF and keeps today's behaviour. A stage given any
    other world path is in a generated room, needs that room's truth file, and refuses
    without one, as C10 rules for FWT. `room_knowledge` counts as generated, and its results
    must match the knowledge world's (B3:160–161).
15. **RT's parameters.** GW's totals depend on `l_min` (GW:2123, GW:232) and F\* on ρ
    (E:85). **Ruled 22 Oct:** RT takes both as arguments, defaulting to GW's
    `L_MIN` 0.5 and E's ρ 0.1 (E:100–101), and writes both into the truth file.
16. **`clearance_check.tsv` columns and hashes** (C5). **Ruled 22 Oct:** the nine
    manifest columns (§1.2). The SDF and truth sha256 are computed from the bytes the
    generator would write, in memory; no room files are written.
17. **Copied SDF blocks and four decimals** (O-c). **Ruled 22 Oct:** the fixed
    blocks (SDF:13–66) are copied verbatim; four decimals apply to the numbers the
    generator writes.
18. **What else carries the commit** (C11). **Ruled 22 Oct:** with the commit out of the
    SDF (§1.13), G1's comparison with the committed `room_knowledge` files skips only the
    truth file's commit field and the truth sha256 in the manifest.
19. **Import cycle** (C7, C8, O-a). **INFERRED:** if RT reuses `ew.cast` (EJ:602), it
    imports EW, which imports SW, which imports GW (EW:58; SW:51). If GW then imported RT,
    which C8 allows, the imports would form a cycle. **Ruled 22 Oct:** GW reads the
    truth JSON (§1.3: readers read the file) and does not import RT; RG, not RT, reads
    `robot_radius` through GW's reader (GW:388–413).
20. **How T19 reads SIM without git** (C3, C11). **Ruled 22 Oct:** parse the
    checked-out SIM file with BO's pattern and `ast.literal_eval` (BO:97–103), not with
    `git show` (BO:84–88).

---

## 5. Conflicts found

C1–C13 were found while drafting and ruled on 22 Oct 2026; the rulings are applied in §1.

- **C1. Gap rule and the outer walls.** Found: B3:85 applies the gap to any two walls,
  outer walls included, but adjacent outer walls overlap (S:71; `wall_north` and
  `wall_east`, SDF:72–75 and SDF:102–105, are 0.0 m apart, INFERRED (computed)). **Ruled:**
  the rule covers every pair with at least one slab; outer wall pairs are exempt (§1.5).
- **C2. The 1 mm allowance.** Found: it admitted values B3:85–86's figures exclude.
  **Ruled:** float tolerance only, value ≥ limit − 1e-9 m (§1.5).
- **C3. Spawn source.** Found: SIM at HEAD against B3:72's `08617b2`. **Ruled:** B3:72's
  values as constants in RG, with a drift test against SIM:134–140 (§1.3; T19).
- **C4. G1's file names.** Found: `room_knowledge.*` with a null seed against B3:121–124's
  `room_<seed>.*`. **Ruled:** kept, recorded as the fixed-layout case (§1.12; §2).
- **C5. Logging of clearance-check rooms.** Found: a summary only, against B3:111 and
  B3:126. **Ruled:** one line per room in `clearance_check.tsv`, plus the summary (§1.2).
- **C6. World name and the launch file.** Found: `room_<seed>` against SIM:710's fixed
  `knowledge_world`. **Ruled:** accepted; nothing is simulated before step 2 adds the
  argument (B3:165) (§1.13).
- **C7. Where `robot_radius` is read.** Found: "from NAV0" against GW's five files
  (GW:398–413). **Ruled:** all five files, stopping on disagreement (§1.8).
- **C8. The import guard.** Found: TSW:478–484 checks names, not imports, and lacked
  `room_truth`. **Ruled:** `room_truth` and `truth.json` join the forbidden names in TSW and
  TEW; reaching RT through graph_walls is acceptable (§1.1; T18).
- **C9. Duplicates and reflections.** Found: the reason covered rotations only. **Ruled:**
  all eight symmetries kept, the reason extended to reflections (§1.7).
- **C10. FWT's default.** Found: ending it conflicted with B3:159–161. **Ruled:** withdrawn;
  FWT keeps `fc050c4` on the knowledge world and takes spawns from the truth file in a
  generated room, refusing without one (§1.15).
- **C11. Git in CI.** Found: no git shown in CI (CI:30–64, CI:48). **Ruled:** the commit check
  applies only when writing into `worlds/gen/`; tests pass the commit in (§1.12, §1.14).
- **C12. Found-element rates in generated rooms.** Found: B3:303–304 named no rooms.
  **Ruled:** computed only in our room's layout; no SJ matching in generated rooms (§1.4).
- **C13. "Exactly EJ's registered F\*" in a generated room.** Found: E registers F\* as the
  12 named pairs of our room, "F\* is these 12 pairs" (E:166; table E:151–164), pinned to a
  file hash (EJ:113–115), so read literally it cannot be a generated room's facing pairs.
  **Ruled:** the method reading. A room's F\* is E §3.3's cast at ρ 0.1 and v0.2, caps as
  occluders, run on that room's truth; on our room it must give E's 12 pairs and widths
  (E:151–169), which T14 checks (§1.3.1).
