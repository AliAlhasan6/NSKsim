# HANDOFF 2026-10-23 — B3 steps 0 and 1 done; step 2 next

Written for: the next chat session (design and review) on NSKsim, Article 3.
Repo: `~/Desktop/NSKsim`. HEAD at writing: `f31bcc8`.

---

## 1. Where things stand

- **Step 0 is closed.** `docs/specs/SPEC_b3_step0.md` v1, registered at `c41607e`
  (sha256 `02c1aa5a…e33a`, 314 lines). It fixes no explorer or mapper code. Its only
  fix is D21: the corpus runner passes `seed:=0` from step 2 on.
- **Step 1 is closed.** `docs/specs/SPEC_b3_step1.md` v1 at `7f066d9`, v1.1 at `34686da`
  (sha256 `a9147628…efee`, 465 lines). Built and committed:
  - `experiments/analysis/room_truth.py` (RT), `591c337`;
  - `experiments/gen/room_gen.py` (RG): core `c9cd6fb`, modes `5a19f49`;
  - outputs in `worlds/gen/`, `f31bcc8`: `room_knowledge.sdf` and `.truth.json`,
    `manifest.tsv`, `clearance_check.tsv` and `.txt`.
- **Clearance verdict: 2.0 m** (B3 §3.3). At both 1.0 and 2.0 m: 0 of 1,000 seeds
  dropped; fewest kept per slab count 181 (5 slabs); central share 0.269 at 2.0 m
  against half of 0.331 at 1.0 m.
- **Tests, all passing:** test_room_gen.py 92 (G1's comparison with the committed files
  now runs), test_room_truth.py 21, test_schema_walls.py 31, test_edges_walls.py 39. RT's
  run also had test_schema_judge.py 74, test_edges_judge.py 61, test_graph_walls.py 63.
- **Commits since the last handoff:** `1a550ca` (that handoff), `c41607e`, `7f066d9`,
  `34686da`, `591c337`, `c9cd6fb`, `5a19f49`, `f31bcc8`.
- **Read-only reports** (gitignored, `experiments/logs/splice/`): `step0_defects.md`
  (DEF, `4ea407ce…37eb`) and `step1_inputs.md` (IN1, `5f653c0e…3552d08`).
- **Current step: step 2, the corpus runner.** Nothing started.

## 2. Step 0 rulings (all in SPEC_b3_step0)

- **Rule:** step 0 fixes only a defect that enters the training maps through the bag and
  that no later check can catch. Later checks: G2, the speed test, and the runner
  coverage check (new, step 2).
- **Limit:** offline-build fixes land before G2; from G2 on the offline build is frozen
  (G2's maps are test maps).
- **Placements:**
  - Step 0: D21 only. The first runner test checks that two engine starts with
    `seed:=0` log the same draws.
  - Step 2: D12–D17 (coverage check, trial in narrow-gap rooms); D19 (a SIGKILLed relay
    is a failed offline build, rebuilt from the same bag; lengthen the stopper's grace).
  - Before G2: D9 (confirm the cause from the extfix maps, then fix).
  - Not fixed: D1, D2 online. This departs from B2_FREEZE.md:647.
  - Recorded only: D4 online, D6, D7, D8, D20, D23. Fixed earlier: D10, D11.
  - Kept out by workarounds the runner must keep: `--extfix` with the pinned binary
    (D2 offline), the relay (D3), `TRAVEL_GATE` with `DETERMINISTIC` (D4 offline, D5),
    truth poses with scan matching off (D18), the truth file for placement (D22).
- **Failure rules:** a run failing coverage is rerun once. In the step 2 trial a second
  failure sends the work back to step 0; in corpus runs it drops the room, reported with
  its reason.
- **Found:** B2's "99 % coverage" (H0927:174) is the map's free area against its own
  final value (map_saturation.py:295), not room coverage. B2 has no truth-based coverage.

## 3. Step 1 rulings (all in SPEC_b3_step1; readings in the code's docstrings)

- **Truth file:** B3's fields plus the spawns (`08617b2` constants), faces tagged
  boundary, long or cap, outside corners, links, F\* by E's registered cast (ρ 0.1, v0.2,
  caps as occluders), caps, GW's box-face totals, the narrowest and same-facing gaps, the
  clearance. One function in RT; readers read the file. Truth hash = the file's sha256.
  The SDF header gives the seed only; the commit lives in the truth file.
- **Judges** (SJ, EJ) run only in our room's layout (speed test, G2); their 6.0 m
  same-facing gap does not limit the generator.
- **Generator:** `random.Random(seed)`, whole-centimetre draws (S1 §1.6); Euclidean gap
  and clearance with float tolerance 1e-9; duplicates under the square's 8 symmetries,
  our room earliest; reachability on a 0.05 m grid at `robot_radius`.
- **Seeds:** 0–999 for the clearance check and step 2's trial rooms; the corpus from
  1000; `random.Random(20261022)` draws 10 test, then 5 validation rooms.
- **Commit check:** writing into `worlds/gen/` needs RG, RT, the knowledge world SDF,
  every repo module RG imports, and the five NAV files to equal HEAD (reading 27).
- **Readings:** 7 in RT's docstring, 27 in RG's. All accepted.

## 4. Step 2: what it has to do

From B3 §4 and §4.1, S0 §4, S1 §1.13–1.15 and S1 §4 items 1 and 14:
- **Runner** (B3 §4): one room, one exploring robot, end to end, unattended. Headless
  sim, `nav_robots:=[K]`, `truth_odom_robots:=[K]`, the room's world, `seed:=0`;
  recorder; explorer with `scan_matching:=false` and `free_space_relay:=true`; stop
  1,200 s after the first command, plus 30 s; cuts 60/120/240/1,200; the final-corpus
  pipeline; per-run record; failure rules.
- **B3 §4.1 changes:** world path and world name launch arguments (SIM:347 and SIM:710
  hard-code the knowledge world; setup.py installs only `worlds/*.sdf`); bag_overlap,
  FWT, CRB and GW take the room's world and truth file; schema truth, edges F\* and GW's
  face totals come from the truth file; FWT's self-check is skipped in generated rooms;
  the judges take the truth hash, stem pattern and run folder.
- **Also ruled for step 2:** every reader of `BO.WORLD_SDF` (run_health,
  wall_attribution, invert_spawn_poses, diagnose_*, bag_viewpoint_diversity) takes the
  room's files or refuses. A stage given no world path keeps today's behaviour on the
  knowledge world; any other world path needs its truth file. `room_knowledge` counts as
  generated, and its results must match the knowledge world's (B3:160–161). FWT keeps its
  `fc050c4` default on the knowledge world. The runner never edits a hashed SDF; if it
  sets the speed through a copy, it records the copy's hash.
- **Open, for step 2 to rule** (proposals in S1 §4 item 1):
  - the coverage measure and threshold, calibrated on the five B2 cut1200 gated extfix
    maps before a threshold is set;
  - how many trial rooms (narrowest-gap kept rooms, seeds 0–999 at 2.0 m);
  - the share of dropped rooms that stops the corpus.
- **Suggested first move:** a read-only step 2 inventory, as for steps 0 and 1.

## 5. Observations

- **Our room is atypical.** Its central share is 0.917 (22/24); generated rooms pool at
  0.27 (2.0 m) to 0.33 (1.0 m). If our room scores worse in P-B1 or in B4, check this
  first. Article 3 should report it.
- `room_knowledge.sdf` is not byte-identical to `knowledge_world.sdf`, so SJ's registered
  hash check cannot pass on it unchanged; the judges take the rebuilt room's truth hash
  instead (B3 §6, §7).

## 6. Owed, outside B3

- Article 1 text: check it says the run-time merge is the fixed 0.7/0.3 average and the
  trained merger is never called (TR Q9).
- `.claude/settings.local.json`: the duplicate `"Bash(grep:*)"` at line 57 (by hand), and
  a check whether splitting line 48 left a broad `ros2 *` allow. If it did,
  `ros2 topic pub`, `service call` and `bag reindex` pass today; allow read-only ros2
  commands only.

## 7. Notes for the next session

- **Pagers:** git opened `less` mid-block and swallowed the pasted lines after it. Every
  git command in pasted blocks uses `git --no-pager`.
- **Re-issued blocks:** a commit block run twice committed in-progress work under the
  wrong message (`583362f`, undone with `git reset --mixed c9cd6fb`). Before re-issuing a
  commit block, ask whether the first one ran.
- **Chain commit steps with `&&`,** so a failed test stops the commit.
- **Block pattern that worked:** Block A (`status --short -uall`, sha256, tests, `cat` the
  message), then Block B (add by name, `diff --cached --stat`, `commit -F`, `log`).
- Claude Code twice more ran a "fresh session" prompt in its existing session; both
  results were kept after it re-checked hashes. When a text needs review, ask Claude Code
  to print it in full; attaching files is rarely done.
- Working rules unchanged: replies 120–130 words excluding code; plain English; prompts
  under a "(for Claude Code)" heading with any fresh-session flag inside the block; every
  command block labelled with terminal, sim-required, blocking and expected wall time,
  sourcing both ROS setup files; commit messages via `printf '%s\n'` into
  `experiments/logs/msgs/` and `git commit -F`; explicit `git add` by filename; only Ali
  commits, only chat gives commit blocks.
