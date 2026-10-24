# HANDOFF 2026-10-24 — B3 step 2 registered; item (a) built; item (b) next

Written for: the next chat session (design and review) on NSKsim, Article 3.
Repo: `~/Desktop/NSKsim`. HEAD at writing: `0d110f3`.

---

## 1. Where things stand

- **Step 2 spec registered.** `docs/specs/SPEC_b3_step2.md` (S2) v1 at `ad2b7f4`
  (sha256 `ae0cd32e…5463af9bfc`, 590 lines). Rulings 1–15, conflicts X1–X17 and
  additions A1–A3, all made in chat on 24 Oct 2026.
- **Item (a) built and committed** at `0d110f3`:
  - `experiments/corpus/build_offline.py` (1,279 lines), the offline driver of S2 §1.9;
  - `experiments/corpus/k0_rebuild_check.py` (182 lines);
  - `experiments/slam/run_offline_maps.sh` (ROM): stopper grace 10 s → 60 s (D19);
  - tests `test_build_offline.py` (77) and `test_run_offline_maps_grace.py` (5), all pass.
- **k0 rebuild: PASS.** B2's k0 bag, rebuilt through the new driver, gave four maps
  byte-identical to B2's (pgm sha256 equal; yaml equal apart from `image:`). Each cut built
  once, with no dropped scans, no leftovers and no SIGKILL, in about 32 min (cut 1200:
  21 min 25 s). So the driver reproduces BAT's path, and the 8 Oct 2026 package upgrade
  did not change the offline build.
- **Commits since the last handoff:** `23f8042` (that handoff), `ad2b7f4`, `0d110f3`.
- **Read-only reports** (gitignored, `experiments/logs/splice/`):
  - `step2_inputs.md` (IN2, 553 lines, `bdb6f45e…a616bec`), the inventory S2 cites;
  - `step2_inputs_b.md` (542 lines, `68b62c84…93be7c34`), a second inventory from an
    accidental rerun, kept as a record and not cited. It missed the package upgrade but
    found the points that became X10–X17.
- **Test outputs** (gitignored): `experiments/logs/b3test/` (stripped bags of about
  0.5 GB, logs, `b3test_b2rebuild_k0_build_offline.json`) and
  `experiments/maps/b3test_b2rebuild_k0_cut*_gated_extfix_robot0.*`. Safe to delete once
  nothing more is wanted from them.
- **Current item: (b),** the world and truth-file inputs. Nothing started.

## 2. S2 in brief (the spec holds the detail and the citations)

- **Build order (§1.1), no simulation first:**
  - (a) offline driver and k0 test. **Done.**
  - (b) BO, CRB, FWT, GW, RH and RD's parts on GW's path take a world file and a truth
    file. S1 §4 item 14: no world path keeps today's behaviour; any other path needs its
    truth file or refuses. Each is tested on B2 data with `room_knowledge`'s files against
    B2's outputs, equal in every field but the provenance fields the test names (X6);
    FWT's `self_check` is one.
  - (c) the coverage stage, then its calibration on the five B2 cut1200 gated extfix
    maps; the threshold is ruled in chat and registered as an amendment before the trial.
  - (d) the graph driver: GW, SW and EW per cut map, no judges; its records must equal the
    judges' per-map files on B2's 20 maps (X6).
  - (e) SIM's `world_path` and `world_name` arguments, defaults unchanged.
  - (f) trial rooms 74, 105 and 842, written by RG and committed; each SDF's sha256 must
    equal CCT's, while the truth sha256 differs by design (it carries the commit).
  - Then `run_one.py` and `run_batch.py`; simulation last.
- **Simulation:** two shakedown runs in `room_knowledge` (K 0, then K 1; they give D21's
  seed check), then the trial: rooms 74, 105 and 842, K 0–4, 15 runs. About 16–18 h for
  the 17 runs (§1.5). Trial rooms are never dropped: a run failing twice pauses the trial,
  and a coverage cause goes back to step 0 (X3).
- **Names (X5):** run `b3_<room>_a<N>_k<K>`, prefix `b3_<room>_a<N>`, stems
  `<prefix>_k<K>_cut<C>_gated_extfix_robot<K>`; REC writes `experiments/logs/b3/`.
- **Stop (§1.3, X9):** the mark is the wall stamp in the explorer's `goal #1` line; the
  recorder stops at mark + 1,230 s / 0.90 (1,366.7 s of wall); C4 at `--min-sim 1200`
  judges afterwards. Nothing attaches to the live stack.
- **Coverage (§1.4):** the share of RG's free points (0.05 m grid, `robot_radius`,
  reachable, computed from the truth file's boxes with RG's own code) whose cell in the
  cut1200 extfix map, placed by the truth-file spawn, is free under TM's three-state
  reading. Points off the map count as uncovered.
- **Stages and record (§1.6):** 14 stages. RH runs in full (X8). FWT gates only cut1200's
  on-wall score at the truth spawn (≥ 80 %), read from its JSON. Record: JSON plus
  `runs.tsv`, with D12–D17 log-line counts (A3). D15–D17 sit behind the reachability
  precheck, which stays off, so the trial really tests D12–D14.
- **Teardown (§1.7):** a Python runner, one session per stage, in B2's order. Grace: 120 s
  for the recorder's flush, 60 s per launch, then SIGTERM and SIGKILL 30 s later. The
  stage fails only if the recorder did not flush or a process survives the kill.
- **Offline (§1.9):** serial; extfix only; BAT's checks inside the driver (X7, A1); failed
  builds redone from the same stripped bag; a cut failing three times pauses (X2).
- **Install and packages (§1.11):** the runner sources `/opt/ros/jazzy` and the repo-root
  install, never `ros2_ws/install`, and refuses unless the repo files it uses equal HEAD
  and the install matches source. **Ali holds the ROS and Gazebo packages before the
  first runner run**; each run records a hash of their versions.
- **Disk (§1.13):** a run refuses to start under 10 GB free; the trial keeps every bag and
  segment, about 1.2–1.3 GB per run (19–21 GiB for the 17 runs, against 36 GB free).
  Corpus retention is ruled once the speed test sets the corpus size.
- **Drop share (X4):** dropped rooms above 10 % of rooms attempted stop the corpus and
  send the work back to step 0.
- **Knowledge-world tools (X10):** they gain no world argument and refuse `b3_` inputs.
- **Open (§4):**
  1. the coverage threshold;
  2. how step 3 sets the simulation speed;
  3. SJ and EJ in a generated room: X1 and X11–X17 are gathered there, with one more open
     question (EJ's `truth` block in its results record has no source when EJ casts
     nothing). Closed by an amendment after a **judges inventory, before step 3**.

## 3. Item (a): what to know

- Exit codes: 0 every cut built; 1 stopped (preflight, CRB, `--start`, strip, library
  hash, params not `det`); 2 bad arguments; 3 a cut's third failed build; 4 a leftover
  survived SIGKILL; 130 and 143 for SIGINT and SIGTERM.
- A wrong library after a build, or a params file that is not `det`, stops the run
  instead of redoing it, since a redo would load the same binary (ruled 24 Oct).
- It overwrites nothing, refuses ROM's other environment settings, and needs
  `SLAM_TOOLBOX_OVERLAY` exported in the environment, never on a command line.
- Untested: the preflight's check that the four scripts exist (the one planted bug no
  test caught).
- The 60 s grace applies to BAT's builds too; BAT's comment at lines 906–908 still says
  10 s.

## 4. Suggested first move: item (b)

- Split it into commits, BO first, since CRB, FWT, GW and RH read through it: (b1) BO's
  world and truth inputs and its refusal rule; (b2) CRB and FWT; (b3) GW and RD's parts;
  (b4) RH. Each with its B2-data equality test under X6.
- The judges stay out of (b) until their inventory and amendment (§4 item 3). That
  inventory is read-only and can come any time before step 3.

## 5. Observations

- B2 k0's mean RTF over the first 60 s of its window was 0.89, against 0.987 over the
  full 1,200 s (C4's lines at each cut). The stop rule's 0.90 floor applies to the whole
  window, so it does not bite, but runs start slower than their average.
- Our room stays atypical: central share 0.917 against 0.27–0.33 for generated rooms
  (previous handoff §5). If our room scores worse in P-B1 or B4, check this first; Article
  3 should report it.

## 6. Owed, outside B3

- Article 1 text: check that it says the run-time merge is the fixed 0.7/0.3 average and
  the trained merger is never called (TR Q9).
- `.claude/settings.local.json`: the duplicate `"Bash(grep:*)"` at line 57 (by hand), and
  a check whether splitting line 48 left a broad `ros2 *` allow; allow read-only ros2
  commands only. Before the runner build.
- Package hold (S2 §1.11): before the first runner run; chat gives the block.

## 7. Notes for the next session

- **Wrong-block pastes, twice.** The inventory prompt was rerun by mistake and overwrote
  IN2 (restored from Claude Code's `/tmp` scratchpad), and an old Claude Code reply was
  pasted again. When unsure what ran, a read-only check (`head -1`, `sha256sum`, `ls`)
  settles it; chat then re-issues the current block so the newest one is the right one.
- **Spec passes and the judges.** Each pass over S2 found new judge conflicts (X11–X17);
  a circuit breaker moved the judges into one open item so registration did not stall.
  Expect the judges inventory to need the same care.
- **Sourcing.** Blocks that build maps or run the simulator source the repo-root install
  (`~/Desktop/NSKsim/install/setup.bash`), not `ros2_ws/install` (RDM:214–230; S2 §1.11).
  Other blocks keep the usual two source lines.
- **Garbled echo.** A long pasted block can echo garbled in the terminal and still run
  correctly; judge by the output lines.
- **Commit pattern that worked:** Claude Code writes the message file and lists the files;
  Block A shows status and message and reruns the tests; Block B pins each file's sha256,
  stages by name, checks the staged count and commits.
- Working rules unchanged: replies 120–130 words excluding code; plain English; prompts
  under a "(for Claude Code)" heading with any fresh-session flag inside the block; every
  command block labelled with terminal, sim-required, blocking and expected wall time;
  commit messages via files in `experiments/logs/msgs/` and `git commit -F`; explicit
  `git add` by filename; `git --no-pager`; `&&` chains; only Ali commits, only chat gives
  commit blocks.
