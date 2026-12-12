# SPEC B3 step 2 — corpus runner, coverage check, trial (v1.5, registered 24 Oct 2026)

Status: **v1, registered 24 Oct 2026**, by the commit that adds this file; v1.1 adds amendment 1 (item (b), 24 Oct 2026); v1.2 adds amendment 2 (item (b), 26 Oct 2026); v1.3 adds amendment 3 (item (b), 26 Oct 2026). v1.4 adds amendment 4 (item (c), 4 Dec 2026). v1.5 adds amendment 5 (room 74 K3 cut1200 recovery, 11 Dec 2026). The rulings of
§1 and the tests of §3 are fixed from the v1 commit, as amended below. Amendment 4 closes
§4 item 1. Items 2 and 3 remain open. Item 3 requires an amendment before step 3.

This spec, v1, registered 24 Oct 2026, records the step 2 rulings made in chat that day
and decides nothing new. Claude Code wrote draft 0 at HEAD `23f8042` and revised it five
times the same day with the chat's rulings: on §5's conflicts X1–X9 and §4's items 2–6; on
X10, X11 and the additions A1–A3; on X12 and X10's placement; on X13, with a sweep of the
judges' pinned inputs; and on X14–X17 with the judges' circuit breaker. No other file was
edited apart from the commit message, nothing was staged or committed, no simulation was
run, and no ros2, gz, colcon or launch command was used. Every claim carries `file:line`
or `log:line`; **INFERRED** marks anything concluded rather than read, and **INFERRED
(computed)** a figure computed from the cited files. Conflicts with B3, S0, S1 or the code
were listed in §5 and ruled in chat; none is open there.

## Inputs and short names

- **B3:** `docs/specs/SPEC_b3.md`, registered at `b54d9dc` (B3:3).
- **S0:** `docs/specs/SPEC_b3_step0.md`, registered at `c41607e` (S0:3).
- **S1:** `docs/specs/SPEC_b3_step1.md`, v1.1 (S1:3), registered at `34686da` (`git log`).
- Their sha256 values match IN2:12's: B3 `6570246…`, S0 `02c1aa5a…`, S1 `a9147628…`
  (`sha256sum`, this session).
- **IN2:** `experiments/logs/splice/step2_inputs.md` (gitignored, `.gitignore:8`), 553 lines,
  sha256 `bdb6f45e…a616bec`, written at `23f8042` (IN2:3). Its short names are used as
  IN2:15–33 defines them, with those it takes from S1, IN1, DEF and S0 (IN2:17–19): SDF,
  SIM, SETUP, BO, GW, SJ, EJ, RH, FWT, CRB, BAT, FE, NAV0…NAV4, CI, DEF, S, E, EL, ROM, L/,
  ES, AM, MS, RG, RT, SW, EW and the rest; and its own RDM, REC, STRIP, DW, RD, PM, GEN/,
  CCT, CCX, TRK and DPKG.
- **Item names.** IN2's open items are cited as IN2 §7.1 items 1–17 (IN2:449–489) and its
  disagreements as IN2 §7.2 items 1–10 (IN2:491–521). D-numbers (D12–D21) are DEF's, as in
  S0. Rulings 1–15 are the chat's, in the order §1 gives them. X1–X17 are the chat's
  rulings on the conflicts of those names, and A1–A3 its additions, cited where they apply.
  The judges' rulings (X1, X11–X17) are gathered under §4 item 3.
- **Added here:**

| Short | File |
|---|---|
| TM | `experiments/analysis/trinary_map.py` |
| TEST/ | `ros2_ws/src/nsk_swarm/test/` (S1:51) |
| FSTAR | `experiments/logs/splice/edges_truth_fstar_out.txt`, EJ's pinned F\* file (EJ:113–115), sha256 `6dbc3354…` |
| RCH | `ros2_ws/src/nsk_swarm/nsk_swarm/reachability.py` |

---

## 1. Rulings (24 Oct 2026)

### 1.1 Build order (ruling 1; X1, X6, X11–X17)

No-sim work first, in this order:

- **(a) Offline driver** and its k0 test (§1.9).
- **(b) World and truth inputs.** BO, CRB, FWT, GW, RH and the parts of RD that GW uses
  (§1.2) take a world file and a truth file, as S1 §4 item 14 rules (S1:399–403). Each is
  tested on B2 data with `room_knowledge`'s files against B2's outputs (B3:160–161), equal
  in every field but the provenance fields the test names (X6; §3). FWT's `self_check`
  field is one (FWT:1165): B3:170 skips the self-check in generated rooms, and
  `room_knowledge` counts as generated (S1:402).
  - **Judges (X1, X11).** SJ and EJ change in step 2, as B3 §4.1 lists (B3:156–171), since
    the speed test uses them (B3:214–216). They take the truth hash, stem pattern and run
    folder. In a generated room, `room_knowledge` included, SJ's counts and EJ's F\* come
    from the truth file, as B3 §4.1 rules (B3:167–168). S's text and FSTAR, with EJ's world
    check (EJ:730–736), apply only when no world path is given. Every other pin
    (SJ:489–509, SJ:2013–2030; EJ:108–115) becomes an input whose default is today's value,
    so B2's judging is unchanged. The runner still never calls them (§1.12). All of the
    judges' rulings stand as written here, and are gathered under §4 item 3.
  - **S's text (X17).** X11's "S's text" means only what B3 §4.1 moves to the truth file:
    S's truth counts, same-facing gap, SDF hash and spawn rev (SJ:489–509). Every
    threshold, bound, row count, K and cut that S's text sets applies as today
    (SJ:350–488; B3:171), through SJ for EJ too (EJ:1090–1100).
  - **EJ's own casts (X13, X14).** E §5.1's table is the knowledge world's (EJ:335–346). In
    a generated room, `room_knowledge` included, EJ uses no cast of its own: its F\* comes
    from the truth file (X11). There EJ's two tests of its own casts against that table
    are skipped and the skip logged, as B3:170 rules for FWT's self-check: the pre-gate
    check of the cast without caps (EJ:633–675, called at EJ:1429) and G-E1 item 2, the
    cast with caps (EJ:773–801). G-E1 item 1, the per-map structure check (EJ:865–868;
    E:177–178), runs as today. With no world path, G-E1 runs in full. X13 is read by its
    citations (X14); this spec's earlier text called the pre-gate check "item 1".
  - **Item 3 (X15).** G-E1 item 3 is also a test of EJ's own cast (EJ:826–842), so in a
    generated room it is skipped and logged with item 2. There a skipped item does not hold
    back the next step: the gate opens when every item that runs passes (EJ:1271–1277,
    EJ:1290), and its record names the skipped items. With no world path, every item runs
    and gates as today.
  - **Other corpora (X16).** For a corpus other than B2's, SJ's A9 file and EJ's schema run
    are inputs that name that corpus's own files, made the way B2's were made, on the same
    maps. Defaults stay B2's.
    - **A9 file.** One GW run with A8–A11 on (no `--no-validate`, GW:2787–2788) over the
      corpus's 20 maps writes `_validation_<stamp>.json` to GW's out folder
      (GW:2863–2888, GW:2908–2915); SJ reads it from `--a9-dir` (SJ:1967, SJ:2093–2094).
      B2's, `experiments/logs/graph_walls/_validation_20261004T021555Z.json`, is one such
      run: one `generated_utc`, 20 `per_map` entries for the gated extfix maps, and
      `spawn_rev` 08617b2 (read this session).
    - **Schema run.** One SJ run over the same 20 maps writes the per-map files and the
      `schema_judge_<stamp>.json` results file into its `--out-dir` (SJ:1845–1862,
      SJ:1958, SJ:2080–2083, SJ:2089–2090); EJ takes the results file, its sha256 and the
      per-map folder (EJ:108–112, EJ:1399–1400, EJ:1047–1082). B2's is
      `experiments/logs/schema/judge_5a72769_20261018T103953Z/`, whose results file lists
      the 20 gated extfix maps (read this session).
    - **INFERRED:** the order is GW, then SJ with that A9 file, then EJ with that SJ run,
      since each takes the one before as input.
    - **D-E1.** Its "5 of 179" (EJ:462–469, EJ:1101–1106) is checked only on B2's corpus,
      and recorded on any other.
  - **Judges' test (X1, X11–X15).** Re-judging B2's 20 maps with `room_knowledge`'s files
    gives B2's verdicts (B3:160–161); a verdict that differs fails the test and pauses the
    work for a chat ruling. The test names the skipped checks among the fields it ignores,
    as X6 does for FWT's `self_check`: the pre-gate cast check and item 2 (X13).
    **INFERRED:** item 3 joins them under X15. It also checks, by content, that TRK's counts
    equal S's registered counts and that TRK's facing pairs equal FSTAR's. See §3, and §4
    item 3 for an open question on the record.
  - **What the pair check compares (X12, X13).** What E pins: the 12 pairs (E:166), matched
    by their two faces. FSTAR's v0.1 cast and TRK's v0.2 cast differ on four pairs by
    design (E:166–169; S1:110–111). The four width differences must be exactly E's drop,
    0.25 m narrower in TRK on E's four drop pairs (E:166–169, E:179–180), and no other pair
    may differ in width. Sample counts are recorded, not checked:

| Pair | FSTAR (v0.1) | TRK (v0.2) |
|---|---|---|
| E – maze_v1+x | 3.000 m, 30 / 30 (FSTAR:28) | 2.75 m, 27 / 28 |
| N – maze_h2+y | 5.000 m, 50 / 50 (FSTAR:32) | 4.75 m, 47 / 48 |
| S – maze_h1-y | 5.000 m, 50 / 50 (FSTAR:33) | 4.75 m, 47 / 48 |
| W – maze_v2-x | 3.000 m, 30 / 30 (FSTAR:36) | 2.75 m, 27 / 28 |

  - FSTAR is the cast with no end cap (FSTAR:1, FSTAR:6), which EJ reproduces "without
    caps" (EJ:732–733); TRK's is the cast with caps as occluders (S1:102–111; TRK:675 ff.).
  - **Check made for X13.** On today's files the other eight pairs have equal widths, and
    the four above are 0.25 m narrower in TRK (FSTAR:27–38; TRK:675 ff.).
  - **Check made for X11.** TRK's counts are 12 faces, 4 inside corners, 4 slabs, 8 slab
    ends and 16 outside corners (TRK:162–172), and its minimum same-facing gap 6.0 m
    (TRK:818); S registers the same (S:230, S:256–262, S:264).
  - **Sweep: what SJ and EJ read from S's text, E's text, FSTAR and other pinned files,**
    and whether each applies in a generated room. Made for X13; X14–X17 settled the four
    entries it left open.

| Read | Where | In a generated room |
|---|---|---|
| SJ: S's text unchanged since `5bf3ee2` | SJ:75, SJ:1993–2006 | applies (X17) |
| SJ: S's ρ, τ_c, ε, g, s_max, τ_e, τ_m, τ_end, 1e-9 | SJ:355–395 | applies as today (X17; B3:171) |
| SJ: S's decoy shift; check 2 and 3 map counts | SJ:392–406 | applies as today (X17) |
| SJ: S's prediction bounds and manifest | SJ:408–480 | applies as today (X17) |
| SJ: S's rows, 20 maps, pattern, K 0–4, cuts | SJ:483–488, checked SJ:2045–2054 | pattern an input (X1); count, K and cuts as today (X17) |
| SJ: S's spawn rev, checked against RD:149 | SJ:489–490, SJ:627–637 | not applied: spawns from the truth file (ruling 1 b; X11) |
| SJ: S's truth counts and same-facing gap | SJ:491–507, checked SJ:640–648 | from the truth file (X11) |
| SJ: S's SDF sha256 prefix | SJ:508–509, checked SJ:2035–2039 | replaced by the truth hash (X1) |
| SJ: A9 file and sha256 | SJ:124–126, SJ:510–512, SJ:539–541, SJ:2015–2016 | an input naming the corpus's own A9 file, made as B2's was (X16); default B2's; check 2 needs it to cover exactly the maps judged (SJ:1556, SJ:1574) |
| SJ: check 1's three files | SJ:127–135, SJ:2017–2022 | inputs, default today's (X1); check 1 builds synthetic grids on `world` (SJ:1518–1524), which GW reads from the room's files (ruling 1 b) |
| EJ: E's text unchanged since `358650a` | EJ:77, EJ:1367–1380 | applies |
| EJ: E's ρ, w_min, min_samples, slack, parallel, gate maps, P-E bounds, rows, reported cuts | EJ:102–105, EJ:291–493 | apply (B3:171; X1); X11 and X13 touch only §5.1 |
| EJ: E's boundary 19.9 m, 8 caps, corners, through-slab counts | EJ:330, EJ:333, EJ:385, EJ:396, EJ:417 | read only by the two skipped checks (EJ:652–675, EJ:801–803) (X13) |
| EJ: §5.1's F\* table and drop | EJ:335–346, EJ:375–385 | not applied: F\* from the truth file (X11); its checks skipped (X13); the pair check applies E's drop to TRK (X13) |
| EJ: FSTAR, its sha256 and world check | EJ:113–115, EJ:1401–1409, EJ:1419–1420, EJ:730–760 | not applied (X11) |
| EJ: D-E1, "5 of 179" on B2's 20 maps | EJ:462–469, checked EJ:1101–1106 | checked only on B2's corpus, recorded on any other (X16) |
| EJ: schema run folder, results file and sha256, maps folder | EJ:108–112, EJ:1399–1400, EJ:1047–1082 | an input naming the corpus's own SJ run, made as B2's was (X16); default B2's |
| EJ: S's text, through SJ | EJ:1384–1393; used at EJ:1090–1100, EJ:1414–1418, EJ:1424, EJ:1428, EJ:1433–1441 | as SJ's rows (X17) |
| EJ: decoy face at x = 20 m | EJ:129; item 3, EJ:1272–1273 | item 3 skipped and logged with item 2 (X15) |

- **(c) Coverage stage** and its calibration (§1.4).
- **(d) Graph driver** (§1.8).
- **(e) SIM's two arguments** (§1.12).
- **(f) Trial rooms** (§1.5), written by RG and committed (S1:60–62). Each SDF's sha256 must
  equal CCT's. Their truth sha256 is expected to differ, since the truth file carries the
  commit (S1:275–276) and CCT's hashes were computed at `5a19f49` (CCX:6).

Then the runner and the batch driver. Simulation comes last (§1.5).

### 1.2 Places and names (ruling 2; X5, X10)

| File | Role |
|---|---|
| `experiments/corpus/run_one.py` | one run |
| `experiments/corpus/run_batch.py` | a list of runs, with the failure rules |
| `experiments/corpus/build_offline.py` | the offline builds (§1.9) |
| `experiments/corpus/build_graphs.py` | the graph driver (§1.8) |
| `experiments/analysis/room_coverage.py` | the coverage measure (§1.4) |

- None of these exists at `23f8042`, nor does `experiments/corpus/` (`ls`).
- Tests go where S1 puts them, in TEST/ (S1:51–52).
- **Run name (X5)** `b3_<room>_a<N>_k<K>`: `<room>` is the world stem (`room_39`,
  `room_knowledge`), N the attempt, 1 or 2, K the exploring robot. The attempt joins the
  prefix, `b3_<room>_a<N>`. REC still writes `experiments/logs/b3/<run>/`, since it names
  the folder after the run's first token (REC:20).
- **Map stems (X5)** `<prefix>_k<K>_cut<C>_gated_extfix_robot<K>`, for example
  `b3_room_74_a1_k0_cut1200_gated_extfix_robot0`.
- **GW, DW and RD's parts on GW's path** keep their grammar (GW:2425–2427; RD:246–251;
  DW:902) and take the prefix and the folder, defaults unchanged. Today both are fixed
  (GW:217–221; RD:142, RD:153; DW:949).
- **Offline names (X5).** The offline driver names its files as BAT does, with this prefix
  and folder. BAT's run is `b2maps_k$K`, its cut run `${RUN}_cut${CUT}` with `_gated` and
  then `_extfix` appended, and its stripped bag `$LOGS/${BAGRUN}_slamin` (BAT:647–648,
  BAT:656–669), with `LOGS` at `experiments/logs/b2maps` (BAT:176). So GW finds the stripped
  bags (GW:1999) and the map→odom logs (GW:2013) unchanged. The replay config, slam log and
  map→odom log stay where ROM writes them, in `experiments/logs/` (ROM:34, ROM:549–550,
  ROM:718), and GW reads them by the same names (GW:1548–1549, GW:1572–1573).
- **RD, as ruled.** If the code confirms that GW's A8–A11 use parts of RD (RD:149, RD:153,
  RD:246–251), those parts take prefix, folder and the room's files too. Otherwise RD, PM
  and the diagnose scripts stay B2 tools and refuse any world path.
- **Knowledge-world tools (X10).** `wall_attribution`, `invert_spawn_poses`,
  `bag_viewpoint_diversity`, PM, the diagnose scripts and RD's own command line gain no
  world argument. Under S1 §4 item 14 (S1:399–403) a stage is in a generated room only when
  given a world path other than none. These tools take none, so they are never in one, and
  S1:265–266 holds; they remain knowledge-world tools, and none runs in the corpus.
  - **Refusal (X10).** To stop silent misuse, each refuses any input whose run name starts
    `b3_` or whose path lies under `experiments/logs/b3/`, through one shared check.
  - **Placement (X10, confirmed 24 Oct).** The check sits on each tool's own entry point,
    not in the RD functions GW calls with `b3_` prefixes (GW:2866–2876).

**Check made for ruling 2.**
- A8–A11 import RD, set its `MAPS_DIR` (RD:142) and call `rd.register_map` (GW:2866–2868,
  GW:2876). `register_map` finds the map through `map_name` and the map→odom log through
  `run_name` (RD:284, RD:299), both built on `RUN_PREFIX` (RD:153, RD:246–251), and refuses
  a map→odom that is not identity (RD:254–270, RD:301). Part B calls RD's
  `check_map_to_odom` too (GW:2011–2015).
- RD:149 (`SPAWN_REV`) is not on that path. GW passes its own spawns (GW:2869, GW:2876);
  RD:149 feeds RD's own `--spawn-rev` (RD:859) and SJ's `check_spawn_rev` (SJ:633–637),
  which EJ calls too (EJ:1424). (The third revision said "only RD's own"; corrected here.)
- So the code confirms the use for RD:153 and RD:246–251, not for RD:149.
- **INFERRED:** the RD parts GW uses read no world file and no spawn table (RD:273–325), so
  for them the room's files change nothing; prefix and folder remain.

### 1.3 Stop rule (ruling 3; X9)

- **Margin.** B3:146–147's 30 s margin is sim time.
- **Reading of B3:146–147 (X9).** Its stop is read as a minimum: at least 1,230 s of sim
  after the first command. Recording past it enters no cut, since cuts end 1,200 s after
  the first command (B3:148–149). Ruling 3 stands, and C4 judges.
- **Nothing attaches** to the live stack (RDM:384–388).
- **The mark** is the wall stamp inside the explorer's `goal #1 ->` line (IN2 §2.5). In B2
  that line fell within 1.2 s of CRB's first nonzero command in every run (IN2:239–242). Its
  stamp is epoch seconds, `1790116333.193101181` (L/b2maps_k0_explore.log:244), not sim
  seconds (k0's first command at sim 105.850 s, IN2:231–232). **INFERRED:** wall time.
- **Output.** Launches run with unbuffered output. Buffering could only delay reading the
  mark, never move it.
- **Stop.** The recorder stops at mark + 1,230 s / 0.90 of wall time. C4 (`--min-sim 1200`)
  judges after teardown (CRB:540, CRB:622–650; RDM:356–357).
  - **INFERRED (computed):** 1,366.7 s of wall. At B2's RTFs, 0.9463 to 0.9924
    (IN2:232–234), that is 1,293 to 1,356 s of sim after the mark. Below an RTF of about
    0.878 (1,200 / 1,366.7) the run falls short of C4's 1,200 s.
- **No goal #1.** No goal #1 line within 300 s of the explorer's start fails the run. B2's
  explorers took 16.3–29.6 s (IN2:402–406).
- **Early finish.** The explorer process ends at `exploration complete` while its launch
  stays up (L/b2maps_k0_explore.log:1237, :1239, :1287). Recording goes on to the stop
  (RDM:347–351).

### 1.4 Coverage (ruling 4; X8)

- **Measure.** The share of RG's free points whose cell in the run's cut1200 extfix map,
  placed by the truth-file spawn and the run's map→odom, is free under the three-state
  reading B2 used.
- **RG's free points.** RG's 0.05 m grid, `robot_radius` rule and reachability (S1:180–187;
  RG:264, RG:472–483, RG:503–523), computed from the truth file's boxes with RG's own code,
  imported. Any refactor leaves RG's outputs and tests unchanged. No new truth-file field;
  S1:263–264 hands step 2 a free area "computed from the boxes".
- **Three-state reading.** TM's rule: "The YAML thresholds split OCCUPIED from FREE. The
  reserved unknown byte 205 then OVERRIDES them" (TM:6–7; `classify`, TM:267–289).
  RDM:646–650 sends every reader through TM, and GW reads through `classify` (GW:448).
- **Off the map.** A point outside the map counts as uncovered.
- **Calibration and threshold.** The five B2 maps of IN2 §4.3 (IN2:324–343), with TRK as
  their truth, gave the calibration for the 99% threshold. For the per-robot cut1200
  decision and the five measurements, see [amendment 4](#amendment-4-4-dec-2026-item-c-stage-13-coverage-threshold).
- **Not used:** the outer-boundary criterion (RDM:147, RDM:728–730), which no script
  implements (IN2:299–301). RH's COVERAGE runs inside RH (§1.6, X8); it is a weak bound
  (RDM:38–44), not this check.
- **Code as it stands.** RG's `free_cells` takes (name, footprint) pairs and
  `reached_cells` a start cell (RG:472–483, RG:503–523); the truth file holds each wall's
  footprint (TRK:1206 ff.). `reachability` returns counts and reasons, not the grid
  (RG:556–558).

### 1.5 Trial (ruling 5; X3)

- **Rooms.** Among the 16 kept rooms with a 1.0 m narrowest gap (IN2:375), at the chosen
  2.0 m clearance (CCX:45): most slabs, then lowest seed. Four have six slabs, 74, 105, 842
  and 900 (IN2:357–358, IN2:368–369), so the trial rooms are **74, 105 and 842** (CCT:1076,
  CCT:1107, CCT:1844).
- **Runs.** Five per room, K 0–4: 15 runs.
- **Shakedown.** Before them, two runs in `room_knowledge`, K 0 then K 1. They also give
  D21's two engine starts (S0:210–212). They are tests, outside the failure rules.
- **Failures (X3).** B3:153–154's drop rule governs corpus rooms. Trial rooms are never
  dropped or replaced: a run failing twice pauses the trial for a chat ruling, and a
  coverage cause goes back to step 0 (S0:248–254).
  - **INFERRED:** a failure of RH's COVERAGE gate is not a coverage cause here, since that
    gate is not §1.4's check (X8).
- **INFERRED (computed),** for planning, from B2's stamps and builds (IN2:400–406, IN2:416)
  with §1.3's stop: 24–28 min live per run (setup, explorer to goal #1, 1,366.7 s,
  teardown) and 33–37 min of offline builds (the gated pass's four cuts), so 16–18 h for
  the 17 runs, not counting reruns or the RH, GW and coverage stages.

### 1.6 Stages and record (ruling 6; X8, A3)

| # | Stage | Source today |
|---|---|---|
| 1 | Preflight: §1.11's checks, disk (§1.13), and no process from B2's leftover list running | RDM:410, RDM:444–451 |
| 2 | Simulator, with R3 | RDM:252–270 |
| 3 | Recorder and the 26-subscription guard | RDM:274–309 |
| 4 | Explorer | RDM:299–309; B3:143–144 |
| 5 | Stop | §1.3 |
| 6 | Teardown | §1.7 |
| 7 | Seed check | §1.10 |
| 8 | CRB, `--min-sim 1200`, on the raw bag | RDM:459–478 |
| 9 | RH, every gate, COVERAGE included (X8) | RDM:483–516 |
| 10 | Strip | §1.9 |
| 11 | Extfix build, per cut | §1.9 |
| 12 | FWT, per cut | RDM:711–723 |
| 13 | Coverage | §1.4 |
| 14 | Graphs | §1.8 |

- **RH (X8)** runs in full, COVERAGE included, with the room's boundary walls from the truth
  file (RH:121–125, RH:494–501); no new switch. Its exit code covers every gate
  (RH:2319–2330). Its COVERAGE is a weak bound (RDM:38–44), not §1.4's check.
- **FWT** scores every cut. Only cut1200's on-wall score at the truth-file spawn placement
  gates, at FWT's 80 % floor (`WELL_FIT_FLOOR`, FWT:171; RDM:720–723). That placement is
  FWT's analytic candidate (FWT:714–732). Its convention verdict is advisory in generated
  rooms. The runner reads FWT's scores from its JSON (`world_fit_<RUN>_<stamp>.json`,
  FWT:1169–1170), since FWT's exit status carries no verdict: `main()` returns nothing
  (FWT:1396–1397).
- **MS and PM** do not run.
- **Record.** JSON at `experiments/logs/b3/<run>_record.json`, plus one line per run in
  `experiments/logs/b3/runs.tsv`. Fields: B3:151–152's (bag, logs, seed, truth hash,
  sim-to-wall ratio, exit status of every stage, the four graphs), plus attempt, HEAD,
  package hash (§1.11), draws, explorer outcome, the D12–D17 line counts below (A3),
  coverage, FWT scores, and each stage's exit status and wall time.
  - **INFERRED:** "draws" is S0:207–209's draw size, each agent's dataset index and node
    count (AM:103–105).
  - **INFERRED:** `experiments/logs/` is ignored (`.gitignore:8`), so the records and
    `runs.tsv` are not committed.
- **D12–D17 lines (A3).** The record counts, per run, the log strings of every D12–D17 path
  (DEF:282–303), quoted from FE. Every path logs at least one string, so no defect reads
  "none".

| Defect | Path | String | FE |
|---|---|---|---|
| D12 | Escape, dispatched | `escape #{attempt}/{MAX_CONSEC_ESCAPES} from inflation pocket` | FE:2374–2384, `warn` |
| D12 | Escape, ended | `escape #{attempt} END` | FE:2395–2401, `warn` |
| D12 | Escape, cap reached | `{consec_escapes} consecutive inflation-pocket escapes` | FE:2746–2756, `error` |
| D12 | Pocket, pose unreadable | `pocket escape: could not read the pose` | FE:2339–2341, `warn` |
| D12 | Pocket, costmap unreadable | `costmap diagnostic (pocket escape): could not read the costmap snapshots` | FE:1302–1305, once per run (FE:1300–1301); `where` from FE:2320, FE:2372, FE:2394 |
| D12 | Pocket, verdict | `Verdict: inflation pocket` | FE:606–611, inside the `termination diagnostic` line (FE:2562–2566) |
| D13 | Goal, dispatched | `goal #{goal_num} -> (` | FE:2915–2916, `info` |
| D13 | Goal, ended | `goal #{goal_num} END frontier=(…) outcome={outcome}` | FE:3053–3056, `info`; `window=` only for `FUTILE_NO_PROGRESS` (FE:3045–3047) |
| D14 | Audit | `termination audit after {goal_num} goals` | FE:2598–2603, `info` |
| D14 | Audit, nothing left | `no reachable frontiers remain — exploration complete after {goal_num} goals` | FE:2610–2612, `info` |
| D14 | Audit, work left | `exploration HALTED with {remaining_cells} frontier cells remaining` | FE:2605–2608, `warn` |
| D14 | Defer cap, nothing reachable | `the planner condemned every candidate it was asked about` | FE:2777–2782, `warn`; exit `defer-world` (FE:257, FE:2783–2784) |
| D15 | Precheck verdict | `precheck cand#{idx} (…) -> INCONCLUSIVE error_code=0` | FE:1635–1638, `info`; verdict text RCH:104 |
| D16 | Precheck verdict | `precheck cand#{idx} (…) -> REACHABLE error_code=…` with `raw=254 LETHAL` in its cost note | FE:1635–1638, `info`; RCH:102; cost note FE:1333, FE:1343–1344, FE:319, FE:324 |
| D17 | Defer cap, probe budget | `ran out of probe budget before it ran out of candidates` … `Raise PRECHECK_MAX_PROBES` | FE:2795–2804, `error`; exit `defer-truncated` (FE:258, FE:2807–2808) |

  - **INFERRED:** D12's rows read its path as `_pocket_escape_target`, `_run_escape` and the
    escape cap (FE:2305–2402, FE:2743–2760), plus the pocket verdict (FE:606–611).
  - **INFERRED:** D13's rows count every goal; a shuttle (DEF:299) shows only in the goals'
    positions, not in a string of its own.
  - **INFERRED:** D15's, D16's and D17's rows, and D14's defer-cap row, come only with the
    precheck on (FE:1813–1814; FE:2618–2620). It is off by default (EL:146–147; FE:3091),
    and B3 sets only scan matching and the relay (B3:143–144), so these count zero unless
    it is switched on.
  - B2's five explore logs (`grep -ac`, this session): no `pocket`, `escape`,
    `precheck cand#`, `exploration HALTED`, `condemned every candidate` or `ran out of
    probe budget`; one `termination audit after` and one `exploration complete after` in
    each; 22, 21, 20, 19 and 24 `END frontier=` lines for k0–k4. DEF:291 and DEF:300 agree.

### 1.7 Teardown (ruling 7; first text's §4 item 2)

- The runner is Python and starts each stage in its own session. Background: commands a
  shell script starts with `&` ignore SIGINT (ROM:269–276).
- **Order,** B2's: the recorder by SIGINT until `Recording stopped` (RDM:394–396); the
  explorer (RDM:397); the simulator (RDM:398); then the bridge, once gz sim has exited
  (RDM:399–409); then B2's leftover check by name, Nav2 servers included (RDM:410–431).
- **Grace:**
  - up to 120 s for `Recording stopped`;
  - 60 s for each launch to exit after SIGINT;
  - then SIGTERM, and SIGKILL 30 s later.
  - B2's k0 flush took under 0.3 s: `Writing remaining messages` at 1790118655.668 and
    `Recording stopped` at 1790118655.898 (L/b2maps_k0_record.log:48–49).
- **Kill.** Anything left after the grace is SIGKILLed and logged.
- **Failure.** The stage fails only if the recorder did not flush (`Recording stopped` and
  `metadata.yaml`) or a process survives the kill. A kill inside a launch's own shutdown is
  logged, not a failure. The aborted k0 bag shows the first case: an `.mcap` and no
  `metadata.yaml` (IN2:219).

### 1.8 Graphs (ruling 8; X6; first text's §4 item 6)

- The driver runs GW, SW and EW on each cut map, with no judges (S1:127–131).
- SW's and EW's per-map records are written today only inside the judges (SJ:1845–1862;
  EJ:1113–1134). The driver writes the same records by calling SW and EW, imported
  unchanged (B3:173): `schema_for_map` and `write_record` (SW:386–419), `edges_for_map` and
  `write_record` (EW:515–572).
- **Provenance** (first text's §4 item 6). The driver supplies what SJ and EJ supply: the
  graph_walls commit from git for SW's record (SJ:2010–2011), and for EW's the builder
  commit and the schema and graph_walls file hashes (EJ:1122–1126, EJ:1395).
- **Test (X6).** For B2's 20 gated extfix maps, the driver's records equal the judges'
  per-map files in every field but the provenance fields the test names (§3): commits,
  hashes of input files, spawn rev and source, run names and times (SW:399; EW:534–539).
  Each hashed input is itself compared by content. B2's files are in
  `experiments/logs/schema/judge_5a72769_20261018T103953Z/schema_maps_20261018T104009Z/` and
  `experiments/logs/edges/judge_e2ae698_20261019T084358Z/edges_maps_20261019T084358Z/`,
  20 each (`ls`).
- **GW runs in full,** Parts A and B, with the room's files (S1:128–131). Part B opens the
  stripped bag (GW:1994–2000); A8–A11 read world truth (GW:2864–2888).

### 1.9 Offline builds (ruling 9; X2, X7, A1, A2)

- **Serial:** a run's builds finish before the next run starts. ROM refuses to start while
  any `slam_toolbox` or `ros2 bag play` process exists (ROM:475–479).
- **Per cut:** CRB, the TRAVEL_GATE strip, ROM through the extfix overlay. No non-extfix
  map is built. BAT stays unchanged.
- **`--start` (A1).** `build_offline.py` keeps BAT's check that `--start` is the same for
  every cut of a run, and stops if it moves (BAT:14–17, BAT:780–806; RDM:554–558). BAT
  compares each cut's `--start` with the run's at `--min-sim 1200` and fails the row if
  they differ (BAT:804–805).
- **BAT's `--extfix`, in `build_offline.py` (X7).** It does what BAT's `--extfix` does
  (BAT:76–101, BAT:146, BAT:569–601): it requires `SLAM_TOOLBOX_OVERLAY`, refuses unless
  the overlay's `libtoolbox_common.so` sha256 starts `f7171cb029990f75`, and after each
  build checks the hash ROM prints (ROM:452–470). ROM itself only sources the overlay
  (ROM:426–446).
- **BAT's settings (X7)** are passed: DETERMINISTIC (BAT:133), TRAVEL_GATE (BAT:170), and
  `SCAN_MATCHING=false` with `FREE_SPACE_RELAY=true` (BAT:869–871). These are S0 §3's
  workarounds (S0:184–190).
- **BAT's per-cut gates (X7)** apply: at most one dropped scan, the segment's first
  (RDM:684–689; BAT:895–904), and no leftover relay or slam_toolbox (BAT:906–921). A failed
  gate is a failed build, as in X2.
- [Amendment 5](#amendment-5-11-dec-2026-room-74-k3-cut1200-recovery) records Work’s
  ruling after the third failed cut1200 build for room 74 K3.
- **Leftovers (A2).** Before redoing a build after a failed leftover gate, the driver stops
  the leftover as teardown does (SIGTERM, then SIGKILL 30 s later; §1.7) and logs it. One
  that survives SIGKILL pauses the batch for a chat ruling. While a leftover lives, ROM
  refuses to start (ROM:475–479).
- **Segments kept.** The stripped segments stay at least until the run's graphs exist,
  since GW's Part B reads them (GW:1992–1999).
- **First test.** Rebuild B2 k0's four extfix maps from its raw bag (`L/b2maps_k0/`) under a
  test name, overwriting no B2 file. Every pgm must equal B2's sha256 (k0 cut1200:
  `af2a3dbb…`, IN2:330), and every yaml must equal B2's apart from its image name
  (`image:`, `experiments/maps/b2maps_k0_cut60_gated_extfix_robot0.yaml:1`).
- **D19 (X2).** S0 stands (S0:148–152, S0:262–264): a killed offline process, relay or
  slam_toolbox, fails that cut's build, which is redone from the same stripped bag; it
  never reruns the simulation or drops the room. A cut killed three times pauses the batch
  for a chat ruling. All four B2 cases are recorded (IN2:492–496): the relay in
  L/b2maps_k4_cut1200_gated_extfix_offline.log:20, L/b2maps_k0_cut60_gated_offline.log:17
  and L/b2maps_k1_cut240_gated_offline.log:17; slam_toolbox in
  L/b2maps_k3_cut1200_gated_offline.log:29.
- **Grace.** ROM's grace becomes 60 s. Today it is 20 polls of 0.5 s after SIGTERM, then
  SIGKILL (ROM:278–280, ROM:304–315).

### 1.10 Seed check (ruling 10; IN2 §7.1 item 15)

- Read from the sim log after teardown. In every B2 sim log the engine's per-agent lines
  come after `Shutting down.` (IN2:118–121; L/b2maps_k0_sim.log:7288 against :7292–7297).
- The two shakedown runs must match each other (S0:210–212). Every later run must match
  them, or the stage fails.
- The runner passes `seed:=0` (S0:110–114, S0:205–206; SIM:599–604).

### 1.11 Install and packages (ruling 11; IN2 §7.1 items 16, 17; §7.2 item 2)

- **Sourcing.** The runner sources `/opt/ros/jazzy` and the repo-root install, never
  `ros2_ws/install` (RDM:200–230).
- **Repo and install.** It refuses to start unless every repo file it uses equals HEAD, as
  RG's commit check defines it (RG:111–118; S1:256–257), and the install matches source.
  The install holds copies (RDM:228–230).
- **Packages.** Ali holds the ROS and Gazebo packages before the first runner run. Each run
  records a hash of their installed versions, and the runner refuses if it differs from the
  first run's.
- **Recorded.** On 2026-10-08 an upgrade moved `ros-jazzy-slam-toolbox` 2.8.5 from build
  20260905 to 20260915 (DPKG:2820), with `ros-gz-sim`, `nav2-bt-navigator` and `rosbag2`
  among 320 packages that day (IN2:485–489). The installed
  `/opt/ros/jazzy/lib/libtoolbox_common.so` now hashes `d58bd64e1141e1e4` (`sha256sum`, this
  session; IN2:497–500), not BAT:144's `991de233df7137bc`.
- The k0 test (§1.9) judges the upgrade offline; G2 judges it online.

### 1.12 World path (ruling 12; X1)

- SIM gets `world_path` and `world_name`, defaults unchanged. Today the path is fixed at
  SIM:347 and passed to `gz sim` (SIM:571–573), and the spawn names `knowledge_world`
  (SIM:710).
- The runner checks the name against the SDF's `<world name>`, where RG writes the stem
  (IN2:263).
- Generated rooms are read from GEN/ in place; nothing there is installed. SETUP installs
  only the package's `worlds/*.sdf` (SETUP:19–20; IN2:264).
- **Judges (X1).** They change in step 2, with the inputs §1.1 (b) lists. The runner never
  calls them.

### 1.13 Disk (ruling 13; IN2 §7.1 item 11)

- The runner refuses to start a run with under 10 GB free.
- The trial keeps every bag and stripped segment. Retention for the corpus is ruled once
  the speed test sets the corpus size (B3:46).
- **INFERRED (computed):** B2's raw bags grew 0.49–0.56 MB per second of recording
  (`du -sb` of L/b2maps_k0 to k4; recording times IN2:402–406). At §1.3's stop a run
  records 1,391–1,435 s (IN2:239–242's leads plus 1,366.7 s), about 0.69–0.80 GB, plus
  about 0.51 GB of stripped segments (`du -sb`, k0's four gated). The 17 runs of §1.5 then
  need 19–21 GiB against 36 GiB free (`df -h`, this session). This assumes bag size grows
  in proportion to recording time.

### 1.14 Drop share (ruling 14; X4)

S0 stands (S0:255, S0:282–283): dropped rooms above 10 % of rooms attempted stop the corpus
and send the work back to step 0. The 10 % is S1's proposal (S1:365–366).

### 1.15 Recorded only (ruling 15)

- **k4's speed** (IN2 §7.2 item 7): RTF 0.9463 (IN2:233–234) against B3:209–210's 0.95.
  For the speed test's step.
- **Errata** (IN2 §7.2 item 9):
  - DEF:361–362 places the seed argument at SIM:598–603; at HEAD it is SIM:599–604.
  - B3:169 cites GW:2181–2190; the totals assertion is GW:2178–2190.
  - B3:171 cites EJ:110–112; the pinned schema run is EJ:108–112.
  - Found while drafting: IN2:316 cites RG:571–574 for `reachability`'s return; it is
    RG:556–558, and RG:571–574 is the central share.
- **FWT's default** (IN2 §7.2 item 10), as ruled: FWT keeps `fc050c4` on the knowledge
  world and takes truth-file spawns in a generated room, refusing without one (S1:267–269,
  S1:453–455).
- IN2 §7.2 items 4 and 5 are covered by rulings 1, 2 and 6 (§1.1, §1.2, §1.6).

---

## 2. Relation to SPEC_b3, S0 and S1

| Ruling | Where B3, S0 or S1 touch it | What the ruling adds |
|---|---|---|
| 1 Build order | B3:43, B3:51–53, B3:156–171, B3:214–216; S1:60–62, S1:399–403 | the order of the no-sim work; each changed stage tested on B2 data with `room_knowledge`'s files, provenance fields aside (X6); the judges changed in step 2 (X1), with counts and F\* from the truth file in a generated room (X11); facing pairs compared by their faces (X12), widths differing only by E's drop (X13); EJ's tests of its own casts, the pre-gate check and G-E1 items 2 and 3, skipped in a generated room (X13–X15); other corpora's A9 file and schema run (X16); S's text limited to what B3 §4.1 moves (X17); trial-room SDFs checked against CCT |
| 2 Places, names | B3:151, B3:173; S1:51–52, S1:265–266, S1:399–403 | file names; the attempt in the prefix (X5); offline names as BAT's; GW and DW arguments; RD's parts on GW's path; knowledge-world tools with no world argument, refusing `b3_` inputs (X10) |
| 3 Stop | B3:146–149 | the margin's clock; B3's stop read as a minimum (X9); the goal #1 mark; a wall-time stop; the 300 s limit |
| 4 Coverage | S0:215–239, S0:279–280; S1:263–264, S1:357–360 | the measure, from RG's free points and TM's reading; off-map points; calibration first; the threshold as a later amendment; RH's COVERAGE left inside RH (X8) |
| 5 Trial | B3:153–154; S0:241–254, S0:281; S1:199, S1:361–364 | the tie-break; rooms 74, 105, 842; two shakedown runs; trial rooms never dropped or replaced (X3) |
| 6 Stages, record | B3:139–154; S0:207–209 | the stage list; RH in full (X8); FWT's gate, read from its JSON; MS and PM out; the record's place and fields; FE's strings for every D12–D17 path (A3) |
| 7 Teardown | B3:139 ("no one watching") | a Python runner, one session per stage; B2's order; the grace times; kill and failure rules |
| 8 Graphs | B3:148–150, B3:173; S1:127–131 | a driver that writes the judges' per-map records without judging, with their provenance; the equality test (X6) |
| 9 Offline | B3:148–150; S0:53–55, S0:148–152, S0:184–190, S0:257–267 | serial builds; extfix only; BAT's `--start` check (A1), `--extfix` checks and per-cut gates (X7) in the driver; leftovers stopped before a redo (A2); segments kept until the graphs; the k0 test; failed builds redone, three kills pause (X2); a 60 s grace |
| 10 Seed | S0:110–114, S0:210–212 | read after teardown; later runs must match |
| 11 Install, packages | B3:141–144; S0:164–165, S0:186; S1:256–259 | sourcing; HEAD and install checks; package hold and hash; the upgrade recorded |
| 12 World path | B3:165, B3:171; S1:246–248 | the argument names; the name check; GEN/ read in place; the runner never calls the judges (X1) |
| 13 Disk | B3:151; S0:46–49 | the 10 GB floor; the trial keeps every bag and segment |
| 14 Drop share | S0:255, S0:282–283; S1:365–366 | S1's 10 %, under S0's stop and return to step 0 (X4) |
| 15 Recorded | B3:169, B3:171, B3:209–210; S1:267–269 | k4's RTF for step 3; errata |

---

## 3. Tests and checks the rulings name

In TEST/ (S1:51–52), except the calibration and the shakedown, which are runs.

**Equality (X6).** Every equality test names every field it ignores, and ignores provenance
fields only: commits, hashes of input files, spawn rev and source, run names and times
(SW:399; EW:534–539; FWT:1133, FWT:1142–1143, FWT:1165; GW:2740). All other fields must be
equal, and each hashed input is itself compared by content.

| Test | Ruling | What it checks |
|---|---|---|
| k0 rebuild | 9 (§1.9) | four extfix maps from `L/b2maps_k0/`; pgm sha256 equal to B2's; yaml equal apart from `image:`; no B2 file overwritten; the upgrade judged offline (§1.11) |
| Stage equivalence | 1 (§1.1 b) | BO, CRB, FWT, GW, RH and RD's parts, on B2 data with `room_knowledge`'s files, give B2's outputs (B3:160–161), under X6 |
| Judges re-judged | X1, X11–X15 (§1.1 b) | B2's 20 maps judged with `room_knowledge`'s files give B2's verdicts (B3:160–161): `experiments/logs/schema/judge_5a72769_20261018T103953Z/schema_judge_20261018T104734Z.json` and `experiments/logs/edges/judge_e2ae698_20261019T084358Z/edges_judge_20261019T084358Z.json` (`ls`); a differing verdict fails and pauses the work; EJ's skipped checks (the pre-gate cast check and G-E1 item 2, X13; item 3, X15) named among the ignored fields; by content, TRK's counts equal S's registered counts, and TRK's 12 facing pairs equal FSTAR's, matched by their two faces, with widths differing only by E's drop on its four pairs and sample counts recorded; see §4 item 3 |
| RG unchanged | 4 (§1.4) | RG's outputs and its tests unchanged by any refactor for coverage |
| Coverage calibration | 4 (§1.4) | the measure on IN2 §4.3's five maps, with TRK; figures for the chat ruling on the threshold |
| Graph records | 8 (§1.8) | the 20 gated extfix maps; records equal the judges' per-map files, under X6 |
| Trial-room SDFs | 1 (§1.1 f) | each SDF's sha256 equals CCT's (CCT:1076, CCT:1107, CCT:1844) |
| Shakedown | 5, 10 (§1.5, §1.10) | `room_knowledge`, K 0 then K 1, end to end; the seed check between them |

- **INFERRED:** the tests on B2 data need the gitignored corpus (GW:206–210). CI runs TEST/
  (S1:51), so there they meet an absent corpus, the case GW:206–210 provides for.

---

## 4. Open (not ruled)

1. **Coverage threshold (closed 4 Dec 2026).** Amendment 4 registers the 99% threshold
   for each robot’s cut1200 map (§1.4).
2. **For step 3.** **INFERRED:** §1.3's stop assumes a target RTF of 1.0, and the speed
   test runs at 1.5 and 2.0 (B3:208). How the runner sets `real_time_factor` (B3:70–71)
   through a hashed copy (S1:251–252) is not ruled here.
3. **SJ and EJ in a generated room: closed by an amendment after a judges inventory,
   before step 3** (circuit breaker, ruled 24 Oct). The judges' rulings X1 and X11–X17
   stand as recorded in §1.1 (b), §1.12 and §3, and are gathered here so that the
   amendment closes them together.
   - **Open, found while applying X14–X17.** EJ's results record holds a `truth` block
     taken from item 2's cast: counts, facing edges, below-w_min pairs, tallies,
     components, through-slab samples and occluders (EJ:1315–1318). Its meta holds the
     summary of the cast without caps (EJ:1453). In a generated room EJ casts nothing
     (X13, X15). TRK holds counts and facing pairs (TRK:162–172, TRK:675 ff.) but no
     tallies, below-w_min pairs, components or through-slab samples (TRK's keys).
     **INFERRED:** there those fields have no source, and the re-judge test, which
     compares by X6 every field it does not name (§3), would meet them.

Items 2–6 of the first text are ruled and applied: the teardown grace (§1.7), the escape
and pocket strings (§1.6, since widened by A3), BAT's per-cut checks (§1.9, X7), the
knowledge-world tools (§1.2) and the graph driver's provenance (§1.8).

---

## 5. Conflicts found

X1–X17 were ruled on 24 Oct 2026 and are applied where cited: X1 in §1.1 and §1.12, X2 in
§1.9, X3 in §1.5, X4 in §1.14, X5 in §1.2, X6 in §1.1, §1.8 and §3, X7 in §1.9, X8 in
§1.4 and §1.6, X9 in §1.3, X10 in §1.2, X11–X13 in §1.1 and §3, X14–X17 in §1.1, §2 and
§3. None is open. The judges' rulings are gathered under §4 item 3, with the one conflict
found while applying X14–X17.

## Amendment 1 (24 Oct 2026): item (b)

Source: experiments/logs/splice/step2_b_plan.md (219 lines, sha256
261d955f...cbd54), the read-only plan for item (b), cited as P§n. Ruled in chat.

1.1 Interface. CRB, FWT, GW, RH and BOF take one option, --world-path <file.sdf>
    (world= in Python). The truth file is the file beside it with the same stem
    and .truth.json, as RG writes them. There is no truth option.
1.2 No --world-path: today's code and output, byte for byte. The one edit is that
    --spawn-rev defaults to None and then to today's value. Any other value,
    knowledge_world.sdf included, loads the pair or refuses with exit 2 and a line
    starting "REFUSED:", before any bag, map or output is opened. (Closes P§6.4.)
1.3 The pair refuses, exit 2, when: the world file is missing or not .sdf; the
    truth file is missing, unreadable, or lacks walls, spawns or sdf_sha256 (for
    GW also gw_box_face_totals); the world's sha256 is not the recorded
    sdf_sha256; there are not five spawns, or a spawn yaw is not 0; or the truth
    walls differ from BO's parse of the world in names, order, or any footprint
    coordinate by more than 1e-9 m. --spawn-rev given with --world-path refuses.
1.4 Walls and spawns come from the truth file (S2:306-307, S1:93); the world file
    is read only for 1.3's checks. (Closes P§6.2b.) FWT keeps its --bag spawn
    check; its self-check is skipped and recorded as skipped (SPEC_b3.md:170).
1.5 X6 gate. Each tool's equality check compares a run with room_knowledge's pair
    against a run without --world-path, both made by the check at the same commit:
    equal in every field but the provenance fields the check names. Stored B2
    outputs are a second comparison. Where they postdate the tool's last commit
    (CRB's five logs, FWT's 18 JSONs), the run without --world-path must equal
    them, apart from time stamps and the file names that carry them. Where they
    predate later commits to the tool (GW's 4 Oct validation, RH's 23-26 Sep
    logs), differences are listed with those commits and not gated; but RH's
    verdicts without --world-path must match RDM:497-505, or the check stops for
    chat. FWT's two missing cut60 references (k0, k2) rest on the same-commit
    comparison alone. (Closes P§6.1, P§6.2a, P§6.3.)
1.6 Unit tests go in ros2_ws/src/nsk_swarm/test/ (S2:535). The slow runs on B2
    data go in one check script, experiments/corpus/stage_equiv.py, run by Ali,
    as item (a)'s k0_rebuild_check.py was; its compare functions are unit-tested.
    Its outputs go under experiments/logs/b3test/ and overwrite nothing.
    (Closes P§6.10.)
1.7 RD's parts on GW's path read no world (S2:217-218) and gain no world input.
    GW's and RD's prefix and folder parameters move to item (d), where the graph
    driver first needs them. (Closes P§6.5.)
1.8 BOF joins item (b): an optional --world-path, passed to CRB in place of
    --spawn-rev, with both files' paths and sha256s in BOF's record. Without it,
    BOF's argv is today's. (Closes P§6.7.)
1.9 X10's list gains BO's own CLI, DW and
    experiments/slam/rewrite_odom_from_truth.py. A tool whose inputs are all fixed
    paths cannot receive a corpus input and needs no check. X10's wiring is one
    commit, b5, which needs only b1. (Closes P§6.6, P§6.8.)
1.10 BAT stays unchanged (S2:404). Its comment at lines 906-908 has been stale
    since ROM's grace became 60 s at 0d110f3. (Closes P§6.9.)
1.11 Addition. A tool that takes --world-path refuses, exit 2, any corpus input (a
    file, folder or stem whose name starts b3_, or a path under
    experiments/logs/b3/) given without --world-path, so a manual rerun cannot
    judge a generated room against the knowledge world's walls.

Commit order for item (b): this amendment; b1 BO; b2 CRB, FWT, BOF (with BOF's
preflight test, P§8); b3 GW; b4 RH; b5 X10.

## Amendment 2 (26 Oct 2026): item (b), b2-b4

Source: chat rulings of 25-26 Oct 2026, made while building b2 and b3
(commits fcfce28, 1990162, 76d94b3) and on b-build-4's stop report.

2.1 Erratum to 1.5. RH's verdicts sit in RDM's gate table, RDM:507-515, not
    at RDM:497-505, which hold prose on --min-sim 1200 and the advisory
    baseline log. P§6.1 carries the same slip.
2.2 RH's expected verdicts. Without --world-path, on RDM:486-491's flags,
    RH gives for each of k0-k4: R2, R4/R5, R7, R9, R10 and COVERAGE PASS,
    and exit 0. Sources: RDM:509 (R9) and RDM:513 (R10); commits 8c002a4
    (R4, all five bags; RH reports R4 and R5 as one verdict), c1f3830 (R9)
    and d28a3df (R10); the stored health logs of 23-26 Sep (R2, R7,
    COVERAGE). stage_equiv.py holds this table with its sources; any
    difference fails RH's check and stops it for chat.
2.3 Spawn labels. In a room, no line that BO, CRB, FWT, GW or RH prints
    names DOT_POSES or a git revision as the spawn source, on the passing
    path or the failing one; such lines name the truth-file spawn. Without
    a room, every line is as before.
2.4 Base run. Where a tool's stored B2 outputs predate later commits to it
    (GW, RH), its check also runs the tool as a base commit had it
    (--base-rev, default HEAD, extracted with git archive into the check's
    folder), without --world-path. Its outputs must equal the working
    tree's run without --world-path, apart from what the check names (GW:
    generated_utc; RH: R7's output-path lines). A base whose tool is
    byte-identical to the working tree's is refused.
2.5 Writes. Every check fails if any file under experiments/ outside its
    own folder is newer than the check's start.
2.6 RH's comparisons. With room_knowledge's pair, RH differs from RH
    without a world in exactly two lines: R4's anchor line, which names the
    truth-file spawn, and COVERAGE's boundary-walls line, which names the
    truth file. In each comparison, R7's output-path lines may also differ,
    matched by patterns fixed in stage_equiv.py; nothing else may.

## Amendment 3 (26 Oct 2026): item (b), b5

Source: chat ruling of 26 Oct 2026 on b-build-5's stop report.

3.1 X10's check covers where a tool reads from, not only its command line.
    A knowledge-world tool that reads GW's default maps folder
    (MAPS_DIR_DEFAULT, which NSK_TRINARY_MAPS_DIR sets), directly or by
    setting RD's MAPS_DIR from it, passes that folder to
    knowledge_world_only right after parsing, beside its command-line
    inputs. Any other environment variable that sets an input path is
    treated the same way. A tool whose inputs are all fixed paths needs no
    check (ruling 1.9).

## Amendment 4 (4 Dec 2026): item (c), stage 13 coverage threshold

Source: Ali’s approval on 4 Dec 2026 following the five-map calibration (§1.4).

4.1 The runner shall judge stage 13 separately for each robot on its cut1200 gated extfix
map. For a valid measurement with `reachable > 0`, the map passes exactly when
`100 * free >= 99 * reachable`. The runner shall use integer counts for this comparison.
A missing or invalid measurement, including one with zero reachable points, cannot pass.
Retain the measured fraction `coverage = free / reachable` and the counts `reachable`,
`free`, `occupied`, `unknown`, and `off_map`. The four outcome counts must sum to `reachable`.

4.2 S1 §4 item 1(a) proposed rounding the lowest of the five B2 cut1200 scores down to a
whole percent (S1:357–360). The stage 13 measurement implementation is recorded in commit
`3125f09`. The saved measurements for the five IN2 §4.3 maps are `k0.json` through
`k4.json` in `experiments/logs/b3test/stage13_calibration_dg_g1kr9/`.

| Robot | Reachable | Free | Occupied | Unknown | Off-map | Coverage (%) |
|---|---:|---:|---:|---:|---:|---:|
| k0 | 151268 | 151232 | 36 | 0 | 0 | 99.97620118 |
| k1 | 151268 | 151240 | 28 | 0 | 0 | 99.98148981 |
| k2 | 151268 | 151236 | 32 | 0 | 0 | 99.97884549 |
| k3 | 151268 | 151240 | 28 | 0 | 0 | 99.98148981 |
| k4 | 151268 | 151232 | 36 | 0 | 0 | 99.97620118 |

k0 and k4 shared the minimum, `151232/151268` (99.97620118%). Rounding that minimum
down to a whole percent gave the approved 99% threshold.

## Amendment 5 (11 Dec 2026): room 74 K3 cut1200 recovery

5.1 **Evidence for the ruling.** At `8df2bce`, the three `RATE=1.0` cut1200 builds
of `b3_room_74_a1_k3` failed the §1.9 logged-drop gate. The late scan stamps were
852.200 and 869.000 s on build 1, 808.200 and 856.200 s on build 2, and 869.000 s
on build 3. The build record is `experiments/logs/b3/b3_room_74_a1_k3_build_offline.json`.
One isolated `RATE=0.5` diagnostic on the same segment passed all per-build gates.
Its only logged drop was the first scan at 32.400 s. Its PGM was byte-identical to
the retained failed build’s PGM. This result supports sensitivity to replay timing.
One replay cannot establish the cause of the drops or how reliably half rate avoids them.

The diagnostic bundle is `experiments/logs/b3test/b3_room_74_a1_k3_cut1200_rate05_diagnostic_20261211/`.
Its original `SHA256SUMS` verifies all 30 entries from that directory (manifest SHA-256
`f42e7c8032b765b193fb0b1180b6c7d66185b088bfe8eba799d340a285a60105`).
The command, configuration, logs, TF capture, maps and verdict can be reviewed there.
For absolute output paths recorded under `/tmp/nsksim-k3-half-g9uBxQIf/`, use the same
relative path inside the bundle. The copied `ros/log/latest` link resolves locally.
The bag, production comparison files, Jazzy install and patched overlay are external
references. The diagnostic serves only as evidence for Work’s ruling.

5.2 **One formal recovery.** Work allows exactly one `RATE=0.5` replay for
`b3_room_74_a1_k3`, cut1200, from the original retained segment
`experiments/logs/b3/b3_room_74_a1_k3_cut1200_gated_slamin/`. Verify its MCAP SHA-256
`1b22da21376968473f83e3430ec4a2f9daa89b5e73f29e8910f4148acb324907` before replay.
Keep robot 3, the recorded clock, relay, deterministic parameters, patched libraries and
all §1.9 acceptance gates. Playback rate is the sole experimental change. All other
cuts and runs retain the `RATE=1.0` default.

Use the recovery identity `b3_room_74_a1_k3_cut1200_recovery_01`. Reserve its own
directory at `experiments/logs/b3/recoveries/b3_room_74_a1_k3_cut1200_recovery_01/`
before replay. Keep the command, input and library hashes, effective settings, replay
logs, TF capture, map pair, output hashes and gate verdict there. Preserve the original
failed attempt journal, its `runs.tsv` row, dispatch receipt, build record, logs and
maps. Reuse the accepted 60, 120 and 240 s builds. Recovery belongs to simulation
attempt 1 and leaves simulation attempt 2 unspent.

5.3 **Disposition and restart.** A failed or interrupted recovery pauses the batch for
Work review. A passing replay admits the registered fit, coverage and four-cut graph
checks (§§1.4, 1.6 and 1.8). Record their results separately under the recovery
directory, binding the recovered cut1200 map and the three accepted cuts to the
original attempt. K4 becomes eligible only once the batch planner can recognize and
verify that separate K3 completion record on restart. Every later trial summary must
report the three original `RATE=1.0` failures and the formal recovery’s rate and outcome.
