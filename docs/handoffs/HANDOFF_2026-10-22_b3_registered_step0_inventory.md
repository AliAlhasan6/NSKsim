# HANDOFF 2026-10-22 — SPEC_b3 registered; permissions narrowed; step 0 inventory done

Written for: the next chat session (design and review) on NSKsim, Article 3.
Repo: `~/Desktop/NSKsim`. HEAD at writing: `b54d9dc`.

---

## 1. Where things stand

- **SPEC_b3 v1 is registered** at `b54d9dc` (`docs/specs/SPEC_b3.md`, sha256
  `6570246954d83b6c2188cbe091eee7c17c89634d0fe39e20a0cf27c672d154e6`, 399 lines).
  From this commit P-B1, P-B2, P-M1, P-M2 and merger attempts M1–M5 are fixed.
- **Rulings open in SPEC_b3:** none.
- **B3 order of work** (SPEC_b3 §2): step 0 explorer/mapper fixes → 1 generator + G1 +
  clearance check → 2 corpus runner → 3 speed test → 4 G2 → 5 corpus size → 6 corpus
  runs → 7 B3a embedder → 8 B3b merger. Nothing is recorded for the corpus before step 0
  is done.
- **Current step: step 0 scoping.** Inventory report is written (§4); scope not ruled.

## 2. Rulings made on 22 Oct (all in SPEC_b3 v1)

- Absolute facing direction dropped from face features; each face has length and closed
  ends only (`input_dim` 2). Direction enters only as the relative turn on links.
- Links: 4 kinds — corner-left (0), corner-right (1), slab (2), facing (3). Turn computed
  from each face's `n_hat` in the map's own frame. Face graph stores links once (i < j);
  the loader adds the reverse.
- Closed end = `end_states` value `occupied` only; `unknown` and `free` are open.
- Speed test: five runs per speed (one per start spot, as G2), speeds 1.0/1.5/2.0, 15 runs,
  ~4 h. A speed passes if it passes every registered P-S/P-E prediction the 1.0 runs pass;
  a prediction the 1.0 runs fail is logged and sent back to step 0.
- Start-spot clearance: 2.0 m by default, 1.0 m only if the clearance check (seeds 0–999
  at each value, no simulation) shows 2.0 m damages the room set (rules in §3.3).
- Validation: 5 generated rooms held out; test 10 rooms + our room's 5 G2 runs; test rooms
  opened once each for B3a and B3b final models.
- Same-room weight: candidates 0.1/0.3/1/3, chosen on validation subject to the P-B2 rule.
- In-view rule: beam tolerance max(3σ, 0.01 m), σ = 0.01 m → 0.03 m; corner/slab-end
  distance 0.30 m (schema `tau_c` 0.2707 m recorded, not changed).
- Merger: option B — five named attempts M1–M5 (§10.1), each trained once, judged on
  validation, first pass judged once on test; none passes → failure reported, B4 uses the
  fixed rule.
- Late additions before commit: §4.1 lists graph_walls `sdf_wall_faces`, the
  fit_world_transform self-check and the schema/edges judges' hash/stem/folder pins as
  stages to change; §3.3 gap wording corrected (0.78 m for the robot centre, 0.50 m
  outside inflation).

## 3. Read-only reports (gitignored, under `experiments/logs/splice/`)

- `b3_toread.md` — sha256 `e918d371…a949`, at HEAD `4ba0a0b`. Answers SPEC_b3's TO READ
  items. Key facts: judges refuse anything but 20-map rows; AgentManager cannot load a
  checkpoint without `merger_state`; run-time merge is always the fixed 0.7/0.3 average
  (`agent_manager.py:154`), the trained merger is never called.
- `step0_defects.md` — sha256 `4ea407ce…37eb`, 424 lines, at HEAD `b54d9dc`. 22 defects:
  - D1 explorer reads `/map` half a cell off; D2 Karto grid stops short of far edge (fixed
    offline by `--extfix`; online sim runs unpatched slam_toolbox). The step 0 pair.
  - D9 (extent boxes not nested across cuts) and D19 (offline stopper kills relay before
    its summary) attached to the same work by the freeze record.
  - D3–D8 other mapper defects, mostly worked around offline; corpus runner keeps the
    workarounds (`--extfix`, `TRAVEL_GATE`, `DETERMINISTIC`, relay, truth odom).
  - D10–D11 explorer, fixed. D12–D17 explorer, open since 7 Aug, never closed.
  - D18–D22 other parts (wheel odometry drift, scan-plane pitch, load, spawn table, stopper).
  - Findings: D1 and D2 have never been measured online; D1 online is 0.025 m, not
    0.05 m (INFERRED); fixing the explorer alone could create a half-cell split with Nav2
    (INFERRED, Nav2 source not read); `DETERMINISTIC` and `TRAVEL_GATE` must stay together
    (INFERRED).
  - Gaps: out-of-repo handoffs (09-29, schema-entry) not read; slam_toolbox/Karto/Nav2
    source cited only via docs; August rung logs not in `experiments/logs/`.

## 4. Next step: step 0 scope

Proposed in chat, **not yet ruled by Ali**:
- Scope rule: a defect is in step 0 if it would enter the B3 training maps and no
  workaround the runner keeps removes it. Everything else is recorded in the step 0
  spec, not fixed.
- Measure before fixing: D1 and D2 measured online first, likely offline from the existing
  B2 bags (e.g. online `/map` extent vs the `--extfix` map from the same bag); no new
  simulation if possible.
- A Nav2 source read (static layer / costmap origin handling) before any explorer change.

To do this, the next session needs `step0_defects.md` attached, especially list (a)
(defects that would enter training maps) and entries D12–D17.

## 5. Permissions (Claude Code), changed 22 Oct

- `.claude/settings.local.json` (project-local, globally gitignored): removed
  `Bash(git *)`, `Bash(bash *)`, `Bash(python3 *)`, `Bash(docker run *)`. Allowed: read-only
  git (status, diff, log, show, rev-parse, ls-files, blame, check-ignore,
  branch --show-current), `python3 -m pytest *`, `pytest *`. Line 48's malformed entry split
  into six rules (ps, grep, cat, awk, colcon, ros2).
- Deny list (22 rules): git commit/push/reset/checkout/restore/stash/rebase/merge/clean/add
  (with and without arguments where relevant), `ros2 launch *`, `ros2 run *`,
  `ros2 bag record *`, `ros2 bag play *`, `gz sim`, `gz sim *`.
- Tested: `git commit --dry-run` was refused outright. The auto-mode classifier also
  blocked Claude Code editing its own permissions.
- Leftover, harmless: duplicate `"Bash(grep:*)"` at line 57 — Ali deletes by hand.
- Backup: `~/nsk_backups/settings.local.json.bak_2026-10-22`.
- These rules stop accidents, not a determined bypass (e.g. `awk` `system()`).
- Global `~/.claude/settings.json` `autoMode.allow` checked: `$defaults` plus read-only
  ros2, colcon build/test, shellcheck, md5sum/sha256sum. This closes the allow-list check
  owed by H20 and B2_FREEZE.

## 6. Owed, outside the B3 spec

- **Article 1 text:** check it states that the run-time merge is the fixed 0.7/0.3 average
  and the trained merger is never called (TR Q9).

## 7. Notes for the next session

- Claude Code twice ran a "fresh session" prompt in its existing session. Both results were
  checked and kept. If it matters for a task, Ali confirms the session is new before pasting.
- Working rules unchanged: replies 120–130 words excluding code; plain English; prompts for
  Claude Code under a "(for Claude Code)" heading with any fresh-session flag inside the
  copy block; every command block labelled with terminal, sim-required, blocking and
  expected wall time, sourcing both ROS setup files; commit messages via `printf '%s\n'`
  into `experiments/logs/msgs/` and `git commit -F`; explicit `git add` by filename; only
  Ali commits, only chat gives commit blocks.
