"""Pure W3c.1 fixtures. The compact W2 stand-in has no command or live path."""
from copy import deepcopy
from dataclasses import replace
import unittest

from experiments.diagnostics.k4_timing.supervisor import admission as a, storage
from experiments.diagnostics.k4_timing.supervisor.admission_host import (
    HelperProof, PREFERRED, Reply, SECOND, WAITS_NS, Wake, Window, Writer)
from experiments.diagnostics.k4_timing.supervisor.candidate_space import Entry, Walk
from experiments.diagnostics.k4_timing.supervisor.host_sources import DATABASE, LOCKS, SERVICES, TIMERS
from experiments.diagnostics.k4_timing.supervisor.test_calibration import BOOT
from experiments.diagnostics.k4_timing.supervisor.test_candidate import DENIED, NS, raw_at

RUN = "b3test_room74_k4_timing_fixture"
REV = "a" * 40
DUE = 5000 * SECOND


def evidence():
    holds = tuple(f"ros-jazzy-{i:03}" for i in range(523))
    versions = "".join(f"{h}:amd64\t1\n" for h in holds).encode()
    manifest = {f"fixture/{n}": a.sha(str(n).encode()) for n in range(67)}
    manifest[str(a.PACKAGES)] = a.sha(versions)
    outputs = dict(bag=RUN, trace="traces/" + RUN, report="traces/" + RUN + ".report.json",
                   evidence=RUN + "_evidence", scratch=RUN + "_scratch")
    plan = dict(run=RUN, schema=a.w2.SCHEMA, branch="main", revision=REV, review_only=True,
                attempt=None, scope="room74-k4-timing", **outputs,
                manifest_sha256=a.sha(a.w2.canonical(manifest)), package_sha256=a.sha(versions),
                overlay_check="overlay", overlay_library=dict(path="lib", sha256="d"*64),
                sourced_ld_library_path="base")
    raw = a.w2.canonical(dict(plan=plan, manifest=manifest))
    b = a.Binding(REV, RUN, tuple(outputs.values()), a.sha(raw), plan["manifest_sha256"],
                  BOOT, NS, 0, 60 * SECOND, "test", "synthetic")
    s = a.Snapshot(b, 0, BOOT, REV, "main", tracked_clean=True, index_clean=True,
                   inputs_match_head=True, install_matches=True, versions=versions, holds=holds,
                   runtime_compatible=True, overlay_root="overlay", overlay_library="lib",
                   overlay_sha256="d"*64, sourced_ld="base", jazzy_root_install=True,
                   controls_clean=True, discovery_matches=True, runtime_unused=True,
                   conflicts_absent=True, batch_free=True, runner_free=True, parents_safe=True,
                   absent=(True,)*5, marker_unused=True, writers=(), overhead_bound_ns=SECOND)
    return b, s, a.Review(raw, raw)


def stream(binding, edit=lambda i, f, s: None, *, helper=False, length=2, extra=()):
    events = []
    for i in range(length):
        t = i * SECOND
        fast, slow = raw_at(t, helper)
        fast["filesystem"].update(available=PREFERRED, walk=Walk((t, t), (), True, "outputs"))
        for row in slow["inventory"].values():
            row["write_bytes"] = 0
        for name in TIMERS:
            slow["units"][name]["next_epoch_ns"] = DUE
        if helper:
            slow["role"] = HelperProof(slow["role"], True, True, True)
        edit(i, fast, slow)
        events.append(Wake(t, t))
        events.append(Reply(binding.generation, "frequent", t, t, t, t, fast))
        if i % 10 == 0 or i in extra:
            events.append(Reply(binding.generation, "expensive", t, t, t, t, slow))
    return Window(binding, 0, tuple(events), t, t, BOOT)


class Policy(unittest.TestCase):
    def setUp(self):
        self.b, self.s, self.review = evidence()
        self.op = a.MockOperation(self.b, True, True)

    def evaluate(self, edit=lambda i, f, s: None, **kwargs):
        w = stream(self.b, edit, **kwargs)
        return a.assess(self.b, self.review, self.s, w, self.op)

    def test_healthy_offline(self):
        w = stream(self.b)
        copy = deepcopy(w)
        result = a.assess(self.b, self.review, self.s, w, self.op)
        self.assertEqual(w, copy)
        self.assertEqual(result, self.evaluate())
        self.assertEqual(result["technical"], "PASS")
        self.assertEqual(result["operation_binding"], "PASS")
        self.assertFalse(result["launch_eligible"])
        self.assertEqual(result["authorization"], "BLOCK")
        self.assertEqual(result["execution"], "NOT_STARTED")
        self.assertEqual(result["rows"]["host.between_polls"]["state"], "UNKNOWN")

    def test_no_operation(self):
        self.op = None
        r = self.evaluate()
        self.assertEqual((r["technical"], r["operation_binding"]), ("PASS", "UNKNOWN"))

    def test_review_is_not_an_operation(self):
        for invalid in (self.review, self.b.review_sha256, replace(self.op, independent=False),
                        replace(self.op, unused=False)):
            self.op = invalid
            self.assertEqual(self.evaluate()["operation_binding"], "BLOCK")

    def test_operation_substitutions(self):
        for key, value in dict(revision="f"*40, run=RUN+"x", generation="another",
                               destinations=tuple(reversed(self.b.destinations)),
                               review_sha256="0"*64, manifest_sha256="b"*64,
                               policy="v0", boot="old", namespace=True, end_ns=1,
                               provenance="historical").items():
            with self.subTest(key=key):
                self.op = replace(self.op, binding=replace(self.b, **{key: value}))
                r = self.evaluate()
                self.assertEqual(r["operation_binding"], "BLOCK")
                self.assertEqual(r["technical"], "PASS")

    def test_review_promotion_and_reseal(self):
        doc = a.decode(self.review.retained)
        doc["plan"]["review_only"] = False
        raw = a.w2.canonical(doc)
        self.b = replace(self.b, review_sha256=a.sha(raw))
        self.review = replace(self.review, retained=raw)
        r = self.evaluate()
        self.assertIn("review.review_only", r["blockers"])
        self.assertIn("review.reconstruction", r["blockers"])

    def test_changed_manifest(self):
        doc = a.decode(self.review.retained)
        doc["manifest"].pop("fixture/1")
        self.review = replace(self.review, retained=a.w2.canonical(doc))
        r = self.evaluate()
        for key in ("manifest.inputs", "manifest.digest", "review.digest"):
            self.assertIn(key, r["blockers"])

    def test_noncanonical(self):
        self.review = replace(self.review, retained=self.review.retained + b"\n")
        self.assertIn("review.canonical", self.evaluate()["blockers"])

    def test_revision_requires_reconstruction(self):
        self.b = replace(self.b, revision="b"*40)
        r = self.evaluate()
        self.assertIn("repository.revision", r["blockers"])
        self.assertIn("review.revision", r["blockers"])

    def test_missing_reconstruction(self):
        self.review = replace(self.review, reconstructed=None)
        self.assertIn("review.reconstruction", self.evaluate()["missing"])

    def test_digest_and_policy(self):
        self.b = replace(self.b, review_sha256="b"*64, policy="superseded")
        self.s = replace(self.s, binding=self.b)
        self.op = replace(self.op, binding=self.b)
        r = self.evaluate()
        self.assertIn("review.digest", r["blockers"])
        self.assertIn("policy", r["blockers"])
        self.assertEqual(r["operation_binding"], "BLOCK")

    def test_substituted_destination(self):
        self.b = replace(self.b, destinations=tuple(reversed(self.b.destinations)))
        self.assertIn("review.bag", self.evaluate()["blockers"])

    def test_missing_or_malformed_envelopes(self):
        with self.assertRaises(ValueError):
            self.evaluate(lambda i, f, s: f.update(units={}))
        with self.assertRaises(ValueError):
            self.evaluate(lambda i, f, s: s.update(role={"argv": "forbidden"}))
        w = replace(stream(self.b), events=())
        r = a.assess(self.b, self.review, self.s, w)
        self.assertEqual(r["technical"], "UNKNOWN")

    def test_installed_and_holds(self):
        self.s = replace(self.s, holds=self.s.holds[1:])
        self.assertIn("packages.holds", self.evaluate()["blockers"])
        self.s = replace(self.s, versions=self.s.versions.replace(b"\t1", b"\t2"))
        self.assertIn("packages.installed", self.evaluate()["blockers"])

    def test_unavailable_packages(self):
        self.s = replace(self.s, versions=None, holds=None)
        r = self.evaluate()
        self.assertIn("packages.installed", r["missing"])
        self.assertIn("packages.holds", r["missing"])

    def test_context_and_runtime(self):
        self.s = replace(self.s, discovery_matches=False, controls_clean=False, sourced_ld="other",
                         runtime_compatible=None, overlay_sha256="b"*64, runtime_unused=False)
        r = self.evaluate()
        self.assertIn("runtime_compatible", r["missing"])
        for name in ("discovery_matches", "controls_clean", "environment.ld",
                     "overlay.digest", "runtime_unused"):
            self.assertIn(name, r["blockers"])

    def test_conflicting_locks_and_occupied_destination(self):
        self.s = replace(self.s, batch_free=False, runner_free=None, marker_unused=False,
                         absent=(True, False, None, True, True))
        r = self.evaluate()
        self.assertCountEqual(r["blockers"], ["batch_free", "marker_unused", "absent.trace"])
        self.assertCountEqual(r["missing"], ["runner_free", "absent.report"])

    def test_provenance(self):
        for source in ("synthetic", "historical"):
            self.b = replace(self.b, provenance=source)
            self.s = replace(self.s, binding=self.b)
            self.op = replace(self.op, binding=self.b)
            self.assertFalse(self.evaluate()["launch_eligible"])
        self.b = replace(self.b, provenance="linux")
        with self.assertRaises(ValueError):
            self.evaluate()

    def test_stale(self):
        w = stream(self.b)
        w = replace(w, now_ns=13 * SECOND)
        r = a.assess(self.b, self.review, self.s, w)
        self.assertEqual(r["technical"], "UNKNOWN")
        for key in ("fresh.units", "fresh.visibility", "storage.prelaunch"):
            self.assertIn(key, r["missing"])
        self.assertEqual(r["rows"]["fresh.units"]["detail"]["age_ns"], 13*SECOND)

    def test_expired_binding(self):
        self.b = replace(self.b, end_ns=1)
        self.s = replace(self.s, binding=self.b)
        self.op = replace(self.op, binding=self.b)
        r = self.evaluate()
        self.assertIn("interval", r["missing"])
        self.assertEqual(r["operation_binding"], "UNKNOWN")

    def test_generation_and_missing_wake(self):
        w = stream(self.b)
        w = replace(w, binding=replace(self.b, generation="other"), now_ns=2*SECOND)
        r = a.assess(self.b, self.review, self.s, w)
        self.assertIn("window.binding", r["blockers"])
        self.assertIn("continuity", r["missing"])

    def test_clock_regression_and_reply_substitution(self):
        w = stream(self.b)
        for last in (Wake(0, 0), replace(w.events[-1], generation="foreign")):
            r = a.assess(self.b, self.review, self.s, replace(w, events=w.events + (last,)))
            self.assertIn("continuity", r["blockers"])

    def test_boot_changed(self):
        self.s = replace(self.s, boot="d"*8 + BOOT[8:])
        self.assertIn("host.same_boot", self.evaluate()["blockers"])

    def test_missing_references(self):
        self.b = replace(self.b, boot=None, namespace=None)
        self.s = replace(self.s, binding=self.b)
        r = self.evaluate()
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertIn("host.boot_reference", r["missing"])
        self.assertIn("host.namespace_reference", r["missing"])

    def test_namespace_recovery_keeps_contradiction(self):
        r = self.evaluate(lambda i, f, s: f["visibility"].update(init_ns=99 if i == 1 else NS),
                          length=3)
        self.assertIn("host.contradiction", r["blockers"])
        self.assertIn("fresh.inventory", r["missing"])

    def test_persistent_denial(self):
        r = self.evaluate(lambda i, f, s: f["visibility"].update(init_ns=DENIED),
                          length=6, extra=(5,))
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertEqual(r["rows"]["host.init_ns"]["detail"], "denied")
        self.assertEqual(r["rows"]["host.observer_ns"]["state"], "PASS")
        self.assertEqual(r["rows"]["writers.process"]["state"], "PASS")
        self.assertTrue(r["pending_work"])

    def test_restricted_mount_and_birth(self):
        def edit(i, f, s):
            f["visibility"]["mount"]["limits"] = ["hidepid=2"]
            s["inventory"][3]["started_ticks"] = True
        r = self.evaluate(edit)
        self.assertIn("host.mount", r["missing"])
        self.assertIn("host.identities", r["missing"])

    def test_multi_level_namespace(self):
        r = self.evaluate(lambda i, f, s: f["visibility"].update(nspid=[2, 1]))
        self.assertIn("host.contradiction", r["blockers"])

    def test_unknown_units_keep_independent_storage(self):
        r = self.evaluate(lambda i, f, s: s.update(units=DENIED))
        self.assertIn("maintenance", r["missing"])
        self.assertEqual(r["rows"]["storage.prelaunch"]["state"], "PASS")

    def test_optional_io(self):
        r = self.evaluate(lambda i, f, s: s["inventory"][3].update(write_bytes=DENIED))
        self.assertEqual(r["rows"]["host.counter_coverage"]["state"], "UNKNOWN")
        self.assertFalse(r["rows"]["host.counter_reads"]["detail"][3])
        self.assertEqual(r["rows"]["maintenance"]["state"], "PASS")
        self.assertEqual(r["technical"], "PASS")
        self.s = replace(self.s, writers=None)
        self.assertIn("writers.review", self.evaluate()["missing"])

    def test_resident_two_proofs(self):
        r = self.evaluate(helper=True)
        self.assertIn("maintenance", r["missing"])
        r = self.evaluate(helper=True, length=11)
        self.assertEqual(r["technical"], "PASS")
        self.assertEqual(r["rows"]["maintenance"]["detail"]["state"], "RESIDENT_IDLE")

    def test_resident_insufficient_proof(self):
        for field in ("membership", "unit_definition", "script_identity"):
            def edit(i, f, s):
                s["role"] = replace(s["role"], **{field: False})
            r = self.evaluate(edit, helper=True, length=11, extra=(5,))
            self.assertEqual(r["technical"], "UNKNOWN")
            self.assertIn("resident helper proof binding", r["pending_work"])

    def test_resident_without_binding(self):
        r = self.evaluate(lambda i, f, s: s.pop("role"), helper=True)
        self.assertIn("unverified_resident", r["rows"]["maintenance"]["detail"]["gaps"])
        self.assertEqual(r["technical"], "UNKNOWN")

    def test_role_substitutions(self):
        for change in (dict(pid=4), dict(after_ticks=4), dict(invocation="other"),
                       dict(executable_verified=False), dict(unit=SERVICES[0])):
            def edit(i, f, s):
                if i == 10:
                    proof = s["role"]
                    s["role"] = replace(proof, role=replace(proof.role, **change))
            r = self.evaluate(edit, helper=True, length=11)
            self.assertIn("maintenance", r["missing"])

    def test_verified_helper_and_active_service(self):
        def edit(i, f, s):
            if i == 10:
                s["units"][SERVICES[0]].update(ActiveState="active", SubState="running", MainPID=8)
        r = self.evaluate(edit, helper=True, length=11)
        self.assertTrue(r["rows"]["maintenance"]["detail"]["role_verified"])
        self.assertIn("maintenance", r["blockers"])

    def test_held_lock_missing_owner_and_timer(self):
        def edit(i, f, s):
            f["locks"][LOCKS[0]]["holders"].append(dict(pid=-1, mode="WRITE"))
            del s["units"][TIMERS[0]]
        r = self.evaluate(edit)
        self.assertIn("maintenance", r["blockers"])
        self.assertIn("owner:" + LOCKS[0], r["rows"]["maintenance"]["detail"]["gaps"])
        self.assertIn(TIMERS[0], r["missing"])

    def test_metadata_change_retained(self):
        r = self.evaluate(lambda i, f, s: f["database"][DATABASE[0]].update(size=int(i > 0)),
                          length=3)
        self.assertIn("maintenance.positive", r["blockers"])
        self.assertIn("metadata:" + DATABASE[0], r["rows"]["maintenance.positive"]["detail"])

    def test_waiting_expired_and_nearby(self):
        for due, state, horizon in ((SECOND, "UNKNOWN", "UNKNOWN"),
                                    (2*SECOND + WAITS_NS, "PASS", "UNKNOWN"),
                                    (DUE, "PASS", "PASS")):
            r = self.evaluate(lambda i, f, s: s["units"][TIMERS[0]].update(next_epoch_ns=due))
            self.assertEqual(r["rows"][TIMERS[0]]["state"], state)
            self.assertEqual(r["rows"][TIMERS[0]+".horizon"]["state"], horizon)
            self.assertFalse(r["blockers"])

    def test_known_writers(self):
        self.s = replace(self.s, writers=tuple(Writer(i, i, name) for i, name in enumerate(
            ("observer", "diagnostic", "unrelated", "other_owned", "unknown", "relevant_external"), 1)))
        r = self.evaluate()
        self.assertEqual(r["blockers"], ["writer.5"])
        self.assertEqual(r["missing"], ["writer.4"])

    def test_counter_alone(self):
        def edit(i, f, s):
            s["inventory"][3].update(write_bytes=i, owner="external")
        r = self.evaluate(edit, length=11)
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertIn(f"writer.counter.3.{10*SECOND}", r["missing"])
        self.s = replace(self.s, writers=(Writer(3, 3, "unrelated"),))
        self.assertEqual(self.evaluate(edit, length=11)["technical"], "PASS")
        self.s = replace(self.s, writers=(Writer(3, 4, "unrelated"),))
        self.assertIn(f"writer.counter.3.{10*SECOND}", self.evaluate(edit, length=11)["missing"])

    def test_contradictory_ownership(self):
        self.s = replace(self.s, writers=(Writer(3, 3, "diagnostic"), Writer(3, 3, "unrelated")))
        self.assertIn("writer.1", self.evaluate()["blockers"])

    def test_unattributed(self):
        for loss in (1, 9076736, 2140631040):
            r = self.evaluate(lambda i, f, s: f["filesystem"].update(available=PREFERRED-i*loss))
            self.assertFalse(r["blockers"])
            self.assertIn("storage.unattributed_decline", r["missing"])
            self.assertEqual(r["rows"]["storage.allocations"]["detail"]["unattributed"], loss)

    def test_observer_allocation_signed(self):
        def edit(i, f, s):
            entries = tuple(Entry(k, k, (8, 2), n, "gen", n*i, 1) for n, k in
                            enumerate(("observer", "diagnostic", "other"), 1))
            f["filesystem"].update(available=PREFERRED-512*i,
                                   walk=replace(f["filesystem"]["walk"], entries=entries))
        r = self.evaluate(edit)
        pair = r["rows"]["storage.allocations"]["detail"]
        self.assertEqual(pair["growth"], dict(observer=512, diagnostic=1024, other=1536))
        self.assertEqual(pair["unattributed"], -2560)
        self.assertEqual(r["rows"]["storage.available"]["detail"], PREFERRED-512)
        self.assertEqual(r["technical"], "QUALIFIED")

    def test_absent_walk(self):
        r = self.evaluate(lambda i, f, s: f["filesystem"].pop("walk"))
        self.assertIn("storage.allocations", r["missing"])
        self.assertEqual(r["rows"]["storage.prelaunch"]["state"], "PASS")

    def test_transient_loss_retained(self):
        def edit(i, f, s):
            if i == 1:
                f["filesystem"]["available"] = storage.STOP
        r = self.evaluate(edit, length=3)
        self.assertIn("storage.stop_observed", r["blockers"])
        self.assertIn("storage.unattributed_decline", r["missing"])
        self.assertEqual(r["rows"]["storage.prelaunch"]["state"], "PASS")

    def test_storage_boundaries(self):
        for free in (storage.FLOOR, storage.STOP, storage.LAUNCH, PREFERRED):
            for value in (free-1, free, free+1):
                r = self.evaluate(lambda i, f, s: f["filesystem"].update(available=value))
                rows = r["rows"]
                for phase in ("locked", "prelaunch", "active", "teardown"):
                    self.assertEqual(rows["storage."+phase]["detail"], storage.decision(value, phase))
                self.assertEqual(r["technical"], "BLOCK" if value < storage.LAUNCH else
                                 "QUALIFIED" if value < PREFERRED else "PASS")


class Boundary(unittest.TestCase):
    def setUp(self):
        self.b, self.s, self.review = evidence()

    def assess(self, window):
        result = a.assess(self.b, self.review, self.s, window)
        self.assertFalse(result["launch_eligible"])
        self.assertEqual(result["execution"], "NOT_STARTED")
        return result

    def pending(self, w, count, *tiers):
        result = self.assess(replace(w, events=w.events[:-count]))
        self.assertEqual(result["technical"], "UNKNOWN")
        self.assertIn("pending", result["missing"])
        self.assertCountEqual(result["rows"]["pending"]["detail"], tiers)
        return result["rows"]

    def test_initial_expensive(self):
        self.pending(stream(self.b, length=1), 1, "expensive")

    def test_periodic_with_active_reply_omitted(self):
        def edit(i, f, s):
            if i == 10:
                s["units"][SERVICES[0]].update(ActiveState="active", SubState="running", MainPID=4)
        w = stream(self.b, edit, length=11)
        self.assertEqual(self.assess(w)["technical"], "BLOCK")
        rows = self.pending(w, 1, "expensive")
        self.assertEqual(rows["fresh.units"]["detail"]["state"], "cached")
        self.assertEqual(rows["fresh.units"]["detail"]["age_ns"], 10*SECOND)

    def test_event_refresh(self):
        def edit(i, f, s):
            if i:
                f["devices"]["disk"]["identity"]["inode"] += 1
        w = stream(self.b, edit, length=6, extra=(5,))
        self.pending(w, 1, "expensive")
        self.assertEqual(self.assess(w)["technical"], "PASS")

    def test_frequent_prevents_qualified(self):
        w = stream(self.b, lambda i, f, s: f["filesystem"].update(available=storage.LAUNCH),
                   length=3)
        rows = self.pending(w, 1, "frequent")
        self.assertEqual(rows["storage.available"]["state"], "QUALIFIED")
        self.assertEqual(self.assess(w)["technical"], "QUALIFIED")

    def test_both_tiers(self):
        self.pending(stream(self.b, length=11), 2, "frequent", "expensive")

    def test_successful_completion(self):
        w = stream(self.b, length=11)
        self.pending(w, 1, "expensive")
        r = self.assess(w)
        self.assertEqual(r["technical"], "PASS")
        self.assertEqual(r["rows"]["pending"]["detail"], [])

    def test_unavailable_completion(self):
        w = stream(self.b, length=11)
        w.events[-1].raw["units"] = DENIED
        r = self.assess(w)
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertIn("fresh.units", r["missing"])
        self.assertNotIn("pending", r["missing"])

    def test_pending_with_blocker(self):
        w = stream(self.b, length=11)
        w.events[-2].raw["filesystem"]["available"] = storage.STOP
        r = self.assess(replace(w, events=w.events[:-1]))
        self.assertIn("pending", r["missing"])
        self.assertIn("storage.stop_observed", r["blockers"])
        self.assertEqual(r["technical"], "BLOCK")

    def test_unsampled_cache(self):
        r = self.assess(stream(self.b))
        self.assertEqual(r["technical"], "PASS")
        self.assertEqual(r["rows"]["fresh.units"]["detail"]["state"], "cached")
        self.assertEqual(r["rows"]["pending"]["state"], "PASS")

    def uncertain(self, w, reason):
        r = self.assess(w)
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertEqual(r["rows"]["continuity"]["state"], "PASS")
        self.assertEqual(r["rows"]["storage.prelaunch"]["state"], "PASS")
        self.assertIn(reason, [issue[1] for issue in r["rows"]["wall_clock"]["detail"]])
        self.assertEqual(r["rows"]["maintenance"]["detail"]["scheduled"], [])
        for name in TIMERS:
            self.assertIn(name + ".horizon", r["missing"])
        return r["rows"]

    def test_horizon_regression_counterexample(self):
        def edit(i, f, s):
            for name in TIMERS:
                s["units"][name]["next_epoch_ns"] = WAITS_NS + 1_500_000_000
        w = stream(self.b, edit)
        self.assertEqual(WAITS_NS, 2_352_666_666_667)
        r = self.assess(w)
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertCountEqual(r["missing"], [name + ".horizon" for name in TIMERS])
        self.uncertain(replace(w, epoch_ns=0), "regression")

    def test_event_regression_then_recovery(self):
        w = stream(self.b, length=3)
        events = list(w.events)
        events[4] = replace(events[4], epoch_ns=SECOND-1)
        rows = self.uncertain(replace(w, events=tuple(events)), "regression")
        self.assertEqual(rows["wall_clock"]["detail"], [(4, "regression", SECOND, SECOND-1)])

    def test_decision_regression_even_with_distant_timers(self):
        self.uncertain(replace(stream(self.b), epoch_ns=SECOND-1), "regression")

    def test_forward_jump_expires_timer(self):
        r = self.assess(replace(stream(self.b), epoch_ns=DUE))
        self.assertEqual(r["rows"]["wall_clock"]["state"], "PASS")
        self.assertEqual(r["rows"]["fresh.units"]["detail"]["age_ns"], SECOND)
        self.assertIn(TIMERS[0], r["missing"])
        self.assertIn(TIMERS[0]+".expired", r["rows"])
        self.assertFalse(r["blockers"])

    def test_unequal_clock_progression(self):
        w = stream(self.b)
        events = tuple(replace(e, epoch_ns=e.at_ns + i) for i, e in enumerate(w.events))
        r = self.assess(replace(w, events=events, epoch_ns=SECOND+100))
        self.assertEqual(r["technical"], "PASS")

    def test_missing_event_epoch(self):
        w = stream(self.b)
        events = (replace(w.events[0], epoch_ns=None), *w.events[1:])
        self.uncertain(replace(w, events=events), "missing")

    def test_missing_or_unreliable_decision_epoch(self):
        w = stream(self.b)
        self.uncertain(replace(w, epoch_ns=None), "missing")
        self.uncertain(replace(w, epoch_ns=False), "invalid")
        self.uncertain(replace(w, epoch_reliable=False), "uncertain")

    def test_clock_uncertainty_keeps_active_maintenance(self):
        w = stream(self.b)
        w.events[2].raw["units"][SERVICES[0]].update(
            ActiveState="active", SubState="running", MainPID=4)
        r = self.assess(replace(w, epoch_ns=None))
        self.assertIn("maintenance", r["blockers"])
        self.assertIn("wall_clock", r["missing"])
        self.assertIn(TIMERS[0]+".horizon", r["missing"])

    def late(self, length=3):
        w = stream(self.b, length=length)
        e = list(w.events)
        # Second 2 wake precedes the second 1 receipt. No second 2 frequent job.
        f = replace(e[4], at_ns=2*SECOND, epoch_ns=2*SECOND)
        return replace(w, events=tuple(e[:4] + [e[5], f] + e[7:]))

    def test_invalidated_combined(self):
        w = self.late()
        f = w.events[-1]
        f.raw["filesystem"]["available"] = storage.STOP
        f.raw["visibility"]["init_ns"] = 999
        r = self.assess(w)
        self.assertEqual(r["technical"], "BLOCK")
        self.assertCountEqual(r["blockers"], ["storage.stop_observed", "host.contradiction"])
        self.assertEqual(r["rows"]["continuity"]["detail"], ["invalidated", "missed"])
        item, = r["rows"]["invalidated"]["detail"]
        self.assertEqual((item["start_ns"], item["scheduled_ns"], item["receipt_ns"]),
                         (SECOND, SECOND, 2*SECOND))
        self.assertEqual(item["reason"], "missed_while_pending")

    def test_invalidated_stop(self):
        w = self.late()
        w.events[-1].raw["filesystem"]["available"] = storage.FLOOR-1
        self.assertEqual(self.assess(w)["blockers"], ["storage.stop_observed"])

    def test_invalidated_scope(self):
        w = self.late()
        w.events[-1].raw["visibility"]["observer_ns"] = NS+1
        self.assertEqual(self.assess(w)["blockers"], ["host.contradiction"])

    def test_invalidated_held_lock_and_metadata(self):
        w = self.late()
        raw = w.events[-1].raw
        raw["locks"][LOCKS[0]]["holders"].append(dict(pid=-1, mode="WRITE"))
        raw["database"][DATABASE[0]]["size"] += 1
        r = self.assess(w)
        self.assertEqual(r["blockers"], ["maintenance.positive"])
        self.assertCountEqual(r["rows"]["maintenance.positive"]["detail"],
                              ["held:" + LOCKS[0], "metadata:" + DATABASE[0]])

    def late_expensive(self):
        w = stream(self.b, helper=True, length=11)
        e = w.events
        late = replace(e[2], at_ns=10*SECOND, epoch_ns=10*SECOND)
        return replace(w, events=e[:2]+e[3:-1]+(late,))

    def test_invalidated_service_without_inventory_or_helper_clearance(self):
        w = self.late_expensive()
        w.events[-1].raw["units"][SERVICES[0]].update(
            ActiveState="active", SubState="running", MainPID=4)
        r = self.assess(w)
        self.assertIn("maintenance.positive", r["blockers"])
        self.assertIn("fresh.inventory", r["missing"])
        self.assertIn("fresh.units", r["missing"])
        self.assertFalse(r["rows"]["maintenance"]["detail"]["role_verified"])

    def test_invalidated_healthy(self):
        r = self.assess(self.late())
        self.assertEqual(r["technical"], "UNKNOWN")
        self.assertFalse(r["blockers"])
        self.assertIn("fresh.filesystem", r["missing"])
        self.assertIn("maintenance", r["missing"])

    def test_invalidated_wrong_generation_or_token(self):
        w = self.late()
        f = w.events[-1]
        f.raw["filesystem"]["available"] = storage.STOP
        for altered in (replace(f, generation="foreign"), replace(f, scheduled_ns=0),
                        replace(f, start_ns=0)):
            r = self.assess(replace(w, events=w.events[:-1]+(altered,)))
            self.assertIn("continuity", r["blockers"])
            self.assertNotIn("storage.stop_observed", r["rows"])
            self.assertNotIn("invalidated", r["rows"])

    def test_substituted_window(self):
        w = self.late()
        w.events[-1].raw["visibility"]["init_ns"] = NS+1
        r = self.assess(replace(w, binding=replace(self.b, provenance="historical")))
        self.assertIn("window.binding", r["blockers"])
        self.assertNotIn("host.contradiction", r["blockers"])

    def test_outside_bound_interval(self):
        self.b = replace(self.b, end_ns=SECOND)
        self.s = replace(self.s, binding=self.b)
        w = self.late()
        w.events[-1].raw["filesystem"]["available"] = storage.STOP
        r = self.assess(w)
        self.assertIn("outside_interval", r["rows"]["continuity"]["detail"])
        self.assertNotIn("storage.stop_observed", r["rows"])

    def test_invalidated_malformed_adverse_fields(self):
        w = self.late()
        raw = w.events[-1].raw
        raw["filesystem"]["available"] = False
        raw["visibility"]["init_ns"] = True
        raw["locks"][LOCKS[0]]["holders"].append(dict(pid=True))
        self.assertFalse(self.assess(w)["blockers"])
        slow = self.late_expensive()
        slow.events[-1].raw["units"][SERVICES[0]] = dict(LoadState="loaded", ActiveState="active")
        self.assertFalse(self.assess(slow)["blockers"])

    def test_invalidated_valid_sibling(self):
        w = self.late()
        raw = w.events[-1].raw
        raw["visibility"] = DENIED
        raw.pop("database")
        raw["filesystem"]["available"] = storage.STOP
        self.assertEqual(self.assess(w)["blockers"], ["storage.stop_observed"])

    def test_invalidation_recovery_requires_new_baseline(self):
        w = self.late(length=5)
        first = replace(w, events=w.events[:-2], now_ns=3*SECOND, epoch_ns=3*SECOND)
        r = self.assess(first)
        self.assertIn("storage.allocations", r["missing"])
        r = self.assess(w)
        self.assertEqual(r["rows"]["storage.allocations"]["state"], "PASS")
        self.assertIn("continuity", r["missing"])
        self.assertEqual(r["technical"], "UNKNOWN")

    def test_same_deadline_receipt_before_wake_remains_eligible(self):
        w = stream(self.b, length=3)
        events = list(w.events)
        events[4] = replace(events[4], at_ns=2*SECOND, epoch_ns=2*SECOND)
        r = self.assess(replace(w, events=tuple(events)))
        self.assertEqual(r["rows"]["continuity"]["state"], "PASS")
        self.assertNotIn("invalidated", r["rows"])
        self.assertEqual(r["rows"]["fresh.filesystem"]["state"], "PASS")

    def test_strictly_late_receipt_before_delayed_wake(self):
        w = stream(self.b)
        t = 2*SECOND+1
        last = replace(w.events[-1], at_ns=t, epoch_ns=t)
        last.raw["locks"][LOCKS[0]]["holders"].append(dict(pid=-1, mode="WRITE"))
        r = self.assess(replace(w, events=w.events[:-1]+(last,), now_ns=t, epoch_ns=t))
        self.assertIn("observations", r["missing"])
        self.assertIn("maintenance.positive", r["blockers"])
        self.assertEqual(r["rows"]["invalidated"]["detail"][0]["reason"], "past_deadline")

    def test_prior_policy_cannot_supply_current_operation(self):
        old = replace(self.b, policy="nsk.k4.admission.offline.v1")
        r = a.assess(self.b, self.review, self.s, stream(self.b), a.MockOperation(old, True, True))
        self.assertEqual(r["operation_binding"], "BLOCK")


if __name__ == "__main__":
    unittest.main()
