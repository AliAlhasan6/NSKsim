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


if __name__ == "__main__":
    unittest.main()
