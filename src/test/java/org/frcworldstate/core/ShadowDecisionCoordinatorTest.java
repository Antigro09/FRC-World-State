package org.frcworldstate.core;

import java.util.List;
import java.util.Set;
import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;
import java.util.concurrent.atomic.AtomicReference;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.ShadowDecisionCoordinator.*;

/** Synthetic feedback and deterministic bounded concurrency; never hardware qualification. */
public final class ShadowDecisionCoordinatorTest {
    private ShadowDecisionCoordinatorTest() {}
    private static int checks;
    private static final long NOW = 1_000_000;
    private static final FieldIdentity FIELD = new FieldIdentity("synthetic", "shadow-test", "v1");
    private static final Uncertainty U = new Uncertainty(.001, 0, .001);
    private static final Sensing UNKNOWN = new Sensing(Possession.UNKNOWN, Readiness.UNKNOWN, NOW, "test-sensors");
    private static final Sensing EMPTY = new Sensing(Possession.EMPTY, Readiness.READY, NOW, "test-sensors");
    private static Config config(long budget, long sensingAge) {
        return new Config(new PlannerBackend.Footprint(.4, .4), new PlannerBackend.Constraints(2, 2, 3),
                new PlannerBackend.Bounds(0, 0, 8, 5), budget, 1_000_000, sensingAge, 500_000,
                .5, .1, 1, .5, .2, .2, .2, Set.of("AUTO"));
    }
    private static World.EgoState ego(long at, double x, double yaw) {
        return new World.EgoState(at, new Pose2(new Vec2(x, 1), yaw), Velocity2.zero(), U, true);
    }
    private static World.ObjectTrack target(long epoch, String source, String boot, double x) {
        var stamp = new World.SourceStamp(source, boot, "cal", "mount", "group", 1, NOW - 5000, NOW - 1000, .05);
        return new World.ObjectTrack(17, epoch, "piece", new Vec2(x, 1), new Vec2(0, 0), NOW, NOW - 5000,
                .9, U, World.TrackLifecycle.COASTING, World.EstimateKind.PROPAGATED, List.of(stamp));
    }
    private static World.WorldSnapshot world(long id, long epoch, long map, long at, double x, double yaw) {
        return new World.WorldSnapshot(id, epoch, map, FIELD, ego(at, x, yaw), List.of(target(epoch, "camera", "boot", 3)));
    }
    private static World.RobotFacts facts(World.WorldSnapshot world, Sensing sensing, long measuredAt) {
        boolean known = sensing.possession() != Possession.UNKNOWN && sensing.readiness() != Readiness.UNKNOWN;
        return new World.RobotFacts(world.ego(), true, true, "AUTO", false, true,
                sensing.readiness() == Readiness.READY, sensing.possession() == Possession.HELD, known, measuredAt);
    }
    private static Task transit(String id) {
        return new Task(id, Kind.TRANSIT, new PlannerBackend.Goal(new Pose2(new Vec2(4, 1), 0), .05, .1, .1), List.of(), 10);
    }
    private static Task pickup() {
        return new Task("pickup", Kind.PICKUP, new PlannerBackend.Goal(new Pose2(new Vec2(2.5, 1), 0), .05, .1, .1), List.of(17L), 10);
    }
    private static Request request(String id, World.WorldSnapshot world, Sensing sensing, List<Task> tasks, long issued) {
        return new Request(id, 1, 1, 1, world, facts(world, sensing, issued), sensing, tasks,
                List.of(), true, issued, issued + 1_000_000, null);
    }
    private static PlannerBackend.Result straight(PlannerBackend.Request r) {
        return new PlannerBackend.Result(r.requestId(), r.taskId(), r.epoch(), r.snapshotId(), r.obstacleMapVersion(),
                PlannerBackend.Status.SUCCESS, new PlannerBackend.GeometricPath(List.of(r.startPose(), r.goal().pose())),
                null, 1, r.validUntilUs(), "synthetic", "test geometry only");
    }
    private static void check(boolean condition, String reason) { checks++; if (!condition) throw new AssertionError(reason); }
    private static Report await(ShadowDecisionCoordinator c, Admission a) throws Exception {
        long deadline = System.nanoTime() + 2_000_000_000L;
        while (System.nanoTime() < deadline) {
            var report = c.poll(a);
            if (report.isPresent()) return report.orElseThrow();
            Thread.sleep(1);
        }
        throw new AssertionError("worker did not complete within bounded test wait");
    }
    private static void idle(ShadowDecisionCoordinator c) throws Exception {
        long deadline = System.nanoTime() + 2_000_000_000L;
        while (System.nanoTime() < deadline) {
            var metrics = c.metrics(); if (!metrics.running() && !metrics.pending()) return;
            Thread.sleep(1);
        }
        throw new AssertionError("worker did not become idle");
    }
    private static void rejected(Runnable call, String reason) {
        boolean rejected = false; try { call.run(); } catch (IllegalArgumentException expected) { rejected = true; }
        check(rejected, reason);
    }
    public static void run() throws Exception {
        missingSensingAndCoasting(); newerPublicationAndInvalidation(); replacementAndVisionIsolation();
        orderingAndClock(); currentSensingAge(); failuresAndQueueBudget(); sourceBoundsAndFrame(); replay();
        regressedEvidence();
        System.out.println("ShadowDecisionCoordinatorTest: " + checks + " checks passed (CPU synthetic, diagnostic only)");
    }
    private static void missingSensingAndCoasting() throws Exception {
        var now = new AtomicLong(NOW); var world = world(1, 4, 8, NOW, 1, 0);
        var score = new Task("score", Kind.SCORE, transit("score").goal(), List.of(), 20);
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            var r = request("unknown", world, UNKNOWN, List.of(pickup(), score, Task.hold("hold", 0)), NOW);
            c.submit(r); var report = await(c, Admission.from(r));
            check(report.status() == Status.COMPLETE && "hold".equals(report.selectedTaskId()), "unknown sensors preserve diagnostic HOLD");
            check(report.rankings().stream().filter(x -> x.kind() != Kind.HOLD).noneMatch(Ranking::eligible), "unknown is not false possession/readiness");
            check(!report.influencesCommands() && !report.measuredSuccess(), "diagnostics have no command or completion authority");
            var next = request("fresh-empty", world, EMPTY, List.of(pickup(), Task.hold("hold", 0)), NOW);
            c.submit(next); report = await(c, Admission.from(next));
            check("pickup".equals(report.selectedTaskId()), "fresh coasting target remains eligible");
            check(report.rankings().get(0).plannerResult() != null && report.rankings().get(0).routeDistanceM() == 1.5,
                    "actual validated geometry supplies route distance");
        }
    }
    private static void newerPublicationAndInvalidation() throws Exception {
        var now = new AtomicLong(NOW); var original = request("publication", world(1, 4, 8, NOW, 1, 0), EMPTY,
                List.of(pickup(), Task.hold("hold", 0)), NOW);
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            c.submit(original); idle(c); now.set(NOW + 1000);
            var live = world(2, 4, 8, now.get(), 1.01, .01);
            var admission = new Admission(live, facts(live, EMPTY, now.get()), EMPTY, 1, 1, 1, null, true);
            var report = await(c, admission);
            check(report.status() == Status.COMPLETE && "pickup".equals(report.selectedTaskId()), "normal newer snapshot does not starve shadow planning");
            check(report.request().snapshot().id() == 1, "original request provenance is preserved");
        }
        for (int change = 0; change < 10; change++) {
            now.set(NOW); final int mutation = change;
            try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
                c.submit(original);
                var live = world(2, mutation == 0 ? 5 : 4, mutation == 1 ? 9 : 8, NOW,
                        mutation == 2 ? 1.3 : 1, mutation == 3 ? .3 : 0);
                if (mutation == 4) live = new World.WorldSnapshot(2, 4, 8, FIELD, live.ego(), List.of(target(4, "camera", "new-boot", 3)));
                if (mutation == 5) live = new World.WorldSnapshot(2, 4, 8, FIELD, live.ego(), List.of(target(4, "camera", "boot", 3.3)));
                var a = new Admission(live, facts(live, EMPTY, NOW), EMPTY, mutation == 6 ? 2 : 1,
                        mutation == 7 ? 2 : 1, mutation == 8 ? 2 : 1, mutation == 9 ? "changed-task" : null, true);
                var report = await(c, a);
                check(report.status() == Status.STALE && report.selectedTaskId() == null, "changed authority/target/revision invalidates choice: " + mutation);
            }
        }
    }
    private static void replacementAndVisionIsolation() throws Exception {
        var entered = new CountDownLatch(1); var release = new CountDownLatch(1); var first = new AtomicBoolean(true);
        var token = new AtomicReference<PlannerBackend.Cancellation>(); var now = new AtomicLong(NOW);
        PlannerBackend blocked = r -> {
            if (first.getAndSet(false)) {
                token.set(r.cancellation()); entered.countDown();
                try { if (!release.await(1, TimeUnit.SECONDS)) throw new AssertionError("test release timeout"); }
                catch (InterruptedException e) { Thread.currentThread().interrupt(); throw new AssertionError(e); }
            }
            return straight(r);
        };
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), blocked, now::get)) {
            var a = request("old", world(1, 4, 8, NOW, 1, 0), UNKNOWN, List.of(transit("old-goal"), Task.hold("hold", 0)), NOW);
            c.submit(a); check(entered.await(1, TimeUnit.SECONDS), "worker started off the caller thread");
            var history = new PoseHistory(8, 500_000);
            var engine = new WorldEngine(new WorldEngine.Config(8, 64, 8, 200_000, 400_000, 10_000, 10_000,
                    .5, .5, .1, .01, 3, 1, .02, 8, .02, 1, .5, .1, false), history, FIELD);
            engine.addEgo(ego(NOW - 10_000, 1, 0)); engine.addEgo(ego(NOW, 1, 0));
            var stamp = new World.SourceStamp("vision", "boot", "cal", "mount", "group", 1, NOW - 5000, NOW - 1000, .05);
            var frame = new World.ObservationFrame(0, stamp, List.of(new World.Observation("observed", "piece", .9, new Vec2(.2, 0), U)));
            check(engine.accept(frame, NOW).acceptedMeasurements() == 1, "blocked planning never gates independent vision tracking");
            var b = request("new", world(2, 4, 8, NOW, 1, 0), UNKNOWN, List.of(transit("new-goal"), Task.hold("hold", 0)), NOW);
            c.submit(b); check(token.get().cancelled(), "replacement composes worker cancellation into backend request"); release.countDown();
            var report = await(c, Admission.from(b));
            check("new-goal".equals(report.selectedTaskId()) && report.request().requestId().equals("new"), "uncooperative old result cannot publish");
            check(c.metrics().dropped() >= 1, "superseded completion counted");
            c.cancel(); check(c.poll(Admission.from(b)).orElseThrow().status() == Status.CANCELLED, "explicit cancellation revokes choice");
        } finally { release.countDown(); }
    }
    private static void orderingAndClock() throws Exception {
        var now = new AtomicLong(NOW);
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            var r = request("ordered", world(1, 4, 8, NOW, 1, 0), UNKNOWN, List.of(Task.hold("hold", 0)), NOW);
            long generation = c.submit(r);
            rejected(() -> c.submit(request("old-epoch", world(2, 3, 8, NOW, 1, 0), UNKNOWN, r.tasks(), NOW)), "old epoch rejected before replacement");
            rejected(() -> c.submit(request("old-map", world(2, 4, 7, NOW, 1, 0), UNKNOWN, r.tasks(), NOW)), "old map rejected");
            var olderHistory = new Request("old-history", 1, 1, 0, r.snapshot(), r.facts(), UNKNOWN, r.tasks(), List.of(), true, NOW, NOW + 1_000_000, null);
            rejected(() -> c.submit(olderHistory), "old pose history rejected");
            check(c.submit(r) == generation, "unchanged request is idempotent");
            var report = await(c, Admission.from(r)); check(report.generation() == generation, "bad submissions leave healthy completion intact");
            now.set(NOW + 100_000); c.poll(new Admission(world(2, 4, 8, now.get(), 1, 0), facts(world(2, 4, 8, now.get(), 1, 0), UNKNOWN, now.get()), UNKNOWN, 1, 1, 1, null, true));
            now.set(NOW + 50_000);
            var next = request("replacement-before-rollback-poll", world(3, 4, 8, now.get(), 1, 0), UNKNOWN, r.tasks(), now.get());
            c.submit(next); check(c.poll(Admission.from(next)).orElseThrow().status() == Status.CANCELLED, "replacement preserves clock rollback high-water");
            rejected(() -> c.submit(request("same-epoch-restart", world(4, 4, 8, now.get(), 1, 0), UNKNOWN, r.tasks(), now.get())), "rollback latch requires new epoch");
            var reboot = request("new-clock-epoch", world(1, 5, 1, now.get(), 1, 0), UNKNOWN, r.tasks(), now.get());
            c.submit(reboot); check(await(c, Admission.from(reboot)).status() == Status.COMPLETE, "explicit new epoch restores diagnostics");
        }
    }
    private static void currentSensingAge() throws Exception {
        var now = new AtomicLong(NOW); var r = request("sensing-age", world(1, 4, 8, NOW, 1, 0), EMPTY, List.of(pickup(), Task.hold("hold", 0)), NOW);
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 50_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            c.submit(r); idle(c); now.set(NOW + 60_000);
            var live = world(2, 4, 8, now.get(), 1, 0);
            var fresh = new Sensing(Possession.EMPTY, Readiness.READY, now.get(), "test-sensors");
            var a = new Admission(live, facts(live, fresh, NOW), fresh, 1, 1, 1, null, true);
            check(await(c, a).status() == Status.STALE, "fresh wrapper cannot freshen old RobotFacts sensing evidence");
        }
    }
    private static void failuresAndQueueBudget() throws Exception {
        var now = new AtomicLong(NOW); var once = new AtomicBoolean(true);
        PlannerBackend failing = r -> { if (once.getAndSet(false)) throw new LinkageError("synthetic unavailable backend"); return straight(r); };
        var r = request("failure", world(1, 4, 8, NOW, 1, 0), UNKNOWN, List.of(transit("move"), Task.hold("hold", 0)), NOW);
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), failing, now::get)) {
            c.submit(r); var report = await(c, Admission.from(r));
            check(report.status() == Status.WORKER_FAILED && "hold".equals(report.selectedTaskId()) && !report.influencesCommands(), "worker failure is observable diagnostic HOLD");
            var recovered = request("recovered", world(2, 4, 8, NOW, 1, 0), UNKNOWN, r.tasks(), NOW);
            c.submit(recovered); check("move".equals(await(c, Admission.from(recovered)).selectedTaskId()), "worker survives backend failure");
        }
        var entered = new CountDownLatch(1); var release = new CountDownLatch(1); once.set(true);
        PlannerBackend blocked = plan -> {
            if (once.getAndSet(false)) { entered.countDown(); try { release.await(1, TimeUnit.SECONDS); } catch (InterruptedException e) { Thread.currentThread().interrupt(); } }
            return straight(plan);
        };
        try (var c = new ShadowDecisionCoordinator(config(40_000_000, 500_000), blocked, now::get)) {
            c.submit(r); check(entered.await(1, TimeUnit.SECONDS), "queue-budget test entered worker");
            var queued = request("queued", world(2, 4, 8, NOW, 1, 0), UNKNOWN, r.tasks(), NOW);
            c.submit(queued); Thread.sleep(60); release.countDown();
            check(await(c, Admission.from(queued)).status() == Status.TIMEOUT, "queue delay consumes shared monotonic budget even with paused robot clock");
        } finally { release.countDown(); }
    }
    private static void sourceBoundsAndFrame() throws Exception {
        var base = world(1, 4, 8, NOW, 1, 0); var first = target(4, "a\u0000b", "c", 3);
        var initial = new World.WorldSnapshot(1, 4, 8, FIELD, base.ego(), List.of(first));
        var r = request("source-fence", initial, EMPTY, List.of(pickup(), Task.hold("hold", 0)), NOW);
        var now = new AtomicLong(NOW);
        try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            c.submit(r);
            var colliding = new World.WorldSnapshot(2, 4, 8, FIELD, base.ego(), List.of(target(4, "a", "b\u0000c", 3)));
            check(await(c, new Admission(colliding, facts(colliding, EMPTY, NOW), EMPTY, 1, 1, 1, null, true)).status() == Status.STALE,
                    "typed source identities cannot collide on embedded separator characters");
        }
        var huge = new World.ObjectTrack(first.id(), first.epoch(), first.objectClass(), first.positionM(), first.velocityMps(), first.estimateUs(),
                first.lastMeasurementUs(), first.confidence(), first.uncertainty(), first.lifecycle(), first.kind(), java.util.Collections.nCopies(9, first.provenance().get(0)));
        rejected(() -> request("large-provenance", new World.WorldSnapshot(1, 4, 8, FIELD, base.ego(), List.of(huge)), EMPTY, r.tasks(), NOW), "unbounded external provenance rejected");
        var conflict = new World.WorldSnapshot(2, 4, 8, FIELD, base.ego(), List.of(first, target(4, "a\u0000b", "changed-boot", 3)));
        rejected(() -> request("duplicate-target", conflict, EMPTY, r.tasks(), NOW), "conflicting duplicate target source rejected at request boundary");
        rejected(() -> new Admission(conflict, facts(conflict, EMPTY, NOW), EMPTY, 1, 1, 1, null, true),
                "conflicting duplicate target cannot hide behind first source at current admission");
        var exact = new World.WorldSnapshot(2, 4, 8, FIELD, base.ego(), List.of(first, first));
        check(request("same-target", exact, EMPTY, r.tasks(), NOW).snapshot().tracks().size() == 2,
                "exact duplicate identity retains the same target evidence");
        rejected(() -> new Sensing(Possession.UNKNOWN, Readiness.UNKNOWN, NOW, "x".repeat(257)), "long identity rejected before periodic admission");
        var converted = ShadowDecisionCoordinator.egoFromBody(NOW, new Pose2(new Vec2(1, 1), Math.PI / 2), 1, 0, .5, U, true);
        check(Math.abs(converted.fieldVelocity().linearMps().x()) < 1e-12 && Math.abs(converted.fieldVelocity().linearMps().y() - 1) < 1e-12,
                "body velocity rotates once into fixed blue field");
        check(converted.fieldVelocity().angularRadPerSec() == .5, "CCW angular velocity preserved");
    }
    private static void replay() throws Exception {
        List<Ranking> previous = null;
        for (int replay = 0; replay < 2; replay++) {
            var now = new AtomicLong(NOW);
            try (var c = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
                var r = request("replay", world(1, 4, 8, NOW, 1, 0), EMPTY, List.of(pickup(), Task.hold("hold", 0)), NOW);
                c.submit(r); var rows = await(c, Admission.from(r)).rankings();
                if (previous != null) check(previous.equals(rows), "same immutable inputs replay identical rankings/path evidence");
                previous = rows;
            }
        }
    }
    private static void regressedEvidence() throws Exception {
        var now = new AtomicLong(NOW); var world = world(1, 4, 8, NOW, 1, 0);
        var original = request("evidence-order", world, EMPTY, List.of(pickup(), Task.hold("hold", 0)), NOW);
        var previous = world.tracks().get(0); var stamp = previous.provenance().get(0);
        for (int mutation = 0; mutation < 4; mutation++) {
            var regressedStamp = new World.SourceStamp(stamp.sourceId(), stamp.bootId(), stamp.calibrationRevision(), stamp.mountRevision(),
                    stamp.correlationGroup(), mutation == 2 ? 0 : stamp.sequence(), mutation == 3 ? stamp.captureUs() - 1000 : stamp.captureUs(),
                    stamp.publicationUs(), stamp.targetHeightM());
            var track = new World.ObjectTrack(previous.id(), previous.epoch(), previous.objectClass(), previous.positionM(), previous.velocityMps(),
                    mutation == 1 ? previous.estimateUs() - 1000 : previous.estimateUs(),
                    mutation == 0 ? previous.lastMeasurementUs() - 1000 : previous.lastMeasurementUs(), previous.confidence(), previous.uncertainty(),
                    previous.lifecycle(), previous.kind(), List.of(regressedStamp));
            var live = new World.WorldSnapshot(2, 4, 8, FIELD, world.ego(), List.of(track));
            try (var coordinator = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
                coordinator.submit(original);
                check(await(coordinator, new Admission(live, facts(live, EMPTY, NOW), EMPTY, 1, 1, 1, null, true)).status() == Status.STALE,
                        "fresh target evidence cannot regress under unchanged epoch/map/history: " + mutation);
            }
        }
        for (int mutation = 0; mutation < 2; mutation++) {
            var live = world(2, 4, 8, NOW, 1, 0);
            var sensing = new Sensing(Possession.EMPTY, Readiness.READY, mutation == 0 ? NOW - 1000 : NOW, "test-sensors");
            try (var coordinator = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
                coordinator.submit(original);
                check(await(coordinator, new Admission(live, facts(live, sensing, mutation == 1 ? NOW - 1000 : NOW), sensing, 1, 1, 1, null, true)).status() == Status.STALE,
                        "known sensor evidence cannot regress despite fresh wrappers: " + mutation);
            }
        }
        var older = new World.SourceStamp(stamp.sourceId(), stamp.bootId(), stamp.calibrationRevision(), stamp.mountRevision(), stamp.correlationGroup(),
                0, stamp.captureUs() - 1000, stamp.publicationUs() - 1000, stamp.targetHeightM());
        var retained = new World.ObjectTrack(previous.id(), previous.epoch(), previous.objectClass(), previous.positionM(), previous.velocityMps(),
                previous.estimateUs(), previous.lastMeasurementUs(), previous.confidence(), previous.uncertainty(), previous.lifecycle(), previous.kind(), List.of(older, stamp));
        var old = new World.WorldSnapshot(1, 4, 8, FIELD, world.ego(), List.of(retained));
        var tail = request("tail-eviction", old, EMPTY, original.tasks(), NOW);
        try (var coordinator = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            coordinator.submit(tail);
            check(await(coordinator, new Admission(world(2, 4, 8, NOW, 1, 0), facts(world, EMPTY, NOW), EMPTY, 1, 1, 1, null, true)).status() == Status.COMPLETE,
                    "bounded provenance-tail eviction preserves latest source high-water evidence");
        }
        var future = new World.ObjectTrack(previous.id(), previous.epoch(), previous.objectClass(), previous.positionM(), previous.velocityMps(),
                NOW + 1000, previous.lastMeasurementUs(), previous.confidence(), previous.uncertainty(), previous.lifecycle(), previous.kind(), previous.provenance());
        var futureWorld = new World.WorldSnapshot(1, 4, 8, FIELD, world.ego(), List.of(future));
        var futureRequest = request("future-at-issuance", futureWorld, EMPTY, original.tasks(), NOW);
        now.set(NOW + 2000);
        var changed = new World.WorldSnapshot(2, 4, 8, FIELD, ego(now.get(), 1, 0), List.of(target(4, "camera", "changed-boot", 3)));
        try (var coordinator = new ShadowDecisionCoordinator(config(2_000_000_000L, 500_000), ShadowDecisionCoordinatorTest::straight, now::get)) {
            coordinator.submit(futureRequest); idle(coordinator);
            check(await(coordinator, new Admission(changed, facts(changed, EMPTY, NOW), EMPTY, 1, 1, 1, null, true)).status() == Status.STALE,
                    "queue delay cannot make future-at-issuance evidence bypass source/target admission");
        }
    }
}
