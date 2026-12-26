package org.frcworldstate.core;

import java.util.List;
import java.util.Set;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.V2Fixtures.*;

/** Drives a version 2 plan through the unchanged pickup controller, from request to arrival. */
public final class TrajectoryIntentTest {
    private TrajectoryIntentTest() {}
    private static final PlannerBackend.Footprint SIZE = new PlannerBackend.Footprint(.9, .9);
    private static final Uncertainty SURE = new Uncertainty(1e-6, 0, 1e-6);
    private static long snapshots;

    public static void run() {
        int before = checks;
        var supervisor = new SafetySupervisor(new SafetySupervisor.Config(100_000, 100_000, 25_000, 7, .04, .02, 5, SIZE, true, SafetySupervisor.Action.STOP, Set.of("AUTO")));
        var motion = new PickupController.Motion(v(.6, 0), .03, .1, .1, .1, 20_000, 30_000, .05, .1, .01);
        var planning = new PickupController.Planning(SIZE, new PlannerBackend.Constraints(4.5, 7, 10), WALLS, 200_000_000, .15, .1);
        var controller = new PickupController(new PickupController.Config("piece", .7, 500_000, 100_000, 3_000_000, 50_000, .2, 5_000_000, 200_000, 150_000, 150_000, 20_000, 2, 1, .3, motion, planning),
                supervisor, PickupController.distanceScorer((t, s) -> true));
        long now = T0;
        controller.start("pickup", 1, now);
        Pose2 start = pose(3, 4, 0);
        PickupController.Decision d = step(controller, now, start, Velocity2.zero(), null, true);
        PlannerBackend.Request old = d.plannerRequest();
        ok(d.intent() == PickupController.Intent.REQUEST_PLAN && old != null, "the version 1 controller asks for a plan");

        // Same question in version 2 form. The planner here just drives straight to it.
        Scene s = new Scene(old.epoch(), old.snapshotId(), old.obstacleMapVersion(), FIELD, WALLS, List.of(), List.of(), List.of(), now);
        PlanRequest q = new PlanRequest(new Ids(old.requestId(), old.taskId(), old.epoch(), old.snapshotId(), old.obstacleMapVersion()), ROBOT, StartState.atRest(old.startPose(), now),
                List.of(Goal.stopAt(old.goal().pose()).withTolerance(old.goal().positionToleranceM(), old.goal().headingToleranceRad(), old.goal().velocityToleranceMps(), .1)), s, null, now, now + 1_000_000, old.budget(), old.cancellation());
        double far = old.goal().pose().position().x() - 3, unit = line(0, 0, 0, 0, 1, .5, 0).last().x();
        MotionPlan plan = line(3, 4, 0, 0, far / unit, .5, 0).plan("plan-1", now);
        PlanValidationV2.Verdict v = PlanValidationV2.validate(q, solved(q, plan), s, 1, LIMITS, TOL, now + 10_000);
        ok(v.accepted(), "a timed plan to its goal passes the version 2 checks (" + v.check() + ")");

        TrajectoryIntent go = TrajectoryIntent.of(v);
        ok(go.kind() == TrajectoryIntent.Kind.FOLLOW_TRAJECTORY && go.plan() == plan && go.zeroUs() == plan.startUs(), "the intent carries the timed plan");
        d = step(controller, now + 20_000, start, Velocity2.zero(), TrajectoryIntent.asV1(old, v), true);
        ok(d.state() == PickupController.State.TRANSIT && d.intent() == PickupController.Intent.FOLLOW_GEOMETRIC_PATH, "the unchanged controller accepts it and moves on to TRANSIT");
        ok(go.mayDrive(d, MotionSafety.Action.CONTINUE, now + 20_000) && go.mayDrive(d, MotionSafety.Action.SLOW, now + 20_000), "the plan may be driven");
        ok(!go.mayDrive(d, MotionSafety.Action.CONTINUE, go.zeroUs() - 1), "not before it starts");
        ok(!go.mayDrive(d, MotionSafety.Action.STOP, now + 20_000), "not when the motion check says STOP");
        ok(!go.mayDrive(d, MotionSafety.Action.CONTINUE, go.validatedUntilUs() + 1), "not after its last check ran out");
        ok(!TrajectoryIntent.hold(q.ids(), "waiting").mayDrive(d, MotionSafety.Action.CONTINUE, now), "a HOLD never drives");

        PlanValidationV2.Verdict no = PlanValidationV2.validate(q.within(budget(100), () -> false), PlanResult.failed(q.ids(), Status.NO_PATH, "blocked", 1), s, 1, LIMITS, TOL, now);
        TrajectoryIntent hold = TrajectoryIntent.of(no);
        ok(hold.kind() == TrajectoryIntent.Kind.HOLD && hold.plan() == null && hold.reason().contains("blocked") && TrajectoryIntent.asV1(old, no).status() == PlannerBackend.Status.NO_PATH, "a refused plan becomes HOLD with its reason, and NO_PATH in version 1");
        refuses("FOLLOW_TRAJECTORY without a plan", () -> new TrajectoryIntent(TrajectoryIntent.Kind.FOLLOW_TRAJECTORY, "t", 1, 1, 0, null, 5, ""));
        refuses("a plan nobody checked", () -> new TrajectoryIntent(TrajectoryIntent.Kind.FOLLOW_TRAJECTORY, "t", 1, 1, 0, plan, 0, ""));

        // Renewal: 300 ms in, a newer scene.
        var at = plan.sample(.3, new MotionPlan.Sample());
        long later = now + 300_000;
        StartState here = StartState.moving(pose(at.x, at.y, at.heading), new Velocity2(v(at.vx, at.vy), at.omega), later);
        Scene clear = new Scene(1, 50, 2, FIELD, WALLS, List.of(), List.of(), List.of(), later);
        PlanRenewal r = PlanRenewal.check(q, plan, here, .3, clear, 1, LIMITS, TOL, .1, later, budget(100), () -> false);
        TrajectoryIntent more = go.renewed(r);
        ok(r.stillSafe() && more.plan() == plan && more.validatedUntilUs() > go.validatedUntilUs() && more.snapshotId() == 50, "a renewal extends the same plan without solving again");
        Scene earlier = new Scene(1, 49, 2, FIELD, WALLS, List.of(), List.of(), List.of(), later);
        PlanRenewal late = PlanRenewal.check(q, plan, here, .3, earlier, 1, LIMITS, TOL, .1, later, budget(100), () -> false);
        ok(late.stillSafe() && more.renewed(late) == more, "an answer about an older scene that comes late changes nothing");
        Scene blocked = new Scene(1, 51, 3, FIELD, WALLS, List.of(), List.of(ObstacleForecast.moving("robot-9", Outline.circle(.6), old.goal().pose().position(), v(0, 0), 0, 0, later, later + 2_000_000)), List.of(), later);
        PlanRenewal bad = PlanRenewal.check(q, plan, here, .3, blocked, 1, LIMITS, TOL, .1, later, budget(100), () -> false);
        ok(!bad.stillSafe() && more.renewed(bad) == more, "a refused renewal gives no more time (" + bad.reason() + ")");

        // Drive it to the end with every check in the loop.
        var safety = new MotionSafety(new MotionSafety.Config(LIMITS, .04, .02, 0, .02, 60_000, 150_000, 400_000, 1_500_000, 4.5, .25, .3, 100_000, .15, .2, .8, .15, .1, 1, 20_000));
        var in = new MotionSafety.Input();
        in.field = FIELD; in.epoch = in.planEpoch = 1; in.localizationValid = in.sensorsConnected = true; in.plan = plan;
        int loops = 0;
        TrajectoryIntent follow = go;
        for (long t = now + 40_000; t <= plan.endUs() + 100_000; t += 20_000) {
            plan.sampleAt(t, at);
            Pose2 pose = pose(at.x, at.y, at.heading);
            Velocity2 speed = new Velocity2(v(at.vx, at.vy), at.omega);
            d = step(controller, t, pose, speed, null, true);
            Scene seen = new Scene(1, snapshots, 1, FIELD, WALLS, List.of(), List.of(), List.of(), t);
            double done = (t - now) * 1e-6;
            follow = follow.renewed(PlanRenewal.check(q, plan, StartState.moving(pose, speed, t), done, seen, 1, LIMITS, TOL, .1, t, budget(100), () -> false));
            in.nowUs = in.poseUs = t; in.x = at.x; in.y = at.y; in.heading = at.heading; in.vx = at.vx; in.vy = at.vy; in.omega = at.omega;
            in.scene = seen; in.planValidUntilUs = follow.validatedUntilUs(); in.progressSec = done;
            MotionSafety.Action a = safety.check(in);
            if (d.state() != PickupController.State.TRANSIT) break;
            if (!follow.mayDrive(d, a, t)) throw new AssertionError("held at " + done + " s: " + d.intent() + " " + a + " " + safety.reason());
            loops++;
        }
        ok(d.state() == PickupController.State.APPROACH && loops > 20, "drives " + loops + " loops, then measured arrival starts APPROACH");
        ok(!follow.mayDrive(d, MotionSafety.Action.CONTINUE, plan.endUs()), "and the plan is no longer driven");

        // The supervisor outranks everything.
        d = step(controller, plan.endUs() + 200_000, pose(at.x, at.y, 0), Velocity2.zero(), null, false);
        ok(d.safety().action() == SafetySupervisor.Action.STOP && !follow.mayDrive(d, MotionSafety.Action.CONTINUE, now), "a disabled robot holds whatever the plan says");
        System.out.println("TrajectoryIntentTest: " + (checks - before) + " checks passed");
    }

    private static PickupController.Decision step(PickupController c, long now, Pose2 pose, Velocity2 speed, PlannerBackend.Result reply, boolean enabled) {
        var ego = new World.EgoState(now, pose, speed, SURE, true);
        var piece = new World.ObjectTrack(1, 1, "piece", v(6, 4), v(0, 0), now, now, .95, SURE, World.TrackLifecycle.CONFIRMED, World.EstimateKind.MEASURED, List.of());
        var snapshot = new World.WorldSnapshot(++snapshots, 1, 1, FIELD_ID, ego, List.of(piece));
        return c.update(snapshot, new World.RobotFacts(ego, enabled, true, "AUTO", false, true, true, false, true, now), new PickupController.Update(now, System.nanoTime(), 1000, List.of(), true, null, reply));
    }
}
