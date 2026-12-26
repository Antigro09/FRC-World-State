package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Random;
import java.util.Set;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.PlanValidationV2.*;
import static org.frcworldstate.core.V2Fixtures.*;

/** Every reason a plan can be refused, plus renewal of a plan being driven. */
public final class PlanValidationV2Test {
    private PlanValidationV2Test() {}
    private static final EnumSet<Check> seen = EnumSet.noneOf(Check.class);
    /** A 2.1 m drive along x at y = 4, from rest to rest in 1.3 s. */
    private static final MotionPlan PLAN = line(3, 4, 0, 0, 6, .5, .1).plan(T0);

    public static void run() {
        int before = checks;
        accepted();
        identity();
        startAndGoals();
        limits();
        collisions();
        stoppingAndContact();
        budgets();
        renewal();
        timing();
        ok(seen.equals(EnumSet.allOf(Check.class)), "every outcome in Check was produced by a test (" + seen.size() + ")");
        System.out.println("PlanValidationV2Test: " + (checks - before) + " checks passed");
    }

    private static Verdict check(MotionPlan p, Scene s) { return check(request(startOf(p), s, endOf(p)), p, s); }
    private static Verdict check(PlanRequest q, MotionPlan p, Scene now) { return validate(q, solved(q, p), now, 1, LIMITS, TOL, T0 + 5000); }
    private static void expect(Check want, Verdict got, String what) {
        seen.add(got.check());
        ok(got.check() == want && (want == Check.OK) == got.accepted(), want + ": " + what + (got.detail().isEmpty() ? "" : " (" + got.detail() + ")"));
        if (want != Check.OK && want != Check.NOT_SOLVED && (got.result().plan() != null || got.result().reason().isBlank())) throw new AssertionError("a refusal leaked its plan");
    }
    private static List<MotionPoint> with(MotionPlan p, int k, java.util.function.UnaryOperator<MotionPoint> f) {
        List<MotionPoint> l = new ArrayList<>(p.points());
        l.set(k, f.apply(l.get(k)));
        return l;
    }
    private static MotionPlan plan(List<MotionPoint> points) { return new MotionPlan("p", ROBOT, FIELD, T0, points, List.of(points.size() - 1)); }

    private static void accepted() {
        Verdict v = check(PLAN, empty(T0));
        expect(Check.OK, v, "a clean straight drive");
        ok(Math.abs(v.result().minClearanceM() - 2.55) < .01, "the planner's claimed clearance of 99 m is replaced by the measured " + Math.round(v.result().minClearanceM() * 100) / 100.0 + " m");
        ok(v.result().validatedUntilUs() == T0 + 500_000, "an empty scene is trusted for half a second, not forever");
        var o = ObstacleForecast.moving("r1", Outline.circle(.6), v(4, 5.9), v(0, .5), .05, .3, T0 - 50_000, T0 + 350_000);
        v = check(PLAN, moving(T0, o));
        ok(v.accepted() && v.result().validatedUntilUs() == T0 + 350_000 && v.result().risk().closestTo().equals("r1") && !v.result().risk().learned(), "a forecast limits how long the check holds, and the closest pass is named");
        // The newest scene decides, even if it's newer than the request's.
        PlanRequest q = request(startOf(PLAN), empty(T0), endOf(PLAN));
        Scene newer = new Scene(1, 2, 9, FIELD, WALLS, List.of(), List.of(), List.of(), T0 + 4000);
        expect(Check.OK, check(q, PLAN, newer), "the map changed during planning but the plan is still clear");
        Scene blocked = new Scene(1, 2, 9, FIELD, WALLS, List.of(), List.of(ObstacleForecast.moving("new", Outline.circle(.6), v(4.4, 4), v(0, 0), 0, .1, T0 + 4000, T0 + 900_000)), List.of(), T0 + 4000);
        expect(Check.HITS_OBSTACLE, check(q, PLAN, blocked), "an opponent that appeared during planning");
    }

    private static void identity() {
        PlanRequest q = request(startOf(PLAN), empty(T0), endOf(PLAN));
        PlanResult good = solved(q, PLAN);
        Scene s = empty(T0);
        expect(Check.NO_RESULT, validate(q, null, s, 1, LIMITS, TOL, T0), "planner returned null");
        expect(Check.NOT_SOLVED, validate(q, PlanResult.failed(q.ids(), Status.NO_PATH, "blocked", 1), s, 1, LIMITS, TOL, T0), "a planner's own failure passes through");
        for (Ids i : List.of(new Ids("other", "task", 1, 1, 1), new Ids("r1", "other", 1, 1, 1), new Ids("r1", "task", 2, 1, 1), new Ids("r1", "task", 1, 2, 1), new Ids("r1", "task", 1, 1, 2)))
            expect(Check.WRONG_IDS, validate(q, PlanResult.solved(i, PLAN, Quality.BACKUP, 1, "", 1), s, 1, LIMITS, TOL, T0), "answer for " + i);
        expect(Check.WRONG_EPOCH, validate(q, good, s, 2, LIMITS, TOL, T0), "the world was reset");
        PlanRequest later = new PlanRequest(new Ids("r1", "task", 1, 5, 3), ROBOT, startOf(PLAN), List.of(endOf(PLAN)), new Scene(1, 5, 3, FIELD, WALLS, List.of(), List.of(), List.of(), T0), null, T0, T0 + 9, budget(100), () -> false);
        expect(Check.OLD_SNAPSHOT, validate(later, solved(later, PLAN), new Scene(1, 4, 3, FIELD, WALLS, List.of(), List.of(), List.of(), T0), 1, LIMITS, TOL, T0), "an older snapshot");
        expect(Check.OLD_SNAPSHOT, validate(later, solved(later, PLAN), new Scene(1, 6, 2, FIELD, WALLS, List.of(), List.of(), List.of(), T0), 1, LIMITS, TOL, T0), "an older obstacle map");
        FieldRef centered = new FieldRef(FIELD_ID, new Frame("field-center-2027"), "field-a"), edited = new FieldRef(FIELD_ID, Frame.BLUE_CORNER_2026, "field-b");
        for (FieldRef f : List.of(centered, edited))
            expect(Check.WRONG_FIELD, validate(q, solved(q, new MotionPlan("p", ROBOT, f, T0, PLAN.points(), PLAN.goalPoints())), s, 1, LIMITS, TOL, T0), f == centered ? "a plan with the 2027 origin" : "a plan from an edited field file");
        expect(Check.WRONG_FIELD, validate(q, good, new Scene(1, 2, 2, edited, WALLS, List.of(), List.of(), List.of(), T0), 1, LIMITS, TOL, T0), "the field changed since the request");
        RobotModelRef other = new RobotModelRef("practice", "robot-b");
        expect(Check.WRONG_ROBOT, validate(q, solved(q, new MotionPlan("p", other, FIELD, T0, PLAN.points(), PLAN.goalPoints())), s, 1, LIMITS, TOL, T0), "same robot name, other fingerprint");
        expect(Check.CLOCK_BACKWARDS, validate(q, good, s, 1, LIMITS, TOL, T0 - 1), "the clock is behind the request");
        expect(Check.EXPIRED, validate(q, good, s, 1, LIMITS, TOL, T0 + 1_000_001), "the request expired");
        PlanRequest slow = new PlanRequest(q.ids(), ROBOT, q.start(), q.goals(), q.scene(), null, T0, T0 + 5_000_000, budget(100), () -> false);
        expect(Check.EXPIRED, validate(slow, good, empty(T0 + 1_400_000), 1, LIMITS, TOL, T0 + 1_400_000), "the plan ended before it was checked");
        expect(Check.STALE_SCENE, validate(q, good, s, 1, LIMITS, TOL, T0 + 500_000), "nobody looked for half a second");
        expect(Check.STALE_SCENE, validate(q, good, moving(T0, ObstacleForecast.moving("a", Outline.circle(.6), v(9, 6), v(0, 0), 0, 0, T0 - 9000, T0 + 100)), 1, LIMITS, TOL, T0 + 200), "a forecast ran out");
    }

    private static void startAndGoals() {
        StartState s = startOf(PLAN);
        Goal g = endOf(PLAN);
        expect(Check.START_TIME, check(request(StartState.atRest(s.pose(), T0 + 1), empty(T0), g), PLAN, empty(T0)), "a plan for another start time");
        expect(Check.START_POSE, check(request(StartState.atRest(pose(3.02, 4, 0), T0), empty(T0), g), PLAN, empty(T0)), "2 cm away");
        expect(Check.START_POSE, check(request(StartState.atRest(pose(3, 4, .05), T0), empty(T0), g), PLAN, empty(T0)), "3 degrees off");
        MotionPlan moving = new Path(3, 4, 0, 2, 0, 1).accelerating(1, 0, 2).to(.3, 0, 0, 0).to(.2, -2, 0, -2).plan(T0);
        PlanRequest q = request(startOf(moving), empty(T0), endOf(moving));
        expect(Check.OK, check(q, moving, empty(T0)), "a moving, turning, accelerating start");
        expect(Check.START_VELOCITY, check(request(new StartState(pose(3, 4, 0), new Velocity2(v(0, 2), 1), v(1, 0), 2, true, T0), empty(T0), endOf(moving)), moving, empty(T0)), "the same speed in another direction");
        expect(Check.START_VELOCITY, check(request(new StartState(pose(3, 4, 0), new Velocity2(v(2, 0), -1), v(1, 0), 2, true, T0), empty(T0), endOf(moving)), moving, empty(T0)), "turning the other way");
        expect(Check.START_ACCELERATION, check(request(new StartState(pose(3, 4, 0), new Velocity2(v(2, 0), 1), v(-1, 0), 2, true, T0), empty(T0), endOf(moving)), moving, empty(T0)), "braking, but the plan speeds up");
        expect(Check.OK, check(request(new StartState(pose(3, 4, 0), new Velocity2(v(2, 0), 1), v(-1, 0), 2, false, T0), empty(T0), endOf(moving)), moving, empty(T0)), "an unknown acceleration isn't compared");
        double x = PLAN.points().get(PLAN.points().size() - 1).x();
        expect(Check.GOAL_MISSED, check(request(s, empty(T0), Goal.stopAt(pose(x + .05, 4, 0))), PLAN, empty(T0)), "5 cm short");
        expect(Check.GOAL_MISSED, check(request(s, empty(T0), Goal.stopAt(pose(x, 4, 1))), PLAN, empty(T0)), "facing the wrong way");
        expect(Check.GOAL_MISSED, check(request(s, empty(T0), g, g), PLAN, empty(T0)), "one goal of two");
        expect(Check.GOAL_MISSED, check(request(startOf(moving), empty(T0), Goal.stopAt(moving.points().get(2).pose())), moving, empty(T0)), "still moving at a stop");
        expect(Check.GOAL_MISSED, check(request(startOf(moving), empty(T0), Goal.stopAt(moving.points().get(2).pose()).with(EndSpeed.atMost(1))), moving, empty(T0)), "faster than the end speed allows");
        expect(Check.OK, check(request(startOf(moving), empty(T0), Goal.stopAt(moving.points().get(2).pose()).with(EndSpeed.atMost(3))), moving, empty(T0)), "under the end speed limit");
        expect(Check.OK, check(request(startOf(moving), empty(T0), Goal.inside(v(4, 4), .5)), moving, empty(T0)), "anywhere in a region at any speed");
        expect(Check.OK, check(request(s, empty(T0), Goal.facing(v(x, 4), .1, v(12, 4))), PLAN, empty(T0)), "facing a point");
        expect(Check.GOAL_MISSED, check(request(s, empty(T0), Goal.facing(v(x, 4), .1, v(x, 7))), PLAN, empty(T0)), "not facing the point");
        expect(Check.UNKNOWN_STANCE, check(request(s, empty(T0), g.inStance("climb")), PLAN, empty(T0)), "a stance the robot doesn't have");
    }

    private static void limits() {
        expect(Check.BROKEN_MOTION, check(plan(with(PLAN, 3, p -> new MotionPoint(p.t(), p.x() + .01, p.y(), 0, p.vx(), p.vy(), 0, p.ax(), p.ay(), 0, null))), empty(T0)), "a 1 cm jump at one point");
        expect(Check.BROKEN_MOTION, check(plan(with(PLAN, 3, p -> new MotionPoint(p.t(), p.x(), p.y(), 2 * Math.PI, p.vx(), p.vy(), 0, p.ax(), p.ay(), 0, null))), empty(T0)), "a heading that wraps by a full turn");
        expect(Check.BROKEN_MOTION, check(plan(with(PLAN, 3, p -> new MotionPoint(p.t(), p.x(), p.y(), 0, p.vx(), .02, 0, p.ax(), p.ay(), 0, null))), empty(T0)), "a velocity that doesn't fit the acceleration");
        // 900 points that each jump by a little less than allowed: 9.8 m/s^2 with none declared.
        List<MotionPoint> creep = new ArrayList<>();
        double x = 3, speed = 0;
        for (int k = 0; k < 900; k++) { creep.add(new MotionPoint(k * 5e-4, x, 4, 0, speed, 0, 0, 0, 0, 0, null)); x += speed * 5e-4; speed += .0049; }
        expect(Check.BROKEN_MOTION, check(plan(creep), empty(T0)), "acceleration hidden in many small jumps");
        List<MotionPoint> rounded = new ArrayList<>();
        MotionPlan fine = line(3, 4, .3, .4, 6, .5, .5).plan(T0);
        for (int k = 0; k <= 150; k++) {
            var q = fine.sample(fine.durationSec() * k / 150, new MotionPlan.Sample());
            rounded.add(new MotionPoint(q.t, r4(q.x), r4(q.y), r4(q.heading), r4(q.vx), r4(q.vy), 0, r4(q.ax), r4(q.ay), 0, null));
        }
        expect(Check.OK, check(plan(rounded), empty(T0)), "an honest plan resampled every 10 ms and rounded to four digits");
        expect(Check.TOO_FAST, check(line(1, 4, 0, 0, 7.5, .7, 0).plan(T0), empty(T0)), "5.6 m/s with a 4.5 m/s robot");
        // Under the limit at every point and over it in between.
        MotionPlan hump = new Path(3, 4, 0, 4.3, 0, 0).accelerating(6, 0, 0).to(.2, -6, 0, 0).to(.8, -5, 0, 0).to(.02, 0, 0, 0).plan(T0);
        expect(Check.TOO_FAST, check(hump, empty(T0)), "over the limit only between two points");
        MotionPlan nearly = new Path(3, 4, 0, 4.4, 0, 0).accelerating(.5, 0, 0).to(.2, -.5, 0, 0).to(.8, -5, 0, 0).to(.02, 0, 0, 0).plan(T0);
        expect(Check.OK, check(nearly, empty(T0)), "just under the limit between two points");
        expect(Check.TOO_MUCH_ACCELERATION, check(line(3, 4, 0, 0, 9, .3, 0).plan(T0), empty(T0)), "9 m/s^2 with 8 available");
        expect(Check.TOO_MUCH_TURN_ACCELERATION, check(new Path(3, 4, 0, 0, 0, 0).to(.1, 0, 0, 45).to(.1, 0, 0, -45).to(.1, 0, 0, 0).plan(T0), empty(T0)), "45 rad/s^2 with 40 available");
        expect(Check.TURNS_TOO_FAST, check(new Path(3, 4, 0, 0, 0, 9).accelerating(0, 0, 30).to(.2, 0, 0, -30).plan(T0), empty(T0)), "too fast a turn between two points");
        // 60 kg robot pushing 6 m/s^2 along x needs 90 N per wheel.
        var push = new MotionPoint.Forces(90, 0, 90, 0, 90, 0, 90, 0);
        MotionPlan steady = new MotionPlan("f", ROBOT, FIELD, T0, forces(new Path(3, 4, 0, 0, 0, 0).accelerating(6, 0, 0).to(.3, 6, 0, 0).points, push), List.of(1));
        expect(Check.OK, check(steady, empty(T0)), "wheel forces that give the planned acceleration");
        MotionPlan sideways = new MotionPlan("f", ROBOT, FIELD, T0, forces(new Path(3, 4, Math.PI / 2, 0, 0, 0).accelerating(6, 0, 0).to(.3, 6, 0, 0).points, push), List.of(1));
        expect(Check.FORCE_MISMATCH, check(sideways, empty(T0)), "field-frame forces sent as robot-frame ones");
        MotionPlan strong = new MotionPlan("f", ROBOT, FIELD, T0, forces(steady.points(), new MotionPoint.Forces(210, 0, 50, 0, 50, 0, 50, 0)), List.of(1));
        expect(Check.TOO_MUCH_FORCE, check(strong, empty(T0)), "210 N on a wheel that grips 200 N");
    }
    private static double r4(double d) { return Math.rint(d * 1e4) / 1e4; }
    private static List<MotionPoint> forces(List<MotionPoint> l, MotionPoint.Forces f) {
        return l.stream().map(p -> new MotionPoint(p.t(), p.x(), p.y(), p.heading(), p.vx(), p.vy(), p.omega(), p.ax(), p.ay(), p.alpha(), f)).toList();
    }

    private static void collisions() {
        expect(Check.HITS_WALL, check(line(3, .5, 0, -.1, 6, .5, .1).plan(T0), empty(T0)), "a bumper through the wall");
        expect(Check.OK, check(line(3, .46, 0, 0, 6, .5, .1).plan(T0), empty(T0)), "square bumper 1 cm from the wall, which a circle around the robot would refuse");
        expect(Check.HITS_WALL, check(new Path(3, .46, 0, 0, 0, 0).to(.1, 0, 0, 20).to(.1, 0, 0, -20).to(.1, 0, 0, 0).plan(T0), empty(T0)), "turning there puts a corner in the wall");
        // Pose error can put the start a little inside a wall. Half a robot can't be.
        expect(Check.OK, check(line(3, .42, 0, 0, 6, .5, .1).plan(T0), empty(T0)), "starting 3 cm inside a wall by pose error");
        expect(Check.HITS_WALL, check(line(3, .1, 0, 0, 6, .5, .1).plan(T0), empty(T0)), "driving along with 35 cm of robot in the wall");
        Scene hub = scene(1, List.of(new StaticShape("hub", Outline.polygon(2, 3.4, 8, 3.4, 8, 6, 2, 6))), List.of(), List.of(), T0);
        expect(Check.HITS_SHAPE, check(line(3, 3.6, 0, 0, 6, .5, .1).plan(T0), hub), "driving through a field shape from inside it");
        // Nothing close: the reported gap must still be the real one and name the right thing.
        Scene roomy = scene(1, List.of(new StaticShape("post", Outline.circle(v(4, 1.6), .1))), List.of(), List.of(), T0);
        Verdict w = check(PLAN, roomy);
        ok(w.accepted() && Math.abs(w.result().minClearanceM() - 1.85) < 1e-6 && w.result().risk().closestTo().equals("post"), "a gap of 1.85 m is reported as 1.85 m");
        Scene post = scene(1, List.of(new StaticShape("post", Outline.circle(v(4, 4.5), .1))), List.of(), List.of(), T0);
        expect(Check.HITS_SHAPE, check(PLAN, post), "a post beside the path");
        Scene tri = scene(1, List.of(new StaticShape("ramp", Outline.polygon(4, 4.46, 5, 4.46, 4.5, 6))), List.of(), List.of(), T0);
        expect(Check.OK, check(PLAN, tri), "a triangle 1 cm away");
        // Crossing traffic: the same lane is free or not depending on when.
        MotionPlan p = PLAN;
        var ahead = crossing("cross", 4.05, 6.4, -3.2);
        expect(Check.HITS_OBSTACLE, check(p, moving(T0, ahead)), "an opponent crossing at the wrong moment");
        // Passes behind one that has already gone through the lane.
        expect(Check.OK, check(p, moving(T0, crossing("gone", 5.05, 3.6, -3.2))), "driving behind an opponent that has crossed the path");
        // Same opponent, but the message is 300 ms old. It has come 60 cm closer.
        var fresh = ObstacleForecast.moving("late", Outline.circle(.6), v(3.6, 6.95), v(0, -2), 0, 0, T0, T0 + 1_400_000);
        var delayed = ObstacleForecast.moving("late", Outline.circle(.6), v(3.6, 6.95), v(0, -2), 0, 0, T0 - 300_000, T0 + 1_400_000);
        boolean freshClear = check(p, moving(T0, fresh)).accepted();
        Verdict late = check(p, moving(T0, delayed));
        ok(freshClear && late.check() == Check.HITS_OBSTACLE, "the age of a measurement counts: clear when fresh, a hit when 300 ms old");
        var guess = ObstacleForecast.moving("later", Outline.circle(.6), v(5, 6.4), v(0, -1.6), 0, 0, T0, T0 + 300_000);
        Verdict v = check(p, moving(T0, guess));
        ok(v.accepted() && v.result().risk().laterConflict().equals("later") && v.result().risk().laterConflictSec() > .3, "a conflict after the forecast ends is reported as a risk, not a refusal");
        Goal wide = endOf(PLAN).inStance("intake");
        Scene nose = scene(1, List.of(new StaticShape("nose", Outline.circle(v(PLAN.points().get(PLAN.points().size() - 1).x() + .65, 4), .05))), List.of(), List.of(), T0);
        expect(Check.OK, check(request(startOf(PLAN), nose, endOf(PLAN)), PLAN, nose), "stopping short of a post");
        expect(Check.HITS_SHAPE, check(request(startOf(PLAN), nose, wide), PLAN, nose), "the same stop with the intake out");
    }
    private static ObstacleForecast crossing(String id, double x, double y, double vy) {
        return ObstacleForecast.moving(id, Outline.circle(.6), v(x, y), v(0, vy), .03, .1, T0, T0 + 1_400_000);
    }

    private static void stoppingAndContact() {
        MotionPlan fast = new Path(11, 4, 0, 4, 0, 0).to(.8, 0, 0, 0).plan(T0);
        expect(Check.OK, check(fast, empty(T0)), "ends at 4 m/s with 1.35 m to the wall, needs 1.14 m");
        MotionPlan closer = new Path(11.3, 4, 0, 4, 0, 0).to(.8, 0, 0, 0).plan(T0);
        expect(Check.CANNOT_STOP, check(closer, empty(T0)), "30 cm closer it can't stop");
        MotionPlan last = new Path(5, 4, 0, 4, 0, 0).to(.3, 0, 0, 0).plan(T0);
        expect(Check.CANNOT_STOP, check(last, moving(T0, ObstacleForecast.moving("wall-e", Outline.circle(.6), v(7.8, 4), v(0, 0), 0, 0, T0, T0 + 1_400_000))), "an opponent where it would roll out");

        MotionPlan touch = new Path(.45 + 1, 4, 0, -2, 0, 0).accelerating(2, 0, 0).to(1, 2, 0, 0).plan(T0);
        double gap = touch.points().get(1).x() - .45;
        ok(Math.abs(gap) < 1e-9, "intake drive ends touching the wall");
        expect(Check.HITS_WALL, check(touch, empty(T0)), "touching a wall without permission");
        expect(Check.OK, contact(touch, "walls", 0, T0 + 2_000_000), "touching it inside a contact region");
        expect(Check.HITS_WALL, contact(touch, "post", 0, T0 + 2_000_000), "a region that names something else");
        expect(Check.HITS_WALL, contact(touch, "walls", .004, T0 + 2_000_000), "closer than the region allows");
        expect(Check.HITS_WALL, contact(touch, "walls", 0, T0 + 900_000), "a region that expires before contact");
    }
    private static Verdict contact(MotionPlan p, String with, double gap, long until) {
        Scene s = scene(1, List.of(), List.of(), List.of(new ContactRegion("intake", Set.of(with), v(.45, 4), .3, .1, gap, until)), T0);
        return check(p, s);
    }

    private static void budgets() {
        PlanRequest q = request(startOf(PLAN), empty(T0), endOf(PLAN));
        expect(Check.CANCELLED, validate(q.within(budget(100), () -> true), solved(q, PLAN), empty(T0), 1, LIMITS, TOL, T0), "cancelled before checking");
        int[] calls = {0};
        expect(Check.CANCELLED, validate(q.within(budget(100), () -> ++calls[0] > 2), solved(q, PLAN), empty(T0), 1, LIMITS, TOL, T0), "cancelled during checking");
        expect(Check.OVER_BUDGET, validate(q.within(new PlannerBackend.SearchBudget(System.nanoTime() - 10_000_000, 5_000_000), () -> false), solved(q, PLAN), empty(T0), 1, LIMITS, TOL, T0), "the shared budget is used up");
        expect(Check.OVER_BUDGET, validate(q, PlanResult.solved(q.ids(), PLAN, Quality.BACKUP, 1, "", 501_000_000), empty(T0), 1, LIMITS, TOL, T0), "the planner took longer than it was given");
        ok(validate(q.within(budget(100), () -> true), solved(q, PLAN), empty(T0), 1, LIMITS, TOL, T0).result().status() == Status.CANCELLED, "refusals map to a contract status");
    }

    private static PlanRenewal renew(MotionPlan p, StartState measured, double progress, Scene s, long epoch, long now, PlannerBackend.Cancellation c) {
        PlanRenewal r = PlanRenewal.check(request(startOf(p), empty(T0), endOf(p)), p, measured, progress, s, epoch, LIMITS, TOL, .1, now, budget(100), c);
        seen.add(r.check());
        return r;
    }
    private static void renewal() {
        MotionPlan p = PLAN;
        var at = p.sample(.4, new MotionPlan.Sample());
        long now = T0 + 400_000;
        StartState here = StartState.moving(pose(at.x, at.y, 0), new Velocity2(v(at.vx, at.vy), 0), now);
        Scene next = scene(9, List.of(), List.of(), List.of(), now);
        PlanRenewal r = renew(p, here, .4, next, 1, now, () -> false);
        ok(r.stillSafe() && r.validatedUntilUs() == now + 500_000 && r.snapshotId() == 9, "a clear plan gets more time from the newer scene");
        // The same crossing opponent is missed on time and hit when running 0.35 s late.
        var cross = ObstacleForecast.moving("cross", Outline.circle(.45), v(4.1, 7.1), v(0, -3), 0, 0, now, now + 1_400_000);
        Scene traffic = scene(10, List.of(), List.of(cross), List.of(), now);
        ok(renew(p, here, .4, traffic, 1, now, () -> false).stillSafe(), "on time, the robot passes in front of an opponent");
        var behind = p.sample(.05, new MotionPlan.Sample());
        PlanRenewal late = renew(p, StartState.moving(pose(behind.x, behind.y, 0), new Velocity2(v(behind.vx, 0), 0), now), .05, traffic, 1, now, () -> false);
        ok(!late.stillSafe() && late.check() == Check.HITS_OBSTACLE && late.validatedUntilUs() == 0, "running late turns the same pass into a hit (" + late.reason() + ")");
        ok(renew(p, StartState.atRest(pose(at.x, at.y + .2, 0), now), .4, next, 1, now, () -> false).check() == Check.OFF_PLAN, "OFF_PLAN: pushed 20 cm off the plan");
        ok(renew(p, StartState.atRest(pose(at.x, at.y, Math.PI / 4), now), .4, next, 1, now, () -> false).check() == Check.OFF_PLAN, "OFF_PLAN: in place, but turned 45 degrees");
        ok(renew(p, StartState.atRest(pose(at.x, at.y, .1 - 2 * Math.PI), now), .4, next, 1, now, () -> false).stillSafe(), "a heading 6 degrees off, counted from another full turn, is fine");
        ok(renew(p, here, 1.4, next, 1, now, () -> false).check() == Check.PLAN_FINISHED, "PLAN_FINISHED: nothing left to renew");
        ok(renew(p, here, .4, next, 2, now, () -> false).check() == Check.WRONG_EPOCH, "WRONG_EPOCH: no renewal across a reset");
        ok(renew(p, here, .4, empty(T0), 1, T0 + 600_000, () -> false).check() == Check.STALE_SCENE, "STALE_SCENE: an old scene can't extend a plan");
        ok(renew(p, here, .4, new Scene(1, 0, 1, FIELD, WALLS, List.of(), List.of(), List.of(), now), 1, now, () -> false).check() == Check.OLD_SNAPSHOT, "OLD_SNAPSHOT: a scene from before the plan");
        ok(renew(p, here, .4, new Scene(1, 5, 1, new FieldRef(FIELD_ID, Frame.BLUE_CORNER_2026, "x"), WALLS, List.of(), List.of(), List.of(), now), 1, now, () -> false).check() == Check.WRONG_FIELD, "WRONG_FIELD: another field file");
        ok(renew(p, here, .4, next, 1, now - 1, () -> false).check() == Check.CLOCK_BACKWARDS, "CLOCK_BACKWARDS: a pose from the future");
        ok(renew(p, here, .4, scene(9, List.of(), List.of(), List.of(), now + 600_000), 1, now + 600_000, () -> false).check() == Check.EXPIRED, "EXPIRED: a pose from 0.6 s ago");
        ok(renew(p, here, .4, next, 1, now, () -> true).check() == Check.CANCELLED, "CANCELLED: a cancelled renewal extends nothing");
    }

    private static void timing() {
        Random r = new Random(7);
        List<ObstacleForecast> five = new ArrayList<>();
        for (int i = 0; i < 5; i++) five.add(ObstacleForecast.moving("r" + i, Outline.circle(.6), v(2 + 2.4 * i, i % 2 == 0 ? 6.6 : 1.4), v(r.nextGaussian(), r.nextGaussian()), .05, .5, T0, T0 + 500_000));
        List<StaticShape> shapes = new ArrayList<>();
        for (int i = 0; i < 20; i++) shapes.add(new StaticShape("s" + i, SweepTest.polygon(r, 1 + .7 * i, i % 2 == 0 ? 7.2 : .8)));
        Scene s = scene(1, shapes, five, List.of(), T0);
        MotionPlan p = line(2, 4, 0, 0, 6, .6, 1.5).plan(T0);
        long[] t = new long[3000];
        for (int i = 0; i < t.length; i++) {
            PlanRequest q = request(startOf(p), s, endOf(p));
            long a = System.nanoTime();
            Verdict v = check(q, p, s);
            t[i] = System.nanoTime() - a;
            if (!v.accepted()) throw new AssertionError(v.check() + " " + v.detail());
        }
        java.util.Arrays.sort(t, 1000, 3000);
        ok(t[2000] < 5_000_000, "checking a " + Math.round(p.durationSec() * 10) / 10.0 + " s plan against 5 opponents and 20 shapes: median " + t[2000] / 1000 + " us, 99% " + t[2980] / 1000 + " us on this computer");
    }
}
