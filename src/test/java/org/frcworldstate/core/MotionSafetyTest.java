package org.frcworldstate.core;

import java.lang.management.ManagementFactory;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.List;
import java.util.Random;
import java.util.Set;
import java.util.function.Consumer;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.MotionSafety.*;
import static org.frcworldstate.core.V2Fixtures.*;

/** The time-parameterized safety check: the cases version 1 gets wrong, bad data, and a closed loop. */
public final class MotionSafetyTest {
    private MotionSafetyTest() {}
    private static final EnumSet<Reason> seen = EnumSet.noneOf(Reason.class);
    private static final double REACTION = .04, CYCLE = .02;
    private static final MotionSafety.Config CONFIG = new MotionSafety.Config(LIMITS, REACTION, CYCLE, 0, .02, 60_000, 150_000, 400_000,
            1_500_000, 4.5, .25, .3, 100_000, .15, .2, .8, .15, .1, 1, 20_000);
    private static final long NOW = 10_000_000;

    public static void run() {
        int before = checks;
        behind();
        crossing();
        walls();
        curves();
        touching();
        badData();
        planProblems();
        closedLoop();
        speedingUp();
        offsets();
        lostPose();
        roughLoop();
        resources();
        ok(seen.equals(EnumSet.allOf(Reason.class)), "every reason was produced by a test (" + seen.size() + ")");
        System.out.println("MotionSafetyTest: " + (checks - before) + " checks passed");
    }

    private static Input at(double x, double y, double h, double vx, double vy, double w, Scene s) {
        Input in = new Input();
        in.nowUs = in.poseUs = NOW; in.epoch = 1; in.field = FIELD;
        in.x = x; in.y = y; in.heading = h; in.vx = vx; in.vy = vy; in.omega = w;
        in.localizationValid = in.sensorsConnected = true; in.scene = s;
        in.ax = in.ay = in.alpha = 0;
        return in;
    }
    private static void expect(Action a, Reason r, MotionSafety m, Input in, String what) {
        Action got = m.check(in);
        seen.add(m.reason());
        ok(got == a && m.reason() == r, a + " " + r + ": " + what + (got == a && m.reason() == r ? "" : " but got " + got + " " + m.reason() + " " + m.against()));
    }
    private static void expect(Action a, Reason r, Input in, String what) { expect(a, r, new MotionSafety(CONFIG), in, what); }
    private static ObstacleForecast robot(String id, double x, double y, double vx, double vy) {
        return ObstacleForecast.moving(id, Outline.circle(.6), v(x, y), v(vx, vy), .05, .5, NOW - 40_000, NOW + 460_000);
    }
    /** The version 1 supervisor on the same situation, with the circle version 1 builds for the opponent. */
    private static SafetySupervisor.Decision v1(Input in, ObstacleForecast... opponents) {
        var ego = new World.EgoState(NOW, pose(in.x, in.y, in.heading), new Velocity2(v(in.vx, in.vy), in.omega), new Uncertainty(1e-4, 0, 1e-4), true);
        List<World.ObjectTrack> tracks = new ArrayList<>();
        for (int i = 0; i < opponents.length; i++) {
            ObstacleForecast o = opponents[i];
            tracks.add(new World.ObjectTrack(i, 1, "robot", o.centerM(), o.velocityMps(), o.capturedUs(), o.capturedUs(), .9, new Uncertainty(6e-4, 0, 6e-4), World.TrackLifecycle.CONFIRMED, World.EstimateKind.MEASURED, List.of()));
        }
        var snapshot = new World.WorldSnapshot(1, 1, 1, FIELD_ID, ego, tracks);
        var builder = new ObstacleEnvelopeBuilder(new ObstacleEnvelopeBuilder.Config(java.util.Map.of("robot", new ObstacleEnvelopeBuilder.ClassGeometry(.6, 4.5, true)), 2, 500_000, 100_000, 1_000_000, 1000, 0));
        // Just long enough to cover its own stopping time, the kindest case for version 1.
        double stop = REACTION + CYCLE + Math.hypot(in.vx, in.vy) / LIMITS.brakingMps2();
        var circles = builder.build(snapshot, NOW, NOW + (long) (stop * 1e6) + 10, true);
        var facts = new World.RobotFacts(ego, true, true, "AUTO", false, true, true, false, true, NOW);
        var supervisor = new SafetySupervisor(new SafetySupervisor.Config(100_000, 100_000, 25_000, LIMITS.brakingMps2(), REACTION + CYCLE, 0, 2,
                new PlannerBackend.Footprint(.9, .9), true, SafetySupervisor.Action.STOP, Set.of("AUTO")));
        return supervisor.evaluate(new SafetySupervisor.Input(1, snapshot, facts, NOW, 1000, circles.obstacles(), true, WALLS));
    }

    private static void behind() {
        var away = robot("behind", 5.4, 4, -2, 0);
        Input in = at(8, 4, 0, 2, 0, 0, moving(NOW - 20_000, away));
        ok(!v1(in, away).permitsMotion(), "version 1 stops at 2 m/s for an opponent 2.6 m behind driving away");
        expect(Action.CONTINUE, Reason.CLEAR, in, "version 2 keeps going");
        var lost = ObstacleForecast.anywhere("behind", Outline.circle(.6), v(5.4, 4), .05, 4.5, NOW - 40_000, NOW + 460_000);
        expect(Action.SLOW, Reason.OBSTACLE, at(8, 4, 0, 2, 0, 0, moving(NOW - 20_000, lost)), "the same opponent with unknown velocity may be charging at us, and is not free space");
        var closer = ObstacleForecast.anywhere("behind", Outline.circle(.6), v(6, 4), .05, 4.5, NOW - 40_000, NOW + 460_000);
        expect(Action.STOP, Reason.OBSTACLE, at(8, 4, 0, 2, 0, 0, moving(NOW - 20_000, closer)), "2 m behind with unknown velocity it could reach us");
        expect(Action.STOP, Reason.OBSTACLE, at(8, 4, 0, 2, 0, 0, moving(NOW - 20_000, robot("ahead", 9.6, 4, 0, 0))), "a stopped opponent close in front");
        expect(Action.SLOW, Reason.OBSTACLE, at(8, 4, 0, 2, 0, 0, moving(NOW - 20_000, robot("ahead", 9.8, 4, 0, 0))), "20 cm more room: slow down first");
        expect(Action.CONTINUE, Reason.CLEAR, at(8, 4, 0, 2, 0, 0, moving(NOW - 20_000, robot("ahead", 9.6, 4, 2.5, 0))), "following one that drives ahead of us faster");
    }

    private static void crossing() {
        // Braking from 3 m/s takes 0.43 s and 0.64 m. The opponent isn't in the way yet, but will be.
        var cross = robot("cross", 9.2, 6.2, 0, -3);
        Input in = at(8, 4, 0, 3, 0, 0, moving(NOW - 20_000, cross));
        var m = new MotionSafety(CONFIG);
        expect(Action.STOP, Reason.OBSTACLE, m, in, "an opponent that crosses into the braking path");
        ok(m.against().equals("cross") && m.contactInSec() > .2 && m.contactInSec() < .6, "names it, with contact " + Math.round(m.contactInSec() * 100) / 100.0 + " s away");
        expect(Action.CONTINUE, Reason.CLEAR, at(8, 4, 0, 3, 0, 0, moving(NOW - 20_000, robot("left", 9.2, 6.2, 0, 3))), "the same place, driving away");
        expect(Action.CONTINUE, Reason.CLEAR, at(8, 4, 0, 3, 0, 0, moving(NOW - 20_000, robot("early", 9.6, 1.8, 0, -3))), "one that has already crossed");
        // A 0.48 s old message about the same opponent.
        var old = ObstacleForecast.moving("cross", Outline.circle(.6), v(9.2, 7.6), v(0, -3), .05, .5, NOW - 40_000, NOW + 960_000);
        var older = ObstacleForecast.moving("cross", Outline.circle(.6), v(9.2, 7.6), v(0, -3), .05, .5, NOW - 480_000, NOW + 960_000);
        ok(new MotionSafety(CONFIG).check(at(8, 4, 0, 3, 0, 0, moving(NOW - 20_000, old))) == Action.CONTINUE
                && new MotionSafety(CONFIG).check(at(8, 4, 0, 3, 0, 0, moving(NOW - 20_000, older))) == Action.STOP, "the age of the measurement decides between CONTINUE and STOP");
    }

    private static void walls() {
        Input along = at(5, .48, 0, 3, 0, 0, empty(NOW));
        ok(!v1(along).permitsMotion(), "version 1 stops a robot driving beside a wall 3 cm away");
        expect(Action.CONTINUE, Reason.CLEAR, along, "version 2 knows the bumper is square");
        expect(Action.STOP, Reason.WALL, at(5, .48, 0, 3, 0, 3, empty(NOW)), "turning there swings a corner into the wall");
        Input parked = at(.46, .46, 0, 0, 0, 0, empty(NOW));
        ok(!v1(parked).permitsMotion(), "version 1 stops a robot parked in a corner");
        expect(Action.CONTINUE, Reason.CLEAR, parked, "version 2 lets it leave");
        expect(Action.STOP, Reason.SHAPE, at(5, 4, 0, 4, 0, 0, scene(1, List.of(new StaticShape("hub", Outline.polygon(6.8, 3, 8, 3, 8, 5, 6.8, 5))), List.of(), List.of(), NOW)), "a field shape inside the braking distance");

        // Drive a real plan to 2 cm from the wall and brake at 6 of 7 m/s^2. Version 1 stops it on the way.
        double x = 16 - .45 - .02;
        Path back = line(0, 0, 0, 0, 6, .63, 0);
        MotionPlan p = line(x - back.last().x(), 4, 0, 0, 6, .63, 0).plan(NOW);
        var m = new MotionSafety(CONFIG);
        var q = new MotionPlan.Sample();
        int stops = 0, slows = 0, loops = 0;
        double first = -1;
        for (double t = 0; t < p.durationSec(); t += .02) {
            p.sample(t, q);
            Input in = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, null);
            in.nowUs = in.poseUs = NOW + Math.round(t * 1e6);
            in.scene = empty(in.nowUs - 10_000);
            follow(in, p, t);
            Action a = m.check(in);
            loops++;
            if (a == Action.STOP) stops++;
            if (a == Action.SLOW) slows++;
            Input same = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, null);
            if (first < 0 && !v1(same).permitsMotion()) first = x - q.x;
        }
        ok(stops == 0 && slows == 0, "a " + Math.round(p.sample(p.durationSec() / 2, q).vx * 10) / 10.0 + " m/s plan that stops 2 cm from a wall is never interrupted in " + loops + " loops");
        ok(first > .2, "version 1 stops the same drive " + Math.round(first * 100) / 100.0 + " m before the goal");
        // Nobody braking: the robot must still end up off the wall, square or turned.
        for (double h : new double[] {0, .3, Math.PI / 4}) {
            double gap = drive(new MotionSafety(CONFIG), 10, 4, h, 4.5, 0, List.of());
            ok(gap >= -.0011 && gap < .12, "full speed at a wall with heading " + Math.round(Math.toDegrees(h)) + ": stops " + Math.round(gap * 1000) + " mm short");
        }
    }
    private static void follow(Input in, MotionPlan p, double t) {
        in.plan = p; in.planEpoch = 1; in.planValidUntilUs = in.nowUs + 400_000; in.progressSec = t; in.progressRate = 1;
    }
    /** Constant velocity until STOP, then reaction time, then a real brake. Returns the smallest bumper gap to a wall. */
    private static double drive(MotionSafety m, double x, double y, double h, double vx, double vy, List<ObstacleForecast> o) {
        long now = NOW;
        double least = 9;
        while (true) {
            Input in = at(x, y, h, vx, vy, 0, moving(now, o.toArray(ObstacleForecast[]::new)));
            in.nowUs = in.poseUs = now;
            if (m.check(in) == Action.STOP) break;
            x += vx * CYCLE; y += vy * CYCLE; now += 20_000;
        }
        double speed = Math.hypot(vx, vy), roll = speed * REACTION + speed * speed / (2 * LIMITS.brakingMps2());
        x += vx / speed * roll; y += vy / speed * roll;
        return Math.min(least, SweepTest.gap(x, y, h, BUMPER, null, null, 0));
    }

    private static void curves() {
        // Quarter circle of 3 m at 4.2 m/s that comes within a few cm of the wall y = 0 while turning away from it.
        MotionPlan p = arc(6, 3.55, 3, 4.2, NOW);
        var q = p.sample(.3, new MotionPlan.Sample());
        Input in = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, empty(NOW));
        expect(Action.STOP, Reason.WALL, in, "a straight brake out of a curve would reach the wall");
        follow(in, p, .3);
        var m = new MotionSafety(CONFIG);
        expect(Action.CONTINUE, Reason.CLEAR, m, in, "with the plan, the robot can slow down along the curve instead");
        ok(m.stopMode() == StopMode.ALONG_PLAN, "and says that a stop must follow the plan");
        in.scene = null;
        in.nowUs += 20_000; in.poseUs += 20_000;
        in.progressSec += .02;
        q = p.sample(.32, q);
        in.x = q.x; in.y = q.y; in.vx = q.vx; in.vy = q.vy; in.heading = q.heading;
        expect(Action.STOP, Reason.NO_OBSERVATIONS, m, in, "losing the scene in the curve");
        ok(m.stopMode() == StopMode.ALONG_PLAN, "still stops along the curve it last found clear");
    }
    /** Enters at an angle, passes its lowest point and leaves again. */
    private static MotionPlan arc(double cx, double cy, double r, double speed, long start) {
        List<MotionPoint> l = new ArrayList<>();
        double a0 = -Math.PI / 2 - .85, w = speed / r, dt = .02;
        Path path = new Path(cx + r * Math.cos(a0), cy + r * Math.sin(a0), 0, -speed * Math.sin(a0), speed * Math.cos(a0), 0);
        path.accelerating(-speed * w * Math.cos(a0), -speed * w * Math.sin(a0), 0);
        for (int i = 1; i <= 60; i++) { double a = a0 + w * i * dt; path.to(dt, -speed * w * Math.cos(a), -speed * w * Math.sin(a), 0); }
        l.addAll(path.points);
        return new MotionPlan("arc", ROBOT, FIELD, start, l, List.of(l.size() - 1));
    }

    private static void touching() {
        var pinned = ObstacleForecast.moving("pin", Outline.circle(.6), v(9.02, 4), v(0, 0), .05, .5, NOW - 20_000, NOW + 480_000);
        expect(Action.SLOW, Reason.TOUCHING, at(8, 4, 0, -1, 0, 0, moving(NOW, pinned)), "backing away from an opponent that touches us");
        expect(Action.STOP, Reason.OBSTACLE, at(8, 4, 0, .5, 0, 0, moving(NOW, pinned)), "pushing into it");
        expect(Action.STOP, Reason.WALL, at(.44, 4, 0, -.5, 0, 0, empty(NOW)), "pressing harder into a wall");
        expect(Action.CONTINUE, Reason.CLEAR, at(.44, 4, 0, 2, 0, 0, empty(NOW)), "leaving a wall the pose says we're 1 cm inside of");
        // A contact region lets the robot come close to a named opponent, or not, by time.
        var near = ObstacleForecast.moving("ally", Outline.circle(.6), v(9.13, 4), v(0, 0), .01, .02, NOW - 20_000, NOW + 980_000);
        var keep = new MotionSafety.Config(LIMITS, REACTION, CYCLE, 0, .2, 60_000, 150_000, 400_000, 1_500_000, 4.5, .25, .3, 100_000, .15, .2, .8, .15, .1, 1, 20_000);
        for (long until : new long[] {NOW + 3_000_000, NOW - 1}) {
            Scene s = scene(1, List.of(), List.of(near), List.of(new ContactRegion("handoff", Set.of("ally"), v(8, 4), .5, .1, 0, until)), NOW);
            Input in = at(8, 4, 0, .01, 0, 0, s);
            if (until > NOW) expect(Action.CONTINUE, Reason.CLEAR, new MotionSafety(keep), in, "inside an active contact region");
            else ok(new MotionSafety(keep).check(in) != Action.CONTINUE, "the same region after it expired");
        }
    }

    private static void badData() {
        Consumer<Input> none = i -> { };
        expect(Action.CONTINUE, Reason.CLEAR, bad(none), "good data");
        expect(Action.STOP, Reason.NOT_FINITE, bad(i -> i.vx = Double.NaN), "NaN velocity");
        expect(Action.STOP, Reason.NOT_FINITE, bad(i -> i.heading = Double.POSITIVE_INFINITY), "infinite heading");
        expect(Action.STOP, Reason.NOT_FINITE, bad(i -> i.progressSec = Double.NaN), "NaN progress");
        expect(Action.STOP, Reason.BAD_OUTLINE, bad(i -> i.outline = Outline.circle(.5)), "a stance outline without corners");
        expect(Action.STOP, Reason.INVALID_POSE, bad(i -> i.localizationValid = false), "localization says it's lost");
        expect(Action.STOP, Reason.STALE_POSE, bad(i -> i.poseUs = NOW - 60_001), "a 60 ms old pose");
        expect(Action.STOP, Reason.FUTURE_DATA, bad(i -> i.poseUs = NOW + 1), "a pose from the future");
        expect(Action.STOP, Reason.FUTURE_DATA, bad(i -> i.scene = empty(NOW + 1)), "a scene from the future");
        expect(Action.STOP, Reason.FUTURE_DATA, bad(i -> i.scene = moving(NOW, ObstacleForecast.moving("f", Outline.circle(.6), v(2, 2), v(0, 0), 0, 0, NOW + 5, NOW + 10))), "a track from the future");
        expect(Action.STOP, Reason.NO_OBSERVATIONS, bad(i -> i.scene = null), "no scene at all isn't an empty field");
        expect(Action.SLOW, Reason.SENSORS_DISCONNECTED, bad(i -> i.sensorsConnected = false), "camera or network just dropped");
        expect(Action.SLOW, Reason.OBSERVATIONS_AGING, bad(i -> i.scene = empty(NOW - 200_000)), "nothing new for 0.2 s");
        expect(Action.STOP, Reason.OBSERVATIONS_TOO_OLD, bad(i -> i.scene = empty(NOW - 400_001)), "nothing new for 0.4 s");
        var gone = ObstacleForecast.anywhere("gone", Outline.circle(.6), v(1, 1), .05, .1, NOW - 1_500_001, NOW + 100_000);
        expect(Action.STOP, Reason.TRACK_TOO_OLD, bad(i -> i.scene = moving(NOW, gone)), "one opponent unseen for 1.5 s");
        expect(Action.STOP, Reason.EPOCH_CHANGED, bad(i -> i.epoch = 2), "the world was reset");
        expect(Action.STOP, Reason.FIELD_CHANGED, bad(i -> i.field = new FieldRef(FIELD_ID, new Frame("field-center-2027"), "field-a")), "another field origin");

        // Network interruption: the last scene stays, time passes, the circle grows until it matters.
        var m = new MotionSafety(CONFIG);
        var far = ObstacleForecast.moving("far", Outline.circle(.6), v(8, 6.8), v(0, 0), .05, .5, NOW, NOW + 300_000);
        Scene last = moving(NOW, far);
        String story = "";
        Action before = null;
        for (int k = 0; k <= 25; k++) {
            Input in = at(8, 3, 0, .4, 0, 0, last);
            in.nowUs = in.poseUs = NOW + k * 20_000L; in.x = 8 + .4 * k * .02; in.sensorsConnected = k < 3;
            Action a = m.check(in);
            if (a != before) story += (story.isEmpty() ? "" : ", ") + a + " " + m.reason() + " at " + k * 20 + " ms";
            before = a;
        }
        ok(story.startsWith("CONTINUE CLEAR at 0 ms, SLOW SENSORS_DISCONNECTED at 60 ms") && story.endsWith("STOP OBSERVATIONS_TOO_OLD at 420 ms"), "network interruption: " + story);
        var bound = ObstacleForecast.moving("o", Outline.circle(.6), v(10.7, 4), v(0, 0), .05, .1, NOW - 100_000, NOW + 100_000);
        ok(new MotionSafety(CONFIG).check(at(8, 4, 0, 1, 0, 0, moving(NOW, bound))) == Action.CONTINUE, "an opponent 2.7 m ahead is fine while its forecast holds");
        Input later = at(8, 4, 0, 1, 0, 0, moving(NOW + 300_000, bound));
        later.nowUs = later.poseUs = NOW + 300_000;
        ok(new MotionSafety(CONFIG).check(later) != Action.CONTINUE, "0.2 s after its forecast ran out it has grown into the way");

        m = new MotionSafety(CONFIG);
        m.check(bad(none));
        Input jump = bad(i -> { i.nowUs = i.poseUs = NOW + 20_000; i.x = 9; i.scene = empty(NOW + 10_000); });
        expect(Action.STOP, Reason.LOCALIZATION_JUMP, m, jump, "the pose jumped 1 m in 20 ms");
        Input next = bad(i -> { i.nowUs = i.poseUs = NOW + 40_000; i.x = 9.04; i.scene = empty(NOW + 10_000); });
        expect(Action.STOP, Reason.LOCALIZATION_JUMP, m, next, "obstacles are still from before the jump");
        // Poses go on normally while it settles.
        for (int k = 3; k <= 6; k++) { int n = k; m.check(bad(i -> { i.nowUs = i.poseUs = NOW + n * 20_000L; i.x = 9 + .04 * (n - 1); i.scene = empty(i.nowUs); })); }
        expect(Action.CONTINUE, Reason.CLEAR, m, bad(i -> { i.nowUs = i.poseUs = NOW + 140_000; i.x = 9.24; i.scene = empty(NOW + 140_000); }), "0.1 s later with new observations");
        m = new MotionSafety(CONFIG);
        m.check(bad(none));
        expect(Action.STOP, Reason.LOCALIZATION_JUMP, m, bad(i -> { i.nowUs = i.poseUs = NOW + 20_000; i.x = 8.04; i.heading = Math.PI; i.scene = empty(i.nowUs); }), "the heading flipped");
        m = new MotionSafety(CONFIG);
        m.check(bad(i -> i.heading = 3.13));
        expect(Action.CONTINUE, Reason.CLEAR, m, bad(i -> { i.nowUs = i.poseUs = NOW + 20_000; i.x = 8.04; i.heading = -3.13; i.scene = empty(i.nowUs); }), "a heading that wraps past half a turn is no jump");
        m = new MotionSafety(CONFIG);
        m.check(bad(none));
        expect(Action.STOP, Reason.CLOCK_BACKWARDS, m, bad(i -> { i.nowUs = i.poseUs = NOW - 1000; i.scene = empty(NOW - 2000); }), "the clock went back 1 ms");
        m.check(bad(i -> { i.nowUs = 5000; i.poseUs = NOW; }));
        expect(Action.STOP, Reason.FUTURE_DATA, m, bad(i -> { i.nowUs = 25_000; i.poseUs = NOW; }), "after a clock restart, old times look like the future");
    }
    private static Input bad(Consumer<Input> change) {
        Input in = at(8, 4, 0, 2, 0, 0, empty(NOW));
        change.accept(in);
        return in;
    }

    private static void planProblems() {
        MotionPlan p = line(3, 4, 0, 0, 6, .5, .5).plan(NOW - 600_000);
        var q = p.sample(.6, new MotionPlan.Sample());
        expect(Action.CONTINUE, Reason.CLEAR, on(p, q, i -> { }), "on its plan");
        expect(Action.STOP, Reason.PLAN_EXPIRED, on(p, q, i -> i.planValidUntilUs = NOW - 1), "a plan nobody renewed");
        expect(Action.STOP, Reason.EPOCH_CHANGED, on(p, q, i -> i.planEpoch = 0), "a plan from before a reset");
        expect(Action.STOP, Reason.WRONG_ROBOT, on(new MotionPlan("x", new RobotModelRef("practice", "robot-b"), FIELD, NOW, p.points(), p.goalPoints()), q, i -> { }), "a plan for another robot profile");
        expect(Action.STOP, Reason.FIELD_CHANGED, on(new MotionPlan("x", ROBOT, new FieldRef(FIELD_ID, Frame.BLUE_CORNER_2026, "field-b"), NOW, p.points(), p.goalPoints()), q, i -> { }), "a plan for another field file");
        expect(Action.SLOW, Reason.OFF_PLAN, on(p, q, i -> i.y += .3), "pushed 30 cm off the plan");
        expect(Action.SLOW, Reason.OFF_PLAN, on(p, q, i -> i.vy += 1), "moving sideways when the plan doesn't");
        expect(Action.CONTINUE, Reason.CLEAR, on(p, q, i -> { i.vx *= .5; i.progressRate = .5; }), "half speed with the follower's clock at half rate");
        var tiny = new MotionSafety.Config(LIMITS, REACTION, CYCLE, 0, .02, 60_000, 150_000, 400_000, 1_500_000, 4.5, .25, .3, 100_000, .15, .2, .8, .15, .1, 1, 100);
        List<ObstacleForecast> crowd = new ArrayList<>();
        for (int i = 0; i < 200; i++) crowd.add(robot("c" + i, 1 + i * .07, 7.3, 0, 0));
        expect(Action.STOP, Reason.OUT_OF_TIME, new MotionSafety(tiny), at(5, 4, 0, 2, 0, 0, scene(1, List.of(), crowd, List.of(), NOW)), "too much to check within the step limit");
    }
    private static Input on(MotionPlan p, MotionPlan.Sample q, Consumer<Input> change) {
        Input in = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, empty(NOW));
        follow(in, p, .6);
        change.accept(in);
        return in;
    }

    /** Random robots among random traffic, with braking done independently in 1 ms steps. A moving robot must never touch anything. */
    private static void closedLoop() {
        Random r = new Random(33000);
        int runs = 0, stopped = 0, along = 0;
        double worst = 9;
        while (runs < 2000) {
            boolean planned = runs % 2 == 0;
            MotionPlan p = null;
            double x = 2 + r.nextDouble() * 12, y = 1 + r.nextDouble() * 6;
            if (planned) p = runs % 4 == 0 ? random(r, x, y).plan(NOW) : arc(x, y + 2, 2 + r.nextDouble() * 3, 1 + r.nextDouble() * 3, NOW);
            double h = r.nextDouble() * 6, vx = r.nextGaussian() * 2, vy = r.nextGaussian() * 2, w = r.nextGaussian() * 3;
            int n = r.nextInt(5);
            double[][] o = new double[n][];
            for (int i = 0; i < n; i++) o[i] = new double[] {r.nextDouble() * 16, r.nextDouble() * 8, r.nextGaussian() * 2, r.nextGaussian() * 2};
            List<StaticShape> shapes = new ArrayList<>();
            for (int i = r.nextInt(3); i > 0; i--) shapes.add(new StaticShape("s" + i, SweepTest.polygon(r, r.nextDouble() * 16, r.nextDouble() * 8)));
            var m = new MotionSafety(CONFIG);
            var q = new MotionPlan.Sample();
            double t = 0, progress = 0, rate = 1, stopAt = -1, w0 = w;
            boolean braking = false, valid = true;
            StopMode mode = null;
            double end = planned ? p.durationSec() - .3 : 1.5;
            for (int ms = 0; ms < 3000; ms++) {
                t = ms * .001;
                if (planned && !braking) { p.sample(progress, q); x = q.x; y = q.y; h = q.heading; vx = q.vx * rate; vy = q.vy * rate; w = q.omega * rate; }
                double speed = Math.hypot(vx, vy);
                // Only start with a little room. Starting in contact is tested on its own.
                if (ms == 0 && nearest(x, y, h, shapes, o, 0) < .05) { valid = false; break; }
                if (stopAt < 0 && ms % 20 == 0) {
                    if (progress >= end) break;
                    long now = NOW + ms * 1000L, seen = now - r.nextInt(80) * 1000L;
                    double age = (seen - NOW) * 1e-6;
                    List<ObstacleForecast> f = new ArrayList<>();
                    for (int i = 0; i < n; i++) f.add(ObstacleForecast.moving("o" + i, Outline.circle(.6), v(o[i][0] + o[i][2] * age, o[i][1] + o[i][3] * age), v(o[i][2], o[i][3]), 0, 0, seen, seen + 3_000_000));
                    Input in = at(x, y, h, vx, vy, w, scene(1, shapes, f, List.of(), now));
                    in.nowUs = in.poseUs = now;
                    if (planned) follow(in, p, progress);
                    if (m.check(in) == Action.STOP) {
                        if (ms == 0) { valid = false; break; }
                        stopAt = t + REACTION; mode = m.stopMode();
                    }
                }
                if (stopAt >= 0 && t >= stopAt - 1e-9) {
                    if (speed < .02 && Math.abs(w) < .02) break;
                    if (planned && mode == StopMode.ALONG_PLAN) {
                        double a = (q.ax * q.vx + q.ay * q.vy) / Math.max(1e-6, Math.hypot(q.vx, q.vy)), v = Math.max(1e-6, Math.hypot(q.vx, q.vy));
                        double side = (q.ax * q.vy - q.ay * q.vx) / v * rate * rate;
                        double slow = Math.min(0, (-Math.sqrt(Math.max(0, 49 - side * side)) - rate * rate * a) / v);
                        if (Math.abs(q.omega) > .05) slow = Math.max(slow, -LIMITS.turnBrakingRadPerSec2() / Math.abs(q.omega));
                        rate = Math.max(0, rate + slow * .001);
                    } else {
                        braking = true;
                        double left = Math.max(0, speed - 7 * .001);
                        if (speed > 0) { vx *= left / speed; vy *= left / speed; }
                        w = Math.signum(w) * Math.max(0, Math.abs(w) - LIMITS.turnBrakingRadPerSec2() * .001);
                    }
                }
                if (planned && !braking) progress += rate * .001;
                else { x += vx * .001; y += vy * .001; h += w * .001; if (!planned) progress = t; }
                double gap = nearest(x, y, h, shapes, o, t + .001);
                if (gap < worst) worst = gap;
                if (gap < -.01) throw new AssertionError("run " + runs + " touched by " + gap + " at " + t + " s, stop at " + stopAt + " " + mode + " planned " + planned + " after " + m.reason() + " " + m.against());
            }
            if (!valid) continue;
            runs++;
            if (stopAt >= 0) { stopped++; if (mode == StopMode.ALONG_PLAN) along++; }
        }
        ok(stopped > 500 && along > 40, runs + " random drives, " + stopped + " stopped, " + along + " of them along the plan");
        ok(worst > -.01, "no moving robot touched a wall, a shape or an opponent (smallest gap " + Math.round(worst * 10000) / 10.0 + " mm)");
    }

    /** Without a plan nothing says how fast the robot will be when it brakes, except its command. */
    private static void speedingUp() {
        for (boolean known : new boolean[] {true, false}) {
            double least = 9, most = 0;
            for (double start = 9; start < 15.4; start += .23) {
                // From rest at full power toward the wall x = 16.
                var m = new MotionSafety(CONFIG);
                double x = start, speed = 0;
                long now = NOW;
                for (int k = 0; ; k++) {
                    Input in = at(x, 4, 0, speed, 0, 0, empty(now));
                    in.nowUs = in.poseUs = now; in.ax = known ? 8 : Double.NaN; in.ay = known ? 0 : Double.NaN;
                    boolean stop = m.check(in) == Action.STOP;
                    for (int i = 0; i < (stop ? 40 : 20); i++) { double next = Math.min(4.5, speed + .008); x += (speed + next) / 2 * .001; speed = next; }
                    if (stop) break;
                    now += 20_000;
                }
                x += speed * speed / 14;
                least = Math.min(least, 15.55 - x); most = Math.max(most, 15.55 - x);
            }
            ok(least > -.0011 && most < .25, "full power at a wall, command " + (known ? "known" : "unknown") + ": stops " + Math.round(least * 1000) + " to " + Math.round(most * 1000) + " mm short");
        }
        Input in = at(15, 4, 0, 2, 0, 0, empty(NOW));
        ok(new MotionSafety(CONFIG).check(in) == Action.SLOW, "at a steady 2 m/s, 55 cm from the wall is enough");
        in.ax = 8;
        expect(Action.STOP, Reason.WALL, in, "not while speeding up");
        in.ax = -7;
        ok(new MotionSafety(CONFIG).check(in) == Action.SLOW, "braking now doesn't promise braking later, so it earns nothing");
        in.ax = Double.POSITIVE_INFINITY;
        expect(Action.STOP, Reason.NOT_FINITE, in, "an infinite command");
        in = at(8, .48, 0, 3, 0, 0, empty(NOW));
        in.ax = in.ay = Double.NaN;
        expect(Action.CONTINUE, Reason.CLEAR, in, "an unknown command along a wall is still fine");
        in = at(15.53, 4, 0, 0, 0, 0, empty(NOW));
        in.ax = 8; in.ay = 0;
        expect(Action.STOP, Reason.WALL, in, "2 cm from a wall at rest, about to drive into it");
        in.ax = -8;
        expect(Action.CONTINUE, Reason.CLEAR, in, "or about to leave it");
    }

    /** The measured motion counts, not the planned one, even while the robot still counts as on its plan. */
    private static void offsets() {
        MotionPlan p = new Path(8, 4, 0, 2.5, 0, 0).to(2, 0, 0, 0).to(.4, -6.25, 0, 0).to(.2, -6.25, 0, 0).plan(NOW);
        Input in = at(8, 4, 0, 2.5, 0, 0, null);
        in.scene = scene(1, List.of(new StaticShape("hub", Outline.circle(v(9.35, 4), .1))), List.of(), List.of(), NOW);
        follow(in, p, 0);
        ok(new MotionSafety(CONFIG).check(in) == Action.SLOW, "2.5 m/s as planned stops short of a post");
        in.vx = 3.25;
        expect(Action.STOP, Reason.SHAPE, in, "the same plan, but the robot really does 3.25 m/s");
        p = new Path(3, .48, 0, 2, 0, 0).to(2, 0, 0, 0).plan(NOW);
        in = at(3, .48, 0, 2, 0, 0, empty(NOW));
        follow(in, p, 0);
        expect(Action.CONTINUE, Reason.CLEAR, in, "beside a wall on a plan that doesn't turn");
        in.omega = 4;
        expect(Action.STOP, Reason.WALL, in, "the robot is spinning although the plan doesn't");
        // A pose from 40 ms ago has the velocity from 40 ms ago. That's no error of the follower.
        double x = 16 - .45 - .02;
        p = line(x - line(0, 0, 0, 0, 6, .63, 0).last().x(), 4, 0, 0, 6, .63, 0).plan(NOW);
        var m = new MotionSafety(CONFIG);
        var q = new MotionPlan.Sample();
        int held = 0, loops = 0;
        for (double t = 0; t < p.durationSec(); t += .02, loops++) {
            p.sample(Math.max(0, t - .04), q);
            in = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, null);
            in.nowUs = NOW + Math.round(t * 1e6); in.poseUs = in.nowUs - Math.round(Math.min(t, .04) * 1e6); in.scene = empty(in.nowUs);
            follow(in, p, t);
            if (m.check(in) != Action.CONTINUE) held++;
        }
        ok(held == 0, "a plan that stops 2 cm from a wall isn't interrupted by 40 ms old poses either (" + loops + " loops)");
    }

    private static void lostPose() {
        for (int kind = 0; kind < 2; kind++) {
            var m = new MotionSafety(CONFIG);
            m.check(bad(i -> { }));
            int k = kind;
            m.check(bad(i -> { i.nowUs = i.poseUs = NOW + 20_000; if (k == 0) i.localizationValid = false; else i.vx = Double.NaN; }));
            expect(Action.STOP, Reason.LOCALIZATION_JUMP, m, bad(i -> { i.nowUs = i.poseUs = NOW + 40_000; i.x = 5; }), "back 3 m away after " + (k == 0 ? "a lost pose" : "a NaN") + ", with obstacles from before");
        }
        expect(Action.STOP, Reason.INVALID_POSE, bad(i -> i.poseUs = Long.MIN_VALUE), "no pose yet, whatever its time says");
        // Everything was seen again after the jump except one remembered opponent, which is now in the wrong place.
        var m = new MotionSafety(CONFIG);
        m.check(bad(i -> { }));
        for (int k = 1; k <= 8; k++) {
            int n = k;
            var old = ObstacleForecast.anywhere("old", Outline.circle(.6), v(2, 6), .05, 1, k < 8 ? NOW - 50_000 : NOW + 160_000, NOW + 900_000);
            Input in = bad(i -> { i.nowUs = i.poseUs = NOW + n * 20_000L; i.x = 9 + .04 * n; i.scene = moving(i.nowUs, old); });
            if (k == 7) expect(Action.STOP, Reason.LOCALIZATION_JUMP, m, in, "an opponent nobody has seen since the jump");
            else if (k == 8) expect(Action.CONTINUE, Reason.CLEAR, m, in, "until it's measured again");
            else m.check(in);
        }
        // A plan that's gone can't be braked along.
        MotionPlan p = arc(6, 3.55, 3, 4.2, NOW);
        var q = p.sample(.3, new MotionPlan.Sample());
        for (int kind = 0; kind < 2; kind++) {
            Input in = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, empty(NOW));
            follow(in, p, .3);
            m = new MotionSafety(CONFIG);
            m.check(in);
            boolean was = m.stopMode() == StopMode.ALONG_PLAN;
            if (kind == 0) { in.noPlan(); in.scene = null; } else in.planEpoch = 9;
            ok(m.check(in) == Action.STOP && was && m.stopMode() == StopMode.STRAIGHT, kind == 0 ? "without a plan a stop is straight" : "a plan from another epoch isn't braked along");
        }
        // The opponent touches us and both stand still. The robot has to be able to start moving.
        for (double x : new double[] {9.02, 9.13}) {
            var pin = ObstacleForecast.moving("pin", Outline.circle(.6), v(x, 4), v(0, 0), .05, .5, NOW - 20_000, NOW + 480_000);
            Input in = at(8, 4, 0, 0, 0, 0, moving(NOW, pin));
            expect(Action.SLOW, Reason.TOUCHING, in, "at rest " + (x < 9.1 ? "in contact" : "2 cm away"));
            in.ax = -4;
            expect(Action.SLOW, Reason.TOUCHING, in, "starting to back away");
            in.ax = 4;
            expect(Action.STOP, Reason.OBSTACLE, in, "starting to push");
        }
        // It touches our left side but is on its way across our front.
        var across = ObstacleForecast.moving("across", Outline.circle(.6), v(8.2, 5.04), v(2, -2), 0, 0, NOW, NOW + 900_000);
        expect(Action.STOP, Reason.OBSTACLE, at(8, 4, 0, 1.5, 0, 0, moving(NOW, across)), "driving on in front of an opponent that touches us and is crossing over");
    }

    /**
     * Closed loop with what the first one leaves out: robots that speed up, followers that are off in speed and turn
     * rate, old poses, and opponents that turn round once their forecast has run out.
     */
    private static void roughLoop() {
        Random r = new Random(6328);
        int runs = 0, stopped = 0, along = 0, starts = 0;
        double worst = 9, guessed = 9;
        while (runs < 2000) {
            boolean planned = runs % 2 == 0, known = r.nextBoolean();
            double x = 2 + r.nextDouble() * 12, y = 1 + r.nextDouble() * 6, h = r.nextDouble() * 6;
            double vx = r.nextGaussian(), vy = r.nextGaussian(), w = r.nextGaussian(), ex = 0, ey = 0, ew = 0;
            MotionPlan p = null;
            if (planned) {
                p = runs % 4 == 0 ? random(r, x, y).plan(NOW) : arc(x, y + 2, 2 + r.nextDouble() * 3, 1 + r.nextDouble() * 3, NOW);
                // Only plans this robot could drive.
                if (p.topSpeed() > 4.5 || p.points().stream().anyMatch(k -> Math.hypot(k.ax(), k.ay()) > 8)) continue;
                double a = r.nextDouble() * 6.3, e = .7 * r.nextDouble();
                ex = e * Math.cos(a); ey = e * Math.sin(a); ew = r.nextGaussian();
            }
            // An unknown command only counts as speeding up straight ahead.
            double turnTo = known ? r.nextDouble() * 6.3 : Math.atan2(vy, vx), push = 8 * r.nextDouble(), ax = push * Math.cos(turnTo), ay = push * Math.sin(turnTo), al = planned ? 0 : known ? r.nextGaussian() * 8 : Math.abs(w) < .2 ? 0 : Math.signum(w) * r.nextDouble() * 20;
            int n = r.nextInt(4), age = r.nextInt(3) * 20;
            double[][] o = new double[n][], back = new double[n][];
            double life = .1 + r.nextDouble() * .3;
            for (int i = 0; i < n; i++) {
                o[i] = new double[] {r.nextDouble() * 16, r.nextDouble() * 8, r.nextGaussian() * 1.5, r.nextGaussian() * 1.5};
                double a = r.nextDouble() * 6.3, e = 4.4 * r.nextDouble();
                back[i] = new double[] {o[i][0] + o[i][2] * life, o[i][1] + o[i][3] * life, e * Math.cos(a), e * Math.sin(a)};
            }
            List<ObstacleForecast> f = new ArrayList<>();
            // Seen once at the start. After its short life the opponent does something else.
            for (int i = 0; i < n; i++) f.add(ObstacleForecast.moving("o" + i, Outline.circle(.6), v(o[i][0], o[i][1]), v(o[i][2], o[i][3]), 0, 0, NOW, NOW + (long) (life * 1e6)));
            List<StaticShape> shapes = new ArrayList<>();
            for (int i = r.nextInt(3); i > 0; i--) shapes.add(new StaticShape("s" + i, SweepTest.polygon(r, r.nextDouble() * 16, r.nextDouble() * 8)));
            var m = new MotionSafety(CONFIG);
            var q = new MotionPlan.Sample();
            double progress = 0, stopAt = -1, rate = 1, offX = 0, offY = 0, offH = 0, sideX = 0, sideY = 0, turnLeft = 0;
            StopMode mode = null;
            boolean valid = true, free = !planned, sure = planned || known;
            double[][] log = new double[400][];
            for (int ms = 0; ms < 1400; ms++) {
                double t = ms * .001;
                if (!free) { p.sample(progress, q); x = q.x + offX; y = q.y + offY; h = q.heading + offH; if (stopAt < 0 || t < stopAt) { vx = q.vx + ex; vy = q.vy + ey; w = q.omega + ew; } }
                if (ms % 20 == 0 && ms / 20 < log.length) log[ms / 20] = new double[] {x, y, h, vx, vy, w};
                double[][] now = new double[n][];
                for (int i = 0; i < n; i++) now[i] = t < life ? new double[] {o[i][0] + o[i][2] * t, o[i][1] + o[i][3] * t, 0, 0} : new double[] {back[i][0] + back[i][2] * (t - life), back[i][1] + back[i][3] * (t - life), 0, 0};
                double gap = nearest(x, y, h, shapes, now, 0);
                if (ms == 0 && gap < .05) { valid = false; break; }
                double speed = Math.hypot(vx, vy);
                if (stopAt < 0 && ms % 20 == 0) {
                    if (ms > 380 || planned && progress > p.durationSec() - .3) break;
                    int seen = Math.max(0, ms - age);
                    double[] s = log[seen / 20];
                    Input in = at(s[0], s[1], s[2], s[3], s[4], s[5], scene(1, shapes, f, List.of(), NOW));
                    in.nowUs = NOW + ms * 1000L; in.poseUs = NOW + seen * 1000L;
                    // Off its plan the check falls back to the command, which here is still the plan's.
                    if (planned) { in.ax = q.ax; in.ay = q.ay; in.alpha = q.alpha; }
                    else { in.ax = known ? ax : Double.NaN; in.ay = known ? ay : Double.NaN; in.alpha = known ? al : 0; }
                    if (planned) follow(in, p, progress);
                    if (m.check(in) == Action.STOP) {
                        if (ms == 0) { valid = false; starts++; break; }
                        stopAt = t + REACTION; mode = m.stopMode(); stopped++;
                        if (mode == StopMode.ALONG_PLAN) along++;
                        // Off the plan its turning acceleration is held constant, which is only a guess.
                        if (planned) sure = Math.hypot(offX, offY) < .14 && Math.abs(offH) < .19;
                    }
                }
                if (sure) worst = Math.min(worst, gap); else guessed = Math.min(guessed, gap);
                if (gap < (sure ? -.0015 : -.25)) throw new AssertionError("rough run " + runs + " touched by " + gap + " at " + t + " s, stop at " + stopAt + " " + mode + " planned " + planned + " known " + known + " age " + age + " " + m.reason() + " " + m.against());
                boolean braking = stopAt >= 0 && t >= stopAt - 1e-9;
                if (!braking) {
                    if (planned) { progress += .001; offX += ex * .001; offY += ey * .001; offH += ew * .001; }
                    else {
                        double nx = vx + ax * .001, ny = vy + ay * .001, s = Math.hypot(nx, ny), top = Math.max(4.5, speed);
                        if (s > top) { nx *= top / s; ny *= top / s; }
                        x += (vx + nx) / 2 * .001; y += (vy + ny) / 2 * .001; h += w * .001; vx = nx; vy = ny; w = Math.max(-10, Math.min(10, w + al * .001));
                    }
                    continue;
                }
                if (planned && mode == StopMode.ALONG_PLAN) {
                    double v = Math.hypot(q.vx, q.vy);
                    if (Math.abs(t - stopAt) < 5e-4) {
                        // The robot keeps its real speed along the path and has to lose the rest sideways.
                        double ahead = v < 1e-3 ? 0 : (ex * q.vx + ey * q.vy) / v;
                        rate = v < 1e-3 ? 1 : Math.max(0, 1 + ahead / v);
                        sideX = ex - (v < 1e-3 ? 0 : ahead * q.vx / v); sideY = ey - (v < 1e-3 ? 0 : ahead * q.vy / v); turnLeft = ew;
                    }
                    double a = v < .05 ? 0 : (q.ax * q.vx + q.ay * q.vy) / v, cross = v < .05 ? 0 : (q.ax * q.vy - q.ay * q.vx) / v * rate * rate;
                    double slow = v < .05 ? -50 : Math.min(0, (-Math.sqrt(Math.max(0, 49 - cross * cross)) - rate * rate * a) / v);
                    if (Math.abs(q.omega) > .05) slow = Math.max(slow, -30 / Math.abs(q.omega));
                    rate = Math.max(0, rate + slow * .001);
                    double e = Math.hypot(sideX, sideY), left = Math.max(0, e - .007);
                    if (e > 0) { sideX *= left / e; sideY *= left / e; }
                    turnLeft = Math.signum(turnLeft) * Math.max(0, Math.abs(turnLeft) - .03);
                    progress += rate * .001; offX += sideX * .001; offY += sideY * .001; offH += turnLeft * .001;
                    if (rate * v < .02 && e < .02) break;
                } else {
                    free = true;
                    if (speed < .02 && Math.abs(w) < .02) break;
                    double left = Math.max(0, speed - .007);
                    if (speed > 0) { vx *= left / speed; vy *= left / speed; }
                    w = Math.signum(w) * Math.max(0, Math.abs(w) - .03);
                    x += vx * .001; y += vy * .001; h += w * .001;
                }
            }
            if (valid) runs++;
        }
        ok(stopped > 400 && along > 10, runs + " rough drives, " + stopped + " stopped, " + along + " of them along the plan");
        ok(worst > -.0015 && guessed > -.25, "nothing touched when the motion is known (smallest gap " + Math.round(worst * 10000) / 10.0 + " mm). With an unknown command, or off the plan, the worst was " + Math.round(guessed * 10000) / 10.0 + " mm");
    }

    private static double nearest(double x, double y, double h, List<StaticShape> shapes, double[][] o, double t) {
        double gap = SweepTest.gap(x, y, h, BUMPER, null, null, 0);
        for (StaticShape s : shapes) gap = Math.min(gap, SweepTest.gap(x, y, h, BUMPER, s.outline(), null, 0));
        for (double[] c : o) gap = Math.min(gap, SweepTest.gap(x, y, h, BUMPER, Outline.circle(v(c[0] + c[2] * t, c[1] + c[3] * t), .6), null, 0));
        return gap;
    }

    private static void resources() {
        MotionPlan p = arc(6, 3.55, 3, 4.2, NOW);
        List<ObstacleForecast> five = new ArrayList<>();
        for (int i = 0; i < 5; i++) {
            // The third is a sampled forecast, so that path is measured too.
            if (i == 2) five.add(ObstacleForecast.sampled("s", ObstacleForecast.Source.LEARNED, Outline.circle(.6), .1, List.of(new ObstacleForecast.Sample(v(12, 5), .05), new ObstacleForecast.Sample(v(12.1, 5), .1), new ObstacleForecast.Sample(v(12.2, 5.1), .2)), .5, NOW, NOW + 200_000));
            else five.add(robot("r" + i, 2 + 3 * i, 6.5, 1, 0));
        }
        List<StaticShape> shapes = new ArrayList<>();
        Random r = new Random(5);
        for (int i = 0; i < 20; i++) shapes.add(new StaticShape("s" + i, SweepTest.polygon(r, .5 + .75 * i, 7.4)));
        Scene s = scene(1, shapes, five, List.of(new ContactRegion("c", Set.of("walls"), v(14, 4), .5, .1, 0, NOW + 9_000_000)), NOW);
        var m = new MotionSafety(CONFIG);
        var q = p.sample(.3, new MotionPlan.Sample());
        Input in = at(q.x, q.y, q.heading, q.vx, q.vy, q.omega, s);
        follow(in, p, .3);
        for (int i = 0; i < 20_000; i++) m.check(in);
        var threads = (com.sun.management.ThreadMXBean) ManagementFactory.getThreadMXBean();
        long id = Thread.currentThread().getId();
        threads.getThreadAllocatedBytes(id);
        long a = threads.getThreadAllocatedBytes(id);
        for (int i = 0; i < 10_000; i++) m.check(in);
        long used = threads.getThreadAllocatedBytes(id) - a;
        ok(used < 1000, "10,000 checks of a curve with 5 opponents and 20 shapes allocate " + used + " bytes in all");
        ok(m.reason() == Reason.CLEAR && m.stopMode() == StopMode.ALONG_PLAN, "that case takes the long way through the check");
        long[] t = new long[20_000];
        for (int i = 0; i < t.length; i++) { long b = System.nanoTime(); m.check(in); t[i] = System.nanoTime() - b; }
        java.util.Arrays.sort(t);
        ok(t[10_000] < 1_000_000, "one check takes " + t[10_000] / 1000 + " us at the median and " + t[19_800] / 1000 + " us at the 99th percentile on this computer");
        // Worst case: a full scene right beside the robot.
        List<ObstacleForecast> many = new ArrayList<>();
        for (int i = 0; i < 256; i++) many.add(robot("m" + i, q.x + 1.6 * Math.cos(i), q.y + 2.4 + .8 * Math.sin(i), .1, 0));
        in.scene = scene(1, List.of(), many, List.of(), NOW);
        for (int i = 0; i < 3000; i++) m.check(in);
        long most = 0, sum = 0;
        for (int i = 0; i < 2000; i++) { long b = System.nanoTime(); m.check(in); long c = System.nanoTime() - b; most = Math.max(most, c); sum += c; }
        ok(sum / 2000 < 5_000_000, "256 opponents around the robot: " + sum / 2_000_000 + " us on average, " + most / 1000 + " us at most");
    }
}
