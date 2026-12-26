package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicBoolean;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.V2Fixtures.*;

/** Constructors, the shared batch budget, and reading plans and forecasts. */
public final class MotionContractTest {
    private MotionContractTest() {}

    public static void run() {
        int before = checks;
        constructors();
        batch();
        sampling();
        forecasts();
        System.out.println("MotionContractTest: " + (checks - before) + " checks passed");
    }

    private static void constructors() {
        ok(MotionPlanner.CONTRACT_VERSION.equals("frc-planner/2") && PlannerBackend.CONTRACT_VERSION.equals("frc-planner/1"), "both contract versions exist side by side");
        double nan = Double.NaN;
        refuses("a clockwise outline", () -> Outline.polygon(0, 0, 0, 1, 1, 1, 1, 0));
        refuses("a dented outline", () -> Outline.polygon(0, 0, 2, 0, 1, .2, 2, 2, 0, 2));
        refuses("a star that winds twice", () -> Outline.polygon(1, 0, -.81, .59, .31, -.95, .31, .95, -.81, -.59));
        refuses("a circle without a size", () -> Outline.circle(0));
        refuses("too many corners", () -> { double[] c = new double[66]; for (int i = 0; i < 33; i++) { c[2 * i] = Math.cos(i * 2 * Math.PI / 33); c[2 * i + 1] = Math.sin(i * 2 * Math.PI / 33); } Outline.polygon(c); });
        refuses("NaN in an outline", () -> Outline.circle(v(0, 0), nan));
        double[] mine = {.5, .5, -.5, .5, -.5, -.5, .5, -.5};
        Outline o = Outline.polygon(mine);
        mine[0] = 99;
        ok(o.x(0) == .5, "an outline keeps its own corners");

        refuses("a forecast that ends before it starts", () -> ObstacleForecast.moving("a", Outline.circle(.6), v(1, 1), v(0, 0), 0, 0, 10, 10));
        refuses("a forecast longer than 10 s", () -> ObstacleForecast.moving("a", Outline.circle(.6), v(1, 1), v(0, 0), 0, 0, 0, 10_000_001));
        refuses("a turn and an acceleration together", () -> new ObstacleForecast("a", ObstacleForecast.Source.MEASURED, Outline.circle(.6), v(0, 0), v(1, 0), v(1, 0), 1, 1, 0, 0, 0, List.of(), 0, 1000));
        var two = List.of(new ObstacleForecast.Sample(v(0, 0), 0), new ObstacleForecast.Sample(v(1, 0), .1));
        refuses("a forecast that outlives its samples", () -> ObstacleForecast.sampled("a", ObstacleForecast.Source.LEARNED, Outline.circle(.6), .1, two, 1, 0, 100_001));
        ok(ObstacleForecast.sampled("a", ObstacleForecast.Source.LEARNED, Outline.circle(.6), .1, two, 1, 0, 100_000).velocityMps().x() == 10, "a sampled forecast ends exactly with its last sample");

        var f = ObstacleForecast.moving("robot-1", Outline.circle(.6), v(1, 1), v(1, 0), 0, 0, 0, 1000);
        refuses("one obstacle as a shape and as a forecast", () -> scene(1, List.of(new StaticShape("robot-1", Outline.circle(v(1, 1), 2))), List.of(f), List.of(), 0));
        refuses("the same forecast twice", () -> moving(0, f, f));
        refuses("a moving version 1 circle as a shape", () -> StaticShape.fromV1(new PlannerBackend.Obstacle("x", v(1, 1), .5, 3, 100, true)));
        ok(StaticShape.fromV1(new PlannerBackend.Obstacle("x", v(1, 1), .5, .1, 100, false)).outline().radiusM() == .6, "a fixed version 1 circle carries over with its margin");
        refuses("a contact region that allows nothing", () -> new ContactRegion("c", Set.of(), v(0, 0), 1, .1, 0, 10));
        refuses("a contact region that allows overlap", () -> new ContactRegion("c", Set.of("walls"), v(0, 0), 1, .1, -.01, 10));
        refuses("a point with a NaN heading", () -> new MotionPoint(0, 0, 0, nan, 0, 0, 0, 0, 0, 0, null));

        MotionPlan p = line(2, 2, 0, 0, 6, .3, 0).plan(T0);
        refuses("a plan with one point", () -> new MotionPlan("p", ROBOT, FIELD, 0, p.points().subList(0, 1), List.of(0)));
        refuses("plan times out of order", () -> new MotionPlan("p", ROBOT, FIELD, 0, List.of(p.points().get(0), p.points().get(2), p.points().get(1)), List.of(2)));
        refuses("a plan that doesn't start at zero", () -> new MotionPlan("p", ROBOT, FIELD, 0, p.points().subList(1, 3), List.of(1)));
        refuses("a plan that goes on past its last goal", () -> new MotionPlan("p", ROBOT, FIELD, 0, p.points(), List.of(1)));
        refuses("a result with a plan but no success", () -> new PlanResult(ids("a"), Status.TIMEOUT, "late", p, Quality.BACKUP, p.durationSec(), 1, "", Risk.NONE, 0, 0));
        refuses("a success without a plan", () -> new PlanResult(ids("a"), Status.SOLVED, "", null, null, 0, 1, "", Risk.NONE, 0, 0));
        refuses("a failure without a reason", () -> PlanResult.failed(ids("a"), Status.NO_PATH, " ", 0));
        refuses("an estimate that claims to be validated", () -> new PlanResult(ids("a"), Status.ESTIMATED, "", null, null, 1, 1, "", Risk.NONE, 0, 5));

        StartState start = StartState.atRest(pose(2, 2, 0), T0);
        Goal goal = Goal.stopAt(pose(4, 2, 0));
        refuses("a request without goals", () -> request(start, empty(T0)));
        refuses("an obstacle measured in the future", () -> request(start, moving(T0, ObstacleForecast.moving("a", Outline.circle(.6), v(9, 5), v(0, 0), 0, 0, T0 + 1, T0 + 100)), goal));
        refuses("a scene observed in the future", () -> request(start, empty(T0 + 1), goal));
        refuses("ids that name another snapshot", () -> new PlanRequest(new Ids("r", "t", 1, 7, 1), ROBOT, start, List.of(goal), empty(T0), null, T0, T0 + 10, budget(1), () -> false));
        refuses("a request that has already expired", () -> new PlanRequest(ids("r"), ROBOT, start, List.of(goal), empty(T0), null, T0, T0, budget(1), () -> false));
        PlanRequest q = request(start, empty(T0), goal);
        refuses("a batch with one id twice", () -> new BatchRequest(List.of(q, q), budget(1), () -> false));
        PlanRequest far = new PlanRequest(ids("r2"), ROBOT, start, List.of(goal), scene(1, List.of(new StaticShape("post", Outline.circle(v(8, 4), .2))), List.of(), List.of(), T0), null, T0, T0 + 10, budget(1), () -> false);
        refuses("a batch of candidates in different scenes", () -> new BatchRequest(List.of(q, far), budget(1), () -> false));
        ok(((MotionPlanner) r -> null).estimate(q).isEmpty(), "a planner without an estimate says so");
    }

    private static PlanRequest candidate(int i, PlannerBackend.Cancellation c) {
        return new PlanRequest(ids("c" + i), ROBOT, StartState.atRest(pose(2, 2, 0), T0), List.of(Goal.stopAt(pose(4, 2, 0))), SHARED, null, T0, T0 + 1000, budget(1000), c);
    }
    private static final Scene SHARED = empty(T0);

    private static void batch() {
        AtomicBoolean third = new AtomicBoolean(true);
        List<PlanRequest> list = new ArrayList<>();
        for (int i = 0; i < 7; i++) { int k = i; list.add(candidate(i, () -> k == 2 && third.get())); }
        MotionPlanner mixed = r -> switch (r.ids().requestId()) {
            case "c0" -> solved(r, line(2, 2, 0, 0, 6, .3, 0).plan(T0));
            case "c1" -> PlanResult.failed(r.ids(), Status.NO_PATH, "blocked", 5);
            case "c3" -> throw new IllegalStateException("bug");
            case "c4" -> null;
            case "c5" -> PlanResult.failed(ids("c1"), Status.NO_PATH, "blocked", 5);
            default -> PlanResult.estimated(r.ids(), 1.5, "distance / speed", 5);
        };
        List<PlanResult> out = mixed.planAll(new BatchRequest(list, budget(200), () -> false));
        boolean order = out.size() == 7;
        for (int i = 0; i < 7; i++) order &= out.get(i).ids().equals(list.get(i).ids());
        ok(order, "batch results stay in request order");
        ok(out.get(0).status() == Status.SOLVED && out.get(1).status() == Status.NO_PATH && out.get(6).status() == Status.ESTIMATED, "each candidate keeps its own status");
        ok(out.get(2).status() == Status.CANCELLED, "one cancelled candidate doesn't cancel the rest");
        ok(out.get(3).status() == Status.INVALID_INPUT && out.get(3).reason().contains("bug") && out.get(4).status() == Status.INVALID_INPUT, "a planner that throws or returns null loses only that candidate");
        ok(out.get(5).status() == Status.STALE, "an answer with the wrong ids is stale");

        // Every candidate would like far more time than there is.
        MotionPlanner greedy = r -> {
            while (!r.budget().expired(System.nanoTime()) && !r.cancellation().cancelled()) Thread.onSpinWait();
            return PlanResult.failed(r.ids(), r.cancellation().cancelled() ? Status.CANCELLED : Status.TIMEOUT, "ran out", r.budget().limitNanos());
        };
        long t = System.nanoTime();
        out = greedy.planAll(new BatchRequest(list, budget(42), () -> false));
        double ms = (System.nanoTime() - t) / 1e6;
        ok(ms < 80, "seven greedy candidates share one 42 ms budget (" + Math.round(ms * 10) / 10.0 + " ms)");
        double least = 1e9;
        for (int i = 0; i < 7; i++) if (i != 2) least = Math.min(least, out.get(i).solveNanos() / 1e6);
        ok(least > 4, "each of them got a fair part, at least " + Math.round(least * 10) / 10.0 + " ms");
        MotionPlanner hog = r -> {
            long end = System.nanoTime() + 12_000_000;
            while (System.nanoTime() < end) Thread.onSpinWait();
            return PlanResult.failed(r.ids(), Status.TIMEOUT, "late", 12_000_000);
        };
        third.set(false);
        out = hog.planAll(new BatchRequest(list, budget(10), () -> false));
        ok(out.get(0).reason().equals("late") && out.get(6).status() == Status.TIMEOUT && out.get(6).reason().contains("shared"), "candidates that never got a turn say why");
        out = greedy.planAll(new BatchRequest(list, budget(10), () -> true));
        ok(out.stream().allMatch(r -> r.status() == Status.CANCELLED), "cancelling the batch cancels every candidate");
    }

    private static void sampling() {
        MotionPlan p = random(new java.util.Random(4), 5, 4).plan(T0);
        var q = new MotionPlan.Sample();
        double worst = 0;
        for (MotionPoint m : p.points()) {
            p.sample(m.t(), q);
            worst = Math.max(worst, Math.hypot(q.x - m.x(), q.y - m.y()) + Math.abs(q.heading - m.heading()) + Math.hypot(q.vx - m.vx(), q.vy - m.vy()) + Math.hypot(q.ax - m.ax(), q.ay - m.ay()));
        }
        ok(worst < 1e-9, "sampling a plan at its points returns the points");
        // Velocity must be the derivative of position, and acceleration of velocity, everywhere in between.
        double h = 1e-5, slope = 0;
        var a = new MotionPlan.Sample(); var b = new MotionPlan.Sample();
        for (int k = 0; k + 1 < p.points().size(); k++) {
            double t = (p.points().get(k).t() + p.points().get(k + 1).t()) / 2;
            p.sample(t - h, a); p.sample(t + h, b); p.sample(t, q);
            slope = Math.max(slope, Math.hypot((b.x - a.x) / (2 * h) - q.vx, (b.y - a.y) / (2 * h) - q.vy) + Math.hypot((b.vx - a.vx) / (2 * h) - q.ax, (b.vy - a.vy) / (2 * h) - q.ay));
        }
        ok(slope < 1e-5, "velocity and acceleration are true derivatives between points");
        p.sampleAt(T0 - 5, a); p.sample(p.durationSec() + 9, b);
        ok(a.x == p.points().get(0).x() && Math.abs(b.x - p.points().get(p.points().size() - 1).x()) < 1e-9, "times outside a plan hold its ends");
        var forces = new MotionPoint.Forces(1, 2, 3, 4, 5, 6, 7, 8);
        var pushed = new MotionPlan("f", ROBOT, FIELD, 0, List.of(new MotionPoint(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, forces), new MotionPoint(1, 0, 0, 0, 0, 0, 0, 0, 0, 0, new MotionPoint.Forces(3, 2, 3, 4, 5, 6, 7, 10))), List.of(1));
        pushed.sample(.5, q);
        ok(q.force[0] == 2 && q.force[7] == 9 && q.force[3] == 4, "wheel forces interpolate in a fixed order");
    }

    private static void forecasts() {
        var c = new ObstacleForecast.Instant();
        var base = ObstacleForecast.moving("a", Outline.circle(.6), v(1, 2), v(3, 1), .1, .5, T0, T0 + 2_000_000);
        base.at(T0 + 100_000, c);
        ok(Math.abs(c.x - 1.3) < 1e-9 && Math.abs(c.y - 2.1) < 1e-9 && Math.abs(c.extra - .15) < 1e-9, "age counts from the capture, not from when the message arrived");
        // Every kind of motion against small-step integration of its own velocity.
        double[] err = new double[3];
        ObstacleForecast[] kinds = {base.turning(2, .7), base.accelerating(v(-2, 3), .4),
            ObstacleForecast.sampled("s", ObstacleForecast.Source.LEARNED, Outline.circle(.6), .1, List.of(new ObstacleForecast.Sample(v(1, 2), .1), new ObstacleForecast.Sample(v(1.4, 2.1), .12), new ObstacleForecast.Sample(v(1.7, 2.5), .2), new ObstacleForecast.Sample(v(1.8, 3), .3)), .5, T0, T0 + 300_000)};
        boolean bounded = true;
        for (int i = 0; i < 3; i++) {
            double end = i == 2 ? .3 : 1.2, x = 1, y = 2, dt = 1e-4;
            var hold = new ObstacleForecast.Instant();
            for (int k = 0; k * dt < end - 1e-9; k++) {
                kinds[i].atAge((k + .5) * dt, c);
                bounded &= Math.hypot(c.vx, c.vy) <= c.speed + 1e-9;
                x += c.vx * dt; y += c.vy * dt;
            }
            kinds[i].atAge(end, hold);
            err[i] = Math.hypot(hold.x - x, hold.y - y);
        }
        ok(err[0] < 1e-5 && err[1] < 1e-5 && err[2] < 1e-5, "turning, accelerating and sampled forecasts match integrating their velocity");
        ok(bounded, "a forecast never moves faster than the bound the sweep uses");
        kinds[2].atAge(1.3, c);
        ok(c.extra > .3 + .9 && c.speed == 0, "after its samples a forecast stays put and keeps growing");
    }
}
