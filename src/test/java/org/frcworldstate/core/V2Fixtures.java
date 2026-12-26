package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Random;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;

/** Shared pieces for the version 2 suites. The robot numbers are made up for tests, not measured. */
final class V2Fixtures {
    private V2Fixtures() {}
    static int checks;

    static void ok(boolean pass, String what) {
        if (!pass) throw new AssertionError(what);
        checks++;
        System.out.println("  ok  " + what);
    }
    static void refuses(String what, Runnable r) {
        try { r.run(); } catch (IllegalArgumentException | NullPointerException | IllegalStateException e) { ok(true, "refuses " + what); return; }
        throw new AssertionError("accepted " + what);
    }

    static final FieldIdentity FIELD_ID = new FieldIdentity("2026", "test", "1");
    static final FieldRef FIELD = new FieldRef(FIELD_ID, Frame.BLUE_CORNER_2026, "field-a");
    static final PlannerBackend.Bounds WALLS = new PlannerBackend.Bounds(0, 0, 16, 8);
    static final RobotModelRef ROBOT = new RobotModelRef("practice", "robot-a");
    static final Outline BUMPER = Outline.box(.9, .9);
    static final PlanValidationV2.Limits LIMITS = new PlanValidationV2.Limits(ROBOT, BUMPER, Map.of("intake", Outline.polygon(.75, .45, -.45, .45, -.45, -.45, .75, -.45)),
            4.5, 8, 7, 10, 40, 30, 60, 200);
    static final PlanValidationV2.Tolerances TOL = PlanValidationV2.Tolerances.DEFAULT;
    static final long T0 = 1_000_000;

    static Pose2 pose(double x, double y, double h) { return new Pose2(new Vec2(x, y), h); }
    static Vec2 v(double x, double y) { return new Vec2(x, y); }

    /** Builds points by exact integration, so neighbors always join. */
    static final class Path {
        final List<MotionPoint> points = new ArrayList<>();
        private double t, x, y, h, vx, vy, w, ax, ay, al;
        Path(double x, double y, double h, double vx, double vy, double w) { this.x = x; this.y = y; this.h = h; this.vx = vx; this.vy = vy; this.w = w; }
        Path accelerating(double ax, double ay, double al) { this.ax = ax; this.ay = ay; this.al = al; return this; }
        private void add() { points.add(new MotionPoint(t, x, y, h, vx, vy, w, ax, ay, al, null)); }
        /** Moves the acceleration in a straight line to a new value over dt. */
        Path to(double dt, double nx, double ny, double nl) {
            if (points.isEmpty()) add();
            double jx = (nx - ax) / dt, jy = (ny - ay) / dt, jl = (nl - al) / dt;
            x += dt * (vx + dt * (ax / 2 + dt * jx / 6)); y += dt * (vy + dt * (ay / 2 + dt * jy / 6)); h += dt * (w + dt * (al / 2 + dt * jl / 6));
            vx += dt * (ax + nx) / 2; vy += dt * (ay + ny) / 2; w += dt * (al + nl) / 2;
            ax = nx; ay = ny; al = nl; t += dt; add();
            return this;
        }
        MotionPoint last() { return points.get(points.size() - 1); }
        MotionPlan plan(long startUs) { return plan("plan", startUs); }
        MotionPlan plan(String id, long startUs) { return new MotionPlan(id, ROBOT, FIELD, startUs, points, List.of(points.size() - 1)); }
    }
    /** Rest to rest along an angle: speed up, cruise, slow down. */
    static Path line(double x, double y, double h, double angle, double a, double fullSec, double cruiseSec) {
        double cx = Math.cos(angle) * a, cy = Math.sin(angle) * a, j = .05;
        Path p = new Path(x, y, h, 0, 0, 0).to(j, cx, cy, 0).to(fullSec, cx, cy, 0).to(j, 0, 0, 0);
        if (cruiseSec > 0) p.to(cruiseSec, 0, 0, 0);
        return p.to(j, -cx, -cy, 0).to(fullSec, -cx, -cy, 0).to(j, 0, 0, 0);
    }
    static Path random(Random r, double x, double y) {
        Path p = new Path(x, y, r.nextDouble() * 6, r.nextGaussian() * 2, r.nextGaussian() * 2, r.nextGaussian() * 3);
        p.accelerating(r.nextGaussian() * 4, r.nextGaussian() * 4, r.nextGaussian() * 8);
        int n = 4 + r.nextInt(8);
        for (int i = 0; i < n; i++) p.to(.05 + r.nextDouble() * .25, r.nextGaussian() * 4, r.nextGaussian() * 4, r.nextGaussian() * 8);
        return p;
    }

    static Scene scene(long snapshot, List<StaticShape> shapes, List<ObstacleForecast> moving, List<ContactRegion> contacts, long observedUs) {
        return new Scene(1, snapshot, 1, FIELD, WALLS, shapes, moving, contacts, observedUs);
    }
    static Scene empty(long observedUs) { return scene(1, List.of(), List.of(), List.of(), observedUs); }
    static Scene moving(long observedUs, ObstacleForecast... f) { return scene(1, List.of(), List.of(f), List.of(), observedUs); }
    static Ids ids(String request) { return new Ids(request, "task", 1, 1, 1); }
    static PlannerBackend.SearchBudget budget(double ms) { return new PlannerBackend.SearchBudget(System.nanoTime(), (long) (ms * 1e6)); }
    static PlanRequest request(StartState start, Scene scene, Goal... goals) {
        return new PlanRequest(new Ids("r1", "task", scene.epoch(), scene.snapshotId(), scene.obstacleMapVersion()), ROBOT, start, List.of(goals), scene, null, T0, T0 + 1_000_000, budget(500), () -> false);
    }
    static StartState startOf(MotionPlan p) {
        MotionPoint a = p.points().get(0);
        return new StartState(a.pose(), a.velocity(), v(a.ax(), a.ay()), a.alpha(), true, p.startUs());
    }
    static Goal endOf(MotionPlan p) {
        MotionPoint a = p.points().get(p.points().size() - 1);
        return Goal.stopAt(a.pose()).with(EndSpeed.exactly(a.velocity()));
    }
    static PlanResult solved(PlanRequest q, MotionPlan p) { return PlanResult.solved(q.ids(), p, Quality.CONVERGED, 99, "grip", 1000); }
}
