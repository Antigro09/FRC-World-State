package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.Set;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.V2Fixtures.*;

/** Conservative advancement against brute force: tiny time steps and separately written distance code. */
public final class SweepTest {
    private SweepTest() {}

    public static void run() {
        int before = checks;
        Random r = new Random(1086);
        String[] names = {"walls", "circles", "capsules", "polygons", "steady opponents", "turning opponents", "accelerating opponents", "forecast samples", "opponents inside contact regions"};
        long steps = 0, brute = 0;
        for (int kind = 0; kind < names.length; kind++) {
            int hits = 0, clear = 0;
            double miss = Double.NEGATIVE_INFINITY, early = Double.NEGATIVE_INFINITY;
            for (int trial = 0; trial < 300; trial++) {
                MotionPlan plan = random(r, 5 + r.nextDouble() * 6, 2 + r.nextDouble() * 4).plan(T0);
                long zero = plan.startUs();
                double end = plan.durationSec(), need = r.nextDouble() * .1;
                Sweep s = new Sweep();
                s.clock(zero);
                Outline shape = null;
                ObstacleForecast f = null;
                List<ContactRegion> contacts = List.of();
                double cx = r.nextDouble() * 14 + 1, cy = r.nextDouble() * 6 + 1;
                switch (kind) {
                    case 0 -> s.against(WALLS);
                    case 1 -> shape = Outline.circle(v(cx, cy), .05 + r.nextDouble());
                    case 2 -> shape = Outline.capsule(v(cx, cy), v(cx + r.nextGaussian(), cy + r.nextGaussian()), .02 + r.nextDouble() * .3);
                    case 3 -> shape = polygon(r, cx, cy);
                    default -> {
                        long captured = zero - r.nextInt(300_000);
                        var base = ObstacleForecast.moving("o", kind % 2 == 0 ? Outline.circle(.3 + r.nextDouble() * .4) : polygon(r, 0, 0), v(cx, cy), v(r.nextGaussian() * 2.5, r.nextGaussian() * 2.5), r.nextDouble() * .1, r.nextDouble(), captured, captured + 5_000_000);
                        if (kind == 5) base = base.turning(r.nextGaussian() * 3, r.nextDouble() * 2);
                        if (kind == 6) base = base.accelerating(v(r.nextGaussian() * 3, r.nextGaussian() * 3), r.nextDouble());
                        if (kind == 7) {
                            List<ObstacleForecast.Sample> q = new ArrayList<>();
                            double x = cx, y = cy;
                            for (int i = 0; i < 12; i++) { q.add(new ObstacleForecast.Sample(v(x, y), i * .02 + r.nextDouble() * .02)); x += r.nextGaussian() * .3; y += r.nextGaussian() * .3; }
                            base = ObstacleForecast.sampled("o", ObstacleForecast.Source.LEARNED, Outline.circle(.5), .1, q, r.nextDouble(), captured, captured + 1_000_000);
                        }
                        if (kind == 8) contacts = List.of(new ContactRegion("c", Set.of("o"), v(cx, cy), r.nextDouble() * 2, .05 + r.nextDouble() * .3, need * r.nextDouble(), zero + r.nextInt(2_000_000)));
                        f = base;
                    }
                }
                if (shape != null) s.against(new StaticShape("s", shape));
                if (f != null) s.against(f, 0);
                double hit = s.first(new PlanValidationV2.PlanMover(plan), 0, end, BUMPER, need, contacts, false, Double.POSITIVE_INFINITY);
                steps += s.steps;
                boolean found = hit < Double.POSITIVE_INFINITY;
                if (found) hits++; else clear++;
                var at = new MotionPlan.Sample();
                double to = found ? hit : end;
                int n = (int) Math.ceil(to / .0005) + 1;
                for (int i = 0; i <= n; i++) {
                    double t = to * i / n;
                    plan.sample(t, at);
                    double want = need;
                    for (ContactRegion c : contacts) if (t < (c.validUntilUs() - zero) * 1e-6) want = Math.min(want, c.needed(need, at.x, at.y));
                    double gap = gap(at, shape, f, zero + t * 1e6);
                    // Up to the reported time nothing may be closer than allowed, beyond the 1 mm accuracy.
                    if (!found || t < hit) miss = Math.max(miss, want - gap);
                    else early = Math.max(early, gap - want);
                    brute++;
                }
            }
            ok(hits > 15 && clear > 15, names[kind] + ": tested both " + hits + " hits and " + clear + " clear runs");
            ok(miss <= Sweep.SLACK + 1e-9, names[kind] + ": nothing missed (worst " + mm(miss) + " mm too close, 1 allowed)");
            ok(early <= 1e-9, names[kind] + ": every hit is real");
        }
        System.out.println("  " + 300 * names.length + " runs, " + steps / (300 * names.length) + " steps each on average against " + brute / (300 * names.length) + " brute-force samples");
        tunneling();
        contactAndLeaving();
        afterForecast();
        System.out.println("SweepTest: " + (checks - before) + " checks passed");
    }

    /** A thin fast obstacle that sits between two 20 ms samples. */
    private static void tunneling() {
        MotionPlan still = new MotionPlan("s", ROBOT, FIELD, T0, List.of(new MotionPoint(0, 5, 4, 0, 0, 0, 0, 0, 0, 0, null), new MotionPoint(1, 5, 4, 0, 0, 0, 0, 0, 0, 0, null)), List.of(1));
        var dart = ObstacleForecast.moving("dart", Outline.circle(.01), v(-20, 4.3), v(60, 0), 0, 0, T0, T0 + 1_000_000);
        var s = new Sweep();
        s.clock(T0); s.against(dart, 0);
        double hit = s.first(new PlanValidationV2.PlanMover(still), 0, 1, BUMPER, 0, List.of(), false, Double.POSITIVE_INFINITY);
        ok(Math.abs(hit - (24.55 - .01) / 60) < 1e-3, "a 60 m/s dart is caught where it touches, " + Math.round(hit * 1e4) / 10.0 + " ms");
    }

    private static void contactAndLeaving() {
        // Parked 1 cm over the wall line by pose error, driving away, then driving in.
        var s = new Sweep();
        s.clock(T0); s.against(WALLS);
        double away = s.first(new PlanValidationV2.PlanMover(line(.44, 4, 0, 0, 6, .2, 0).plan(T0)), 0, .5, BUMPER, .005, List.of(), true, Double.POSITIVE_INFINITY);
        double in = s.first(new PlanValidationV2.PlanMover(line(.44, 4, 0, Math.PI, 6, .2, 0).plan(T0)), 0, .5, BUMPER, .005, List.of(), true, Double.POSITIVE_INFINITY);
        double strict = s.first(new PlanValidationV2.PlanMover(line(.44, 4, 0, 0, 6, .2, 0).plan(T0)), 0, .5, BUMPER, .005, List.of(), false, Double.POSITIVE_INFINITY);
        ok(away == Double.POSITIVE_INFINITY && in < .1 && strict == 0, "a robot touching a wall may leave it but not press into it");
    }

    /** Once a forecast has run out the opponent may do anything its top speed allows, turning round included. */
    private static void afterForecast() {
        Random r = new Random(254);
        double outside = 0, miss = Double.NEGATIVE_INFINITY;
        int hits = 0;
        for (int trial = 0; trial < 600; trial++) {
            double cx = 3 + r.nextDouble() * 10, cy = 2 + r.nextDouble() * 4, valid = .05 + r.nextDouble() * .4, top = 4.5;
            var f = ObstacleForecast.moving("o", Outline.circle(.6), v(cx, cy), v(r.nextGaussian() * 1.5, r.nextGaussian() * 1.5), .02, .1, T0, T0 + (long) (valid * 1e6));
            if (trial % 3 == 1) f = f.turning(r.nextGaussian() * 4, 1);
            if (trial % 3 == 2) f = f.accelerating(v(r.nextGaussian() * 3, r.nextGaussian() * 3), 1);
            var end = new ObstacleForecast.Instant();
            f.atAge(valid, end);
            MotionPlan plan = random(r, 8, 4).plan(T0);
            var s = new Sweep();
            s.clock(T0); s.against(f, top);
            var path = new PlanValidationV2.PlanMover(plan);
            double a = r.nextDouble() * 6.3, x = end.x, y = end.y;
            for (double t = valid; t < Math.min(1.5, plan.durationSec()); t += .01) {
                path.at(t);
                var here = new MotionPlan.Sample();
                plan.sample(t, here);
                double real = gap(here.x, here.y, here.heading, BUMPER, Outline.circle(v(x, y), .6), null, 0);
                // Overlap depth is measured differently by the reference, so compare only clear moments.
                if (real > .01) outside = Math.max(outside, s.gap(path, t, BUMPER) - real);
                x += top * .01 * Math.cos(a); y += top * .01 * Math.sin(a);
            }
            // And the search must not step over the growing circle.
            double to = Math.min(1.5, plan.durationSec()), hit = s.first(path, 0, to, BUMPER, .02, List.of(), false, Double.POSITIVE_INFINITY);
            boolean found = hit < Double.POSITIVE_INFINITY;
            if (found) hits++;
            for (int i = 0; i < 1000 && hit > 0; i++) {
                double t = (found ? hit : to) * i / 1000;
                path.at(t);
                miss = Math.max(miss, .02 - s.gap(path, t, BUMPER));
            }
        }
        ok(outside < 1e-9, "an opponent that turns round when its forecast ends is still inside its circle");
        ok(hits > 50 && hits < 550 && miss <= Sweep.SLACK + 1e-9, "the growing circle isn't stepped over (" + hits + " hits in 600)");
    }

    static Outline polygon(Random r, double cx, double cy) {
        int n = 3 + r.nextInt(5);
        double[] p = new double[2 * n];
        double turn = r.nextDouble() * 6, wide = .2 + r.nextDouble() * .8, tall = .1 + r.nextDouble() * .6;
        for (int i = 0; i < n; i++) {
            // Points around a turned ellipse are always convex.
            double a = 2 * Math.PI * (i + .3 * r.nextDouble()) / n, x = wide * Math.cos(a), y = tall * Math.sin(a);
            p[2 * i] = cx + x * Math.cos(turn) - y * Math.sin(turn); p[2 * i + 1] = cy + x * Math.sin(turn) + y * Math.cos(turn);
        }
        return Outline.polygon(p);
    }

    // Reference distance: everything in field coordinates, segment against segment, inside test by winding.
    static double gap(MotionPlan.Sample s, Outline shape, ObstacleForecast f, double robotUs) {
        return gap(s.x, s.y, s.heading, BUMPER, shape, f, robotUs);
    }
    static double gap(double x, double y, double h, Outline bumper, Outline shape, ObstacleForecast f, double robotUs) {
        double[][] a = new double[bumper.corners()][];
        for (int i = 0; i < a.length; i++) a[i] = new double[] {x + bumper.x(i) * Math.cos(h) - bumper.y(i) * Math.sin(h), y + bumper.x(i) * Math.sin(h) + bumper.y(i) * Math.cos(h)};
        if (shape == null && f == null) {
            double g = 1e9;
            for (double[] c : a) g = Math.min(g, Math.min(Math.min(c[0], 16 - c[0]), Math.min(c[1], 8 - c[1])));
            return g;
        }
        Outline o = f == null ? shape : f.outline();
        double ox = 0, oy = 0, extra = o.radiusM();
        if (f != null) { var c = new ObstacleForecast.Instant(); f.atAge((robotUs - f.capturedUs()) * 1e-6, c); ox = c.x; oy = c.y; extra += c.extra; }
        double[][] b = new double[o.corners()][];
        for (int i = 0; i < b.length; i++) b[i] = new double[] {o.x(i) + ox, o.y(i) + oy};
        double d = 1e9;
        for (int i = 0; i < a.length; i++) for (int j = 0; j < b.length; j++) d = Math.min(d, segments(a[i], a[(i + 1) % a.length], b[j], b[(j + 1) % b.length]));
        if (inside(b[0], a) || b.length > 2 && inside(a[0], b)) d = 0;
        return d - extra;
    }
    private static boolean inside(double[] p, double[][] poly) {
        for (int i = 0; i < poly.length; i++) {
            double[] a = poly[i], b = poly[(i + 1) % poly.length];
            if ((b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]) < 0) return false;
        }
        return true;
    }
    private static double segments(double[] a, double[] b, double[] c, double[] d) {
        if (side(a, b, c) * side(a, b, d) < 0 && side(c, d, a) * side(c, d, b) < 0) return 0;
        return Math.min(Math.min(point(a, c, d), point(b, c, d)), Math.min(point(c, a, b), point(d, a, b)));
    }
    private static double side(double[] a, double[] b, double[] p) { return (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]); }
    private static double point(double[] p, double[] a, double[] b) {
        double x = b[0] - a[0], y = b[1] - a[1], l = x * x + y * y, u = l == 0 ? 0 : Math.max(0, Math.min(1, ((p[0] - a[0]) * x + (p[1] - a[1]) * y) / l));
        return Math.hypot(p[0] - a[0] - u * x, p[1] - a[1] - u * y);
    }
    private static double mm(double m) { return Math.round(m * 1e5) / 100.0; }
}
