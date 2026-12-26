package org.frcworldstate.core;

import java.util.List;

/**
 * Finds when a moving robot outline comes too close to something, by conservative advancement: measure the
 * gap, work out the soonest it could be used up at the fastest either side can move, jump there, repeat.
 * Nothing slips between two steps. Buffers are reused, so keep one instance per thread.
 */
final class Sweep {
    /** Robot motion. {@code at} fills in the pose and bounds that hold from then until {@code until}. */
    abstract static class Mover {
        double x, y, heading, speed, turn, until;
        abstract void at(double t);
    }

    /** Guaranteed accuracy, m: a clearance may be missed by at most this much. */
    static final double SLACK = .001;
    /** Gaps beyond this are only bounded from below, which is all the search needs. */
    private static final double FAR = 1;

    private final double[] other = new double[2 * Outline.MAX_CORNERS];
    private final ObstacleForecast.Instant where = new ObstacleForecast.Instant();
    private double cos, sin;
    int steps, maxSteps = Integer.MAX_VALUE;
    /** Deepest overlap a leaving robot may start with, m. */
    double deepest = Double.POSITIVE_INFINITY;
    /** Whether {@code closest} must be the real gap even when it's far. Costs time. */
    boolean exact;
    /** Smallest gap measured by the last search, and when. */
    double closest, closestAt;
    boolean gaveUp;

    // What the current search runs against. Exactly one of walls, shape, forecast is set.
    private PlannerBackend.Bounds walls;
    private Outline shape;
    private ObstacleForecast forecast;
    private String id;
    private long zeroUs;
    private double expiredGrowth;

    void against(PlannerBackend.Bounds b) { walls = b; shape = null; forecast = null; id = MotionPlanner.ContactRegion.WALLS; }
    void against(MotionPlanner.StaticShape s) { walls = null; shape = s.outline(); forecast = null; id = s.id(); }
    /**
     * @param zeroUs robot time at which the robot motion's t is 0
     * @param expiredGrowth growth once the forecast has run out, m/s. The center then stays where the forecast
     *        ended, since an opponent may turn round as well as drive on. 0 trusts the forecast for as long as asked
     */
    void against(ObstacleForecast f, double expiredGrowth) { walls = null; shape = f.outline(); forecast = f; id = f.id(); this.expiredGrowth = expiredGrowth; }
    void clock(long zeroUs) { this.zeroUs = zeroUs; }

    /**
     * First time in [from, to] with less than {@code usual} clearance, or infinity. When {@code leaving} is set a
     * robot that starts closer than that, such as one parked on a wall, may stay as close but no closer.
     *
     * @param maxStep longest jump, s. Smaller finds the smallest gap more exactly
     */
    double first(Mover m, double from, double to, Outline robot, double usual, List<MotionPlanner.ContactRegion> contacts,
            boolean leaving, double maxStep) {
        closest = Double.POSITIVE_INFINITY; closestAt = from;
        double floor = Double.POSITIVE_INFINITY, t = from;
        boolean begun = false;
        while (true) {
            if (++steps > maxSteps) { gaveUp = true; return t; }
            m.at(t);
            double end = Math.min(to, m.until), rate = m.speed + m.turn * robot.reach;
            double need = usual, slope = 0;
            for (int i = 0; i < contacts.size(); i++) {
                MotionPlanner.ContactRegion c = contacts.get(i);
                if (!c.with().contains(id)) continue;
                double expires = (c.validUntilUs() - zeroUs) * 1e-6;
                if (t >= expires) continue;
                end = Math.min(end, expires);
                need = Math.min(need, c.needed(usual, m.x, m.y));
                slope = Math.max(slope, c.slope(usual));
            }
            rate += slope * m.speed;
            double gap = gap(m, t, robot);
            if (forecast != null) {
                double age = (zeroUs - forecast.capturedUs()) * 1e-6 + t;
                rate += where.speed + where.growth + expiredGrowth;
                // A forecast read before its capture stands still, so its bounds hold there too.
                end = Math.min(end, t + Math.max(0, where.until - Math.max(0, age)));
            }
            if (gap < closest) { closest = gap; closestAt = t; }
            if (!begun) { begun = true; if (leaving && gap < need && gap >= -deepest) floor = gap; }
            double spare = gap - Math.min(need, floor);
            if (!(spare >= -SLACK / 2)) return t;
            if (t >= to) return Double.POSITIVE_INFINITY;
            double next = Math.min(end, t + Math.min(maxStep, (spare + SLACK) / rate));
            // A nanosecond of progress even when rounding puts the end of a segment on t itself.
            t = Math.min(to, Math.max(next, t + 1e-9));
        }
    }

    /** Gap at one instant, or a lower bound on it when far. Negative means overlap, by about that depth. */
    double gap(Mover m, double t, Outline robot) {
        cos = Math.cos(m.heading); sin = Math.sin(m.heading);
        if (walls != null) return wallGap(m, robot);
        double ox = 0, oy = 0, extra = 0;
        if (forecast != null) {
            double age = (zeroUs - forecast.capturedUs()) * 1e-6 + t;
            double valid = (forecast.validUntilUs() - forecast.capturedUs()) * 1e-6, late = expiredGrowth > 0 ? Math.max(0, age - valid) : 0;
            forecast.atAge(late > 0 ? valid : age, where);
            ox = where.x; oy = where.y; extra = where.extra;
            if (late > 0) {
                extra += (where.growth + Math.max(expiredGrowth, Math.hypot(where.vx, where.vy))) * late;
                where.until = Double.POSITIVE_INFINITY;
            }
        }
        return between(robot, m.x, m.y, shape, ox, oy, extra);
    }

    private double wallGap(Mover m, Outline robot) {
        double gap = Double.POSITIVE_INFINITY;
        double[] p = robot.xy;
        for (int i = 0; i < p.length; i += 2) {
            double x = m.x + cos * p[i] - sin * p[i + 1], y = m.y + sin * p[i] + cos * p[i + 1];
            gap = Math.min(gap, Math.min(Math.min(x - walls.minXM(), walls.maxXM() - x), Math.min(y - walls.minYM(), walls.maxYM() - y)));
        }
        return gap - robot.radius;
    }

    private double between(Outline robot, double x, double y, Outline o, double ox, double oy, double extra) {
        double dx = o.middleX + ox - x, dy = o.middleY + oy - y;
        double bound = Math.hypot(dx, dy) - robot.reach - o.size - extra;
        if (bound > FAR && (!exact || bound >= closest)) return bound;
        // Turn the other shape into robot coordinates: usually fewer corners to move, and no copy of ours.
        int n = o.xy.length;
        for (int i = 0; i < n; i += 2) {
            double px = o.xy[i] + ox - x, py = o.xy[i + 1] + oy - y;
            other[i] = cos * px + sin * py; other[i + 1] = -sin * px + cos * py;
        }
        double apart = split(robot.xy, robot.xy.length, other, n);
        if (n > 2) apart = Math.max(apart, split(other, n, robot.xy, robot.xy.length));
        // No edge separates them, so they overlap and the best edge says by how much.
        if (apart <= 0) return apart - robot.radius - o.radius - extra;
        return Math.sqrt(Math.min(corners(robot.xy, robot.xy.length, other, n), corners(other, n, robot.xy, robot.xy.length))) - robot.radius - o.radius - extra;
    }

    /** Best separation along the edge normals of p. Zero or less from both sides means overlap. */
    private static double split(double[] p, int n, double[] q, int m) {
        if (n == 2) return Double.NEGATIVE_INFINITY;
        double best = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < n; i += 2) {
            int j = i + 2 == n ? 0 : i + 2;
            double ex = p[j] - p[i], ey = p[j + 1] - p[i + 1], length = Math.hypot(ex, ey), low = Double.POSITIVE_INFINITY;
            for (int k = 0; k < m; k += 2) low = Math.min(low, (q[k] - p[i]) * ey - (q[k + 1] - p[i + 1]) * ex);
            best = Math.max(best, low / length);
        }
        return best;
    }

    /** Smallest squared distance from a corner of q to an edge of p. */
    private static double corners(double[] p, int n, double[] q, int m) {
        double best = Double.POSITIVE_INFINITY;
        for (int i = 0; i < n; i += 2) {
            int j = i + 2 == n ? 0 : i + 2;
            double ex = p[j] - p[i], ey = p[j + 1] - p[i + 1], l2 = ex * ex + ey * ey;
            for (int k = 0; k < m; k += 2) {
                double dx = q[k] - p[i], dy = q[k + 1] - p[i + 1];
                double u = l2 == 0 ? 0 : (dx * ex + dy * ey) / l2;
                u = u < 0 ? 0 : u > 1 ? 1 : u;
                double a = dx - u * ex, b = dy - u * ey;
                best = Math.min(best, a * a + b * b);
            }
        }
        return best;
    }
}
