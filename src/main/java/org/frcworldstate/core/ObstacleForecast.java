package org.frcworldstate.core;

import java.util.List;
import java.util.Objects;
import static org.frcworldstate.core.Geometry.*;

/**
 * Where one opponent was measured and where it could be after that. Ages count from {@code capturedUs},
 * the moment the camera saw it, not from when the message arrived.
 *
 * <p>At age {@code a} the opponent is inside its outline, moved along the forecast and grown by
 * {@code uncertaintyM + growthMps * a}. The outline is the opponent's real size only; the planner adds
 * our robot's size once. The outline doesn't turn, so use a circle around the corners for a robot that
 * can spin.
 *
 * @param velocityMps field-relative velocity when measured
 * @param accelerationMps2 held for {@code maneuverSec}, then the velocity stays constant
 * @param turnRateRadPerSec how fast the direction of travel turns, held for {@code maneuverSec}. Give
 *        this or an acceleration, not both: a turn already is an acceleration
 * @param uncertaintyM position error when measured
 * @param growthMps how fast that error grows
 * @param stepSec spacing of {@code samples}, or 0 without samples
 * @param samples optional forecast, evenly spaced, the first one at {@code capturedUs}. It replaces
 *        velocity, acceleration and turn rate, and each sample has its own uncertainty
 * @param validUntilUs last moment the forecast claims anything. The opponent is still there afterwards
 */
public record ObstacleForecast(String id, Source source, Outline outline, Vec2 centerM, Vec2 velocityMps,
        Vec2 accelerationMps2, double turnRateRadPerSec, double maneuverSec, double uncertaintyM, double growthMps,
        double stepSec, List<Sample> samples, long capturedUs, long validUntilUs) {
    /** LEARNED means a model made it. It may move an obstacle, never remove one. */
    public enum Source { MEASURED, LEARNED }
    public record Sample(Vec2 centerM, double uncertaintyM) {
        public Sample { Objects.requireNonNull(centerM); nonnegative(uncertaintyM); }
    }
    public static final int MAX_SAMPLES = 64;
    /** Longest forecast anyone may claim. */
    public static final long MAX_LIFE_US = 10_000_000;
    private static final Vec2 ZERO = new Vec2(0, 0);

    public ObstacleForecast {
        Geometry.id(id); Objects.requireNonNull(source); Objects.requireNonNull(outline); Objects.requireNonNull(centerM);
        Objects.requireNonNull(velocityMps); Objects.requireNonNull(accelerationMps2); finite(turnRateRadPerSec);
        nonnegative(maneuverSec); nonnegative(uncertaintyM); nonnegative(growthMps); nonnegative(stepSec);
        time(capturedUs); time(validUntilUs);
        if (validUntilUs <= capturedUs || validUntilUs - capturedUs > MAX_LIFE_US) throw new IllegalArgumentException("forecast " + id + " must last more than 0 and at most 10 s");
        if (turnRateRadPerSec != 0 && accelerationMps2.norm() != 0) throw new IllegalArgumentException("forecast " + id + " has both a turn rate and an acceleration");
        samples = List.copyOf(samples);
        if (samples.isEmpty()) {
            if (stepSec != 0) throw new IllegalArgumentException("a step needs samples");
        } else {
            if (samples.size() < 2 || samples.size() > MAX_SAMPLES || stepSec < 1e-3) throw new IllegalArgumentException("forecast " + id + " needs 2 to " + MAX_SAMPLES + " samples at least 1 ms apart");
            if (turnRateRadPerSec != 0 || accelerationMps2.norm() != 0) throw new IllegalArgumentException("samples replace acceleration and turn rate");
            if (samples.get(0).centerM().subtract(centerM).norm() > 1e-6) throw new IllegalArgumentException("the first sample is the measured center");
            // Past its samples a forecast knows nothing, so it can't claim to be valid there.
            if (validUntilUs - capturedUs > Math.round((samples.size() - 1) * stepSec * 1e6)) throw new IllegalArgumentException("forecast " + id + " outlives its samples");
        }
    }

    /** Constant velocity. */
    public static ObstacleForecast moving(String id, Outline outline, Vec2 center, Vec2 velocity, double uncertaintyM,
            double growthMps, long capturedUs, long validUntilUs) {
        return new ObstacleForecast(id, Source.MEASURED, outline, center, velocity, ZERO, 0, 0, uncertaintyM, growthMps, 0, List.of(), capturedUs, validUntilUs);
    }
    /** Velocity not known: everywhere it could have driven at its top speed. */
    public static ObstacleForecast anywhere(String id, Outline outline, Vec2 center, double uncertaintyM,
            double topSpeedMps, long capturedUs, long validUntilUs) {
        return moving(id, outline, center, ZERO, uncertaintyM, topSpeedMps, capturedUs, validUntilUs);
    }
    /** A model's forecast. {@code growthMps} applies after the last sample. */
    public static ObstacleForecast sampled(String id, Source source, Outline outline, double stepSec, List<Sample> samples,
            double growthMps, long capturedUs, long validUntilUs) {
        if (samples.size() < 2 || !(stepSec > 0)) throw new IllegalArgumentException("a sampled forecast needs two samples and a step");
        Vec2 first = samples.get(0).centerM();
        return new ObstacleForecast(id, source, outline, first, samples.get(1).centerM().subtract(first).scale(1 / stepSec), ZERO, 0, 0,
                samples.get(0).uncertaintyM(), growthMps, stepSec, samples, capturedUs, validUntilUs);
    }
    public ObstacleForecast accelerating(Vec2 accelerationMps2, double forSec) {
        return new ObstacleForecast(id, source, outline, centerM, velocityMps, accelerationMps2, 0, forSec, uncertaintyM, growthMps, 0, List.of(), capturedUs, validUntilUs);
    }
    public ObstacleForecast turning(double radPerSec, double forSec) {
        return new ObstacleForecast(id, source, outline, centerM, velocityMps, ZERO, radPerSec, forSec, uncertaintyM, growthMps, 0, List.of(), capturedUs, validUntilUs);
    }

    /** One instant of a forecast. Reused by the caller, so reading a forecast makes no garbage. */
    public static final class Instant {
        public double x, y, vx, vy;
        /** Add this to the outline's radius, m. */
        public double extra;
        // Until this age the center moves no faster than speed and extra grows no faster than growth.
        double until, speed, growth;
    }

    public double ageSec(long robotUs) { return (robotUs - capturedUs) * 1e-6; }
    /** Fills {@code out} for a robot time. Before the capture it reports the measurement. */
    public void at(long robotUs, Instant out) { atAge(ageSec(robotUs), out); }

    public void atAge(double ageSec, Instant out) {
        double a = Math.max(0, ageSec);
        if (!samples.isEmpty()) { sampled(a, out); return; }
        double vx = velocityMps.x(), vy = velocityMps.y();
        double m = Math.min(a, maneuverSec), rest = a - m;
        out.extra = uncertaintyM + growthMps * a;
        out.growth = growthMps;
        out.until = Double.POSITIVE_INFINITY;
        if (Math.abs(turnRateRadPerSec) > 1e-6) {
            // Integral of a velocity that turns at a constant rate.
            double w = turnRateRadPerSec, c = Math.cos(w * m), s = Math.sin(w * m);
            out.vx = vx * c - vy * s; out.vy = vx * s + vy * c;
            out.x = centerM.x() + (vx * s - vy * (1 - c)) / w + out.vx * rest;
            out.y = centerM.y() + (vx * (1 - c) + vy * s) / w + out.vy * rest;
            out.speed = Math.hypot(vx, vy);
            return;
        }
        double ax = accelerationMps2.x(), ay = accelerationMps2.y();
        out.vx = vx + ax * m; out.vy = vy + ay * m;
        out.x = centerM.x() + (vx + ax * m / 2) * m + out.vx * rest;
        out.y = centerM.y() + (vy + ay * m / 2) * m + out.vy * rest;
        out.speed = Math.hypot(out.vx, out.vy);
        if (a < maneuverSec && (ax != 0 || ay != 0)) {
            // A straight line in velocity space is longest at one of its ends.
            double h = Math.min(maneuverSec - a, .1);
            out.until = a + h;
            out.speed = Math.max(out.speed, Math.hypot(out.vx + ax * h, out.vy + ay * h));
        }
    }

    /** Cubics through the samples, so the speed never jumps. Velocities are central differences. */
    private void sampled(double a, Instant out) {
        int n = samples.size();
        double q = a / stepSec;
        if (q >= n - 1) {
            Sample last = samples.get(n - 1), before = samples.get(n - 2);
            double end = (n - 1) * stepSec;
            out.x = last.centerM().x(); out.y = last.centerM().y(); out.vx = out.vy = out.speed = 0;
            out.growth = Math.max(growthMps, (last.uncertaintyM() - before.uncertaintyM()) / stepSec);
            out.extra = last.uncertaintyM() + out.growth * (a - end);
            out.until = Double.POSITIVE_INFINITY;
            return;
        }
        int i = (int) q;
        double u = q - i, h = stepSec;
        Vec2 p = samples.get(i).centerM(), r = samples.get(i + 1).centerM();
        double px = slope(i, true), py = slope(i, false), rx = slope(i + 1, true), ry = slope(i + 1, false);
        double dx = r.x() - p.x(), dy = r.y() - p.y();
        double b = u * u * (3 - 2 * u), c = h * u * (1 - u) * (1 - u), d = -h * u * u * (1 - u);
        double db = 6 * u * (1 - u) / h, dc = (1 - u) * (1 - 3 * u), dd = u * (3 * u - 2);
        out.x = p.x() + b * dx + c * px + d * rx; out.y = p.y() + b * dy + c * py + d * ry;
        out.vx = db * dx + dc * px + dd * rx; out.vy = db * dy + dc * py + dd * ry;
        double from = samples.get(i).uncertaintyM(), to = samples.get(i + 1).uncertaintyM();
        out.extra = from + u * (to - from);
        out.growth = Math.max(0, (to - from) / h);
        out.until = (i + 1) * h;
        // The velocity is a quadratic Bezier curve and stays inside the triangle of its control points.
        double mx = 3 * dx / h - px - rx, my = 3 * dy / h - py - ry;
        out.speed = Math.max(Math.hypot(px, py), Math.max(Math.hypot(rx, ry), Math.hypot(mx, my)));
    }
    private double slope(int i, boolean x) {
        int a = Math.max(0, i - 1), b = Math.min(samples.size() - 1, i + 1);
        Vec2 p = samples.get(a).centerM(), q = samples.get(b).centerM();
        return ((x ? q.x() : q.y()) - (x ? p.x() : p.y())) / ((b - a) * stepSec);
    }
}
