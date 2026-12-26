package org.frcworldstate.core;

import java.util.Arrays;
import java.util.List;
import java.util.Objects;
import static org.frcworldstate.core.Geometry.*;

/**
 * A timed path to drive. Between two points the jerk is constant, so acceleration is a straight line and
 * position an exact cubic. Immutable and safe to share between threads.
 *
 * <p>Making one checks shapes and sizes only. Whether it may be driven is up to {@link PlanValidationV2}.
 */
public final class MotionPlan {
    public static final int MAX_POINTS = 2000;
    public static final double MAX_SECONDS = 60;
    private static final int STATE = 9;

    private final String planId;
    private final MotionPlanner.RobotModelRef robot;
    private final MotionPlanner.FieldRef field;
    private final long startUs;
    private final List<MotionPoint> points;
    private final List<Integer> goalPoints;
    private final double[] t, force;
    private final double[][] s;
    // Largest speed and turn rate anywhere in each segment, not just at its ends.
    private final double[] speed, turn;
    private final double topSpeed, topTurn;

    /**
     * @param startUs robot time of the first point
     * @param goalPoints index of the point that reaches each goal of the request, in order. The last one is the last point
     */
    public MotionPlan(String planId, MotionPlanner.RobotModelRef robot, MotionPlanner.FieldRef field, long startUs,
            List<MotionPoint> points, List<Integer> goalPoints) {
        this.planId = id(planId); this.robot = Objects.requireNonNull(robot); this.field = Objects.requireNonNull(field);
        this.startUs = time(startUs); this.points = List.copyOf(points); this.goalPoints = List.copyOf(goalPoints);
        int n = this.points.size();
        if (n < 2 || n > MAX_POINTS) throw new IllegalArgumentException("a plan has 2 to " + MAX_POINTS + " points");
        if (this.points.get(0).t() != 0) throw new IllegalArgumentException("plan time starts at zero");
        t = new double[n]; s = new double[n][STATE]; speed = new double[n - 1]; turn = new double[n - 1];
        boolean forces = this.points.get(0).forces() != null;
        force = forces ? new double[8 * n] : null;
        double[] row = new double[8];
        for (int k = 0; k < n; k++) {
            MotionPoint p = this.points.get(k);
            t[k] = p.t();
            if (k > 0 && !(t[k] > t[k - 1])) throw new IllegalArgumentException("plan times must increase");
            if ((p.forces() != null) != forces) throw new IllegalArgumentException("give wheel forces for every point or for none");
            s[k] = new double[] {p.x(), p.y(), p.heading(), p.vx(), p.vy(), p.omega(), p.ax(), p.ay(), p.alpha()};
            if (forces) { p.forces().into(row); System.arraycopy(row, 0, force, 8 * k, 8); }
        }
        if (t[n - 1] > MAX_SECONDS) throw new IllegalArgumentException("a plan lasts at most " + MAX_SECONDS + " s");
        int last = 0;
        for (int g : this.goalPoints) {
            if (g <= last || g >= n) throw new IllegalArgumentException("goal points must increase");
            last = g;
        }
        if (last != n - 1) throw new IllegalArgumentException("a plan ends at its last goal");
        double fast = 0, spin = 0;
        for (int k = 0; k + 1 < n; k++) {
            // Velocity is a quadratic Bezier curve; it can't leave the triangle of its control points.
            double[] a = s[k], b = s[k + 1];
            double h = (t[k + 1] - t[k]) / 2;
            double endX = a[3] + h * (a[6] + b[6]), endY = a[4] + h * (a[7] + b[7]), endW = a[5] + h * (a[8] + b[8]);
            speed[k] = Math.max(Math.hypot(a[3], a[4]), Math.max(Math.hypot(a[3] + a[6] * h, a[4] + a[7] * h), Math.hypot(endX, endY)));
            turn[k] = Math.max(Math.abs(a[5]), Math.max(Math.abs(a[5] + a[8] * h), Math.abs(endW)));
            if (!Double.isFinite(speed[k] + turn[k])) throw new IllegalArgumentException("plan motion is not finite");
            fast = Math.max(fast, speed[k]); spin = Math.max(spin, turn[k]);
        }
        topSpeed = fast; topTurn = spin;
    }

    public String planId() { return planId; }
    public MotionPlanner.RobotModelRef robot() { return robot; }
    public MotionPlanner.FieldRef field() { return field; }
    public long startUs() { return startUs; }
    public long endUs() { return startUs + (long) Math.ceil(durationSec() * 1e6); }
    public double durationSec() { return t[t.length - 1]; }
    public List<MotionPoint> points() { return points; }
    public List<Integer> goalPoints() { return goalPoints; }
    public boolean hasForces() { return force != null; }

    /** One instant of a plan. The drive loop reuses one of these, so following a plan makes no garbage. */
    public static final class Sample {
        public double t, x, y, heading, vx, vy, omega, ax, ay, alpha;
        /** Robot frame, N: front left x, y, front right, back left, back right. Zero when the plan has none. */
        public final double[] force = new double[8];
    }

    /** Index of the segment at this time. */
    int segment(double sec) {
        int n = t.length;
        if (!(sec > 0)) return 0;
        if (sec >= t[n - 1]) return n - 2;
        int i = Arrays.binarySearch(t, sec);
        return Math.min(n - 2, i >= 0 ? i : -i - 2);
    }
    double timeAt(int k) { return t[k]; }
    double segmentSpeed(int k) { return speed[k]; }
    double segmentTurn(int k) { return turn[k]; }
    double topSpeed() { return topSpeed; }
    double topTurn() { return topTurn; }
    /** Fills {@code out}. Times outside the plan give its first or last instant. */
    public Sample sample(double sec, Sample out) {
        double q = !(sec > 0) ? 0 : Math.min(sec, durationSec());
        int k = segment(q);
        motion(k, q - t[k], out);
        out.t = q;
        if (force != null) {
            double u = (q - t[k]) / (t[k + 1] - t[k]);
            for (int i = 0; i < 8; i++) out.force[i] = force[8 * k + i] + u * (force[8 * k + 8 + i] - force[8 * k + i]);
        } else Arrays.fill(out.force, 0);
        return out;
    }
    public Sample sampleAt(long robotUs, Sample out) { return sample((robotUs - startUs) * 1e-6, out); }

    /** State h seconds into segment k. */
    void motion(int k, double h, Sample out) {
        double[] a = s[k], b = s[k + 1];
        double dt = t[k + 1] - t[k], jx = (b[6] - a[6]) / dt, jy = (b[7] - a[7]) / dt, jw = (b[8] - a[8]) / dt;
        out.x = a[0] + h * (a[3] + h * (a[6] / 2 + h * jx / 6));
        out.y = a[1] + h * (a[4] + h * (a[7] / 2 + h * jy / 6));
        out.heading = a[2] + h * (a[5] + h * (a[8] / 2 + h * jw / 6));
        out.vx = a[3] + h * (a[6] + h * jx / 2);
        out.vy = a[4] + h * (a[7] + h * jy / 2);
        out.omega = a[5] + h * (a[8] + h * jw / 2);
        out.ax = a[6] + h * jx; out.ay = a[7] + h * jy; out.alpha = a[8] + h * jw;
    }
}
