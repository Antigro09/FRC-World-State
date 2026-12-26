package org.frcworldstate.core;

import java.util.Arrays;
import static org.frcworldstate.core.Geometry.*;

/**
 * A convex shape: corners counterclockwise, grown by a radius (m). One corner and a radius is a
 * circle, two corners and a radius a capsule, three or more a polygon. Immutable.
 *
 * <p>A robot outline is drawn around the robot's center, an opponent's around its measured center,
 * and a field shape in field coordinates.
 */
public final class Outline {
    public static final int MAX_CORNERS = 32;
    final double[] xy;
    final double radius;
    /** Farthest point from the origin, radius included. Bounds how fast a turning outline sweeps. */
    final double reach;
    /** Circle around everything, for skipping far-away shapes. */
    final double middleX, middleY, size;

    private Outline(double[] xy, double radius) {
        int n = xy.length / 2;
        if (xy.length % 2 != 0 || n < 1 || n > MAX_CORNERS) throw new IllegalArgumentException("an outline has 1 to " + MAX_CORNERS + " corners");
        for (double d : xy) finite(d);
        this.radius = nonnegative(radius);
        if (n < 3 && radius == 0) throw new IllegalArgumentException("an outline needs a size");
        if (n == 2 && Math.hypot(xy[2] - xy[0], xy[3] - xy[1]) < 1e-9) throw new IllegalArgumentException("a capsule needs two different ends");
        if (n >= 3) convex(xy, n);
        this.xy = xy;
        double far = 0, sx = 0, sy = 0, out = 0;
        for (int i = 0; i < xy.length; i += 2) {
            far = Math.max(far, Math.hypot(xy[i], xy[i + 1]));
            sx += xy[i] / n; sy += xy[i + 1] / n;
        }
        for (int i = 0; i < xy.length; i += 2) out = Math.max(out, Math.hypot(xy[i] - sx, xy[i + 1] - sy));
        reach = far + radius; middleX = sx; middleY = sy; size = out + radius;
    }

    private static void convex(double[] p, int n) {
        // Left turns alone also accept a star that winds twice, so the corners must circle once.
        double turned = 0;
        for (int i = 0; i < n; i++) {
            int a = 2 * i, b = 2 * ((i + 1) % n), c = 2 * ((i + 2) % n);
            double ux = p[b] - p[a], uy = p[b + 1] - p[a + 1], vx = p[c] - p[b], vy = p[c + 1] - p[b + 1];
            double cross = ux * vy - uy * vx;
            if (!(cross > 1e-9)) throw new IllegalArgumentException("outline must be convex and counterclockwise");
            turned += Math.atan2(cross, ux * vx + uy * vy);
        }
        if (turned > 2 * Math.PI + 1e-6) throw new IllegalArgumentException("outline crosses itself");
    }

    public static Outline circle(double radiusM) { return new Outline(new double[] {0, 0}, radiusM); }
    public static Outline circle(Vec2 center, double radiusM) { return new Outline(new double[] {center.x(), center.y()}, radiusM); }
    public static Outline capsule(Vec2 a, Vec2 b, double radiusM) { return new Outline(new double[] {a.x(), a.y(), b.x(), b.y()}, radiusM); }
    /** Corners counterclockwise as x, y pairs. */
    public static Outline polygon(double... xy) {
        if (xy.length < 6) throw new IllegalArgumentException("a polygon needs three corners");
        return new Outline(xy.clone(), 0);
    }
    /** A rectangle around the origin, x along the length. */
    public static Outline box(double lengthM, double widthM) {
        double a = lengthM / 2, b = widthM / 2;
        return polygon(a, b, -a, b, -a, -b, a, -b);
    }
    /** The same corners with more radius. */
    public Outline grown(double byM) { return new Outline(xy, radius + nonnegative(byM)); }

    public int corners() { return xy.length / 2; }
    public double x(int corner) { return xy[2 * corner]; }
    public double y(int corner) { return xy[2 * corner + 1]; }
    public double radiusM() { return radius; }
    public double reachM() { return reach; }

    @Override public boolean equals(Object o) { return o instanceof Outline b && radius == b.radius && Arrays.equals(xy, b.xy); }
    @Override public int hashCode() { return 31 * Arrays.hashCode(xy) + Double.hashCode(radius); }
    @Override public String toString() { return "Outline" + Arrays.toString(xy) + "+" + radius; }
}
