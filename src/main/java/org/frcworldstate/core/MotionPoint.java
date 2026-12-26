package org.frcworldstate.core;

import static org.frcworldstate.core.Geometry.*;

/**
 * One planned instant, field frame, {@code t} seconds after the plan starts. The heading keeps counting
 * past half a turn (it's not wrapped like {@link Geometry.Pose2}), so a plan never contains a jump.
 *
 * @param forces what each wheel pushes with, or null when the planner doesn't know. Give them for every
 *        point of a plan or for none
 */
public record MotionPoint(double t, double x, double y, double heading, double vx, double vy, double omega,
        double ax, double ay, double alpha, Forces forces) {
    /** Push of each wheel on the robot in N, robot frame: x forward, y left. Named so the order can't get mixed up. */
    public record Forces(double frontLeftX, double frontLeftY, double frontRightX, double frontRightY,
            double backLeftX, double backLeftY, double backRightX, double backRightY) {
        public Forces {
            finite(frontLeftX); finite(frontLeftY); finite(frontRightX); finite(frontRightY);
            finite(backLeftX); finite(backLeftY); finite(backRightX); finite(backRightY);
        }
        public double sumX() { return frontLeftX + frontRightX + backLeftX + backRightX; }
        public double sumY() { return frontLeftY + frontRightY + backLeftY + backRightY; }
        public double largest() {
            return Math.max(Math.max(Math.hypot(frontLeftX, frontLeftY), Math.hypot(frontRightX, frontRightY)),
                    Math.max(Math.hypot(backLeftX, backLeftY), Math.hypot(backRightX, backRightY)));
        }
        void into(double[] out) {
            out[0] = frontLeftX; out[1] = frontLeftY; out[2] = frontRightX; out[3] = frontRightY;
            out[4] = backLeftX; out[5] = backLeftY; out[6] = backRightX; out[7] = backRightY;
        }
    }
    public MotionPoint {
        nonnegative(t); finite(x); finite(y); finite(heading); finite(vx); finite(vy); finite(omega);
        finite(ax); finite(ay); finite(alpha);
    }
    public Pose2 pose() { return new Pose2(new Vec2(x, y), heading); }
    public Velocity2 velocity() { return new Velocity2(new Vec2(vx, vy), omega); }
}
