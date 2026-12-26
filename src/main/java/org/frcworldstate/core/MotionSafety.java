package org.frcworldstate.core;

import java.util.Objects;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.PlanValidationV2.BrakeMover;
import static org.frcworldstate.core.PlanValidationV2.Limits;

/**
 * Asks every loop: if the robot keeps going for one more loop and then brakes, does it stop clear of
 * everything, given where each opponent could be at that moment? It uses the real bumper outline and doesn't
 * trust the planner.
 *
 * <p>It runs beside {@link SafetySupervisor}, which keeps the final word until this one is qualified on the
 * robot, and which alone checks enable, driver station, driver cancel and command authority.
 *
 * <p>Call it from one thread. {@link #check} creates no objects. A new instance per robot, not per plan.
 */
public final class MotionSafety {
    public enum Action {
        CONTINUE,
        /** Stay at or under {@link #speedLimitMps()}. */
        SLOW,
        /** Brake now, the way {@link #stopMode()} says. */
        STOP
    }
    public enum Reason {
        CLEAR,
        // Always STOP
        NOT_FINITE, BAD_OUTLINE, CLOCK_BACKWARDS, FUTURE_DATA, INVALID_POSE, STALE_POSE, NO_OBSERVATIONS, OBSERVATIONS_TOO_OLD, TRACK_TOO_OLD,
        EPOCH_CHANGED, FIELD_CHANGED, WRONG_ROBOT, LOCALIZATION_JUMP, PLAN_EXPIRED, OUT_OF_TIME,
        // STOP when braking is needed now, SLOW when it soon will be
        WALL, SHAPE, OBSTACLE,
        // Always SLOW
        SENSORS_DISCONNECTED, OBSERVATIONS_AGING, OFF_PLAN, TOUCHING
    }
    /** ALONG_PLAN slows down on the planned path. A curve past a wall is safe that way when a straight line isn't. */
    public enum StopMode { STRAIGHT, ALONG_PLAN }

    /**
     * Every number needs a measurement on the real robot. There are no defaults on purpose.
     *
     * @param reactionSec from a STOP leaving this class to the wheels braking
     * @param cycleSec longest time until the next check, so waiting one more loop is still safe
     * @param wallClearanceM gap to keep from walls and field shapes, pose error included. Must be under the planner's
     * @param obstacleClearanceM the same for opponents
     * @param slowSceneAgeUs observations older than this mean SLOW, and older than {@code maxSceneAgeUs} STOP
     * @param maxTrackAgeUs oldest measurement of one opponent. Until then its circle keeps growing
     * @param expiredGrowthMps growth around the last forecast position once a forecast has run out. An opponent's top
     *        speed is always safe
     * @param jumpM pose change that driving can't explain
     * @param settleUs how long to hold still after a jump
     * @param offPlanM farther from the plan than this, the plan no longer says where the robot is going
     * @param touchDepthM an opponent overlapping us by up to this much counts as contact the robot may back out of
     * @param slowAheadSec how much earlier than STOP to say SLOW
     * @param maxSteps most collision steps per call, which bounds the time
     */
    public record Config(Limits limits, double reactionSec, double cycleSec, double wallClearanceM, double obstacleClearanceM,
            long maxPoseAgeUs, long slowSceneAgeUs, long maxSceneAgeUs, long maxTrackAgeUs, double expiredGrowthMps,
            double jumpM, double jumpRad, long settleUs, double offPlanM, double offPlanRad, double offPlanMps,
            double touchDepthM, double slowAheadSec, double slowSpeedMps, int maxSteps) {
        public Config {
            Objects.requireNonNull(limits);
            for (double d : new double[] {reactionSec, wallClearanceM, obstacleClearanceM, expiredGrowthMps, offPlanM, offPlanRad, offPlanMps, touchDepthM, slowAheadSec, slowSpeedMps}) nonnegative(d);
            for (double d : new double[] {cycleSec, jumpM, jumpRad}) if (nonnegative(d) == 0) throw new IllegalArgumentException("cycle and jump limits must be positive");
            SafetySupervisor.positive(maxPoseAgeUs); SafetySupervisor.positive(slowSceneAgeUs); SafetySupervisor.positive(maxTrackAgeUs); time(settleUs);
            if (maxSceneAgeUs < slowSceneAgeUs) throw new IllegalArgumentException("STOP must not come before SLOW");
            if (maxSteps < 100) throw new IllegalArgumentException("too few collision steps");
        }
    }

    /** What the robot knows this loop. Reuse one object. */
    public static final class Input {
        public long nowUs, epoch;
        /** Null when no field is loaded. */
        public FieldRef field;
        public long poseUs;
        /** Measured, field frame. */
        public double x, y, heading, vx, vy, omega;
        /**
         * Acceleration this loop is about to command, field frame. Used when no plan says how fast the robot will go by
         * the time it brakes. NaN means unknown: it then counts as speeding up as hard as it can the way it is going,
         * which misses a sudden push sideways. Give the command whenever there is one. A turn acceleration that isn't
         * given counts as 0.
         */
        public double ax = Double.NaN, ay = Double.NaN, alpha;
        public boolean localizationValid;
        /** False the moment a camera, coprocessor or network link is known to be down. */
        public boolean sensorsConnected;
        public Scene scene;
        /** Bumper outline of the stance the robot is in now. Null for the normal one. It needs at least three corners. */
        public Outline outline;

        /** Plan being followed, or null in teleop and while stopped. */
        public MotionPlan plan;
        public long planEpoch, planValidUntilUs;
        /** Plan time reached now, and how fast the follower's clock runs: 1 is as planned. */
        public double progressSec, progressRate = 1;
        public void noPlan() { plan = null; planEpoch = planValidUntilUs = 0; progressSec = 0; progressRate = 1; }
    }

    private final Config config;
    private final Sweep sweep = new Sweep();
    private final Stopping path = new Stopping();
    private final MotionPlan.Sample planned = new MotionPlan.Sample();
    private long lastNow = -1, lastPose = -1, lastEpoch = -1, jumpedUs = -1, jumpSeenUs;
    private double px, py, ph, pvx, pvy, pw;

    private Reason reason = Reason.NO_OBSERVATIONS;
    private StopMode mode = StopMode.STRAIGHT;
    private String against = "";
    private double atSec, speedLimit;
    // Result of one look at the scene.
    private double hitAt;
    private Reason hitReason;
    private String hitId = "";
    private boolean touching, stopping, lost;
    private String touchId = "";

    public MotionSafety(Config config) { this.config = Objects.requireNonNull(config); }

    public Reason reason() { return reason; }
    /** Id of the obstacle behind the last decision, {@code "walls"}, or empty. */
    public String against() { return against; }
    /** Seconds until contact if the robot brakes one loop later, for the reasons WALL, SHAPE and OBSTACLE. */
    public double contactInSec() { return atSec; }
    /**
     * How to brake. Decided when a STOP begins and kept until the robot stands. After a sensor failure it's the
     * way the last good loop found clear, so a failure in a curve still stops along the curve.
     */
    public StopMode stopMode() { return mode; }
    public double speedLimitMps() { return speedLimit; }

    public Action check(Input in) {
        sweep.steps = 0; sweep.maxSteps = config.maxSteps(); sweep.gaveUp = false;
        long now = in.nowUs;
        if (lastNow >= 0 && now < lastNow) {
            // The robot clock restarted. Every stored time is meaningless now.
            lastNow = now; lastPose = -1; jumpedUs = -1; lost = true;
            return stop(Reason.CLOCK_BACKWARDS, "");
        }
        lastNow = now;
        if (in.plan == null) mode = StopMode.STRAIGHT;
        if (!Double.isFinite(in.x + in.y + in.heading + in.vx + in.vy + in.omega) || !Double.isFinite(in.progressSec + in.progressRate)
                || Double.isInfinite(in.ax) || Double.isInfinite(in.ay) || !Double.isFinite(in.alpha) || now < 0) {
            lost = true;
            return stop(Reason.NOT_FINITE, "");
        }
        if (in.epoch != lastEpoch) { lastEpoch = in.epoch; lastPose = -1; jumpedUs = -1; lost = false; mode = StopMode.STRAIGHT; }
        if (in.poseUs > now) return stop(Reason.FUTURE_DATA, "");
        if (in.poseUs < 0 || !in.localizationValid) { lost = true; return stop(Reason.INVALID_POSE, ""); }
        if (now - in.poseUs > config.maxPoseAgeUs()) return stop(Reason.STALE_POSE, "");
        if (jumped(in)) mode = StopMode.STRAIGHT;

        Scene scene = in.scene;
        if (scene == null || in.field == null) return stop(Reason.NO_OBSERVATIONS, "");
        if (scene.epoch() != in.epoch) return stop(Reason.EPOCH_CHANGED, "");
        if (!scene.field().equals(in.field)) return stop(Reason.FIELD_CHANGED, "");
        if (scene.observedUs() > now) return stop(Reason.FUTURE_DATA, "");
        // Obstacles seen before a jump were placed with the old pose, so wait for new ones too.
        if (jumpedUs >= 0) {
            if (scene.observedUs() < jumpedUs || now - jumpSeenUs < config.settleUs()) return stop(Reason.LOCALIZATION_JUMP, "");
            // One that nobody has seen since is still in the wrong place.
            for (int i = 0; i < scene.moving().size(); i++)
                if (scene.moving().get(i).capturedUs() < jumpedUs) return stop(Reason.LOCALIZATION_JUMP, scene.moving().get(i).id());
            jumpedUs = -1;
        }
        long age = now - scene.observedUs();
        if (age > config.maxSceneAgeUs()) return stop(Reason.OBSERVATIONS_TOO_OLD, "");
        for (int i = 0; i < scene.moving().size(); i++) {
            ObstacleForecast o = scene.moving().get(i);
            if (o.capturedUs() > now) return stop(Reason.FUTURE_DATA, o.id());
            if (now - o.capturedUs() > config.maxTrackAgeUs()) return stop(Reason.TRACK_TOO_OLD, o.id());
        }

        boolean tracked = false, off = false;
        if (in.plan != null) {
            Reason wrong = in.planEpoch != in.epoch ? Reason.EPOCH_CHANGED : !in.plan.field().equals(in.field) ? Reason.FIELD_CHANGED
                    : !in.plan.robot().equals(config.limits().robot()) ? Reason.WRONG_ROBOT : null;
            // Nobody should brake along a plan that isn't ours.
            if (wrong != null) { mode = StopMode.STRAIGHT; return stop(wrong, ""); }
            if (now > in.planValidUntilUs) return stop(Reason.PLAN_EXPIRED, "");
            tracked = path.follow(in);
            off = !tracked;
        }

        Outline robot = in.outline == null ? config.limits().outline() : in.outline;
        double from = (now - in.poseUs) * 1e-6, wait = from + config.reactionSec() + config.cycleSec();
        if (robot.corners() < 3) return stop(Reason.BAD_OUTLINE, "");
        sweep.clock(in.poseUs);
        touching = false;
        StopMode clear = mode;
        if (!canStop(in, robot, tracked, from, wait)) {
            double at = hitAt;
            Reason why = hitReason;
            String id = hitId;
            boolean late = sweep.gaveUp;
            // One more loop is too long, but braking right now was clear a loop ago. Find out which way.
            // A robot already braking keeps the way it started, since changing halfway costs grip.
            if (late || stopping && tracked && Math.hypot(in.vx, in.vy) > .1) mode = clear;
            else canStop(in, robot, tracked, from, from + config.reactionSec());
            return late ? stop(Reason.OUT_OF_TIME, "") : decide(Action.STOP, why, id, 0, at - from);
        }
        clear = mode;
        boolean soon = !canStop(in, robot, tracked, from, wait + config.slowAheadSec());
        mode = clear;
        // Too many steps looking further ahead isn't a danger yet, but it isn't clear either.
        if (soon) return decide(Action.SLOW, sweep.gaveUp ? Reason.OUT_OF_TIME : hitReason, hitId, config.slowSpeedMps(), hitAt - from);
        if (touching) return decide(Action.SLOW, Reason.TOUCHING, touchId, config.slowSpeedMps(), 0);
        if (off) return decide(Action.SLOW, Reason.OFF_PLAN, "", config.slowSpeedMps(), 0);
        if (!in.sensorsConnected) return decide(Action.SLOW, Reason.SENSORS_DISCONNECTED, "", config.slowSpeedMps(), 0);
        if (age > config.slowSceneAgeUs()) return decide(Action.SLOW, Reason.OBSERVATIONS_AGING, "", config.slowSpeedMps(), 0);
        return decide(Action.CONTINUE, Reason.CLEAR, "", config.limits().speedMps(), 0);
    }

    private Action stop(Reason why, String id) { return decide(Action.STOP, why, id, 0, 0); }
    private Action decide(Action a, Reason why, String id, double limit, double at) {
        stopping = a == Action.STOP;
        reason = why; against = id; speedLimit = limit; atSec = Math.max(0, at);
        return a;
    }

    /**
     * Compares each new pose with where the last one and the measured velocity say the robot should be. A pose that was
     * lost and came back counts as a jump: the obstacles were placed with one nobody trusts.
     */
    private boolean jumped(Input in) {
        boolean jump = lost || in.poseUs < lastPose;
        lost = false;
        if (!jump && lastPose >= 0) {
            double dt = (in.poseUs - lastPose) * 1e-6;
            // Over a gap the average of two velocities is only a guess; allow what braking and speeding up could hide.
            double hidden = config.limits().accelerationMps2() * dt * dt / 4, twist = config.limits().turnAccelerationRadPerSec2() * dt * dt / 4;
            double dx = in.x - px - (in.vx + pvx) * dt / 2, dy = in.y - py - (in.vy + pvy) * dt / 2;
            double dh = Math.IEEEremainder(in.heading - ph - (in.omega + pw) * dt / 2, 2 * Math.PI);
            jump = Math.hypot(dx, dy) > config.jumpM() + hidden || Math.abs(dh) > config.jumpRad() + twist;
        }
        lastPose = in.poseUs; px = in.x; py = in.y; ph = in.heading; pvx = in.vx; pvy = in.vy; pw = in.omega;
        if (jump) { jumpedUs = in.poseUs; jumpSeenUs = in.nowUs; }
        return jump;
    }

    /** Is there a clear way to stop when braking starts at {@code wait}? Leaves the way in {@code mode}, or the hit. */
    private boolean canStop(Input in, Outline robot, boolean tracked, double from, double wait) {
        path.prepare(in, tracked, from, wait, false);
        if (clear(in.scene, robot, from)) { mode = StopMode.STRAIGHT; return true; }
        double at = hitAt;
        Reason why = hitReason;
        String id = hitId;
        mode = StopMode.STRAIGHT;
        if (tracked && !sweep.gaveUp && path.prepare(in, true, from, wait, true)) {
            if (clear(in.scene, robot, from)) { mode = StopMode.ALONG_PLAN; return true; }
            // Neither is clear. Take the one that hits later, since it has lost more speed by then.
            if (hitAt > at) { mode = StopMode.ALONG_PLAN; return false; }
        }
        hitAt = at; hitReason = why; hitId = id;
        return false;
    }

    /** Checks the prepared path against everything and keeps the earliest hit. */
    private boolean clear(Scene scene, Outline robot, double from) {
        hitAt = Double.POSITIVE_INFINITY; hitId = "";
        sweep.against(scene.walls());
        look(scene, robot, from, config.wallClearanceM(), Reason.WALL, ContactRegion.WALLS);
        for (int i = 0; i < scene.shapes().size() && !sweep.gaveUp; i++) {
            StaticShape s = scene.shapes().get(i);
            sweep.against(s);
            look(scene, robot, from, config.wallClearanceM(), Reason.SHAPE, s.id());
        }
        for (int i = 0; i < scene.moving().size() && !sweep.gaveUp; i++) {
            ObstacleForecast o = scene.moving().get(i);
            sweep.against(o, config.expiredGrowthMps());
            look(scene, robot, from, config.obstacleClearanceM(), Reason.OBSTACLE, o.id());
        }
        return hitAt == Double.POSITIVE_INFINITY;
    }

    private void look(Scene scene, Outline robot, double from, double clearance, Reason why, String id) {
        double to = Math.min(path.end, hitAt);
        // A robot on a wall may drive along it or off it. It may not press harder.
        double hit = sweep.first(path, from, to, robot, clearance, scene.contacts(), why != Reason.OBSTACLE, Double.POSITIVE_INFINITY);
        if (hit == Double.POSITIVE_INFINITY || !sweep.gaveUp && why == Reason.OBSTACLE && (hit <= from || path.standing) && leaving(robot, from, clearance, id)) return;
        if (hit < hitAt) { hitAt = hit; hitReason = why; hitId = id; }
    }

    /**
     * Already touching an opponent, or standing where it is about to: fine as long as moving is at no time worse than
     * standing here. Otherwise a robot in contact could never drive away from it.
     */
    private boolean leaving(Outline robot, double from, double clearance, String id) {
        path.at(from);
        double x = path.x, y = path.y, heading = path.heading;
        if (sweep.gap(path, from, robot) < -config.touchDepthM()) return false;
        for (int i = 1; i <= 8; i++) {
            double t = from + (path.end - from) * i / 8;
            path.at(t);
            double moving = sweep.gap(path, t, robot);
            path.x = x; path.y = y; path.heading = heading;
            if (moving < clearance && moving < sweep.gap(path, t, robot) - Sweep.SLACK) return false;
        }
        touching = true; touchId = id;
        return true;
    }

    /** The robot's motion from its measured pose: on for {@code wait} seconds, then braking to a stop. */
    private final class Stopping extends Sweep.Mover {
        private static final double STEP = .02;
        private static final int MAX = 256;
        private final double[] progress = new double[MAX], rate = new double[MAX], slowing = new double[MAX];
        private final BrakeMover brake = new BrakeMover();
        private final MotionPlan.Sample q = new MotionPlan.Sample();
        private MotionPlan plan;
        private boolean onPlan, along;
        /** Not moving yet, so an opponent that reaches us isn't our doing. */
        boolean standing;
        private double dx, dy, dh, from, wait, start, pace;
        // Measured velocity that the plan doesn't explain, and the part of it across the plan's direction.
        private double evx, evy, ew, ev, sideX, sideY, side;
        // Without a plan: the measured state, and how it speeds up until the brakes bite.
        private double x0, y0, h0, v0x, v0y, w0, a0x, a0y, al0, fast, spin;
        private int steps;
        double end;

        /** Measures how far off the plan the robot is. False when the plan doesn't describe its motion. */
        boolean follow(Input in) {
            plan = in.plan; start = in.progressSec; pace = Math.max(0, in.progressRate);
            // Compare with the plan at the moment of the pose, not of this loop: in between it may have braked.
            double age = (in.nowUs - in.poseUs) * 1e-6, back = pace > 0 ? Math.max(0, Math.min(age, start / pace)) : 0, rest = age - back;
            plan.sample(start - pace * back, planned);
            evx = in.vx - pace * planned.vx; evy = in.vy - pace * planned.vy; ew = in.omega - pace * planned.omega; ev = Math.hypot(evx, evy);
            dx = in.x + in.vx * rest - planned.x; dy = in.y + in.vy * rest - planned.y;
            dh = Math.IEEEremainder(in.heading + in.omega * rest - planned.heading, 2 * Math.PI);
            boolean on = Math.hypot(dx, dy) <= config.offPlanM() && Math.abs(dh) <= config.offPlanRad() && ev <= config.offPlanMps();
            // From here on the offsets belong to the moment of the pose.
            dx -= evx * rest; dy -= evy * rest; dh -= ew * rest;
            return on;
        }

        /** @return false when the robot can't stop along the plan before the plan ends */
        boolean prepare(Input in, boolean tracked, double from, double wait, boolean along) {
            this.from = from; this.wait = wait; this.along = along; onPlan = tracked;
            standing = Math.hypot(in.vx, in.vy) < .05 && Math.abs(in.omega) < .1;
            double at = start + pace * (wait - from);
            // A plan that ends moving says nothing about what comes after it.
            if (tracked && at > plan.durationSec()) {
                plan.sample(plan.durationSec(), q);
                if (Math.hypot(q.vx, q.vy) > .05) onPlan = false;
            }
            double decel = config.limits().brakingMps2(), turnDecel = config.limits().turnBrakingRadPerSec2();
            if (!onPlan) {
                if (along) return false;
                x0 = in.x; y0 = in.y; h0 = in.heading; v0x = in.vx; v0y = in.vy; w0 = in.omega;
                speedUp(in);
                double vx = v0x + a0x * wait, vy = v0y + a0y * wait, w = w0 + al0 * wait;
                fast = Math.max(Math.hypot(v0x, v0y), Math.hypot(vx, vy)); spin = Math.max(Math.abs(w0), Math.abs(w));
                brake.set(x0 + (v0x + vx) / 2 * wait, y0 + (v0y + vy) / 2 * wait, h0 + (w0 + w) / 2 * wait, vx, vy, w, 0, decel, turnDecel);
                end = wait + brake.end;
                return true;
            }
            if (along) {
                // Going faster than planned means the plan's clock runs faster. What's left moves the robot sideways.
                plan.sample(at, q);
                double v = Math.hypot(q.vx, q.vy), ahead = v < .3 ? 0 : (evx * q.vx + evy * q.vy) / v;
                sideX = evx - (v < .3 ? 0 : ahead * q.vx / v); sideY = evy - (v < .3 ? 0 : ahead * q.vy / v); side = Math.hypot(sideX, sideY);
                if (!slowDown(at, pace + (ahead > 0 ? ahead / v : 0))) return false;
                end = Math.max(end, wait + Math.max(side / decel, Math.abs(ew) / turnDecel));
                return true;
            }
            plan.sample(at, q);
            double left = at < plan.durationSec() ? pace : 0;
            brake.set(q.x + dx + evx * wait, q.y + dy + evy * wait, q.heading + dh + ew * wait, left * q.vx + evx, left * q.vy + evy, left * q.omega + ew, 0, decel, turnDecel);
            end = wait + brake.end;
            return true;
        }

        /** Acceleration until the brakes bite. Slowing down isn't counted on, but turning round is. */
        private void speedUp(Input in) {
            PlanValidationV2.Limits l = config.limits();
            double v = Math.hypot(v0x, v0y);
            boolean known = !Double.isNaN(in.ax + in.ay);
            a0x = known ? in.ax : v < .05 ? 0 : l.accelerationMps2() * v0x / v;
            a0y = known ? in.ay : v < .05 ? 0 : l.accelerationMps2() * v0y / v;
            double braking = v < .05 ? 0 : Math.min(0, (a0x * v0x + a0y * v0y) / v);
            if (braking < 0 && -braking * wait <= v) { a0x -= braking * v0x / v; a0y -= braking * v0y / v; }
            // It can't pass its top speed.
            double a = Math.hypot(a0x, a0y), room = Math.max(0, l.speedMps() - v), top = Math.hypot(v0x + a0x * wait, v0y + a0y * wait);
            if (top > Math.max(v, l.speedMps())) { a0x *= room / (a * wait); a0y *= room / (a * wait); }
            al0 = in.alpha;
            if (al0 * w0 < 0 && Math.abs(al0) * wait <= Math.abs(w0)) al0 = 0;
            double most = Math.max(Math.abs(w0), l.turnRadPerSec());
            if (Math.abs(w0 + al0 * wait) > most) al0 = (Math.signum(al0) * most - w0) / wait;
        }

        /**
         * Runs the plan's clock down. Cornering uses part of the braking limit; what's left slows the robot.
         * Turning in place shares the same grip and isn't counted.
         */
        private boolean slowDown(double at, double r) {
            double s = at, stop = plan.durationSec();
            for (steps = 0; steps < MAX - 1; steps++) {
                progress[steps] = s; rate[steps] = r;
                double change = grip(s, r);
                // Hold the weaker braking of this step's two ends, so the predicted stop is never too short.
                double next = r + change * STEP;
                if (next > 0) change = Math.max(change, grip(Math.min(stop, s + (r + next) * STEP / 2), next));
                slowing[steps] = change;
                if (r + change * STEP <= 0) {
                    double last = change < 0 ? r / -change : 0;
                    end = wait + steps * STEP + last;
                    steps++;
                    if (s + r * last / 2 <= stop) return true;
                    plan.sample(stop, q);
                    return Math.hypot(q.vx, q.vy) < .05;
                }
                s += r * STEP + change * STEP * STEP / 2; r += change * STEP;
                if (s >= stop) {
                    plan.sample(stop, q);
                    if (Math.hypot(q.vx, q.vy) > .05) return false;
                    progress[++steps] = stop; rate[steps] = slowing[steps] = 0;
                    end = wait + steps * STEP; steps++;
                    return true;
                }
            }
            return false;
        }

        /** Strongest slowing of the plan's clock, 1/s, at plan time {@code s} when it runs at rate {@code r}. */
        private double grip(double s, double r) {
            plan.sample(s, q);
            double v = Math.hypot(q.vx, q.vy), limit = config.limits().brakingMps2(), change = -1 / STEP;
            if (v >= .05) {
                double lengthwise = (q.ax * q.vx + q.ay * q.vy) / v, sideways = (q.ax * q.vy - q.ay * q.vx) / v * r * r;
                change = Math.min(0, (-Math.sqrt(Math.max(0, limit * limit - sideways * sideways)) - r * r * lengthwise) / v);
            }
            return Math.abs(q.omega) > .05 ? Math.max(change, -config.limits().turnBrakingRadPerSec2() / Math.abs(q.omega)) : change;
        }

        @Override void at(double t) {
            if (t < wait) {
                if (onPlan) { planAt(start + pace * (t - from), pace, wait); drift(t, 0); return; }
                x = x0 + t * (v0x + a0x * t / 2); y = y0 + t * (v0y + a0y * t / 2); heading = h0 + t * (w0 + al0 * t / 2);
                speed = fast; turn = spin; until = wait;
                return;
            }
            if (!along) {
                brake.at(t - wait);
                x = brake.x; y = brake.y; heading = brake.heading; speed = brake.speed; turn = brake.turn; until = Double.POSITIVE_INFINITY;
                return;
            }
            int i = Math.min(steps - 1, (int) ((t - wait) / STEP));
            double h = t - wait - i * STEP, r = rate[i], c = slowing[i];
            if (c < 0) h = Math.min(h, r / -c);
            planAt(progress[i] + h * (r + c * h / 2), r, wait + (i + 1) * STEP);
            // The step may cross from one plan segment into the next, so bound it by the whole plan.
            speed = r * plan.topSpeed(); turn = r * plan.topTurn();
            until = i == steps - 1 ? Double.POSITIVE_INFINITY : wait + (i + 1) * STEP;
            drift(wait, t - wait);
        }
        /** Adds where the unplanned velocity takes the robot: all of it until {@code wait}, then its sideways part while that brakes. */
        private void drift(double t, double braking) {
            double go = side > 0 && braking > 0 ? BrakeMover.travel(braking, side / config.limits().brakingMps2()) : 0;
            double twist = ew != 0 && braking > 0 ? BrakeMover.travel(braking, Math.abs(ew) / config.limits().turnBrakingRadPerSec2()) : 0;
            x += evx * t + sideX * go; y += evy * t + sideY * go; heading += ew * (t + twist);
            speed += t < wait ? ev : side; turn += Math.abs(ew);
        }
        private void planAt(double s, double pace, double limit) {
            int k = plan.segment(s);
            double h = Math.min(s, plan.durationSec()) - plan.timeAt(k);
            plan.motion(k, Math.max(0, h), q);
            x = q.x + dx; y = q.y + dy; heading = q.heading + dh;
            boolean over = s >= plan.durationSec();
            speed = over ? 0 : pace * plan.segmentSpeed(k); turn = over ? 0 : pace * plan.segmentTurn(k);
            until = over || pace == 0 ? limit : Math.min(limit, from + (plan.timeAt(k + 1) - start) / pace);
        }
    }
}
