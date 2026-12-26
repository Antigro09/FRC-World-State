package org.frcworldstate.core;

import java.util.List;
import java.util.Map;
import java.util.Objects;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;

/**
 * Checks a planner's answer without trusting it. Runs off the control loop, inside the request's budget and
 * cancellation. It shares no code with any planner, and nothing a planner claims about its own plan
 * (clearance, validity) survives: the returned result carries what was measured here.
 */
public final class PlanValidationV2 {
    private PlanValidationV2() {}
    /** Bounds one check even if the budget's clock misbehaves. */
    private static final int MAX_STEPS = 500_000;
    /** A robot can't be inside a wall, so an overlap at the start is pose error. More than this, m, is a wrong pose. */
    private static final double START_OVERLAP_M = .1;

    /**
     * What this robot can do, as plain numbers so no planner type is needed. Take them from the same profile
     * the planner uses, without its reserve.
     *
     * @param outline bumper outline around the robot's center, in robot coordinates
     * @param stances outline of each named stance
     * @param brakingMps2 deceleration measured on carpet that the robot can always hold
     * @param massKg 0 skips the check that wheel forces match the acceleration
     * @param moduleForceN most one wheel can push
     */
    public record Limits(RobotModelRef robot, Outline outline, Map<String, Outline> stances, double speedMps,
            double accelerationMps2, double brakingMps2, double turnRadPerSec, double turnAccelerationRadPerSec2,
            double turnBrakingRadPerSec2, double massKg, double moduleForceN) {
        public Limits {
            Objects.requireNonNull(robot); stances = Map.copyOf(stances);
            solid(outline); stances.values().forEach(Limits::solid);
            for (double d : new double[] {speedMps, accelerationMps2, brakingMps2, turnRadPerSec, turnAccelerationRadPerSec2, turnBrakingRadPerSec2, moduleForceN})
                if (nonnegative(d) == 0) throw new IllegalArgumentException("a robot limit is zero");
            nonnegative(massKg);
        }
        private static void solid(Outline o) { if (o.corners() < 3) throw new IllegalArgumentException("the robot's outline needs its real corners, not a circle"); }
        /** Null for a stance this robot doesn't have. */
        public Outline outlineFor(String stance) { return stance.isEmpty() ? outline : stances.get(stance); }
    }

    /**
     * How strict to be.
     *
     * @param clearanceM smallest gap allowed outside contact regions. Less than the planner's own margin
     * @param startM start mismatch allowed in position; the next five are heading, velocity, turn rate, acceleration
     *        and turn acceleration
     * @param jointM how far apart two neighboring segments may be where they meet; {@code jointMps} is for velocity.
     *        Over a whole plan the jumps may add up to ten of these plus {@code limitShare} of what the robot can do
     * @param limitShare how far over a robot limit a plan may go, such as 0.02
     * @param forceMps2 mismatch allowed between wheel forces and planned acceleration
     * @param trustSec how long a scene may be trusted after it was observed, even when it's empty
     */
    public record Tolerances(double clearanceM, double startM, double startRad, double startMps, double startRadPerSec,
            double startMps2, double startRadPerSec2, double jointM, double jointMps, double limitShare, double forceMps2, double trustSec) {
        public static final Tolerances DEFAULT = new Tolerances(.005, .005, .01, .02, .02, .1, .3, .001, .005, .02, .5, .5);
        public Tolerances {
            for (double d : new double[] {clearanceM, startM, startRad, startMps, startRadPerSec, startMps2, startRadPerSec2, jointM, jointMps, limitShare, forceMps2, trustSec}) nonnegative(d);
            if (trustSec == 0) throw new IllegalArgumentException("a scene must be trusted for some time");
        }
    }

    /** Outcome of a check. Everything but OK is a refusal, except NOT_SOLVED, which passes a planner's own failure on. */
    public enum Check {
        OK, NOT_SOLVED, NO_RESULT, CANCELLED, OVER_BUDGET, WRONG_IDS, WRONG_EPOCH, OLD_SNAPSHOT, WRONG_FIELD, WRONG_ROBOT,
        CLOCK_BACKWARDS, EXPIRED, STALE_SCENE, START_TIME, START_POSE, START_VELOCITY, START_ACCELERATION, UNKNOWN_STANCE,
        BROKEN_MOTION, TOO_FAST, TOO_MUCH_ACCELERATION, TURNS_TOO_FAST, TOO_MUCH_TURN_ACCELERATION, TOO_MUCH_FORCE,
        FORCE_MISMATCH, GOAL_MISSED, HITS_WALL, HITS_SHAPE, HITS_OBSTACLE, CANNOT_STOP, PLAN_FINISHED, OFF_PLAN
    }

    /** @param atSec plan time of the problem, or 0 */
    public record Verdict(Check check, String detail, double atSec, PlanResult result) {
        public Verdict { Objects.requireNonNull(check); Objects.requireNonNull(detail); finite(atSec); Objects.requireNonNull(result); }
        public boolean accepted() { return check == Check.OK; }
    }

    /** A refusal on its way out. No stack trace, since it is an answer and not an error. */
    static final class Refused extends Exception {
        private static final long serialVersionUID = 1;
        final transient Check check;
        final double at;
        Refused(Check check, String detail, double at) { super(detail, null, false, false); this.check = check; this.at = at; }
    }

    /**
     * @param current newest scene. It may be newer than the request's: the plan is checked against where things
     *        are now, so a map that changed during planning doesn't waste the plan
     */
    public static Verdict validate(PlanRequest request, PlanResult result, Scene current, long currentEpoch,
            Limits limits, Tolerances tolerances, long nowUs) {
        Objects.requireNonNull(request); Objects.requireNonNull(current); Objects.requireNonNull(limits); Objects.requireNonNull(tolerances); time(nowUs);
        try {
            if (result == null) throw new Refused(Check.NO_RESULT, "planner returned nothing", 0);
            Guard guard = new Guard(request.budget(), request.cancellation());
            guard.check();
            identity(request, result, current, currentEpoch, limits, nowUs);
            if (result.status() != Status.SOLVED) return new Verdict(Check.NOT_SOLVED, result.reason(), 0, result);
            if (result.solveNanos() > request.budget().limitNanos()) throw new Refused(Check.OVER_BUDGET, "planner reported more time than its budget", 0);
            MotionPlan plan = result.plan();
            start(request, plan, tolerances);
            Outline[] outlines = outlines(plan, request.goals(), limits);
            motion(plan, limits, tolerances, guard);
            goals(plan, request.goals());
            Found found = clear(plan, outlines, 0, plan.startUs(), current, limits, tolerances, nowUs, guard);
            return new Verdict(Check.OK, "", 0, result.checked(found.clearance, found.risk(), found.untilUs));
        } catch (Refused r) {
            Status status = switch (r.check) {
                case CANCELLED -> Status.CANCELLED;
                case OVER_BUDGET -> Status.TIMEOUT;
                case WRONG_IDS, WRONG_EPOCH, OLD_SNAPSHOT, CLOCK_BACKWARDS, EXPIRED, STALE_SCENE, PLAN_FINISHED -> Status.STALE;
                default -> Status.INVALID_INPUT;
            };
            return new Verdict(r.check, r.getMessage(), r.at, PlanResult.failed(request.ids(), status, r.check + ": " + r.getMessage(), result == null ? 0 : result.solveNanos()));
        }
    }

    /** Budget and cancellation, checked often enough that neither is overrun by more than a moment. */
    static final class Guard {
        private final PlannerBackend.SearchBudget budget;
        private final PlannerBackend.Cancellation cancellation;
        Guard(PlannerBackend.SearchBudget budget, PlannerBackend.Cancellation cancellation) { this.budget = budget; this.cancellation = cancellation; }
        void check() throws Refused {
            if (cancellation.cancelled()) throw new Refused(Check.CANCELLED, "cancelled", 0);
            if (budget.expired(System.nanoTime())) throw new Refused(Check.OVER_BUDGET, "checking used up the shared budget", 0);
        }
    }

    private static void identity(PlanRequest q, PlanResult r, Scene now, long epoch, Limits limits, long nowUs) throws Refused {
        if (!r.ids().equals(q.ids())) throw new Refused(Check.WRONG_IDS, "answer is for another request", 0);
        if (q.ids().epoch() != epoch || now.epoch() != epoch) throw new Refused(Check.WRONG_EPOCH, "the world was reset", 0);
        if (now.snapshotId() < q.ids().snapshotId() || now.obstacleMapVersion() < q.ids().obstacleMapVersion()) throw new Refused(Check.OLD_SNAPSHOT, "current scene is older than the request's", 0);
        if (!now.field().equals(q.scene().field()) || !now.walls().equals(q.scene().walls())) throw new Refused(Check.WRONG_FIELD, "the field changed", 0);
        if (!q.robot().equals(limits.robot())) throw new Refused(Check.WRONG_ROBOT, "request names another robot profile", 0);
        if (nowUs < q.issuedUs()) throw new Refused(Check.CLOCK_BACKWARDS, "robot clock is behind the request", 0);
        if (nowUs > q.validUntilUs()) throw new Refused(Check.EXPIRED, "request expired", 0);
        MotionPlan plan = r.plan();
        if (plan == null) return;
        if (!plan.field().equals(q.scene().field())) throw new Refused(Check.WRONG_FIELD, "plan was made for another field or origin", 0);
        if (!plan.robot().equals(q.robot())) throw new Refused(Check.WRONG_ROBOT, "plan was made for another robot profile", 0);
        if (nowUs >= plan.endUs()) throw new Refused(Check.EXPIRED, "plan is already over", 0);
    }

    private static void start(PlanRequest q, MotionPlan plan, Tolerances tol) throws Refused {
        StartState s = q.start();
        if (plan.startUs() != s.timeUs()) throw new Refused(Check.START_TIME, "plan starts at " + plan.startUs() + " us, not " + s.timeUs(), 0);
        MotionPoint p = plan.points().get(0);
        if (Math.hypot(p.x() - s.pose().position().x(), p.y() - s.pose().position().y()) > tol.startM() || Math.abs(angle(p.heading() - s.pose().headingRad())) > tol.startRad())
            throw new Refused(Check.START_POSE, "plan starts somewhere else", 0);
        // The whole vector: the right speed in the wrong direction is still a jump.
        Vec2 v = s.velocity().linearMps();
        if (Math.hypot(p.vx() - v.x(), p.vy() - v.y()) > tol.startMps() || Math.abs(p.omega() - s.velocity().angularRadPerSec()) > tol.startRadPerSec())
            throw new Refused(Check.START_VELOCITY, "plan starts with another velocity", 0);
        if (s.accelerationKnown() && (Math.hypot(p.ax() - s.accelerationMps2().x(), p.ay() - s.accelerationMps2().y()) > tol.startMps2()
                || Math.abs(p.alpha() - s.alphaRadPerSec2()) > tol.startRadPerSec2()))
            throw new Refused(Check.START_ACCELERATION, "plan starts with another acceleration", 0);
    }

    /** Outline in use on each segment: the stance of the goal it drives to. */
    static Outline[] outlines(MotionPlan plan, List<Goal> goals, Limits limits) throws Refused {
        if (plan.goalPoints().size() != goals.size()) throw new Refused(Check.GOAL_MISSED, "plan reaches " + plan.goalPoints().size() + " goals of " + goals.size(), plan.durationSec());
        Outline[] out = new Outline[goals.size()];
        for (int i = 0; i < out.length; i++) {
            out[i] = limits.outlineFor(goals.get(i).stance());
            if (out[i] == null) throw new Refused(Check.UNKNOWN_STANCE, "robot has no stance named " + goals.get(i).stance(), 0);
        }
        return out;
    }

    /** Do the points join into one motion, and can the robot do it? */
    private static void motion(MotionPlan plan, Limits limits, Tolerances tol, Guard guard) throws Refused {
        double over = 1 + tol.limitShare(), top = limits.speedMps() * over, spin = limits.turnRadPerSec() * over;
        int n = plan.points().size();
        MotionPlan.Sample q = new MotionPlan.Sample();
        double slipM = 0, slipMps = 0, slipRad = 0, slipRadPerSec = 0;
        for (int k = 0; k < n; k++) {
            if ((k & 63) == 0) guard.check();
            MotionPoint p = plan.points().get(k);
            // Acceleration and force change linearly between points, so they are largest at a point.
            if (Math.hypot(p.ax(), p.ay()) > limits.accelerationMps2() * over) throw new Refused(Check.TOO_MUCH_ACCELERATION, fmt(Math.hypot(p.ax(), p.ay()), "m/s^2"), p.t());
            if (Math.abs(p.alpha()) > limits.turnAccelerationRadPerSec2() * over) throw new Refused(Check.TOO_MUCH_TURN_ACCELERATION, fmt(p.alpha(), "rad/s^2"), p.t());
            if (p.forces() != null) {
                if (p.forces().largest() > limits.moduleForceN() * over) throw new Refused(Check.TOO_MUCH_FORCE, fmt(p.forces().largest(), "N on one wheel"), p.t());
                if (limits.massKg() > 0) {
                    double c = Math.cos(p.heading()), s = Math.sin(p.heading()), fx = p.forces().sumX(), fy = p.forces().sumY();
                    double miss = Math.hypot((c * fx - s * fy) / limits.massKg() - p.ax(), (s * fx + c * fy) / limits.massKg() - p.ay());
                    if (miss > tol.forceMps2()) throw new Refused(Check.FORCE_MISMATCH, "wheel forces miss the acceleration by " + fmt(miss, "m/s^2"), p.t());
                }
            }
            if (k + 1 == n) break;
            MotionPoint b = plan.points().get(k + 1);
            double h = b.t() - p.t();
            plan.motion(k, h, q);
            if (Math.hypot(q.x - b.x(), q.y - b.y()) > tol.jointM() || Math.abs(q.heading - b.heading()) > tol.jointM() * 2
                    || Math.hypot(q.vx - b.vx(), q.vy - b.vy()) > tol.jointMps() || Math.abs(q.omega - b.omega()) > tol.jointMps() * 2)
                throw new Refused(Check.BROKEN_MOTION, "point " + (k + 1) + " doesn't follow from the one before", b.t());
            // Many small jumps add up to motion that no declared speed or acceleration shows.
            slipM += Math.hypot(q.x - b.x(), q.y - b.y()); slipMps += Math.hypot(q.vx - b.vx(), q.vy - b.vy());
            slipRad += Math.abs(q.heading - b.heading()); slipRadPerSec += Math.abs(q.omega - b.omega());
            double share = tol.limitShare() * b.t();
            if (slipM > 10 * tol.jointM() + share * limits.speedMps() || slipMps > 10 * tol.jointMps() + share * limits.accelerationMps2()
                    || slipRad > 20 * tol.jointM() + share * limits.turnRadPerSec() || slipRadPerSec > 20 * tol.jointMps() + share * limits.turnAccelerationRadPerSec2())
                throw new Refused(Check.BROKEN_MOTION, "small jumps between points add up", b.t());
            if (plan.segmentSpeed(k) > top && fastest(plan, k, 0, h, top, false, 0)) throw new Refused(Check.TOO_FAST, "over " + fmt(limits.speedMps(), "m/s"), p.t());
            if (plan.segmentTurn(k) > spin && fastest(plan, k, 0, h, spin, true, 0)) throw new Refused(Check.TURNS_TOO_FAST, "over " + fmt(limits.turnRadPerSec(), "rad/s"), p.t());
        }
    }

    /** Whether the speed (or turn rate) really passes the limit on part of a segment, by halving it. */
    private static boolean fastest(MotionPlan plan, int k, double from, double to, double limit, boolean turn, int depth) {
        MotionPlan.Sample a = new MotionPlan.Sample(), b = new MotionPlan.Sample();
        plan.motion(k, from, a); plan.motion(k, to, b);
        double h = (to - from) / 2;
        double first = turn ? Math.abs(a.omega) : Math.hypot(a.vx, a.vy), last = turn ? Math.abs(b.omega) : Math.hypot(b.vx, b.vy);
        if (first > limit || last > limit) return true;
        double middle = turn ? Math.abs(a.omega + a.alpha * h) : Math.hypot(a.vx + a.ax * h, a.vy + a.ay * h);
        if (middle <= limit) return false;
        if (depth == 12) return true;
        return fastest(plan, k, from, from + h, limit, turn, depth + 1) || fastest(plan, k, from + h, to, limit, turn, depth + 1);
    }

    private static void goals(MotionPlan plan, List<Goal> goals) throws Refused {
        for (int i = 0; i < goals.size(); i++) {
            Goal g = goals.get(i);
            MotionPoint p = plan.points().get(plan.goalPoints().get(i));
            String why = null;
            if (Math.hypot(p.x() - g.positionM().x(), p.y() - g.positionM().y()) > g.radiusM() + g.positionToleranceM() + 1e-9) why = "position";
            Facing f = g.facing();
            if (f.kind() != Facing.Kind.ANY) {
                double want = f.kind() == Facing.Kind.ANGLE ? f.angleRad() : Math.atan2(f.target().y() - p.y(), f.target().x() - p.x());
                if (Math.abs(angle(p.heading() - want)) > g.headingToleranceRad() + 1e-9) why = "heading";
            }
            EndSpeed e = g.end();
            double tol = g.velocityToleranceMps() + 1e-9;
            boolean speed = switch (e.kind()) {
                case FREE -> true;
                case MAX -> Math.hypot(p.vx(), p.vy()) <= e.maxMps() + tol;
                // STOP is the value zero.
                case STOP, VALUE -> Math.hypot(p.vx() - e.velocity().linearMps().x(), p.vy() - e.velocity().linearMps().y()) <= tol
                        && Math.abs(p.omega() - e.velocity().angularRadPerSec()) <= g.omegaToleranceRadPerSec() + 1e-9;
            };
            if (!speed) why = "end speed";
            if (why != null) throw new Refused(Check.GOAL_MISSED, "goal " + (i + 1) + ": wrong " + why, p.t());
        }
    }

    /** What a collision check measured. */
    static final class Found {
        double clearance = Double.POSITIVE_INFINITY, closestAt, laterAt;
        String closestTo = "", later = "";
        boolean learned;
        long untilUs;
        Risk risk() { return new Risk(closestTo, Math.max(0, closestAt), learned, later, Math.max(0, laterAt)); }
    }

    /**
     * Sweeps the real outline along the plan from {@code fromSec} on.
     *
     * @param zeroUs robot time at which the robot is, or would have been, at plan time 0. Later than the plan's own
     *        start when the robot runs late, which can turn a pass in front of an opponent into a hit
     */
    static Found clear(MotionPlan plan, Outline[] outlines, double fromSec, long zeroUs, Scene scene, Limits limits,
            Tolerances tol, long nowUs, Guard guard) throws Refused {
        Found found = new Found();
        if (scene.observedUs() > nowUs) throw new Refused(Check.CLOCK_BACKWARDS, "scene observed in the future", 0);
        long until = scene.observedUs() + (long) (tol.trustSec() * 1e6);
        if (until <= nowUs) throw new Refused(Check.STALE_SCENE, "nobody has looked at the field recently enough", 0);
        for (ObstacleForecast o : scene.moving()) {
            if (o.capturedUs() > nowUs) throw new Refused(Check.CLOCK_BACKWARDS, o.id() + " measured in the future", 0);
            if (o.validUntilUs() <= nowUs) throw new Refused(Check.STALE_SCENE, o.id() + "'s forecast ran out", 0);
            until = Math.min(until, o.validUntilUs());
        }
        found.untilUs = until;

        Sweep sweep = new Sweep();
        sweep.maxSteps = MAX_STEPS; sweep.deepest = START_OVERLAP_M; sweep.exact = true;
        sweep.clock(zeroUs);
        PlanMover path = new PlanMover(plan);
        double end = plan.durationSec();
        for (int g = 0; g < outlines.length; g++) {
            double a = Math.max(fromSec, g == 0 ? 0 : plan.timeAt(plan.goalPoints().get(g - 1))), b = plan.timeAt(plan.goalPoints().get(g));
            if (b < a) continue;
            // Only a robot that is already touching something at the start may stay that close.
            still(sweep, path, a, b, outlines[g], scene, tol, a == fromSec, guard, found, false);
            for (ObstacleForecast o : scene.moving()) {
                guard.check();
                sweep.against(o, 0);
                double valid = (o.validUntilUs() - zeroUs) * 1e-6;
                if (valid >= a) {
                    double hit = search(sweep, path, a, Math.min(b, valid), outlines[g], tol, scene, false);
                    if (hit < Double.POSITIVE_INFINITY) throw new Refused(Check.HITS_OBSTACLE, "comes too close to " + o.id(), hit);
                    note(found, sweep, o.id(), o.source() == ObstacleForecast.Source.LEARNED);
                }
                // Past its validity a forecast is a guess. Worth telling a policy, not worth refusing the plan.
                if (valid < b) {
                    double hit = search(sweep, path, Math.max(a, valid), b, outlines[g], tol, scene, false);
                    if (hit < Double.POSITIVE_INFINITY && (found.later.isEmpty() || hit < found.laterAt)) { found.later = o.id(); found.laterAt = hit; }
                }
            }
        }

        // Slowing down along the plan covers the same ground, so stopping early is as clear as the plan itself.
        // What's left is a plan that ends moving: nothing may stand where it would roll out.
        MotionPoint last = plan.points().get(plan.points().size() - 1);
        BrakeMover brake = new BrakeMover();
        brake.set(last.x(), last.y(), last.heading(), last.vx(), last.vy(), last.omega(), 0, limits.brakingMps2(), limits.turnBrakingRadPerSec2());
        if (brake.end > .01) {
            Outline o = outlines[outlines.length - 1];
            sweep.clock(zeroUs + (long) (end * 1e6));
            still(sweep, brake, 0, brake.end, o, scene, tol, false, guard, found, true);
            for (ObstacleForecast f : scene.moving()) {
                double valid = (f.validUntilUs() - zeroUs) * 1e-6 - end;
                if (valid <= 0) continue;
                guard.check();
                sweep.against(f, 0);
                if (search(sweep, brake, 0, Math.min(valid, brake.end), o, tol, scene, false) < Double.POSITIVE_INFINITY)
                    throw new Refused(Check.CANNOT_STOP, "ends too fast to stop short of " + f.id(), end);
            }
        }
        return found;
    }

    /** 20 ms steps at most, so the reported clearance is close to the true minimum. */
    private static double search(Sweep sweep, Sweep.Mover path, double a, double b, Outline robot, Tolerances tol, Scene scene, boolean leaving) throws Refused {
        double hit = sweep.first(path, a, b, robot, tol.clearanceM(), scene.contacts(), leaving, .02);
        if (sweep.gaveUp) throw new Refused(Check.OVER_BUDGET, "collision check needs too many steps", hit);
        return hit;
    }
    /** Walls and field shapes. They don't move, so they count for the whole plan. */
    private static void still(Sweep sweep, Sweep.Mover path, double a, double b, Outline robot, Scene scene, Tolerances tol,
            boolean leaving, Guard guard, Found found, boolean tail) throws Refused {
        guard.check();
        for (int i = -1; i < scene.shapes().size(); i++) {
            String id = i < 0 ? ContactRegion.WALLS : scene.shapes().get(i).id();
            if (i < 0) sweep.against(scene.walls());
            else { if ((i & 15) == 0) guard.check(); sweep.against(scene.shapes().get(i)); }
            double hit = search(sweep, path, a, b, robot, tol, scene, leaving);
            if (hit < Double.POSITIVE_INFINITY) {
                if (tail) throw new Refused(Check.CANNOT_STOP, "ends too fast to stop short of " + id, hit);
                throw new Refused(i < 0 ? Check.HITS_WALL : Check.HITS_SHAPE, "comes too close to " + id, hit);
            }
            if (!tail) note(found, sweep, id, false);
        }
    }
    private static void note(Found found, Sweep sweep, String id, boolean learned) {
        if (sweep.closest >= found.clearance) return;
        found.clearance = sweep.closest; found.closestAt = sweep.closestAt; found.closestTo = id; found.learned = learned;
    }

    /** A robot exactly on its plan. */
    static final class PlanMover extends Sweep.Mover {
        private final MotionPlan plan;
        private final MotionPlan.Sample q = new MotionPlan.Sample();
        PlanMover(MotionPlan plan) { this.plan = plan; }
        @Override void at(double t) {
            int k = plan.segment(t);
            plan.motion(k, Math.max(0, t - plan.timeAt(k)), q);
            x = q.x; y = q.y; heading = q.heading;
            speed = plan.segmentSpeed(k); turn = plan.segmentTurn(k); until = plan.timeAt(k + 1);
        }
    }

    /** Straight-line braking after a delay at constant velocity. The turn slows down on its own. */
    static final class BrakeMover extends Sweep.Mover {
        private double x0, y0, h0, vx, vy, w, delay, decel, turnDecel, v;
        /** When the robot stands still. */
        double end;
        void set(double x, double y, double heading, double vx, double vy, double omega, double delaySec, double decel, double turnDecel) {
            x0 = x; y0 = y; h0 = heading; this.vx = vx; this.vy = vy; w = omega; delay = delaySec; this.decel = decel; this.turnDecel = turnDecel;
            v = Math.hypot(vx, vy);
            end = delay + Math.max(v / decel, Math.abs(w) / turnDecel);
        }
        @Override void at(double t) {
            double before = Math.min(t, delay), b = Math.max(0, t - delay);
            // Seconds of full speed that cover the same distance as this much braking.
            double go = v > 0 ? travel(b, v / decel) : 0, spin = travel(b, Math.abs(w) / turnDecel);
            x = x0 + vx * (before + go); y = y0 + vy * (before + go); heading = h0 + w * (before + spin);
            speed = v > 0 ? v * Math.max(0, 1 - b * decel / v) : 0;
            turn = Math.max(0, Math.abs(w) - b * turnDecel);
            until = Double.POSITIVE_INFINITY;
        }
        static double travel(double b, double stop) { return b >= stop ? stop / 2 : b * (1 - b / (2 * stop)); }
    }

    private static String fmt(double v, String unit) { return Math.round(v * 100) / 100.0 + " " + unit; }
}
