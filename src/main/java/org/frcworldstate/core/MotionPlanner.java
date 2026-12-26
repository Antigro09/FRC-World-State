package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.PlannerBackend.Bounds;
import static org.frcworldstate.core.PlannerBackend.Cancellation;
import static org.frcworldstate.core.PlannerBackend.SearchBudget;

/**
 * Version 2 planner contract. A decision policy asks through it and a planner answers through it, so
 * neither needs to know the other. Version 1 ({@link PlannerBackend}) is unchanged beside it.
 *
 * <p>SI units, angles in radians counterclockwise. Names ending in {@code Us} are microseconds on the robot
 * clock. {@link SearchBudget} is on the {@link System#nanoTime()} clock. The two never mix.
 *
 * <p>The small types are nested here because version 1 and the predictor already use names such as
 * {@code Goal}, {@code Status} and {@code Frame} in this package.
 */
@FunctionalInterface
public interface MotionPlanner {
    String CONTRACT_VERSION = "frc-planner/2";
    int MAX_GOALS = 32, MAX_SHAPES = 256, MAX_MOVING = 256, MAX_CONTACTS = 32, MAX_BATCH = 64;
    /** How far ahead a start may lie, such as the second leg of a two-pickup plan. */
    long MAX_LEAD_US = 30_000_000;

    /** Solve one request. Never throws for a hard problem; a failure is a status with a reason. */
    PlanResult plan(PlanRequest request);

    /**
     * Solve several candidates out of one budget. Result {@code i} always answers request {@code i}. Here each
     * candidate gets an equal share of the time that is left, so one hard candidate can't starve
     * the rest and time a quick one didn't use moves on. Planners with several threads may override it.
     */
    default List<PlanResult> planAll(BatchRequest batch) {
        int n = batch.requests().size();
        List<PlanResult> out = new ArrayList<>(n);
        for (int i = 0; i < n; i++) {
            PlanRequest r = batch.requests().get(i);
            if (batch.cancellation().cancelled() || r.cancellation().cancelled()) { out.add(PlanResult.failed(r.ids(), Status.CANCELLED, "cancelled before it started", 0)); continue; }
            long now = System.nanoTime(), left = batch.budget().limitNanos() - (now - batch.budget().startedNanos());
            if (left < n - i) { out.add(PlanResult.failed(r.ids(), Status.TIMEOUT, "earlier candidates used the shared budget", 0)); continue; }
            PlanRequest share = r.within(new SearchBudget(now, left / (n - i)), () -> batch.cancellation().cancelled() || r.cancellation().cancelled());
            PlanResult result;
            try {
                result = plan(share);
            } catch (RuntimeException e) {
                // One broken candidate must not lose the others.
                result = PlanResult.failed(r.ids(), Status.INVALID_INPUT, "planner failed: " + e, System.nanoTime() - now);
            }
            if (result == null) result = PlanResult.failed(r.ids(), Status.INVALID_INPUT, "planner returned nothing", System.nanoTime() - now);
            else if (!result.ids().equals(r.ids())) result = PlanResult.failed(r.ids(), Status.STALE, "planner answered " + result.ids().requestId(), System.nanoTime() - now);
            out.add(result);
        }
        return List.copyOf(out);
    }

    /** A quick travel time for ranking many goals: status ESTIMATED, no plan. Empty when the planner has none. */
    default Optional<PlanResult> estimate(PlanRequest request) { return Optional.empty(); }

    /** Which question this is and which picture of the world it was asked about. Echoed in the answer. */
    record Ids(String requestId, String taskId, long epoch, long snapshotId, long obstacleMapVersion) {
        public Ids { id(requestId); id(taskId); time(epoch); time(snapshotId); time(obstacleMapVersion); }
    }

    /** Which origin and axes the coordinates use. 2026 and 2027 differ, so a mismatch is always refused. */
    record Frame(String name) {
        /** Origin at the blue corner, +x toward red. What the rest of this library calls BLUE_FIELD. */
        public static final Frame BLUE_CORNER_2026 = new Frame("blue-corner-2026");
        public Frame { id(name); }
    }

    /** @param fingerprint digest of the field file the planner uses, so both sides know they loaded the same one */
    record FieldRef(FieldIdentity identity, Frame frame, String fingerprint) {
        public FieldRef { Objects.requireNonNull(identity); Objects.requireNonNull(frame); id(fingerprint); }
    }

    /** Names a robot profile. The numbers stay in the profile; the fingerprint proves which numbers. */
    record RobotModelRef(String id, String fingerprint) {
        public RobotModelRef { Geometry.id(id); Geometry.id(fingerprint); }
    }

    /**
     * Where the plan has to pick the robot up.
     *
     * @param accelerationMps2 what the wheels are doing at that moment, ignored unless {@code accelerationKnown}
     * @param timeUs robot time this state applies: usually a little ahead of now, by the time planning takes
     */
    record StartState(Pose2 pose, Velocity2 velocity, Vec2 accelerationMps2, double alphaRadPerSec2,
            boolean accelerationKnown, long timeUs) {
        public StartState { Objects.requireNonNull(pose); Objects.requireNonNull(velocity); Objects.requireNonNull(accelerationMps2); finite(alphaRadPerSec2); time(timeUs); }
        public static StartState moving(Pose2 pose, Velocity2 velocity, long timeUs) { return new StartState(pose, velocity, new Vec2(0, 0), 0, false, timeUs); }
        public static StartState atRest(Pose2 pose, long timeUs) { return moving(pose, Velocity2.zero(), timeUs); }
        public StartState accelerating(Vec2 mps2, double radPerSec2) { return new StartState(pose, velocity, mps2, radPerSec2, true, timeUs); }
    }

    /** Which way the robot faces at a goal: exactly {@code angleRad}, toward {@code target}, or any way at all. */
    record Facing(Kind kind, double angleRad, Vec2 target) {
        public enum Kind { ANGLE, TOWARD, ANY }
        public static final Facing ANY = new Facing(Kind.ANY, 0, null);
        public Facing {
            Objects.requireNonNull(kind); angleRad = angle(angleRad);
            if ((kind == Kind.TOWARD) != (target != null)) throw new IllegalArgumentException("only TOWARD has a target");
        }
        public static Facing angleOf(double rad) { return new Facing(Kind.ANGLE, rad, null); }
        public static Facing toward(Vec2 target) { return new Facing(Kind.TOWARD, 0, target); }
    }

    /** How fast the robot may be going at a goal. */
    record EndSpeed(Kind kind, Velocity2 velocity, double maxMps) {
        public enum Kind { STOP, VALUE, FREE, MAX }
        public static final EndSpeed STOP = new EndSpeed(Kind.STOP, Velocity2.zero(), 0), FREE = new EndSpeed(Kind.FREE, Velocity2.zero(), 0);
        public EndSpeed { Objects.requireNonNull(kind); Objects.requireNonNull(velocity); nonnegative(maxMps); }
        public static EndSpeed exactly(Velocity2 v) { return new EndSpeed(Kind.VALUE, v, 0); }
        public static EndSpeed atMost(double mps) { return new EndSpeed(Kind.MAX, Velocity2.zero(), mps); }
    }

    /**
     * One place to reach: a pose, a region, or a region while facing something.
     *
     * @param radiusM the robot's center may end anywhere this close to {@code positionM}; 0 means exactly there
     * @param stance robot stance on the way to this goal, such as intake out. Empty for the normal one
     */
    record Goal(Vec2 positionM, double radiusM, Facing facing, EndSpeed end, double positionToleranceM,
            double headingToleranceRad, double velocityToleranceMps, double omegaToleranceRadPerSec, String stance) {
        public Goal {
            Objects.requireNonNull(positionM); nonnegative(radiusM); Objects.requireNonNull(facing); Objects.requireNonNull(end);
            nonnegative(positionToleranceM); nonnegative(headingToleranceRad); nonnegative(velocityToleranceMps); nonnegative(omegaToleranceRadPerSec);
            Objects.requireNonNull(stance);
        }
        private static Goal of(Vec2 p, double r, Facing f, EndSpeed e) { return new Goal(p, r, f, e, .01, .02, .02, .05, ""); }
        public static Goal stopAt(Pose2 pose) { return of(pose.position(), 0, Facing.angleOf(pose.headingRad()), EndSpeed.STOP); }
        public static Goal through(Pose2 pose) { return stopAt(pose).with(EndSpeed.FREE); }
        public static Goal inside(Vec2 center, double radiusM) { return of(center, radiusM, Facing.ANY, EndSpeed.FREE); }
        public static Goal facing(Vec2 center, double radiusM, Vec2 target) { return of(center, radiusM, Facing.toward(target), EndSpeed.STOP); }
        public Goal with(EndSpeed e) { return new Goal(positionM, radiusM, facing, e, positionToleranceM, headingToleranceRad, velocityToleranceMps, omegaToleranceRadPerSec, stance); }
        public Goal withTolerance(double m, double rad, double mps, double radPerSec) { return new Goal(positionM, radiusM, facing, end, m, rad, mps, radPerSec, stance); }
        public Goal inStance(String name) { return new Goal(positionM, radiusM, facing, end, positionToleranceM, headingToleranceRad, velocityToleranceMps, omegaToleranceRadPerSec, name); }
    }

    /** Something that never moves, in field coordinates. */
    record StaticShape(String id, Outline outline) {
        public StaticShape { Geometry.id(id); Objects.requireNonNull(outline); }
        /**
         * Reuses a version 1 obstacle that doesn't move. A moving one is refused: its circle already holds
         * everywhere it might go, and the same robot also comes as an {@link ObstacleForecast}.
         */
        public static StaticShape fromV1(PlannerBackend.Obstacle o) {
            if (o.dynamic()) throw new IllegalArgumentException(o.id() + " moves; send it as an ObstacleForecast instead");
            return new StaticShape(o.id(), Outline.circle(o.centerM(), o.envelopeRadiusM()));
        }
    }

    /**
     * Permission to come closer than usual to named things. While the robot's center is inside the circle its
     * outline may come within {@code clearanceM}. Outside, the usual clearance returns over {@code blendM}.
     * Touching (0) is the closest anyone can allow; overlap never is.
     *
     * @param with obstacle ids this covers, or {@link #WALLS}. Everything else keeps its full clearance
     */
    record ContactRegion(String id, Set<String> with, Vec2 centerM, double radiusM, double blendM, double clearanceM, long validUntilUs) {
        /** Stands for the field's border. */
        public static final String WALLS = "walls";
        public ContactRegion {
            Geometry.id(id); with = Set.copyOf(with); with.forEach(Geometry::id); Objects.requireNonNull(centerM);
            nonnegative(radiusM); nonnegative(clearanceM); time(validUntilUs);
            if (with.isEmpty() || with.size() > 64) throw new IllegalArgumentException("a contact region names what it allows");
            if (nonnegative(blendM) < .01) throw new IllegalArgumentException("contact blend must be at least 1 cm");
        }
        /** Clearance needed with the robot's center at x, y. */
        double needed(double usual, double x, double y) {
            if (clearanceM >= usual) return usual;
            double u = (Math.hypot(x - centerM.x(), y - centerM.y()) - radiusM) / blendM;
            return u <= 0 ? clearanceM : u >= 1 ? usual : clearanceM + (usual - clearanceM) * u * u * (3 - 2 * u);
        }
        /** Most the needed clearance can change per meter driven. */
        double slope(double usual) { return clearanceM >= usual ? 0 : 1.5 * (usual - clearanceM) / blendM; }
    }

    /**
     * Everything to stay clear of, as of one snapshot.
     *
     * @param observedUs last moment the sensors that see obstacles really covered the field. An empty list with an old
     *        time means nobody looked, not that the field is empty
     */
    record Scene(long epoch, long snapshotId, long obstacleMapVersion, FieldRef field, Bounds walls,
            List<StaticShape> shapes, List<ObstacleForecast> moving, List<ContactRegion> contacts, long observedUs) {
        public Scene {
            time(epoch); time(snapshotId); time(obstacleMapVersion); Objects.requireNonNull(field); Objects.requireNonNull(walls); time(observedUs);
            shapes = List.copyOf(shapes); moving = List.copyOf(moving); contacts = List.copyOf(contacts);
            if (shapes.size() > MAX_SHAPES || moving.size() > MAX_MOVING || contacts.size() > MAX_CONTACTS) throw new IllegalArgumentException("scene has too many entries");
            Set<String> seen = new HashSet<>();
            seen.add(ContactRegion.WALLS);
            // One robot sent both as a grown circle and as a forecast would count its motion twice.
            for (StaticShape o : shapes) if (!seen.add(o.id())) throw new IllegalArgumentException("obstacle " + o.id() + " appears twice");
            for (ObstacleForecast o : moving) if (!seen.add(o.id())) throw new IllegalArgumentException("obstacle " + o.id() + " appears twice");
        }
    }

    /** The plan being driven and the time on it that matches the new start. The planner looks it up by id. */
    record WarmStart(String planId, double offsetSec) {
        public WarmStart { id(planId); nonnegative(offsetSec); }
    }

    /** @param warmStart may be null */
    record PlanRequest(Ids ids, RobotModelRef robot, StartState start, List<Goal> goals, Scene scene, WarmStart warmStart,
            long issuedUs, long validUntilUs, SearchBudget budget, Cancellation cancellation) {
        public PlanRequest {
            Objects.requireNonNull(ids); Objects.requireNonNull(robot); Objects.requireNonNull(start); Objects.requireNonNull(scene);
            goals = List.copyOf(goals);
            if (goals.isEmpty() || goals.size() > MAX_GOALS) throw new IllegalArgumentException("a request has 1 to " + MAX_GOALS + " goals");
            time(issuedUs); time(validUntilUs); Objects.requireNonNull(budget); Objects.requireNonNull(cancellation);
            if (validUntilUs <= issuedUs) throw new IllegalArgumentException("expired request");
            if (ids.epoch() != scene.epoch() || ids.snapshotId() != scene.snapshotId() || ids.obstacleMapVersion() != scene.obstacleMapVersion()) throw new IllegalArgumentException("request ids name another scene");
            if (start.timeUs() > issuedUs + MAX_LEAD_US) throw new IllegalArgumentException("start lies too far ahead");
            if (scene.observedUs() > issuedUs) throw new IllegalArgumentException("scene observed in the future");
            for (ObstacleForecast o : scene.moving()) if (o.capturedUs() > issuedUs) throw new IllegalArgumentException("obstacle " + o.id() + " measured in the future");
        }
        /** The same question with another budget. */
        public PlanRequest within(SearchBudget b, Cancellation c) { return new PlanRequest(ids, robot, start, goals, scene, warmStart, issuedUs, validUntilUs, b, c); }
    }

    /**
     * Candidates to compare, all in the same scene for the same robot. {@code budget} covers the whole batch
     * and replaces the budgets inside the requests.
     */
    record BatchRequest(List<PlanRequest> requests, SearchBudget budget, Cancellation cancellation) {
        public BatchRequest {
            requests = List.copyOf(requests); Objects.requireNonNull(budget); Objects.requireNonNull(cancellation);
            if (requests.isEmpty() || requests.size() > MAX_BATCH) throw new IllegalArgumentException("a batch has 1 to " + MAX_BATCH + " requests");
            Set<String> seen = new HashSet<>();
            PlanRequest first = requests.get(0);
            for (PlanRequest r : requests) {
                if (!seen.add(r.ids().requestId())) throw new IllegalArgumentException("request " + r.ids().requestId() + " appears twice");
                if (r.scene() != first.scene() && !r.scene().equals(first.scene()) || !r.robot().equals(first.robot())) throw new IllegalArgumentException("candidates in a batch share one scene and one robot");
            }
        }
    }

    enum Status {
        /** Carries a plan. */
        SOLVED,
        /** Carries a duration only. Never drive on it. */
        ESTIMATED,
        TIMEOUT, NO_PATH, CANCELLED, INVALID_INPUT, STALE
    }

    enum Quality {
        /** A simpler planner's path, or a safe stop. */
        BACKUP,
        /** Obeys every limit, but the solver ran out of time to make it faster. */
        FEASIBLE,
        CONVERGED
    }

    /**
     * What could go wrong, for a policy that compares plans.
     *
     * @param closestTo id of what the robot passes closest to, or empty
     * @param closestAtSec plan time of that
     * @param learned whether that obstacle's position came from a model
     * @param laterConflict obstacle the plan would hit if forecasts held past their validity, or empty. Not a reason
     *        to refuse the plan, but a reason to expect a new one
     */
    record Risk(String closestTo, double closestAtSec, boolean learned, String laterConflict, double laterConflictSec) {
        public static final Risk NONE = new Risk("", 0, false, "", 0);
        public Risk { Objects.requireNonNull(closestTo); nonnegative(closestAtSec); Objects.requireNonNull(laterConflict); nonnegative(laterConflictSec); }
    }

    /**
     * The answer to one request.
     *
     * @param plan present only when SOLVED
     * @param minClearanceM smallest gap between outlines. Means nothing without a plan
     * @param limitedBy what holds the plan back most, such as "grip" or "supply current"
     * @param validatedUntilUs how long the check covers. 0 from a planner: only {@link PlanValidationV2} sets it
     */
    record PlanResult(Ids ids, Status status, String reason, MotionPlan plan, Quality quality, double durationSec,
            double minClearanceM, String limitedBy, Risk risk, long solveNanos, long validatedUntilUs) {
        public PlanResult {
            Objects.requireNonNull(ids); Objects.requireNonNull(status); Objects.requireNonNull(reason); Objects.requireNonNull(limitedBy); Objects.requireNonNull(risk);
            nonnegative(durationSec); time(solveNanos); time(validatedUntilUs);
            if (Double.isNaN(minClearanceM)) throw new IllegalArgumentException("clearance is not a number");
            if ((status == Status.SOLVED) != (plan != null) || (plan != null) != (quality != null)) throw new IllegalArgumentException("a plan and its quality come with SOLVED and only then");
            if (plan != null && Math.abs(plan.durationSec() - durationSec) > 1e-9) throw new IllegalArgumentException("duration differs from the plan's");
            if (status != Status.SOLVED && validatedUntilUs != 0) throw new IllegalArgumentException("only a plan can be validated");
            if (status != Status.SOLVED && status != Status.ESTIMATED && reason.isBlank()) throw new IllegalArgumentException("a failure needs a reason");
        }
        public static PlanResult solved(Ids ids, MotionPlan plan, Quality quality, double minClearanceM, String limitedBy, long solveNanos) {
            return new PlanResult(ids, Status.SOLVED, "", plan, quality, plan.durationSec(), minClearanceM, limitedBy, Risk.NONE, solveNanos, 0);
        }
        public static PlanResult estimated(Ids ids, double durationSec, String how, long solveNanos) {
            return new PlanResult(ids, Status.ESTIMATED, how, null, null, durationSec, Double.POSITIVE_INFINITY, "", Risk.NONE, solveNanos, 0);
        }
        public static PlanResult failed(Ids ids, Status status, String reason, long solveNanos) {
            return new PlanResult(ids, status, reason, null, null, 0, Double.POSITIVE_INFINITY, "", Risk.NONE, solveNanos, 0);
        }
        PlanResult checked(double clearance, Risk risk, long untilUs) {
            return new PlanResult(ids, status, reason, plan, quality, durationSec, clearance, limitedBy, risk, solveNanos, untilUs);
        }
    }
}
