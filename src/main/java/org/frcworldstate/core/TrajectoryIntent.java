package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Objects;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;

/**
 * What the robot should drive when version 2 plans it. {@link PickupController} keeps deciding what to do and
 * can only say FOLLOW_GEOMETRIC_PATH; while it says so, this carries the timed plan to follow instead.
 * Make one when a plan is accepted or renewed and ask {@link #mayDrive} every loop.
 *
 * <p>Like every intent it is a request to the robot code, never a motor command, and reaching the end of the
 * plan never completes a task.
 *
 * @param zeroUs robot time that stands for plan time 0
 * @param plan null unless the kind is FOLLOW_TRAJECTORY
 */
public record TrajectoryIntent(Kind kind, String taskId, long epoch, long snapshotId, long zeroUs, MotionPlan plan,
        long validatedUntilUs, String reason) {
    public enum Kind { FOLLOW_TRAJECTORY, HOLD }

    public TrajectoryIntent {
        Objects.requireNonNull(kind); id(taskId); time(epoch); time(snapshotId); time(validatedUntilUs); Objects.requireNonNull(reason);
        if ((kind == Kind.FOLLOW_TRAJECTORY) != (plan != null)) throw new IllegalArgumentException("only FOLLOW_TRAJECTORY carries a plan");
        if (plan != null && validatedUntilUs == 0) throw new IllegalArgumentException("a plan has to be checked before it is followed");
        if (plan == null && reason.isBlank()) throw new IllegalArgumentException("say why the robot holds");
    }
    public static TrajectoryIntent hold(Ids ids, String why) { return new TrajectoryIntent(Kind.HOLD, ids.taskId(), ids.epoch(), ids.snapshotId(), 0, null, 0, why); }

    /** Follows an accepted plan, or holds and says why not. */
    public static TrajectoryIntent of(PlanValidationV2.Verdict v) {
        PlanResult r = v.result();
        if (!v.accepted()) return hold(r.ids(), v.check() + (v.detail().isEmpty() ? "" : ": " + v.detail()));
        return new TrajectoryIntent(Kind.FOLLOW_TRAJECTORY, r.ids().taskId(), r.ids().epoch(), r.ids().snapshotId(), r.plan().startUs(), r.plan(), r.validatedUntilUs(), "");
    }

    /** More time on the same plan. A refused renewal changes nothing, so the plan runs out when its last good
     * check does, which leaves the planner that long to replace it. An answer about an older scene is ignored too. */
    public TrajectoryIntent renewed(PlanRenewal r) {
        if (plan == null || !r.stillSafe() || !r.planId().equals(plan.planId()) || r.snapshotId() < snapshotId) return this;
        return new TrajectoryIntent(kind, taskId, epoch, r.snapshotId(), r.zeroUs(), plan, r.validatedUntilUs(), "");
    }

    /**
     * Every condition for driving this plan right now. Creates no objects. False before the plan's start, so keep
     * driving the old plan until this one begins.
     *
     * @param d the pickup controller's decision this loop. Its {@link SafetySupervisor} verdict has the final word
     * @param a this loop's {@link MotionSafety} answer
     */
    public boolean mayDrive(PickupController.Decision d, MotionSafety.Action a, long nowUs) {
        return kind == Kind.FOLLOW_TRAJECTORY && d.safety().permitsMotion() && d.intent() == PickupController.Intent.FOLLOW_GEOMETRIC_PATH
                && d.epoch() == epoch && d.taskId().equals(taskId) && a != MotionSafety.Action.STOP
                && nowUs >= zeroUs && nowUs <= validatedUntilUs;
    }

    /**
     * The same answer in version 1 form, so an unchanged {@link PickupController} moves on to TRANSIT. The path is
     * for its bookkeeping only; drive the plan.
     */
    public static PlannerBackend.Result asV1(PlannerBackend.Request q, PlanValidationV2.Verdict v) {
        PlanResult r = v.result();
        PlannerBackend.GeometricPath path = null;
        PlannerBackend.Status status = switch (r.status()) {
            case SOLVED -> PlannerBackend.Status.SUCCESS;
            case TIMEOUT, ESTIMATED -> PlannerBackend.Status.TIMEOUT;
            case NO_PATH -> PlannerBackend.Status.NO_PATH;
            case CANCELLED -> PlannerBackend.Status.CANCELLED;
            case INVALID_INPUT -> PlannerBackend.Status.INVALID_INPUT;
            case STALE -> PlannerBackend.Status.STALE_RESULT;
        };
        if (status == PlannerBackend.Status.SUCCESS) {
            if (!v.accepted()) throw new IllegalArgumentException("a plan has to be checked before it is followed");
            List<Pose2> poses = new ArrayList<>();
            for (MotionPoint p : r.plan().points()) poses.add(p.pose());
            path = new PlannerBackend.GeometricPath(poses);
        }
        return new PlannerBackend.Result(r.ids().requestId(), r.ids().taskId(), r.ids().epoch(), r.ids().snapshotId(), r.ids().obstacleMapVersion(),
                status, path, null, r.solveNanos(), q.validUntilUs(), CONTRACT_VERSION, r.reason().isBlank() ? "timed plan" : r.reason());
    }
}
