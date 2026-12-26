package org.frcworldstate.core;

import java.util.Objects;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;
import static org.frcworldstate.core.PlanValidationV2.*;

/**
 * A re-check of the plan being driven against a newer scene. It solves nothing. When the plan is still
 * clear it may be driven until {@code validatedUntilUs}; otherwise the old limit stands and a new plan is needed.
 *
 * @param progressSec plan time the robot had reached at {@code zeroUs + progressSec}
 * @param zeroUs robot time that now stands for plan time 0. Later than the plan's start when the robot runs late
 * @param validatedUntilUs 0 when refused
 */
public record PlanRenewal(String planId, long snapshotId, long obstacleMapVersion, double progressSec, long zeroUs,
        boolean stillSafe, long validatedUntilUs, Check check, String reason, double minClearanceM, Risk risk) {
    public PlanRenewal {
        id(planId); time(snapshotId); time(obstacleMapVersion); nonnegative(progressSec); time(validatedUntilUs);
        Objects.requireNonNull(check); Objects.requireNonNull(reason); Objects.requireNonNull(risk);
        if (stillSafe != (check == Check.OK) || stillSafe != validatedUntilUs > 0) throw new IllegalArgumentException("only a plan that is still safe gets more time");
    }

    /**
     * Runs off the control loop.
     *
     * @param original the request this plan answered, for its goals and epoch
     * @param measured where the robot really is; {@code progressSec} is the plan time it has reached there
     * @param offPlanM how far from the plan the robot's center, or a corner of a robot turned the wrong way, may be
     *        before the plan says nothing about it
     */
    public static PlanRenewal check(PlanRequest original, MotionPlan plan, StartState measured, double progressSec, Scene newer,
            long currentEpoch, Limits limits, Tolerances tolerances, double offPlanM, long nowUs,
            PlannerBackend.SearchBudget budget, PlannerBackend.Cancellation cancellation) {
        nonnegative(progressSec); nonnegative(offPlanM); time(nowUs);
        long zero = measured.timeUs() - (long) (progressSec * 1e6);
        try {
            Guard guard = new Guard(budget, cancellation);
            guard.check();
            if (original.ids().epoch() != currentEpoch || newer.epoch() != currentEpoch) throw new Refused(Check.WRONG_EPOCH, "the world was reset", progressSec);
            if (newer.snapshotId() < original.ids().snapshotId() || newer.obstacleMapVersion() < original.ids().obstacleMapVersion()) throw new Refused(Check.OLD_SNAPSHOT, "scene is older than the plan", progressSec);
            if (!newer.field().equals(plan.field()) || !newer.walls().equals(original.scene().walls())) throw new Refused(Check.WRONG_FIELD, "the field changed", progressSec);
            if (!plan.robot().equals(limits.robot())) throw new Refused(Check.WRONG_ROBOT, "plan was made for another robot profile", progressSec);
            if (measured.timeUs() > nowUs) throw new Refused(Check.CLOCK_BACKWARDS, "pose measured in the future", progressSec);
            if (nowUs - measured.timeUs() > tolerances.trustSec() * 1e6) throw new Refused(Check.EXPIRED, "pose is too old", progressSec);
            if (progressSec >= plan.durationSec()) throw new Refused(Check.PLAN_FINISHED, "nothing left to drive", progressSec);
            MotionPlan.Sample at = plan.sample(progressSec, new MotionPlan.Sample());
            Vec2 p = measured.pose().position();
            double off = Math.hypot(p.x() - at.x, p.y() - at.y);
            if (off > offPlanM) throw new Refused(Check.OFF_PLAN, "robot is " + Math.round(off * 100) + " cm off the plan", progressSec);
            double turned = Math.abs(angle(measured.pose().headingRad() - at.heading));
            if (turned * limits.outline().reachM() > offPlanM) throw new Refused(Check.OFF_PLAN, "robot is turned " + Math.round(Math.toDegrees(turned)) + " degrees off the plan", progressSec);
            Outline[] outlines = outlines(plan, original.goals(), limits);
            Found found = clear(plan, outlines, progressSec, zero, newer, limits, tolerances, nowUs, guard);
            return new PlanRenewal(plan.planId(), newer.snapshotId(), newer.obstacleMapVersion(), progressSec, zero, true, found.untilUs, Check.OK, "", found.clearance, found.risk());
        } catch (Refused r) {
            return new PlanRenewal(plan.planId(), newer.snapshotId(), newer.obstacleMapVersion(), progressSec, zero, false, 0, r.check, r.getMessage(), 0, Risk.NONE);
        }
    }
}
