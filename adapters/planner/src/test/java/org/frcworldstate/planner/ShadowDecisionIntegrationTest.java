package org.frcworldstate.planner;

import java.util.List;
import java.util.Set;
import java.util.concurrent.atomic.AtomicLong;
import org.frcworldstate.core.*;
import pathplanning.backend.AStarPlannerBackend;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.ShadowDecisionCoordinator.*;

/** The actual A* backend supplies diagnostic route evidence; no follower or hardware. */
public final class ShadowDecisionIntegrationTest {
    private ShadowDecisionIntegrationTest() {}
    public static void main(String[] args) throws Exception {
        long nowUs = 1_000_000; var clock = new AtomicLong(nowUs);
        var field = new FieldIdentity("synthetic", "shadow-detour", "v1");
        var ego = new World.EgoState(nowUs, new Pose2(new Vec2(1, 1), 0), Velocity2.zero(), new Uncertainty(.001, 0, .001), true);
        var snapshot = new World.WorldSnapshot(1, 3, 5, field, ego, List.of());
        var facts = new World.RobotFacts(ego, true, true, "AUTO", false, true, false, false, false, nowUs);
        var config = new Config(new PlannerBackend.Footprint(.4, .4), new PlannerBackend.Constraints(2, 2, 3),
                new PlannerBackend.Bounds(0, 0, 6, 4), 2_000_000_000L, 500_000, 500_000, 500_000, .5, .1, 1, .5, .2, .2, .2, Set.of("AUTO"));
        var obstacle = new PlannerBackend.Obstacle("synthetic-barrier", new Vec2(2.5, 1), .3, 0, nowUs + 1_000_000, false);
        var task = new Task("detour", Kind.TRANSIT, new PlannerBackend.Goal(new Pose2(new Vec2(4, 1), .7), .02, .05, .1), List.of(), 10);
        var request = new Request("actual-astar", 1, 1, 1, snapshot, facts,
                new Sensing(Possession.UNKNOWN, Readiness.UNKNOWN, nowUs, "synthetic-unavailable-sensors"),
                List.of(task, Task.hold("hold", 0)), List.of(obstacle), true, nowUs, nowUs + 1_000_000, null);
        try (var coordinator = new ShadowDecisionCoordinator(config, new AStarPlannerBackend(clock::get), clock::get)) {
            coordinator.submit(request); Report report = null;
            long deadline = System.nanoTime() + 3_000_000_000L;
            while (report == null && System.nanoTime() < deadline) { report = coordinator.poll(Admission.from(request)).orElse(null); if (report == null) Thread.sleep(1); }
            if (report == null || report.status() != Status.COMPLETE || !"detour".equals(report.selectedTaskId())) throw new AssertionError("actual geometric backend failed shadow detour: " + report);
            var row = report.rankings().get(0);
            if (row.routeDistanceM() <= 3 || row.plannerResult().trajectory() != null || !row.plannerResult().backendId().equals(AStarPlannerBackend.BACKEND_ID))
                throw new AssertionError("route evidence fabricated or ignored obstacle");
            if (report.influencesCommands() || report.measuredSuccess()) throw new AssertionError("shadow acquired command authority");
            System.out.println("ShadowDecisionIntegrationTest: actual A* detour, owner validation and diagnostic-only authority passed");
        }
    }
}
