package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.frcworldstate.core.MotionPlanner.StaticShape;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.StaleTracks.*;
import static org.frcworldstate.core.V2Fixtures.*;

/** Opponents that go stale, vanish or lack a velocity must grow, not disappear and not spoil the others. */
public final class StaleTracksTest {
    private StaleTracksTest() {}
    private static final long NOW = 5_000_000;
    private static StaleTracks converter(int onField) {
        return new StaleTracks(new StaleTracks.Config(Map.of("robot", new ClassMotion(Outline.circle(.6), 4.5, .6, onField)), Set.of("fuel"), 2, 150_000, 1_500_000, 500_000, 10_000, 100_000));
    }

    public static void run() {
        int before = checks;
        StaleTracks c = converter(0);
        // The first call starts the epoch. Only observations made after that count.
        c.convert(world(0, NOW - 500_000), NOW - 500_000, NOW - 500_000);
        World.ObjectTrack fresh = track(1, "robot", 4, 4, 2, 0, NOW - 50_000, NOW - 50_000), quiet = track(2, "robot", 8, 4, 1, 0, NOW - 400_000, NOW - 400_000);
        Decision d = c.convert(world(1, NOW, fresh, quiet), NOW - 20_000, NOW);
        ok(d.status() == Status.DEGRADED && d.usable() && d.obstacles().size() == 2, "one stale track doesn't throw away the other");
        ok(v1Rejects(fresh, quiet), "version 1 rejects the same list");
        var at = new ObstacleForecast.Instant();
        find(d, 1).at(NOW, at);
        ok(Math.abs(at.x - 4.1) < 1e-9 && Math.abs(at.extra - (.02 + .045 + .03)) < 1e-9, "the fresh one is forecast along its velocity, with 2 sigma, 10 ms of timing error and 50 ms of growth");
        find(d, 2).at(NOW, at);
        ok(at.x == 8 && at.extra > 1.8 && at.vx == 0, "the stale one is a circle that has grown for 0.4 s at 4.5 m/s: " + Math.round(at.extra * 100) / 100.0 + " m");
        ok(find(d, 1).capturedUs() == NOW - 50_000 && find(d, 1).validUntilUs() == NOW + 500_000 && d.observedUs() == NOW - 20_000, "times are the measurement's, not the message's");

        // The tracker moves its estimate forward. Growth and age must start at the measurement.
        d = converter(0).convert(world(1, NOW, track(1, "robot", 4.2, 4, 2, 0, NOW, NOW - 100_000)), NOW, NOW);
        ok(Math.abs(find(d, 1).centerM().x() - 4) < 1e-9 && find(d, 1).capturedUs() == NOW - 100_000, "a propagated estimate goes back to where it was measured");
        d = converter(0).convert(world(1, NOW, track(1, "robot", 4, 4, 0, 0, NOW, NOW)), NOW, NOW);
        ok(d.status() == Status.READY && find(d, 1).growthMps() == 4.5, "a track without a velocity yet grows at top speed");
        d = converter(0).convert(world(1, NOW, track(1, "robot", 4, 4, 9, 0, NOW, NOW)), NOW, NOW);
        ok(find(d, 1).velocityMps().norm() == 0 && find(d, 1).growthMps() == 4.5, "an impossible velocity isn't used");

        // Disappearing.
        d = c.convert(world(2, NOW + 100_000, track(1, "robot", 4.3, 4, 2, 0, NOW + 100_000, NOW + 100_000)), NOW + 90_000, NOW + 100_000);
        ok(d.status() == Status.DEGRADED && d.obstacles().size() == 2 && find(d, 2).centerM().x() == 8, "a track that vanished from the list is still avoided");
        d = c.convert(world(3, NOW + 200_000), NOW + 190_000, NOW + 200_000);
        ok(d.obstacles().size() == 2 && d.detail().startsWith("2 opponents"), "an empty list isn't an empty field");
        d = c.convert(world(4, NOW + 1_200_000), NOW + 1_190_000, NOW + 1_200_000);
        ok(d.status() == Status.TOO_OLD && !d.usable() && d.obstacles().size() == 2 && d.detail().contains("track:1:2"), "after 1.5 s unseen, planning stops and says why");
        d = c.convert(world(5, NOW + 60_000_000), NOW + 60_000_000, NOW + 60_000_000);
        ok(d.status() == Status.TOO_OLD && d.scene(world(5, NOW + 60_000_000), FIELD, WALLS, List.of(), List.of()).moving().size() == 2, "a minute later it's still refused, without an error");
        c.forget(1); c.forget(2);
        d = c.convert(world(6, NOW + 60_100_000), NOW + 60_100_000, NOW + 60_100_000);
        ok(d.status() == Status.READY && d.obstacles().isEmpty(), "until something proves they're gone");

        c = converter(0);
        c.convert(world(1, NOW, tentative(7, NOW)), NOW, NOW);
        d = c.convert(world(2, NOW + 20_000), NOW + 20_000, NOW + 20_000);
        ok(d.status() == Status.READY && d.obstacles().isEmpty(), "a one-frame false detection isn't remembered");
        d = converter(0).convert(world(1, NOW, tentative(7, NOW)), NOW, NOW);
        ok(d.obstacles().size() == 1 && find(d, 7).growthMps() == 4.5, "but it's avoided while it's there");

        c = converter(1);
        c.convert(world(1, NOW, fresh), NOW, NOW);
        d = c.convert(world(2, NOW + 100_000, track(9, "robot", 4.3, 4, 2, 0, NOW + 100_000, NOW + 100_000)), NOW + 100_000, NOW + 100_000);
        ok(d.status() == Status.READY && d.obstacles().size() == 1, "with every opponent in view under new numbers, the old number is dropped");

        // Refusals.
        ok(converter(0).convert(world(1, NOW, track(1, "fuel", 1, 1, 0, 0, NOW, NOW)), NOW, NOW).obstacles().isEmpty(), "game pieces are left out on purpose");
        status(Status.UNKNOWN_CLASS, converter(0).convert(world(1, NOW, fresh, track(3, "cart", 1, 1, 0, 0, NOW, NOW)), NOW, NOW), "an object of unknown size");
        status(Status.NO_POSE, converter(0).convert(world(1, NOW - 100_001, fresh), NOW, NOW), "a stale pose");
        status(Status.INVALID_INPUT, converter(0).convert(world(1, NOW, fresh), NOW + 1, NOW), "an observation from the future");
        status(Status.INVALID_INPUT, converter(0).convert(world(1, NOW, fresh, fresh), NOW, NOW), "one track twice");
        c = converter(0);
        c.convert(world(1, NOW, fresh), NOW, NOW);
        status(Status.INVALID_INPUT, c.convert(world(2, NOW - 10, List.of()), NOW - 10, NOW - 10), "a clock that went backwards");
        c = converter(0);
        c.convert(world(1, NOW, fresh), NOW, NOW);
        World.WorldSnapshot reset = new World.WorldSnapshot(2, 2, 1, FIELD_ID, ego(NOW + 20_000), List.of());
        status(Status.NO_COVERAGE, c.convert(reset, NOW, NOW + 20_000), "an empty list right after a reset");
        ok(c.convert(reset, NOW + 20_000, NOW + 40_000).status() == Status.READY, "and accepts it once the sensors have looked again");
        List<World.ObjectTrack> many = new ArrayList<>();
        for (int i = 0; i < 256; i++) many.add(track(i, "robot", 1, 1, 0, 0, NOW, NOW));
        c = converter(0);
        c.convert(world(1, NOW, many), NOW, NOW);
        status(Status.TOO_MANY, c.convert(world(2, NOW, track(999, "robot", 1, 1, 0, 0, NOW, NOW)), NOW, NOW), "257 obstacles");
        refuses("a scene without obstacle information", () -> converter(0).convert(world(1, NOW - 100_001, fresh), NOW, NOW).scene(world(1, NOW, fresh), FIELD, WALLS, List.of(), List.of()));

        // The two forms of one opponent can't meet in a scene.
        var old = v1Circles(world(1, NOW, fresh)).obstacles().get(0);
        Decision both = converter(0).convert(world(1, NOW, fresh), NOW, NOW);
        ok(old.id().equals(both.obstacles().get(0).id()), "both versions name an opponent the same way");
        refuses("the worst-case circle beside the forecast", () -> both.scene(world(1, NOW, fresh), FIELD, WALLS, List.of(StaticShape.fromV1(old)), List.of()));
        refuses("the same with the circle relabeled as fixed", () -> both.scene(world(1, NOW, fresh), FIELD, WALLS, List.of(new StaticShape(old.id(), Outline.circle(old.centerM(), old.radiusM()))), List.of()));
        System.out.println("StaleTracksTest: " + (checks - before) + " checks passed");
    }

    private static void status(Status want, Decision d, String what) { ok(d.status() == want && !d.usable() && d.obstacles().isEmpty() && !d.detail().isBlank(), want + ": " + what); }
    private static ObstacleForecast find(Decision d, long id) { return d.obstacles().stream().filter(o -> o.id().endsWith(":" + id)).findFirst().orElseThrow(); }
    private static World.EgoState ego(long t) { return new World.EgoState(t, pose(2, 2, 0), Velocity2.zero(), new Uncertainty(1e-4, 0, 1e-4), true); }
    private static World.WorldSnapshot world(long id, long t, World.ObjectTrack... tracks) { return world(id, t, List.of(tracks)); }
    private static World.WorldSnapshot world(long id, long t, List<World.ObjectTrack> tracks) { return new World.WorldSnapshot(id, 1, 1, FIELD_ID, ego(t), tracks); }
    private static World.ObjectTrack track(long id, String type, double x, double y, double vx, double vy, long estimate, long measured) {
        return new World.ObjectTrack(id, 1, type, v(x, y), v(vx, vy), estimate, measured, .9, new Uncertainty(1e-4, 0, 1e-4), World.TrackLifecycle.CONFIRMED, World.EstimateKind.MEASURED, List.of());
    }
    private static World.ObjectTrack tentative(long id, long t) {
        return new World.ObjectTrack(id, 1, "robot", v(5, 5), v(1, 0), t, t, .5, new Uncertainty(1e-4, 0, 1e-4), World.TrackLifecycle.TENTATIVE, World.EstimateKind.MEASURED, List.of());
    }
    private static ObstacleEnvelopeBuilder.Decision v1Circles(World.WorldSnapshot s) {
        return new ObstacleEnvelopeBuilder(new ObstacleEnvelopeBuilder.Config(Map.of("robot", new ObstacleEnvelopeBuilder.ClassGeometry(.6, 4.5, true)), 2, 150_000, 100_000, 1_000_000, 10_000, 0)).build(s, NOW, NOW + 500_000, true);
    }
    private static boolean v1Rejects(World.ObjectTrack... t) { return v1Circles(world(1, NOW, t)).obstacles().isEmpty(); }
}
