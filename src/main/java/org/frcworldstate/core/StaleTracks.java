package org.frcworldstate.core;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Set;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.MotionPlanner.*;

/**
 * Turns tracked opponents into version 2 forecasts. {@link ObstacleEnvelopeBuilder} throws the whole list away
 * when one track goes stale; here that one track becomes a circle that grows at the opponent's top speed and
 * the others stay useful. A confirmed track that disappears is remembered, because not seeing a robot doesn't mean it left.
 *
 * <p>Use this or {@code ObstacleEnvelopeBuilder} for a scene, never both: version 1 circles already contain
 * the motion. Both name a track the same way, so a {@link Scene} holding both is refused.
 *
 * <p>Runs once per camera frame, off the control loop, on one thread.
 */
public final class StaleTracks {
    /**
     * @param outline real size of the opponent, around its center. Use a circle around its corners
     * @param topSpeedMps fastest it can go. Growth while nobody sees it
     * @param growthMps how fast the error of a constant-velocity forecast grows, from recorded matches
     * @param onField how many of these can be on the field besides us, or 0 if unknown. Once that many are
     *        in view, a missing track must be one of them
     */
    public record ClassMotion(Outline outline, double topSpeedMps, double growthMps, int onField) {
        public ClassMotion {
            Objects.requireNonNull(outline); nonnegative(growthMps);
            if (nonnegative(topSpeedMps) == 0) throw new IllegalArgumentException("something that never moves is a StaticShape");
            if (growthMps > topSpeedMps || onField < 0) throw new IllegalArgumentException("invalid class motion");
        }
    }
    /**
     * @param notObstacles object classes to leave out on purpose, such as game pieces. Any other unknown class is an error
     * @param sigma standard deviations of position error to keep clear of
     * @param freshUs a measurement this recent supports a velocity
     * @param maxAgeUs older than this, autonomous planning stops. Match it to {@link MotionSafety.Config#maxTrackAgeUs()}
     * @param forecastUs how far past now a forecast claims to hold
     */
    public record Config(Map<String, ClassMotion> classes, Set<String> notObstacles, double sigma, long freshUs, long maxAgeUs,
            long forecastUs, long timingErrorUs, long maxPoseAgeUs) {
        public Config {
            classes = Map.copyOf(classes); notObstacles = Set.copyOf(notObstacles); classes.keySet().forEach(Geometry::id);
            nonnegative(sigma); time(timingErrorUs);
            SafetySupervisor.positive(freshUs); SafetySupervisor.positive(forecastUs); SafetySupervisor.positive(maxPoseAgeUs);
            if (maxAgeUs < freshUs || maxAgeUs + forecastUs > ObstacleForecast.MAX_LIFE_US) throw new IllegalArgumentException("track ages must satisfy fresh <= max, and max + forecast <= 10 s");
            for (String c : notObstacles) if (classes.containsKey(c)) throw new IllegalArgumentException(c + " can't be both an obstacle and not one");
        }
    }
    public enum Status {
        READY,
        /** Usable. At least one opponent is only a growing circle. */
        DEGRADED,
        /** The list is complete, but some opponent hasn't been seen for too long. Don't plan on it. */
        TOO_OLD,
        NO_POSE, NO_COVERAGE, UNKNOWN_CLASS, TOO_MANY, INVALID_INPUT
    }
    /** @param observedUs goes into {@link Scene#observedUs()} */
    public record Decision(Status status, List<ObstacleForecast> obstacles, long observedUs, String detail) {
        public Decision {
            Objects.requireNonNull(status); obstacles = List.copyOf(obstacles); time(observedUs); Objects.requireNonNull(detail);
            if (status.ordinal() > Status.TOO_OLD.ordinal() && !obstacles.isEmpty()) throw new IllegalArgumentException("a partial list can't be used");
        }
        public boolean usable() { return status == Status.READY || status == Status.DEGRADED; }
        /** Everything to stay clear of, for a request or a safety check. */
        public Scene scene(World.WorldSnapshot s, FieldRef field, PlannerBackend.Bounds walls, List<StaticShape> shapes, List<ContactRegion> contacts) {
            if (status.ordinal() > Status.TOO_OLD.ordinal()) throw new IllegalStateException("no scene without obstacle information: " + detail);
            if (!field.identity().equals(s.field())) throw new IllegalArgumentException("snapshot is from another field");
            return new Scene(s.epoch(), s.id(), s.obstacleMapVersion(), field, walls, shapes, obstacles, contacts, observedUs);
        }
    }
    private record Seen(String type, Vec2 center, double error, long capturedUs) {}

    private final Config config;
    private final Map<Long, Seen> memory = new HashMap<>();
    private long epoch = -1, epochSinceUs, lastNowUs = -1;

    public StaleTracks(Config config) { this.config = Objects.requireNonNull(config); }

    /** Drops an opponent that disappeared, once something else proves it isn't there. */
    public void forget(long trackId) { memory.remove(trackId); }

    /**
     * @param observedUs last time the obstacle sensors really covered the field, from the robot's own sensor
     *        monitoring. Never the time of an empty message, and never guessed from a missing one
     */
    public Decision convert(World.WorldSnapshot snapshot, long observedUs, long nowUs) {
        Objects.requireNonNull(snapshot); time(nowUs); time(observedUs);
        if (nowUs < lastNowUs) { memory.clear(); epoch = -1; lastNowUs = nowUs; return none(Status.INVALID_INPUT, "robot clock went backwards"); }
        lastNowUs = nowUs;
        if (snapshot.epoch() != epoch) { memory.clear(); epoch = snapshot.epoch(); epochSinceUs = nowUs; }
        World.EgoState ego = snapshot.ego();
        if (observedUs > nowUs || ego.timeUs() > nowUs) return none(Status.INVALID_INPUT, "data from the future");
        if (!ego.localizationValid() || nowUs - ego.timeUs() > config.maxPoseAgeUs()) return none(Status.NO_POSE, "no recent pose");
        // A reset cleared the tracker. Until the sensors have looked again, its empty list means nothing.
        if (observedUs < epochSinceUs) return none(Status.NO_COVERAGE, "nothing observed since the last reset");

        Set<Long> present = new HashSet<>();
        Map<String, Integer> inView = new HashMap<>();
        for (World.ObjectTrack t : snapshot.tracks()) {
            if (config.notObstacles().contains(t.objectClass())) continue;
            ClassMotion c = config.classes().get(t.objectClass());
            if (c == null) return none(Status.UNKNOWN_CLASS, "no size or top speed for " + t.objectClass());
            if (t.estimateUs() > nowUs || !present.add(t.id())) return none(Status.INVALID_INPUT, "track " + t.id() + " is repeated or from the future");
            if (nowUs - t.lastMeasurementUs() <= config.freshUs() && t.lifecycle() != World.TrackLifecycle.TENTATIVE) inView.merge(t.objectClass(), 1, Integer::sum);
        }

        List<ObstacleForecast> out = new ArrayList<>();
        int stale = 0;
        String old = "";
        for (World.ObjectTrack t : snapshot.tracks()) {
            ClassMotion c = config.classes().get(t.objectClass());
            if (c == null) continue;
            // The tracker publishes where it thinks the robot is now. Go back to where it was really measured.
            Vec2 v = t.velocityMps(), center = t.positionM().subtract(v.scale((t.estimateUs() - t.lastMeasurementUs()) / 1e6));
            double error = config.sigma() * Math.sqrt(t.uncertainty().maxVariance()) + c.topSpeedMps() * config.timingErrorUs() * 1e-6;
            Seen seen = new Seen(t.objectClass(), center, error, t.lastMeasurementUs());
            // A track that was never confirmed is avoided while it exists. Remembering it would turn one bad frame
            // into an opponent that never goes away.
            if (t.lifecycle() != World.TrackLifecycle.TENTATIVE || memory.containsKey(t.id())) memory.put(t.id(), seen);
            long age = nowUs - t.lastMeasurementUs();
            if (age > config.maxAgeUs()) old = id(t.id());
            // Exactly zero is what the tracker reports when it has no velocity yet, so it isn't proof of standing still.
            boolean known = age <= config.freshUs() && v.norm() > 0 && v.norm() <= c.topSpeedMps() && t.lifecycle() != World.TrackLifecycle.TENTATIVE;
            if (known) out.add(ObstacleForecast.moving(id(t.id()), c.outline(), center, v, error, c.growthMps(), t.lastMeasurementUs(), nowUs + config.forecastUs()));
            else { out.add(growing(t.id(), seen, c, nowUs)); if (age > config.freshUs()) stale++; }
        }
        for (var it = memory.entrySet().iterator(); it.hasNext(); ) {
            var e = it.next();
            if (present.contains(e.getKey())) continue;
            Seen s = e.getValue();
            ClassMotion c = config.classes().get(s.type());
            if (c.onField() > 0 && inView.getOrDefault(s.type(), 0) >= c.onField()) { it.remove(); continue; }
            if (nowUs - s.capturedUs() > config.maxAgeUs()) old = id(e.getKey());
            out.add(growing(e.getKey(), s, c, nowUs));
            stale++;
        }
        if (out.size() > MAX_MOVING) return none(Status.TOO_MANY, "more obstacles than a scene holds");
        if (!old.isEmpty()) return new Decision(Status.TOO_OLD, out, observedUs, old + " hasn't been seen for too long");
        return new Decision(stale == 0 ? Status.READY : Status.DEGRADED, out, observedUs, stale == 0 ? "" : stale + " opponents out of sight");
    }

    private ObstacleForecast growing(long track, Seen s, ClassMotion c, long nowUs) {
        // Someone lost for a minute could be anywhere. Ten seconds of growth already covers the field.
        long valid = Math.min(nowUs + config.forecastUs(), s.capturedUs() + ObstacleForecast.MAX_LIFE_US);
        return ObstacleForecast.anywhere(id(track), c.outline(), s.center(), s.error(), c.topSpeedMps(), s.capturedUs(), valid);
    }
    private String id(long track) { return "track:" + epoch + ":" + track; }
    private static Decision none(Status s, String why) { return new Decision(s, List.of(), 0, why); }
}
