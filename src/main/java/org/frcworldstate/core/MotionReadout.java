package org.frcworldstate.core;

import java.util.*;
import org.frcworldstate.core.Geometry.Vec2;
import org.frcworldstate.core.World.*;

/**
 * Diagnostic output for the latest admitted snapshot. Call on the WorldEngine owner
 * thread after publish. Reproject retained observations so ego corrections do not look
 * like object motion. Never substitute forecasts for camera observations or clearance.
 */
public record MotionReadout(List<Track> fuel, List<Track> robots) {
    public MotionReadout {
        fuel=List.copyOf(fuel);
        robots=List.copyOf(robots);
    }
    public record Track(long id, long lastCaptureUs, int samples, Vec2 positionM,
                        Vec2 velocityMps, double decelerationMps2, Vec2 ahead300msM,
                        double allowance300msM) {
        public double speedMps(){return velocityMps.norm();}
    }

    public static MotionReadout latest(WorldEngine engine) {
        var snapshots=engine.history();
        if(snapshots.isEmpty())return new MotionReadout(List.of(), List.of());
        var s=snapshots.get(snapshots.size()-1);
        long now=s.ego().timeUs();
        if(!s.ego().localizationValid() || s.epoch()!=engine.epoch())
            return new MotionReadout(List.of(), List.of());
        Map<Long,TrackFit> histories=new HashMap<>();
        for(var t:s.tracks()){
            if(t.lifecycle()==TrackLifecycle.TENTATIVE || now-t.lastMeasurementUs()>250_000)continue;
            if(t.objectClass().equals("fuel")||t.objectClass().equals("robot"))
                histories.put(t.id(),t.objectClass().equals("fuel")?new RollingFit():new MotionFit(false));
        }
        for(var raw:engine.rawHistory()){
            var fit=histories.get(raw.trackId());
            long captured=raw.stamp().captureUs();
            if(fit==null||captured>now||now-captured>570_000)continue;
            engine.poseHistory().sample(captured).filter(EgoState::localizationValid).ifPresent(ego->
                fit.observe(captured/1e6,ego.fieldPose().toField(raw.observation().robotRelativeM()),
                    Math.sqrt(Math.max(.000144,raw.observation().relativeUncertainty().maxVariance()))));
        }
        var balls=new ArrayList<Track>();
        var robots=new ArrayList<Track>();
        double time=now/1e6;
        for(var track:s.tracks()){
            var fit=histories.get(track.id());
            if(fit==null||fit.count()<3||fit.span()<.07||Math.round(fit.last()*1e6)!=track.lastMeasurementUs())continue;
            var velocity=fit.speedAt(time);
            if(velocity.norm()>engine.config().maxObjectSpeedMps())continue;
            var list=track.objectClass().equals("fuel")?balls:robots;
            list.add(new Track(track.id(),track.lastMeasurementUs(),fit.count(),fit.at(time),velocity,
                fit.deceleration(),fit.at(time+.30),fit.radius(time+.30)+Math.sqrt(track.uncertainty().maxVariance())));
        }
        return new MotionReadout(balls,robots);
    }
}
