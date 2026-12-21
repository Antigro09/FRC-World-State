package org.frcworldstate.core;

import java.util.List;
import static org.frcworldstate.core.Geometry.*;
import static org.frcworldstate.core.World.*;

final class MotionReadoutTest {
    static void check(boolean ok){if(!ok)throw new AssertionError("motion separation");}
    static void run(){
        // Robot camera translates and turns. The first piece is stationary in field coordinates.
        var engine=TrackerWorkerTest.engine();
        var u=new Uncertainty(.01,0,.01);
        for(int k=0;k<6;k++){
            long time=60_000L*k;
            double t=time/1e6;
            var pose=new Pose2(new Vec2(t,0),.5*t);
            var ego=new EgoState(time,pose,new Velocity2(new Vec2(1,0),.5),u,true);
            engine.addEgo(ego);
            var frame=new ObservationFrame(0,new SourceStamp("cam","boot","cal","mount","sync",k,time,time,0),
                List.of(new Observation("1","fuel",.9,pose.toRobot(new Vec2(2,1)),u),
                        new Observation("2","fuel",.9,pose.toRobot(new Vec2(4+2*t-1.1*t*t,1)),u),
                        new Observation("3","robot",.9,pose.toRobot(new Vec2(2,1+1.5*t)),u),
                        new Observation("4","unknown",.9,pose.toRobot(new Vec2(6,2)),u)));
            check(engine.accept(frame,time).acceptedMeasurements()==4);
            engine.publish(ego);
            if(k<2)check(MotionReadout.latest(engine).fuel().isEmpty());
        }
        var result=MotionReadout.latest(engine);
        check(result.fuel().size()==2&&result.robots().size()==1);
        check(result.fuel().get(0).speedMps()<1e-6);
        var ball=result.fuel().get(1);
        check(Math.abs(ball.speedMps()-1.34)<.01&&ball.ahead300msM().x()>ball.positionM().x());
        check(Math.abs(result.robots().get(0).velocityMps().y()-1.5)<1e-6);
        check(result.robots().get(0).decelerationMps2()==0);
        engine.correctPoses(p->new Pose2(p.position().add(new Vec2(.2,0)),p.headingRad()),300000);
        check(MotionReadout.latest(engine).fuel().isEmpty());
        engine.publish(TrackerWorkerTest.ego(300_000,.5,0,.15));
        check(MotionReadout.latest(engine).fuel().get(0).speedMps()<1e-6);
        engine.publish(TrackerWorkerTest.ego(600_000,.5,0,.15));
        check(MotionReadout.latest(engine).fuel().isEmpty()&&MotionReadout.latest(engine).robots().isEmpty());
        System.out.println("Separate FUEL and robot speed, ego compensation, correction and age checks passed");
    }
}
