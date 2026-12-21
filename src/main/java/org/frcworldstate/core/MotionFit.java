package org.frcworldstate.core;

import java.util.ArrayDeque;
import org.frcworldstate.core.Geometry.Vec2;


/** Short history of measured centers only. All timestamps refer to capture.
 * Fit the recent trajectory, then coast to rest. Abrupt impacts invalidate old fits. */
public final class MotionFit implements TrackFit {
    private static final Vec2 ZERO=new Vec2(0,0);
    private static double dot(Vec2 a,Vec2 b){return a.x()*b.x()+a.y()*b.y();}
    private final boolean rolling;
    /** Set rolling for loose FUEL. Robots use a short constant-velocity forecast. */
    public MotionFit(boolean rolling){this.rolling=rolling;drag=rolling?2.2:0;}
    public double deceleration(){return drag;}
    public double last(){return last;}
    public double residual(){return residual;}
    public int count(){return history.size();}
    public double span(){return history.isEmpty()?0:last-history.getFirst().t();}
    record Fix(double t,Vec2 p){}
    public static final double TTL=.78;
    private final ArrayDeque<Fix> history=new ArrayDeque<>();
    private Vec2 position,velocity=ZERO;
    private double last=Double.NEGATIVE_INFINITY,residual=.05,drag=2.2;
    private Vec2 filtered;
    public void accept(double time,Vec2 z){
        if(!Double.isFinite(time)||z==null)throw new IllegalArgumentException("invalid fix");
        if(time<=last)return;
        double dt=time-last;
        double alpha=filtered==null||dt>TTL?1:z.subtract(filtered).norm()>.15?.84:.36;
        filtered=filtered==null?z:filtered.scale(1-alpha).add(z.scale(alpha));
        if(dt>TTL || z.subtract(at(time)).norm()>.31+.6*dt){
            history.clear();velocity=ZERO;drag=rolling?2.2:0;residual=.05;filtered=z;
        }
        while(!history.isEmpty() && (time-history.getFirst().t()>.32||history.size()>=32))history.removeFirst();
        history.addLast(new Fix(time,z));
        double center=0;
        Vec2 mean=ZERO;
        for(var f:history){center+=f.t()-time;mean=mean.add(f.p());}
        int n=history.size();
        center/=n;mean=mean.scale(1./n);
        double den=0;
        Vec2 num=ZERO;
        for(var f:history){
            double d=f.t()-time-center;
            den+=d*d;num=num.add(f.p().subtract(mean).scale(d));
        }
        Vec2 slope=den<1e-8?ZERO:num.scale(1/den);
        double err=0;
        for(var f:history)err+=f.p().subtract(mean.add(slope.scale(f.t()-time-center))).norm();
        residual=.62*residual+.38*err/n;
        double span=time-history.getFirst().t();
        double threshold=Math.max(.125,3.25*residual);
        boolean moving=n>=3 && span>=.07 && slope.norm()*span>threshold && slope.norm()>.48;
        if(moving){
            // Correct the mid-window velocity for slowing. Learn drag only from
            // consecutive, aligned coasting fits and shrink toward the nominal prior.
            var dir=slope.scale(1/slope.norm());
            double u=Math.max(0,slope.norm()+drag*center);
            // Reject isolated jumps in distant, noisy observations unless net motion agrees.
            if(dot(z.subtract(history.getFirst().p()),dir)<.10)u=0;
            if(rolling&&velocity.norm()>.65&&u>.45&&dt<.2&&dot(dir,velocity)>.95*velocity.norm()){
                double observed=(velocity.norm()-u)/dt;
                if(observed>.2&&observed<5)drag=.83*drag+.17*observed;
            }
            position=mean.add(slope.scale(-center)).subtract(dir.scale(drag*center*center/3));
            velocity=dir.scale(Math.min(5,u));

        }else{
            position=filtered;
            velocity=ZERO;
        }
        last=time;
    }
    public Vec2 at(double t){
        if(history.isEmpty()||!Double.isFinite(t))throw new IllegalStateException("need a measurement and finite time");
        double speed=velocity.norm();
        if(speed==0)return position;
        double dt=Math.min(rolling?speed/drag:.55,Math.max(0,t-last));
        return position.add(velocity.scale(dt*(1-.5*drag*dt/speed)));

    }
    public Vec2 speedAt(double t){
        double v=velocity.norm();
        return v==0?ZERO:velocity.scale(Math.max(0,1-drag*Math.max(0,t-last)/v));
    }
    // An empirical radial allowance in metres. No assumption of Gaussian coverage.
    public double radius(double t){
        double age=Math.max(0,t-last);
        return .044+1.76*residual+.10*age+Math.min(age,.55)*Math.min(1,velocity.norm()*2)*(.61+.26*velocity.norm());
    }
}
