package org.frcworldstate.core;

import org.frcworldstate.core.Geometry.Vec2;

/** Static / rolling hypotheses. Search short suffixes so an impact doesn't inherit
 * the velocity of every observation preceding it. Camera noise is per axis in metres. */
public final class RollingFit implements TrackFit {
    private static final int CAPACITY=32;
    private static final Vec2 ZERO=new Vec2(0,0);
    private final Vec2[] points=new Vec2[CAPACITY];
    private final double[] times=new double[CAPACITY];
    private int size;
    private Vec2 position,velocity=ZERO;
    private double last=Double.NEGATIVE_INFINITY,noise=.04,error=.04,drag=2.2;
    public double deceleration(){return drag;}
    public double last(){return last;}
    public double residual(){return error;}
    public int count(){return size;}
    public double span(){return size==0?0:last-times[0];}
    public void accept(double t,Vec2 p){observe(t,p,.04);}
    public void observe(double t,Vec2 p,double sigma){
        if(!Double.isFinite(t)||!Double.isFinite(sigma)||sigma<=0||p==null)
            throw new IllegalArgumentException("expected a finite fix with positive uncertainty");
        if(t<=last)return;
        double dt=t-last;
        noise=Math.max(.012,sigma);
        if(dt>MotionFit.TTL||at(t).subtract(p).norm()>5*dt+4*noise){
            size=0;velocity=ZERO;drag=2.2;
        }
        int first=0;
        while(first<size&&(t-times[first]>.68||size-first>=CAPACITY))first++;
        if(first>0){
            size-=first;
            System.arraycopy(points,first,points,0,size);
            System.arraycopy(times,first,times,0,size);
        }
        points[size]=p;times[size++]=t;
        double sx=0,sy=0,st=0,stt=0,sxt=0,syt=0,ss=0;
        double best=-1,lag=0,scatter=noise;
        Vec2 slope=ZERO,center=p,rest=p;
        boolean wasMoving=velocity.norm()>.18,local=!wasMoving;
        for(int i=size-1;i>=0;i--){
            double x=points[i].x()-p.x(),y=points[i].y()-p.y(),u=times[i]-t;
            int n=size-i;
            sx+=x;sy+=y;st+=u;stt+=u*u;sxt+=x*u;syt+=y*u;ss+=x*x+y*y;
            // Average only the recent stationary patch, never smear a prior impact across it.
            local&=Math.hypot(x-sx/n,y-sy/n)<Math.max(.075,3.35*noise);
            if(local)
                rest=new Vec2(p.x()+sx/n,p.y()+sy/n);
            else if(i<size-1&&-u>.37)break;
            double den=stt-st*st/n;
            if(n<3||-u<.075||-u>.34||den<=1e-9)continue;
            double vx=(sxt-sx*st/n)/den,vy=(syt-sy*st/n)/den;
            double speed=Math.hypot(vx,vy);
            double sse=Math.max(0,ss-(sx*sx+sy*sy)/n-speed*speed*den);
            double fitNoise=Math.sqrt(sse/Math.max(2,2*n-4));
            double evidence=speed*Math.sqrt(den)/noise;
            // Prefer longer windows unless the extra samples fit a different motion.
            double quality=-u*12-1.4*Math.pow(fitNoise/noise,2);
            if(quality<=best||speed>5.5||speed<.32||evidence<(n>=4&&fitNoise<.12*noise?1.9:wasMoving?2.5:4.0))continue;
            if(-(x*vx+y*vy)/speed<Math.max(.065,noise*2.4))continue;
            best=quality;slope=new Vec2(vx,vy);lag=-st/n;
            scatter=fitNoise;center=new Vec2(p.x()+sx/n,p.y()+sy/n);
        }
        // After a kick the history can be a full window of stationary fixes
        // and just one displaced point. Test it against the prior centre.
        if(!wasMoving&&size>=4&&dt<=.125
                &&points[size-2].subtract(position).norm()<2.3*noise
                &&points[size-3].subtract(position).norm()<2.3*noise
                &&points[size-4].subtract(position).norm()<2.3*noise){
            Vec2 jump=p.subtract(position);
            double distance=jump.norm();
            if(distance>Math.max(.080,4.8*noise)&&distance/dt>Math.max(.72,1.55*slope.norm())){
                velocity=jump.scale(Math.min(3.8,distance/dt*.87)/distance);
                position=p;error=1.6*noise;last=t;
                return;
            }
        }
        if(best>-1){
            var direction=slope.scale(1/slope.norm());
            double speed=Math.max(0,slope.norm()-drag*lag);
            if(wasMoving&&dt<=.16&&speed>.4&&
                    velocity.x()*direction.x()+velocity.y()*direction.y()>.97*velocity.norm()){
                double decel=(velocity.norm()-speed)/dt;
                if(decel>.25&&decel<4.5)drag=.88*drag+.12*decel;
            }
            velocity=direction.scale(Math.min(4.8,speed));
            position=center.add(slope.scale(lag)).subtract(direction.scale(drag*lag*lag/3));
            error=Math.max(scatter,.6*noise);
        }else{
            // On abrupt changes trust the latest centre, then rebuild a stationary mean.
            position=rest;
            velocity=ZERO;
            error=noise;
        }
        last=t;
    }
    public Vec2 at(double t){
        if(position==null||!Double.isFinite(t))throw new IllegalStateException("missing fix or invalid time");
        double speed=velocity.norm();
        if(speed<1e-9)return position;
        double dt=Math.min(speed/drag,Math.max(0,t-last));
        return position.add(velocity.scale(dt*(1-.5*drag*dt/speed)));
    }
    public Vec2 speedAt(double t){
        double v=velocity.norm();
        return v==0?ZERO:velocity.scale(Math.max(0,1-drag*Math.max(0,t-last)/v));
    }
    public double radius(double t){
        double age=Math.max(0,t-last);
        return .024+1.4*error+.095*age+Math.min(age,.6)*Math.min(1,velocity.norm()*2)*(.62+.24*velocity.norm());
    }
}
