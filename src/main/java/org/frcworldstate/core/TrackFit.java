package org.frcworldstate.core;

import org.frcworldstate.core.Geometry.Vec2;

/** Owner-thread diagnostics. Inputs are field centres at capture in seconds and metres. */
public interface TrackFit {
    void accept(double time,Vec2 point);
    default void observe(double time,Vec2 point,double sigma){accept(time,point);}
    Vec2 at(double time);
    Vec2 speedAt(double time);
    double radius(double time);
    double deceleration();
    double last();
    double residual();
    int count();
    double span();
}
