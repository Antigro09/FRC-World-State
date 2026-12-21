# Measured motion for a Java dashboard

Call this on the WorldEngine owner thread right after publishing a snapshot. Existing admission, clock, class association, uncertainty and pose-history checks stay in front of the readout.

```java
import org.frcworldstate.core.MotionReadout;

// After accepting any camera frames and calling engine.publish(ego)
var motion = MotionReadout.latest(engine);
for (var ball : motion.fuel()) {
    System.out.printf("FUEL %d %.2f m/s, projected XY %s, allowance %.2f m%n",
        ball.id(), ball.speedMps(), ball.ahead300msM(), ball.allowance300msM());
}
for (var robot : motion.robots()) {
    System.out.printf("Robot %d velocity %s%n", robot.id(), robot.velocityMps());
}
```

Use a slow dashboard or replay cadence for this diagnostic. It reconstructs fits over bounded retained measurements. Each track provides the ID, last capture time in robot microseconds, sample count, current field XY, velocity vector, modeled deceleration, 300 ms projected XY and a radial allowance. The allowance adds projected track uncertainty to an empirical fit allowance. It has no certified coverage.

Only measured observations enter a fit. Each is projected with the matching historical robot pose, including corrections. A delayed or coasting snapshot never counts as another observation. Reset, invalid localization or expired observations suppress output. Output uses the latest published snapshot's time. A consumer must independently check clock freshness and source health if publishing stops.

Exact class labels are `fuel` and `robot`. Tentative tracks, other labels, tracks older than 250 ms, fewer than three samples, spans below 70 ms and missing pose history are omitted. The FUEL path now uses RollingFit. It tests a local stationary mean against several recent rolling fits, scaled by each latest observation’s reported one-axis noise. A large jump after a steady history can start a new roll. It keeps at most 32 fixes per track and considers slope windows from 75 to 340 ms. Clocks must be in seconds and distances in metres. Roll forecasts stop at zero speed. The robot path extrapolates at constant velocity for at most 550 ms. Weak motion is treated as unresolved and returns zero. The default 2.2 m/s² FUEL prior needs carpet measurements. This dashboard extrapolates free motion. The [V4 simulator](https://github.com/Antigro09/1086-On-The-Fly-A-Star/blob/main/tools/live-sim/V4.md) adds a separate bumper-contact hypothesis from estimated poses. Its measured errors include that hypothesis. Repeat the tests with recorded observations before using the readout on the field.

The stereo dashboard's robot-sized face proposals are diagnostics. They never create semantic robot tracks. Use independent class-specific geometry profiles when observations require different height or stereo models. Keep conservative obstacle handling even when the classifier is unsure. Do not send these forecasts as measurements or drive commands.

Run `bash scripts/test.sh` and `bash scripts/test-vision-adapter.sh ../Custom-Vision-Java ../Custom-Vision`. The synthetic tests include ego translation and rotation, a stationary piece, a rolling piece, a robot, an unknown class, pose correction and expiry. [LiveSim V3](https://github.com/Antigro09/1086-On-The-Fly-A-Star/blob/main/tools/live-sim/FREE.md) uses the same MotionFit with separate simulation-specific contact allowances, field bounds and timeouts.
