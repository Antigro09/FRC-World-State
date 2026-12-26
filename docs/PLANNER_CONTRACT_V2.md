# Planner contract `frc-planner/2`

Version 2 asks for a timed trajectory and gets one back, with moving obstacles as forecasts instead of
worst-case circles. Version 1 (`PlannerBackend`, see [PLANNER_CONTRACT.md](PLANNER_CONTRACT.md)) is unchanged and
keeps working beside it. Nothing here has run on a robot yet.

- API: `org.frcworldstate.core.MotionPlanner` and the types nested in it. Java 17, `java.base` only.
- Users: any planner on one side, any decision policy on the other. Neither needs to know the other.

```mermaid
flowchart TB
    T[Tracked opponents] --> ST[StaleTracks]
    ST --> SC[Scene: field, shapes, forecasts, contact regions]
    SC --> PQ[PlanRequest or BatchRequest]
    POL[Decision policy or PickupController] --> PQ
    PQ --> MP[MotionPlanner: any planner]
    MP --> PR[PlanResult]
    PR --> V[PlanValidationV2: off the control loop]
    SC --> V
    V -->|accepted| TI[TrajectoryIntent]
    SC --> RN[PlanRenewal: same plan, newer scene]
    RN -->|still safe: more time| TI
    TI --> F[Trajectory follower: 20 ms loop]
    SC --> MS[MotionSafety: 20 ms loop]
    MS -->|CONTINUE, SLOW, STOP| F
    SS[SafetySupervisor: final word] --> F
```

## Units, clocks and origin

| What | Rule |
|---|---|
| Lengths, angles, forces | m, rad counterclockwise, N. Headings in a plan don't wrap |
| Names ending in `Us` | microseconds on the robot clock |
| `SearchBudget`, `solveNanos` | `System.nanoTime()`. Never compare it with robot time |
| Plan times (`t`, `progressSec`) | seconds from the start of the plan |
| `Frame` | names the field origin. 2026 uses `blue-corner-2026`. Give 2027 another name; a mismatch is refused |
| Velocity, acceleration | field frame |
| Wheel forces | robot frame, order front left, front right, back left, back right |

## Request

| Field of `PlanRequest` | Meaning |
|---|---|
| `ids` | request, task, epoch, snapshot and obstacle map. Echoed in the answer |
| `robot` | id and fingerprint of the robot profile. The numbers stay in the profile |
| `start` | pose, velocity, optional acceleration, and the robot time they apply to. May lie up to 30 s ahead, for a second leg |
| `goals` | 1 to 32, in order |
| `scene` | everything to stay clear of |
| `warmStart` | id of the plan being driven and the time on it. May be null |
| `issuedUs`, `validUntilUs` | robot time window for the answer |
| `budget`, `cancellation` | the same types as version 1 |

| `Goal` | Meaning |
|---|---|
| `stopAt(pose)`, `through(pose)` | a pose, stopping or at any speed |
| `inside(center, radius)` | anywhere in a circle, facing anywhere |
| `facing(center, radius, target)` | anywhere in a circle, stopped and facing a point |
| `.with(EndSpeed)` | `STOP`, `FREE`, `exactly(velocity)` or `atMost(speed)` |
| `.withTolerance(...)`, `.inStance("intake")` | how exact, and which robot outline on the way there |

| Field of `Scene` | Meaning |
|---|---|
| `epoch`, `snapshotId`, `obstacleMapVersion`, `field` | which picture of the world this is |
| `walls` | field border |
| `shapes` | things that never move: circle, capsule or convex polygon with up to 32 corners |
| `moving` | one `ObstacleForecast` per opponent |
| `contacts` | where touching something is allowed |
| `observedUs` | when the sensors last really covered the field. An empty list with an old time means nobody looked |

| Field of `ObstacleForecast` | Meaning |
|---|---|
| `outline` | the opponent's real size only. The planner adds our robot once |
| `centerM`, `velocityMps` | measured at `capturedUs`, when the camera saw it, not when the message came |
| `accelerationMps2` or `turnRateRadPerSec`, `maneuverSec` | optional, held for that long. A turn already is an acceleration, so give one or the other |
| `samples`, `stepSec` | optional forecast from a model. `source` LEARNED marks it |
| `uncertaintyM`, `growthMps` | the outline grows by `uncertaintyM + growthMps * age` |
| `validUntilUs` | how long the forecast claims anything, at most 10 s. The opponent is still there afterwards |

`ContactRegion` names what may be touched (`"walls"` or an obstacle id), where, how close and until when. Everything it
doesn't name keeps its full clearance. Overlap is never allowed.

A model may move an obstacle. It must never remove one or make a refused plan acceptable.

## Answer

| Status | Has a plan | Meaning |
|---|---|---|
| `SOLVED` | yes | `quality` says `BACKUP`, `FEASIBLE` (valid, not finished improving) or `CONVERGED` |
| `ESTIMATED` | no | a duration for ranking. Never drive on it |
| `TIMEOUT`, `NO_PATH`, `CANCELLED`, `INVALID_INPUT`, `STALE` | no | `reason` says why |

A `MotionPlan` is a list of `MotionPoint`s: time, pose, velocity, acceleration and optionally wheel forces.
Between two points the acceleration changes in a straight line, and position and velocity are its exact integrals.
`plan.sample(t, sample)` reads any time without creating objects.

`Risk` is for comparing plans: what the robot passes closest to, whether a model placed it, and what the plan would hit
if a forecast stayed true past its validity.

`planAll(batch)` solves up to 64 candidates out of one budget. Answers keep the order of the requests, and each has its own
status. One hard, cancelled or crashing candidate doesn't lose the others. `estimate(request)` is optional and cheap.

## Checking a plan

`PlanValidationV2.validate` runs off the control loop and trusts nothing in the answer.

| Checked | How |
|---|---|
| Ids, epoch, field, origin, robot profile, expiry | must match exactly. The scene may be newer than the request's, never older |
| Start | position, heading, full velocity vector, turn rate, and acceleration when it's known |
| Joints between points | each point must follow from the one before, and small jumps may not add up |
| Speed, acceleration, turning, wheel forces | against plain `Limits`, also between points |
| Goals | reached in order, within tolerance |
| Walls, shapes, opponents | the real bumper outline along the whole motion, each opponent at the matching time |
| End | a plan that ends moving must leave room to brake |
| Budget and cancellation | the check uses up the same budget as the solve, so a planner has to leave a few ms of it |

Collisions aren't checked at sample times. From each instant the check computes how long nothing can possibly touch
and jumps ahead by that much, so a thin or fast obstacle can't slip between samples. It is accurate to 1 mm.

- An opponent counts until its forecast ends. A conflict after that goes into `Risk`, because refusing it would refuse most
  plans longer than a forecast. Renewal catches it once newer forecasts exist.
- An accepted result has `validatedUntilUs`: the first forecast to end, or `trustSec` after the last observation.
- A robot that already touches a wall may leave it, with up to 10 cm of overlap from pose error. A plan that starts inside an opponent's forecast is refused.

`PlanRenewal.check` tests the rest of the plan against a newer scene, from the plan time the robot has reached. A robot too far off
the plan, or turned away from it, is refused. It solves nothing.
Still clear means a later `validatedUntilUs`. Refused means the old limit stands, which is how long there is to get a
new plan. Run it for every new scene.

## Safety check in the robot loop

`MotionSafety.check(input)` runs every 20 ms. It asks: if the robot goes on for one more loop and then brakes, does it stop
clear of everything, with each opponent where it could be at that moment?

| Case | Version 1 `SafetySupervisor` | `MotionSafety` |
|---|---|---|
| Opponent 2.6 m behind, driving away at 2 m/s, robot at 2 m/s | STOP | CONTINUE |
| Opponent that will cross into the braking path | STOP | STOP |
| Driving beside a wall 3 cm away with a square bumper | STOP | CONTINUE |
| Same, while turning so a corner would hit | STOP | STOP |

| Answer | Reasons |
|---|---|
| STOP, bad data | NaN, clock backwards, data from the future, invalid or stale pose, no scene, scene or one track too old, epoch, field or robot changed, pose jumped, plan expired, step limit reached. After a jump or a lost pose it also waits until every opponent has been measured again |
| STOP, geometry | wall, shape or opponent in the braking path |
| SLOW | the same a little later, sensors disconnected, observations aging, robot off its plan, touching an opponent while standing or backing away |
| CONTINUE | clear |

Rules for the robot code:

1. **Obey `stopMode()`.** `STRAIGHT` means brake along the current velocity. `ALONG_PLAN` means stay on the planned path
   and slow its clock down. In a curve beside a wall a straight brake can hit the wall. A follower that can only brake
   straight must not pass a plan to this check.
2. After STOP keep braking until the robot stands, then ask for a new plan.
3. An opponent whose forecast ran out becomes a circle around its last forecast position that grows by
   `expiredGrowthMps`, since it may also have turned round. Use its top speed. Nothing is ever free because it wasn't seen.
4. `SafetySupervisor` still has the final word, with the version 1 circles it needs. It also checks enable, driver
   station, driver cancel and command authority, which `MotionSafety` doesn't. So on the robot the first row of the table
   above still stops until a season owner has qualified `MotionSafety` and changes that on purpose.
5. Without a plan, set `ax`, `ay` and `alpha` to the acceleration this loop is about to command. Left at NaN, `ax` and
   `ay` count as full power straight ahead, which misses a push sideways. With a plan the check compares it with the
   measured velocity and turn rate and brakes from the measured ones.
6. Every number in `MotionSafety.Config` needs a measurement on carpet. There are no defaults.

## Stale and missing opponents

`StaleTracks` turns tracks into forecasts. Version 1's `ObstacleEnvelopeBuilder` rejects the whole list when one track is
stale. Here:

| Track | Becomes |
|---|---|
| Measured recently, with a velocity | a forecast along that velocity, growing slowly |
| Stale, unconfirmed or without a velocity | a circle growing at the opponent's top speed |
| Confirmed, then gone from the list | the same circle, remembered |
| Unseen longer than `maxAgeUs` | still in the list, and the status is `TOO_OLD`: don't plan |
| Unknown object class | the whole list is refused |

An opponent that drives out of view stays `TOO_OLD` until the epoch resets, `forget(id)` is called, or `onField`
opponents are in view at once. Set `onField` from the match schedule if the cameras can see everyone.

**Never send one opponent both ways.** A version 1 circle already contains everywhere the opponent might drive.
Sent next to a forecast it counts the motion twice. Both builders use the same id, so `Scene` refuses that, and
`StaticShape.fromV1` refuses moving obstacles.

## Moving from version 1

| Version 1 | Version 2 |
|---|---|
| `PlannerBackend.plan(Request)` | `MotionPlanner.plan(PlanRequest)`, `planAll`, `estimate` |
| `Goal(pose, tolerances)` | `Goal.stopAt(pose).withTolerance(...)`, up to 32 of them |
| start pose and velocity | `StartState` with time and acceleration |
| `Footprint` | `Limits.outline`, one per stance |
| `Obstacle`, fixed | `StaticShape.fromV1(obstacle)` or an exact `Outline` |
| `Obstacle`, moving | `ObstacleForecast` from `StaleTracks` |
| `GeometricPath` | `MotionPlan` |
| `PlannerValidation` | `PlanValidationV2` |
| `Result.matches` against the saved snapshot | `validate` against the newest scene |
| replan when the obstacle map changes | `PlanRenewal`, and replan only if it's refused |
| `SafetySupervisor` alone | the same, with `MotionSafety` beside it |
| `FOLLOW_GEOMETRIC_PATH` | `TrajectoryIntent` with kind `FOLLOW_TRAJECTORY` |

`PickupController` doesn't change. Give it `TrajectoryIntent.asV1(request, verdict)` as the planner's reply. While it answers
`FOLLOW_GEOMETRIC_PATH`, drive the plan in the `TrajectoryIntent` whenever `mayDrive` says so. It says no
before the plan's start, so keep driving the old plan until then.

## Examples

Ask for a plan, check it and follow it:

```java
TrajectoryIntent plan(MotionPlanner planner, StaleTracks.Decision seen, World.WorldSnapshot snapshot, FieldRef field, RobotModelRef robot,
        Limits limits, StartState start, long nowUs, Cancellation stop) {
    Ids ids = new Ids("request-7", "pickup-3", snapshot.epoch(), snapshot.id(), snapshot.obstacleMapVersion());
    if (!seen.usable()) return TrajectoryIntent.hold(ids, seen.detail());
    var walls = new PlannerBackend.Bounds(0, 0, 16.54, 8.07);
    var touch = new ContactRegion("intake", Set.of(ContactRegion.WALLS), new Vec2(15.9, 7.4), .4, .2, 0, nowUs + 5_000_000);
    Scene scene = seen.scene(snapshot, field, walls, List.of(new StaticShape("hub", Outline.circle(new Vec2(4.6, 4), .6))), List.of(touch));
    var request = new PlanRequest(ids, robot, start, List.of(Goal.through(new Pose2(new Vec2(9, 5), 0)), Goal.stopAt(new Pose2(new Vec2(15, 7), 0)).inStance("intake")),
            scene, null, nowUs, nowUs + 200_000, new SearchBudget(System.nanoTime(), 50_000_000), stop);
    PlanResult result = planner.plan(request);
    return TrajectoryIntent.of(PlanValidationV2.validate(request, result, scene, snapshot.epoch(), limits, Tolerances.DEFAULT, nowUs));
}
```

Real code reads the clock, the newest scene and the epoch again after `plan` returns.

Compare candidates. Check the winner out of the batch's budget, so the check can't run over it:

```java
Verdict best(MotionPlanner planner, BatchRequest batch, Scene newest, long epoch, Limits limits, long nowUs) {
    List<PlanResult> results = planner.planAll(batch);
    int best = -1;
    for (int i = 0; i < results.size(); i++)
        if (results.get(i).status() == MotionPlanner.Status.SOLVED && (best < 0 || results.get(i).durationSec() < results.get(best).durationSec())) best = i;
    if (best < 0) return null;
    PlanRequest request = batch.requests().get(best).within(batch.budget(), batch.cancellation());
    return PlanValidationV2.validate(request, results.get(best), newest, epoch, limits, Tolerances.DEFAULT, nowUs);
}
```

Every robot loop, with `in` filled from the drivetrain and the newest scene:

```java
boolean drive(MotionSafety safety, MotionSafety.Input in, TrajectoryIntent intent, PickupController.Decision decision, MotionPlan.Sample out) {
    in.plan = intent.plan(); in.planEpoch = intent.epoch(); in.planValidUntilUs = intent.validatedUntilUs();
    MotionSafety.Action action = safety.check(in);
    if (!intent.mayDrive(decision, action, in.nowUs)) return false;   // brake, the way safety.stopMode() says
    intent.plan().sample(in.progressSec, out);                        // SLOW: also run the plan's clock slower
    return true;
}
```

## Tests

`scripts/test.sh` runs six suites for version 2: `MotionContractTest`, `SweepTest` (2,700 random motions against brute force),
`PlanValidationV2Test` (every refusal), `MotionSafetyTest` (every reason, 4,000 random closed-loop drives, memory and
time), `StaleTracksTest` and `TrajectoryIntentTest` (a plan through the real `PickupController`). All of it is desktop
software evidence with made-up robot numbers. Braking distance, delays, pose error and time on the
robot's own computer still have to be measured.
