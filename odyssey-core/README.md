# odyssey-core

The path-following math. Plain Java, no FTC SDK, so it can be tested on a computer:

```
./gradlew :odyssey-core:test
```

Units are mm, seconds and radians. +X is forward, +Y is left, and counterclockwise is positive.

## Two followers

| | `Follower` | `PathFollower` |
|---|---|---|
| Plan | `VelocityProfile`: one top speed and one acceleration | `MotionProfile`: as fast as the motors can go at each point |
| Output | `DriveSignal` for `MecanumDrive.drive()` | four wheel powers for `MecanumDrive.setPowers()` |
| Example | `SamplePath` | `FastPath` |

`Follower` still works the way it did. Paths, curves and heading interpolators are the same for both.

## Using PathFollower

```java
MecanumModel model = new MecanumModel(kS, kV, kA, lX, lY);
PathFollower follower = new PathFollower(localizer, model, new MotionLimits(), new FollowerGains());

// init(): plan ahead, it takes some milliseconds
MotionProfile plan = follower.plan(path, drive.getVoltage());

// start()
follower.follow(plan);

// loop()
localizer.update();
drive.setPowers(follower.update(timer.seconds(), drive.getVoltage()));
if (follower.isDone()) { /* follow the next path */ }
```

- Keep calling `update()` after the path is done, and it holds the end pose.
- To do something on the way, add it to the plan: `plan.at(600, () -> intake.setPower(1))` runs once when the robot
  has driven 600 mm. `follower.getDistance()` and `getProgress()` (0 to 1) say how far along it really is.
- `follower.hold(pose)` goes to a pose close by without a path.
- If the robot is still moving when a path starts, plan with its speed: `follower.plan(path, volts, startSpeed)`.

## First time on a robot

1. Run `AutoTune` and paste what it gives you into `FastPath`. `kS`, `kV` and `kA` matter most.
2. Run `DriveSignCheck` if you didn't use `AutoTune`.
3. Run `FastPath` with `PACE` at 0.4, then 0.7, then 1. `pace` plays the same plan in slow motion.
4. If the robot slips when it starts or stops, lower `maxAccel` or `maxBrake`.

## Settings worth knowing

| Setting | Default | What it does |
|---|---|---|
| `MotionLimits.maxAccel` / `maxBrake` / `maxCentripetal` | 5000 / 4500 / 5000 mm/s² | How hard the wheels may push on the floor. The motors' own limits come from `MecanumModel`. |
| `MotionLimits.cornerCut` | 0 mm | How far the robot may leave the path to round off corners. More is faster. At 0 it slows down for them instead, almost to a stop at 90°. |
| `MotionLimits.headingSlack` | 3° | How far the heading may be off so that turns start and stop smoothly. |
| `FollowerGains.delay` | 0 s | How late the robot reacts, from `AutoTune`. The later it is, the softer it corrects, so it doesn't wobble. |
| `FollowerGains.translation` / `heading` | | Correction strength. They turn an error into an acceleration, so they don't depend on the robot's weight. |

`AutoTune` also measures what strafing and turning need, and how late the robot reacts. Paste those too. If you leave
them out, `MecanumModel` estimates them, and a robot that scrubs a lot or reacts late can wobble.

## How it works

1. **The plan uses the motors' real limits.** At each point, `MotionProfile` asks `MecanumModel` how much acceleration is left. That is a lot from rest, little near top speed, and less when strafing or turning.
2. **The wheels share work.** Four motors make only three motions, so work can move between the front and back wheels without changing how the robot moves. When one wheel runs out of power, another takes over. This is why it's faster through curves.
3. **The plan waits for the robot.** If the robot is slowed down or hit, the plan's clock slows down until it catches up, so it doesn't cut across the field.
4. **It aims at where the robot will be.** Readings are a few ms old when the motors get their power.
5. **It stays on the path first.** When there isn't enough power for everything, it gives up speed along the path, not steering.
