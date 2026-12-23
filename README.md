# Odyssey

Path following for FTC mecanum robots. You describe a path as smooth Bézier curves; Odyssey plans
how fast to drive along it (respecting acceleration, braking and how sharp the curves are) and
drives it with kS / kV / kA feedforward plus PID corrections, using a goBILDA Pinpoint for
odometry. It comes with a simulator that runs your OpModes on a model of the robot.

> **Heads up: this is still early.** It works well in the simulator, but it hasn't been proven on a
> real robot or at a competition yet. If you need something solid today,
> [Pedro Pathing](https://pedropathing.com) is more mature and does more. What's still missing is in the
> [roadmap](#roadmap).

## Add it to your project

Odyssey is on JitPack, so you don't have to download or copy anything. Open
`build.dependencies.gradle` in your robot project and add these two lines. A lot of FTC projects already
have the first one.

```gradle
repositories {
    maven { url = 'https://jitpack.io' }
}

dependencies {
    implementation 'com.github.saquer916.odyssey-ftc-pathing:odyssey-ftc:v0.3.0'
}
```

Then sync Gradle. When there's a new version, swap `v0.3.0` for the newest
[tag](https://github.com/saquer916/odyssey-ftc-pathing/tags).

You need FTC SDK 10.3 or newer, because Odyssey uses the Pinpoint driver that comes with it.

### Your first run

You need a mecanum robot with a goBILDA Pinpoint. `AutoTune` measures the robot for you and writes the code, so
there's not much to type:

1. Copy [`AutoTune.java`](examples/AutoTune.java) and [`FastPath.java`](examples/FastPath.java) into your
   TeamCode folder.
2. At the top of `AutoTune`, put in what your motors and Pinpoint are called in the robot configuration, and which
   odometry pods you have. If your names are different from ours, change them in `FastPath` too.
3. Charge the battery and put the robot on field tiles with 2 m clear in front and half a meter everywhere else.
   Then run **Odyssey Auto Tune**. It drives by itself for about 25 seconds, so keep a finger on stop.
4. Paste the code it gives you into `FastPath`. It's on the Driver Station, and in Logcat in Android Studio
   (search for `Odyssey`), where you can copy it.
5. Before you stop it, push the robot 1 m forward by hand. X should say about 1000. If it says about 670 or 1500,
   you picked the wrong pods, so change `PODS` and run it again.
6. Measure `lX` and `lY` with a ruler and change them in `FastPath`. They're how far your wheels are from the
   middle of the robot in mm, front to back and side to side.

If something is wrong, like two motors in each other's ports, `AutoTune` stops and tells you what to check.

Now run `FastPath`. It needs about 1.3 m clear in front of the robot and 1 m to its left. It starts at 40% speed
on purpose. If the robot goes where it should, change `PACE` to 0.7, then to 1. Run `AutoTune` again whenever the
robot gets a lot heavier or lighter.

If it does something weird, [open an issue](https://github.com/saquer916/odyssey-ftc-pathing/issues) and
say what happened. Real robot results are what Odyssey needs most right now.

### Which follower?

There are two. `FastPath` uses `PathFollower`, the newer one. It plans around what your motors can really
do, and in the simulator it's faster and stays closer to the path. How to use it is in
[odyssey-core/README.md](odyssey-core/README.md). `Follower` is the older one, and it's what the rest of
this page is about.

## What's in this repo

| Folder | What it is |
|---|---|
| [`odyssey-core/`](odyssey-core) | The math: geometry, Bézier paths, planning, the followers, PID. Plain Java with no FTC dependencies, so it's unit-tested on a computer. |
| [`odyssey-ftc/`](odyssey-ftc) | The robot side: `MecanumDrive` (turns the follower's output into motor powers) and `PinpointLocalizer`. This is the one you add to your project, and it brings `odyssey-core` with it. |
| [`examples/`](examples) | OpModes to test, tune and drive your first path with. Copy the ones you want into your own TeamCode. |
| [`odyssey-sim/`](odyssey-sim) | The simulator: give it an OpMode `.java` file and it runs it on a modeled robot, then reports where the robot went compared to the path. |
| [`odyssey-gui/`](odyssey-gui) | The [path editor](#path-editor): drag a curve over a picture of the field and copy the code for it. |

## How it works

```mermaid
flowchart LR
    Path["Path<br/>Bézier curves + heading"] --> Profile["VelocityProfile<br/>target speed at each point"]
    Path --> Follower
    Profile --> Follower
    Localizer["PinpointLocalizer<br/>where the robot is"] --> Follower
    Follower -->|"DriveSignal<br/>speed, acceleration, turn"| Drive["MecanumDrive<br/>four motor powers"]
```

**Before the OpMode starts**, the `VelocityProfile` walks the whole path and works out the
fastest safe speed at every point: no faster than the max velocity, slow enough on curves that the
robot doesn't slide (the centripetal limit), and ramping up and down within the acceleration and
braking limits.

**Every loop:**

1. The localizer reads the robot's position and heading from the Pinpoint.
2. The follower finds the closest point on the path and how far along the path that is.
3. It looks up the target speed there. A minimum drive speed keeps the robot from stalling, since
   the plan starts and ends at zero.
4. It combines four things into one command:
   - drive along the path's direction at that speed;
   - a **translational PID** that pulls the robot back toward the path when it drifts sideways;
   - a **heading PID** that turns the robot toward the heading the path wants there;
   - **feedforward acceleration**: speeding up, braking, and the inward pull needed on curves.
5. `MecanumDrive` turns that into four wheel powers with `power = kS + kV·velocity + kA·acceleration`
   per wheel. It scales for battery voltage and, if any wheel would go over 1, scales all four down
   together so the robot keeps its direction.

**Paths.** A `BezierCurve` has four control points plus a heading interpolator: `ConstantInterpolator`,
`LinearInterpolator` (turn from one heading to another), `TangentInterpolator` (face where you're
going), or `FaceTargetInterpolator` (keep facing a point). A `Path` chains curves together.

**Units and directions.** Millimetres and radians, in the Pinpoint's frame: +X is forward, +Y is
left, and positive headings turn counter-clockwise. `resetPosAndIMU()` makes wherever the robot is
the origin.

## Using it in an OpMode

The robot needs four drive motors named `leftFront`, `rightFront`, `leftBack`, `rightBack` and a
Pinpoint named `localizer` in the robot configuration. A complete example is
[`SamplePath`](examples/SamplePath.java); the core of it is:

```java
// init()
GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "localizer");
pinpoint.resetPosAndIMU();
localizer = new PinpointLocalizer(pinpoint);

Path path = new Path(
        new BezierCurve(new Vector2d(0, 0), new Vector2d(200, 0),
                new Vector2d(400, 0), new Vector2d(600, 0), new ConstantInterpolator(0)),
        new BezierCurve(new Vector2d(600, 0), new Vector2d(850, 0),
                new Vector2d(1000, 150), new Vector2d(1000, 400), new LinearInterpolator(0, Math.PI / 2)));
VelocityProfile profile = new VelocityProfile(path, MAX_VELOCITY, MAX_ACCEL, MAX_BRAKE, MAX_CENTRIPETAL, 1.25);

PIDController translational = new PIDController(0, TRANSLATIONAL_kP, TRANSLATIONAL_kI, TRANSLATIONAL_kD);
translational.setOutputLimits(-TRANSLATIONAL_LIMIT, TRANSLATIONAL_LIMIT);
PIDController heading = new PIDController(0, HEADING_kP, HEADING_kI, HEADING_kD);
heading.setOutputLimits(-HEADING_LIMIT, HEADING_LIMIT);

follower = new Follower(path, localizer, profile, translational, heading, MIN_DRIVE_SPEED, FLOOR_CUTOFF);
drive = new MecanumDrive(kS, kV, kA, lX, lY, leftFront, rightFront, leftBack, rightBack, voltageSensor);

// start()
timer = new ElapsedTime();

// loop()
localizer.update();
drive.drive(follower.update(timer.seconds()));
```

### Doing something on the way

Both followers know how far along the path your robot really is: `follower.getDistance()` is what it has driven so
far in mm, and `follower.getDistanceRemaining()` is what's left. That's measured from the robot's position, so if
it gets stuck, the number stops too.

With `PathFollower` you can also tell the plan to do things along the way, so your intake is already down when you
get there:

```java
plan = follower.plan(path, drive.getVoltage());
plan.at(600, () -> intake.setPower(1))
    .at(path.getTotalLength(), () -> intake.setPower(0));
```

Each one runs once, when the robot gets that far. Keep them quick (set a motor or a servo, don't wait for it),
because the robot is still driving while they run. The path editor below shows you which distance is where.

## Setting up and tuning a robot

`AutoTune` from [your first run](#your-first-run) does steps 1 to 3 for you. This is the long way, for when you
want to check something yourself. Do these in order; each one depends on the one before.

1. **`PushTest`.** Push the robot by hand and check the odometry: 1 m forward should read about
   1000 mm of X, pushing left should increase Y, and turning left should increase the heading.
2. **`Drive Sign Check`.** It drives forward, left and counter-clockwise for half a second each and
   should print three PASS lines. If one fails, motor directions or the mecanum mixing are wrong;
   fix that before anything else.
3. **`StaticCoefficientOpMode`, then `kAOpMode`.** These measure kS / kV and then kA. `kAOpMode`
   drives about 1.6 m, so give it room. Put your own `kV` into it first.
4. **Path gains**, for the older `Follower`. Start from the constants in [`SamplePath`](examples/SamplePath.java),
   which were tuned in the simulator, and run `SamplePath` with plenty of space. If the robot
   shakes or oscillates, halve `TRANSLATIONAL_kP` and `TRANSLATIONAL_kI` first.

One rule to keep when changing the speed limits: `MIN_DRIVE_SPEED` must stay above
`(kA / kV) × MAX_BRAKE`, which is about `0.35 × MAX_BRAKE` on this robot. Below that, the braking
feedforward cancels the minimum speed near the end of a path, and the robot stops short.

## Path editor

Instead of guessing control points, you can drag them on a picture of the field:

```
./gradlew :odyssey-gui:run
```

Green is where the robot starts, red is where it ends, and the blue points bend the path. **Add curve** makes the
path longer, and the orange points are where two curves meet. The editor keeps those smooth, so the robot doesn't
have to stop there. The numbers are how far the robot has driven by then, and pointing at the path shows it for
any spot, which is handy for `plan.at()`.

Pick which way your robot faces at the start, press **Copy code**, and paste it over the `path = new Path(...)` in
[`FastPath`](examples/FastPath.java) or [`SamplePath`](examples/SamplePath.java). The robot keeps facing the
same way the whole time, unless you swap the `ConstantInterpolator` for another one.

It doesn't know about obstacles, so check that your robot fits. It also can't open a path again once you close it,
so copy the code first. You need Java 17 or newer.

## Simulator

[`odyssey-sim`](odyssey-sim) runs a real OpMode file
against a model of the robot: DC motors with friction and braking, battery sag, weaker strafing, a
noisy Pinpoint, and loop timing that comes from the OpMode's own hardware calls. Its defaults are
calibrated to the kS / kV / kA measured on this robot.

```
./gradlew :odyssey-sim:run --args="examples/FirstTest.java"
```

It writes `odyssey-sim/out/<OpMode>/report.html` (the path vs where the robot went, plus speed,
wheel powers and battery over time) and `trace.csv`. Details are in
[odyssey-sim/README.md](odyssey-sim/README.md).

**No computer set up for the robot?** A [GitHub Actions workflow](.github/workflows/simulate.yml)
runs the tests and simulates every OpMode in `examples/` on each push. Open the
**Actions** tab, click a run, and the summary shows how each OpMode did; the full reports are under
**Artifacts**.

## Branches

| Branch | What it's for |
|---|---|
| `main` | The stable version, and what this page shows. It moves forward only after `test` has been tried on the real robot. `PathFollower` is the exception: it's here, but has only been simulated so far. |
| `test` | Where finished work comes together. Every pull request targets `test`; this is the branch to build and try. |
| `fix/…`, `docs/…`, `ci/…`, `tune/…`, `sample/…` | One change each. They're opened as a pull request into `test` and can be deleted once merged. |

The flow is: make a branch for one change → open a pull request into `test` → review (the
simulator runs on it) → merge into `test` → try it on the robot → merge `test` into `main`.

## Roadmap

Known limits, roughly in order of importance:

- **Real-robot testing.** Everything after the bug fixes has only been checked in the simulator,
  and that includes `AutoTune`.
- **`Follower`'s limits.** It knows how far the robot has driven, but not how far it *should* be by now, so reaching
  the end relies on the minimum drive speed rule above, its tuned max velocity is 890 mm/s (about
  35 in/s), and each loop re-solves for the robot's position several times. `PathFollower` fixes these.
- **Features teams expect:** saving and opening paths in the editor, more
  localizers, and drawing on a field dashboard.

## Contributing

Help is very welcome, especially with the roadmap, and beginners are welcome too. See
[CONTRIBUTING.md](.github/CONTRIBUTING.md) for how it works, step by step. Pull requests go into the
`test` branch.

## Credits and license

Odyssey is under the [MIT License](LICENSE).

`PIDController` is adapted from Charles Grassin's [SimplyPID](https://github.com/CGrassin/SimplyPID), which is
under the MIT License too.
