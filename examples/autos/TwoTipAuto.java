package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.follower.FollowerGains;
import com.odysseypathing.follower.PathFollower;
import com.odysseypathing.ftc.MecanumDrive;
import com.odysseypathing.ftc.PinpointLocalizer;
import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.MotionLimits;
import com.odysseypathing.path.MotionProfile;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.heading.LinearInterpolator;

// BIOBUZZ auto: tips our hive twice without touching a flower, then parks in the loading zone.
//   tip 1: the 4 preloads (the hive already has 3 nectar in it)
//   tip 2: 4 pollen from the garden and 4 from the loading zone
// The robot turns to aim, so it works without a turret. Preload 4 pollen, back against the audience wall.
@Autonomous(name = "Two Tips - Odyssey")
public class TwoTipAuto extends LinearOpMode {

    private static final boolean BLUE = false;

    // From AutoTune.
    private static final double kS = 0.11265261;
    private static final double kV = 0.000444;
    private static final double kA = 0.000154;
    private static final double lX = 140.25;
    private static final double lY = 221.75;

    // Slow motion for the first runs. Try 0.4, then 0.7 and 1. The second tip is only reliable at 1.
    private static final double PACE = 0.4;

    // Shooter and intake. Tune SHOOT_RPM at SHOOT_1, SHOOT_2 is just as far from the hive.
    private static final double SHOOT_RPM = 3200;
    private static final double RPM_TOLERANCE = 80;
    private static final double TICKS_PER_REV = 28; // bare goBILDA motor, no gearbox
    private static final double FEED_POWER = 0.7;
    private static final double EMPTY_SECONDS = 0.6; // no ball for this long means they're all gone
    private static final double GRAB_SECONDS = 1.6;
    private static final double STOPPER_CLOSED = 0;
    private static final double STOPPER_OPEN = 1;

    // Inches and degrees for red. (0, 0) is the middle of the field, +y points away from the audience.
    // These are for the middle of the robot, so START and the WALL spots depend on its size.
    private static final Pose2d START = at(-40.2, -63.5, 90);
    private static final Pose2d SHOOT_1 = at(-43, -46, 45);
    private static final Pose2d SHOOT_2 = at(-43, 46, -45);
    private static final Pose2d GARDEN = at(-49, -64.4, 180);
    private static final Pose2d GARDEN_WALL = at(-60.8, -64.4, 180);
    private static final Pose2d LOADING_1 = at(-52, 27.5, 180);
    private static final Pose2d LOADING_WALL_1 = at(-60.8, 27.5, 180);
    private static final Pose2d LOADING_2 = at(-52, 35.5, 180);
    private static final Pose2d LOADING_WALL_2 = at(-60.8, 35.5, 180);

    private PinpointLocalizer localizer;
    private MecanumDrive drive;
    private PathFollower follower;
    private DcMotorEx intake;
    private DcMotorEx flywheel;
    private Servo stopper;
    private ElapsedTime clock;

    @Override
    public void runOpMode() {
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        stopper = hardwareMap.get(Servo.class, "stopper");
        stopper.setPosition(STOPPER_CLOSED);
        // if one spins the wrong way: flywheel.setDirection(DcMotorEx.Direction.REVERSE);

        GoBildaPinpointDriver pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "localizer");
        // part 2 of what AutoTune shows goes here
        pinpointDriver.resetPosAndIMU();
        localizer = new PinpointLocalizer(pinpointDriver);

        drive = new MecanumDrive(kS, kV, kA, lX, lY, leftFront, rightFront, leftBack, rightBack, voltageSensor);
        // part 5 goes here, if AutoTune shows one
        // parts 3 and 4 go in here
        follower = new PathFollower(localizer, new MecanumModel(kS, kV, kA, lX, lY),
                new MotionLimits().pace(PACE), new FollowerGains());

        telemetry.addLine(BLUE ? "Two tips, BLUE" : "Two tips, RED");
        telemetry.update();
        waitForStart();
        localizer.setPose(START);
        sleep(20); // the Pinpoint needs a moment before it reads back the new pose
        localizer.update();
        clock = new ElapsedTime();

        // tip 1
        spinUp();
        driveTo(SHOOT_1);
        shoot();

        // garden
        driveTo(GARDEN);
        grab(GARDEN_WALL);
        // out from the wall first, then past the flower and the hive
        driveTo(SHOOT_2, at(-40, -62, 0), at(-44, 10, 0));
        shoot();

        // loading zone, this makes tip 2
        // these are in a row along the wall, so grab at both ends of it
        driveTo(LOADING_1);
        grab(LOADING_WALL_1);
        driveTo(LOADING_2);
        grab(LOADING_WALL_2);
        driveTo(SHOOT_2);
        shoot();

        flywheel.setPower(0);
        driveTo(LOADING_WALL_2);
        while (opModeIsActive()) step();
    }

    // Straight there, or along a curve that bends toward the points in between.
    private void driveTo(Pose2d goal, Pose2d... bend) {
        while (opModeIsActive() && Double.isNaN(localizer.getPose().getX())) step(); // wait out a bad reading
        if (!opModeIsActive()) return;
        Pose2d now = localizer.getPose();
        Vector2d from = new Vector2d(now.getX(), now.getY());
        Vector2d to = new Vector2d(goal.getX(), goal.getY());
        Vector2d a = bend.length > 0 ? new Vector2d(bend[0].getX(), bend[0].getY()) : between(from, to, 1 / 3.0);
        Vector2d b = bend.length > 1 ? new Vector2d(bend[1].getX(), bend[1].getY()) : between(from, to, 2 / 3.0);

        MotionProfile plan = follower.plan(new Path(new BezierCurve(from, a, b, to,
                new LinearInterpolator(now.getHeading(), goal.getHeading()))), drive.getVoltage());
        follower.follow(plan);
        ElapsedTime timer = new ElapsedTime();
        // the extra second is for when something is in the way
        while (opModeIsActive() && !follower.isDone() && timer.seconds() < plan.getDuration() + 1) step();
    }

    // Into the pollen along a wall, then back and forth: just leaning on them pins them there.
    private void grab(Pose2d wall) {
        intake.setPower(1);
        driveTo(wall);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < GRAB_SECONDS) {
            localizer.update();
            double forward = timer.seconds() % 0.6 < 0.25 ? -0.25 : 0.3;
            double off = wall.getHeading() - localizer.getPose().getHeading();
            double turn = 1.7 * Math.atan2(Math.sin(off), Math.cos(off));
            drive.setPowers(new double[]{forward - turn, forward + turn, forward - turn, forward + turn});
        }
        intake.setPower(0);
    }

    // Feeds only while the flywheel is at full speed. Every ball slows it down, so once it stays there the robot is empty.
    private void shoot() {
        ElapsedTime sinceBall = new ElapsedTime();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && sinceBall.seconds() < EMPTY_SECONDS && timer.seconds() < 6) {
            step();
            double rpm = flywheel.getVelocity() * 60 / TICKS_PER_REV;
            boolean ready = Math.abs(rpm - SHOOT_RPM) < RPM_TOLERANCE;
            stopper.setPosition(ready ? STOPPER_OPEN : STOPPER_CLOSED);
            intake.setPower(ready ? FEED_POWER : 0);
            if (!ready) sinceBall.reset();
        }
        stopper.setPosition(STOPPER_CLOSED);
        intake.setPower(0);
    }

    private void spinUp() {
        flywheel.setVelocity(SHOOT_RPM * TICKS_PER_REV / 60);
    }

    // One loop of following. After the end of a path this holds the robot there.
    private void step() {
        localizer.update();
        drive.setPowers(follower.update(clock.seconds(), drive.getVoltage()));
        telemetry.addData("Pose", localizer.getPose());
        telemetry.addData("Time", clock.seconds());
        telemetry.update();
    }

    private static Vector2d between(Vector2d from, Vector2d to, double share) {
        return new Vector2d(from.getX() + (to.getX() - from.getX()) * share, from.getY() + (to.getY() - from.getY()) * share);
    }

    // Inches and degrees to Odyssey's mm and radians. The blue side is the red side turned half way around.
    private static Pose2d at(double x, double y, double degrees) {
        double side = BLUE ? -1 : 1;
        return new Pose2d(side * x * 25.4, side * y * 25.4, Math.toRadians(BLUE ? degrees + 180 : degrees));
    }
}
