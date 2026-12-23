package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.follower.FollowerGains;
import com.odysseypathing.follower.PathFollower;
import com.odysseypathing.ftc.MecanumDrive;
import com.odysseypathing.ftc.PinpointLocalizer;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.MotionLimits;
import com.odysseypathing.path.MotionProfile;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.heading.ConstantInterpolator;
import com.odysseypathing.path.heading.LinearInterpolator;

// SamplePath's path with PathFollower, as fast as the motors allow. Needs the same room: ~1.3 m clear ahead
// and ~1 m to the left of where it starts.
@Autonomous(name = "Fast Path - Odyssey")
public class FastPath extends OpMode {

    // Measured on our robot. Get yours from AutoTune, and measure lX and lY with a ruler.
    private static final double kS = 0.11265261;
    private static final double kV = 0.000444;
    private static final double kA = 0.000154;
    private static final double lX = 140.25;
    private static final double lY = 221.75;

    // Slow motion for the first runs. Run DriveSignCheck, then this at 0.4, 0.7 and 1.
    private static final double PACE = 0.4;

    private PinpointLocalizer localizer;
    private MecanumDrive drive;
    private Path path;
    private PathFollower follower;
    private MotionProfile plan;
    private ElapsedTime timer;
    private double finishTime;

    @Override
    public void init() {
        DcMotorEx leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        DcMotorEx leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        DcMotorEx rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();

        GoBildaPinpointDriver pinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "localizer");
        pinpointDriver.resetPosAndIMU();
        localizer = new PinpointLocalizer(pinpointDriver);

        drive = new MecanumDrive(kS, kV, kA, lX, lY, leftFront, rightFront, leftBack, rightBack, voltageSensor);
        follower = new PathFollower(localizer, new MecanumModel(kS, kV, kA, lX, lY),
                new MotionLimits().pace(PACE), new FollowerGains());

        path = new Path(
                new BezierCurve(
                        new Vector2d(0, 0), new Vector2d(200, 0),
                        new Vector2d(400, 0), new Vector2d(600, 0),
                        new ConstantInterpolator(0)),
                new BezierCurve(
                        new Vector2d(600, 0), new Vector2d(850, 0),
                        new Vector2d(1000, 150), new Vector2d(1000, 400),
                        new LinearInterpolator(0, Math.PI / 2)),
                new BezierCurve(
                        new Vector2d(1000, 400), new Vector2d(1000, 533),
                        new Vector2d(1000, 667), new Vector2d(1000, 800),
                        new ConstantInterpolator(Math.PI / 2)));
        plan = follower.plan(path, drive.getVoltage());
        // to do something on the way, 600 mm along the path:
        // plan.at(600, () -> intake.setPower(1));

        telemetry.addLine("Odyssey FastPath ready. Needs ~1.3 m clear ahead and ~1 m to the left.");
        telemetry.addData("Planned time (s)", plan.getDuration());
        telemetry.update();
    }

    @Override
    public void start() {
        follower.follow(plan);
        timer = new ElapsedTime();
    }

    @Override
    public void loop() {
        localizer.update();
        drive.setPowers(follower.update(timer.seconds(), drive.getVoltage()));

        if (follower.isDone() && finishTime == 0) finishTime = timer.seconds();
        telemetry.addData("Pose", localizer.getPose());
        telemetry.addData("Distance driven (mm)", follower.getDistance());
        telemetry.addData("Distance Remaining", follower.getDistanceRemaining());
        telemetry.addData("End error (mm)", follower.getEndError());
        if (finishTime > 0) telemetry.addData("PATH COMPLETE after (s)", finishTime);
        telemetry.update();
    }
}
