package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.follower.FollowerGains;
import com.odysseypathing.follower.PathFollower;
import com.odysseypathing.ftc.PinpointLocalizer;
import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.path.MotionLimits;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

// Measures your robot and writes the code to paste into FastPath: motor directions, odometry pods, kS, kV and kA,
// how it turns and strafes, and how late it reacts to a new power.
// It drives by itself for about 40 s. Needs 2 m clear in front and 0.5 m everywhere else, on field tiles, with
// a charged battery. The code is on the Driver Station, and in Logcat (search for "Odyssey") so you can copy it.
@TeleOp(name = "Odyssey Auto Tune")
public class AutoTune extends LinearOpMode {

    // Change these to match your robot: left front, right front, left back, right back.
    private static final String[] MOTORS = {"leftFront", "rightFront", "leftBack", "rightBack"};
    private static final String PINPOINT = "localizer";
    private static final GoBildaPinpointDriver.GoBildaOdometryPods PODS =
            GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;

    private static final double[] FORWARD = {1, 1, 1, 1};
    private static final double[] LEFT = {-1, 1, 1, -1};
    private static final double[] COUNTERCLOCKWISE = {-1, 1, -1, 1};

    private static final double[] DRIVE_POWERS = {0.35, -0.35, 0.6, -0.6};
    private static final double DRIVE_SECONDS = 1.1;
    private static final double MAX_TRAVEL = 850; // mm
    private static final double SPIN_POWER = 0.5;
    private static final double[] TURN_POWERS = {0.4, 0.6};
    private static final double STRAFE_POWER = 0.5;
    private static final double MAX_DELAY = 0.15; // s

    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final boolean[] motorReversed = new boolean[4];
    private GoBildaPinpointDriver pinpoint;
    private VoltageSensor battery;
    private boolean xReversed;
    private boolean yReversed;
    private double xOffset; // mm
    private double yOffset;
    private double kS;
    private double kV;
    private double kA;
    private double kSStrafe;
    private double kSTurn;
    private double kATurn;
    private double toWheels; // lX + lY, mm
    private double delay;    // s
    private boolean calm;

    private static class Problem extends Exception {
        Problem(String message) {
            super(message);
        }
    }

    @Override
    public void runOpMode() {
        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, MOTORS[i]);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motors[i].setDirection(DcMotorEx.Direction.FORWARD);
        }
        battery = hardwareMap.voltageSensor.iterator().next();
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT);
        pinpoint.setEncoderResolution(PODS);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        pinpoint.resetPosAndIMU();

        while (opModeInInit()) {
            pinpoint.update();
            telemetry.addLine("Drives by itself for about 40 s. Needs 2 m clear in front, 0.5 m around it.");
            telemetry.addLine("Watch the first moves: a little forward, then a little left.");
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.update();
        }
        waitForStart();

        try {
            for (int i = 0; i < 10 && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.CALIBRATING; i++) rest(100);
            if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
                throw new Problem("The Pinpoint says " + pinpoint.getDeviceStatus() + ". Check its cables, then try again.");
            }
            findMotorDirections();
            findPodDirections();
            findPodOffsets();
            measureDrive();
            measureTurning();
            measureStrafing();
            calmDown();
        } catch (Problem problem) {
            setPowers(FORWARD, 0);
            System.out.println("Odyssey | stopped: " + problem.getMessage());
            while (opModeIsActive()) {
                telemetry.addLine("STOPPED");
                telemetry.addLine(problem.getMessage());
                telemetry.update();
            }
            return;
        }
        if (opModeIsActive()) showResults();
    }

    // ---- motors: one wheel at a time. Left wheels turn the robot clockwise when they go forward, and the
    // Pinpoint's gyro is right no matter how the pods are set up.

    private void findMotorDirections() throws Problem {
        for (int i = 0; i < 4; i++) {
            say("Checking " + MOTORS[i]);
            setBrakes(DcMotor.ZeroPowerBehavior.FLOAT); // so the other three don't hold the robot back
            pinpoint.update();
            double start = heading();
            double turned = 0;
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && Math.abs(turned) < 0.06 && timer.seconds() < 1.2) {
                motors[i].setPower(Math.min(0.8, 0.2 + 0.6 * timer.seconds()));
                pinpoint.update();
                turned = heading() - start;
            }
            motors[i].setPower(0);
            if (opModeIsActive() && Math.abs(turned) < 0.06) {
                throw new Problem(MOTORS[i] + " didn't turn the robot. Check its cable and its name in the configuration.");
            }
            motorReversed[i] = turned * COUNTERCLOCKWISE[i] < 0;
            motors[i].setDirection(motorReversed[i] ? DcMotorEx.Direction.REVERSE : DcMotorEx.Direction.FORWARD);
            setBrakes(DcMotor.ZeroPowerBehavior.BRAKE);
            rest(500);
        }
    }

    // ---- pods: which way they count, then how far they are from the middle of the robot

    private void findPodDirections() throws Problem {
        faceForward();
        say("Driving forward");
        Pose2d moved = nudge(FORWARD);
        if (opModeIsActive()) {
            checkPod(moved, moved.getX(), moved.getY(), "forward");
            xReversed = moved.getX() < 0;
        }

        say("Driving left");
        moved = nudge(LEFT);
        if (opModeIsActive()) {
            checkPod(moved, moved.getY(), moved.getX(), "sideways");
            yReversed = moved.getY() < 0;
        }
        pinpoint.setEncoderDirections(direction(xReversed), direction(yReversed));
        // Mixed-up motor names look just like a pod that's mounted backward, so only a person can tell.
        for (int i = 0; i < 8; i++) {
            say("Did it go forward, then left? If not, press stop now.\n"
                    + "Backward: the left and right motor names are mixed up.\n"
                    + "Right: the front and back motor names are mixed up.");
            rest(500);
        }
    }

    // drives until a pod has seen 80 mm, and returns how far it went from the robot's view
    private Pose2d nudge(double[] way) {
        pinpoint.update();
        Pose2d start = pose();
        Pose2d moved = pose().relativeTo(start);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && Math.hypot(moved.getX(), moved.getY()) < 80 && timer.seconds() < 1.2) {
            setPowers(way, Math.min(0.5, 0.2 + 0.4 * timer.seconds()));
            pinpoint.update();
            moved = pose().relativeTo(start);
        }
        setPowers(way, 0);
        rest(600);
        return moved;
    }

    private void checkPod(Pose2d moved, double right, double wrong, String pod) throws Problem {
        if (Math.abs(moved.getHeading()) > 0.35) {
            throw new Problem("The robot turned instead of driving straight. Two motors are probably in each other's ports.");
        }
        if (Math.hypot(right, wrong) < 80) {
            throw new Problem("The " + pod + " pod didn't count, or the robot didn't move. Check the pod's cable, that no motors are"
                    + " in each other's ports, and that the rollers make an X from above.");
        }
        if (Math.abs(wrong) > Math.abs(right)) {
            throw new Problem("The pods are in each other's ports on the Pinpoint. Swap their cables.");
        }
    }

    // With the offsets at 0, a turning pod looks like the robot is moving: the forward pod by -xOffset per radian
    // and the sideways pod by yOffset. Once each way, so drifting to a side cancels out.
    private void findPodOffsets() throws Problem {
        for (int way = 1; way >= -1; way -= 2) {
            say(way == 1 ? "Spinning left" : "Spinning right");
            pinpoint.update();
            Pose2d last = pose();
            double lastHeading = heading();
            double turned = 0;
            double forward = 0;
            double sideways = 0;
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && Math.abs(turned) < 2 * Math.PI) {
                if (timer.seconds() > 10) throw new Problem("The robot turns too slowly. Charge the battery and try again.");
                setPowers(COUNTERCLOCKWISE, way * SPIN_POWER);
                pinpoint.update();
                Pose2d now = pose();
                double turn = heading() - lastHeading;
                double middle = lastHeading + turn / 2;
                double dx = now.getX() - last.getX();
                double dy = now.getY() - last.getY();
                forward += dx * Math.cos(middle) + dy * Math.sin(middle);
                sideways += -dx * Math.sin(middle) + dy * Math.cos(middle);
                turned += turn;
                last = now;
                lastHeading = heading();
            }
            setPowers(COUNTERCLOCKWISE, 0);
            if (!opModeIsActive()) return;
            xOffset += -forward / turned / 2;
            yOffset += sideways / turned / 2;
            rest(700);
        }
        pinpoint.setOffsets(xOffset, yOffset, DistanceUnit.MM);
    }

    // ---- kS, kV, kA: drives back and forth at two powers. Over any bit of time, power * time adds up to
    // kS * time + kV * distance + kA * change in speed, so least squares over all of them gives all three.

    private void measureDrive() throws Problem {
        double[][] sums = new double[3][4];
        for (double power : DRIVE_POWERS) {
            faceForward();
            say(String.format(Locale.US, "Driving at %.2f", power));
            pinpoint.update();
            Pose2d start = pose();
            double way = Math.signum(power);
            double[] piece = new double[3]; // time, distance, power * time
            double pieceSpeed = Double.NaN;
            double lastSpeed = 0;
            double last = 0;
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < DRIVE_SECONDS
                    && Math.abs(pose().relativeTo(start).getX()) < MAX_TRAVEL) {
                setPowers(FORWARD, power);
                double volts = battery.getVoltage();
                pinpoint.update();
                double now = timer.seconds();
                double speed = way * forwardSpeed();
                if (!Double.isNaN(pieceSpeed)) {
                    piece[0] += now - last;
                    piece[1] += (speed + lastSpeed) / 2 * (now - last);
                    piece[2] += Math.abs(power) * volts / 12 * (now - last);
                }
                // friction is different below walking pace
                if (Double.isNaN(pieceSpeed) ? speed > 60 : piece[0] > 0.08) {
                    if (!Double.isNaN(pieceSpeed)) add(sums, piece[0], piece[1], speed - pieceSpeed, piece[2]);
                    piece = new double[3];
                    pieceSpeed = speed;
                }
                last = now;
                lastSpeed = speed;
            }
            setPowers(FORWARD, 0);
            rest(900);
        }
        if (!opModeIsActive()) return;

        double[] k = solve(sums);
        kS = k[0];
        kV = k[1];
        kA = k[2];
        if (!(kS > 0 && kS < 0.4 && kV > 0.0002 && kV < 0.002 && kA > 0 && kA < 0.002)) {
            throw new Problem(String.format(Locale.US, "These don't look right: kS %.4f, kV %.6f, kA %.6f. Check that the"
                    + " wheels aren't slipping and PODS is the right kind, then try again.", kS, kV, kA));
        }
    }

    private static void add(double[][] sums, double time, double distance, double speedChange, double push) {
        double[] row = {time, distance, speedChange, push};
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 4; c++) sums[r][c] += row[r] * row[c];
        }
    }

    // Cramer's rule
    private static double[] solve(double[][] m) {
        double all = determinant(m, 0, 1, 2);
        return new double[] {determinant(m, 3, 1, 2) / all, determinant(m, 0, 3, 2) / all, determinant(m, 0, 1, 3) / all};
    }

    private static double determinant(double[][] m, int a, int b, int c) {
        return m[0][a] * (m[1][b] * m[2][c] - m[1][c] * m[2][b])
                - m[0][b] * (m[1][a] * m[2][c] - m[1][c] * m[2][a])
                + m[0][c] * (m[1][a] * m[2][b] - m[1][b] * m[2][a]);
    }

    // ---- turning: back and forth, the same least squares gives kS, kV and kA for it. A robot always reacts a bit
    // late, so this tries different delays and keeps the one where the powers fit the motion best.

    private void measureTurning() throws Problem {
        faceForward();
        say("Turning back and forth");
        List<double[]> sent = new ArrayList<>(); // time, power
        List<double[]> seen = new ArrayList<>(); // time, heading, turning speed, volts
        ElapsedTime timer = new ElapsedTime();
        double way = 1;
        for (double power : TURN_POWERS) {
            for (int i = 0; i < 6; i++) {
                setPowers(COUNTERCLOCKWISE, way * power);
                double from = timer.seconds();
                sent.add(new double[] {from, way * power});
                while (opModeIsActive() && timer.seconds() < from + 0.3) {
                    double volts = battery.getVoltage();
                    pinpoint.update();
                    seen.add(new double[] {timer.seconds(), heading(), turnSpeed(), volts});
                }
                way = -way;
            }
        }
        setPowers(COUNTERCLOCKWISE, 0);
        rest(500);
        if (!opModeIsActive()) return;

        double[] best = null;
        for (double late = 0; late <= MAX_DELAY; late += 0.002) {
            double[] k = fitTurning(sent, seen, late);
            if (best == null || k[3] < best[3]) {
                best = k;
                delay = late;
            }
        }
        kSTurn = Math.max(0, best[0] - kS);
        toWheels = best[1] / kV;
        kATurn = best[2];
        if (!(best[0] > 0 && best[0] < 0.6 && toWheels > 100 && toWheels < 800 && kATurn > 0)) {
            throw new Problem(String.format(Locale.US, "Turning doesn't look right: kS %.4f, lX + lY %.0f, kATurn %.5f. Check"
                    + " for loose wheels and that the Pinpoint can't move, then try again.", best[0], toWheels, kATurn));
        }
    }

    // kS, kV, kA, and how badly they fit
    private static double[] fitTurning(List<double[]> sent, List<double[]> seen, double late) {
        double[][] sums = new double[3][4];
        double squares = 0;
        double[] piece = new double[3]; // time, angle, power * time
        double pieceSpeed = Double.NaN;
        for (int i = 1; i < seen.size(); i++) {
            double[] last = seen.get(i - 1);
            double[] now = seen.get(i);
            double way = Math.signum(now[2]);
            // friction flips when the robot does, so every piece turns one way
            if (Math.abs(now[2]) < 0.3 || way != Math.signum(last[2]) || Double.isNaN(pieceSpeed)) {
                piece = new double[3];
                pieceSpeed = Math.abs(now[2]) < 0.3 ? Double.NaN : now[2];
                continue;
            }
            piece[0] += now[0] - last[0];
            piece[1] += way * (now[1] - last[1]);
            piece[2] += way * (powerUntil(sent, now[0] - late) - powerUntil(sent, last[0] - late)) * now[3] / 12;
            if (piece[0] > 0.04) {
                add(sums, piece[0], piece[1], way * (now[2] - pieceSpeed), piece[2]);
                squares += piece[2] * piece[2];
                piece = new double[3];
                pieceSpeed = now[2];
            }
        }
        double[] k = solve(sums);
        return new double[] {k[0], k[1], k[2], squares - k[0] * sums[0][3] - k[1] * sums[1][3] - k[2] * sums[2][3]};
    }

    // power * time of everything sent up to then
    private static double powerUntil(List<double[]> sent, double time) {
        double sum = 0;
        for (int i = 0; i < sent.size(); i++) {
            double to = i + 1 < sent.size() ? Math.min(time, sent.get(i + 1)[0]) : time;
            if (to > sent.get(i)[0]) sum += sent.get(i)[1] * (to - sent.get(i)[0]);
        }
        return sum;
    }

    // ---- strafing: kV and kA are known by now, so what's left of the power is friction

    private void measureStrafing() {
        double time = 0;
        double friction = 0;
        for (double way : new double[] {-1, 1, -1, 1}) { // right first, the robot is already left of where it started
            faceForward();
            say("Strafing");
            pinpoint.update();
            Pose2d start = pose();
            double firstSpeed = Double.NaN;
            double last = 0;
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && timer.seconds() < 1 && Math.abs(pose().relativeTo(start).getY()) < 200) {
                setPowers(LEFT, way * STRAFE_POWER);
                double volts = battery.getVoltage();
                pinpoint.update();
                double now = timer.seconds();
                double speed = way * leftSpeed();
                if (!Double.isNaN(firstSpeed)) {
                    time += now - last;
                    friction += (STRAFE_POWER * volts / 12 - kV * speed) * (now - last);
                } else if (speed > 60) {
                    firstSpeed = speed;
                }
                last = now;
            }
            if (!Double.isNaN(firstSpeed)) friction -= kA * (way * leftSpeed() - firstSpeed);
            setPowers(LEFT, 0);
            rest(600);
        }
        kSStrafe = time > 0 ? Math.max(0, friction / time - kS) : kS;
    }

    // ---- the real test: turn 20 degrees and back with Odyssey, and plan for more delay until it stops wobbling

    private void calmDown() {
        delay += 0.004; // a bit too soft is better than a wobble
        for (int i = 0; i < 5 && !calm && opModeIsActive(); i++) {
            faceForward();
            say(String.format(Locale.US, "Checking for a wobble at %.0f ms", delay * 1000));
            PathFollower follower = new PathFollower(new PinpointLocalizer(pinpoint),
                    new MecanumModel(kS, kV, kA, toWheels / 2, toWheels / 2, kSStrafe, kSTurn, kATurn),
                    new MotionLimits(), new FollowerGains().delay(delay));
            Pose2d here = pose();
            int swings = 0;
            ElapsedTime timer = new ElapsedTime();
            for (double turn : new double[] {Math.toRadians(20), 0}) {
                follower.hold(new Pose2d(here.getX(), here.getY(), turn));
                double from = timer.seconds();
                double furthest = Double.NaN;
                double way = 0;
                while (opModeIsActive() && timer.seconds() < from + 1.6) {
                    pinpoint.update();
                    double[] powers = follower.update(timer.seconds(), battery.getVoltage());
                    for (int w = 0; w < 4; w++) motors[w].setPower(powers[w]);
                    if (timer.seconds() < from + 0.5) continue; // still on its way
                    double off = heading() - (Double.isNaN(furthest) ? heading() : furthest);
                    if (Double.isNaN(furthest) || off * way > 0) furthest = heading();
                    if (Math.abs(off) > Math.toRadians(0.6) && off * way <= 0) {
                        if (way != 0) swings++;
                        way = Math.signum(off);
                        furthest = heading();
                    }
                }
            }
            setPowers(FORWARD, 0);
            rest(300);
            calm = swings <= 2;
            if (!calm) delay += 0.015;
        }
    }

    // ---- results

    private void showResults() {
        String code = String.format(Locale.US, "// 1. in place of the same lines\n"
                        + "private static final double kS = %.5f;\n"
                        + "private static final double kV = %.6f;\n"
                        + "private static final double kA = %.6f;\n"
                        + "private static final double lX = %.1f;\n" // only lX + lY matters
                        + "private static final double lY = %.1f;\n"
                        + "// 2. right above pinpointDriver.resetPosAndIMU()\n"
                        + "pinpointDriver.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.%s);\n"
                        + "pinpointDriver.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.%s, GoBildaPinpointDriver.EncoderDirection.%s);\n"
                        + "pinpointDriver.setOffsets(%.1f, %.1f, org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);\n"
                        + "// 3. in place of new MecanumModel(kS, kV, kA, lX, lY)\n"
                        + "new MecanumModel(kS, kV, kA, lX, lY, %.4f, %.4f, %.5f)\n"
                        + "// 4. in place of new FollowerGains()\n"
                        + "new FollowerGains().delay(%.3f)\n",
                kS, kV, kA, toWheels / 2, toWheels / 2, PODS, direction(xReversed), direction(yReversed), xOffset, yOffset,
                kSStrafe, kSTurn, kATurn, delay);
        // MecanumDrive reverses the left side by itself
        if (!motorReversed[0] || motorReversed[1] || !motorReversed[2] || motorReversed[3]) {
            String[] names = {"leftFront", "rightFront", "leftBack", "rightBack"};
            code += "// 5. right below drive = new MecanumDrive(...)\n";
            for (int i = 0; i < 4; i++) {
                code += names[i] + ".setDirection(DcMotorEx.Direction." + (motorReversed[i] ? "REVERSE" : "FORWARD") + ");\n";
            }
        }
        for (String line : code.split("\n")) System.out.println("Odyssey | " + line);

        setBrakes(DcMotor.ZeroPowerBehavior.FLOAT);
        pinpoint.resetPosAndIMU();
        rest(300);
        while (opModeIsActive()) {
            pinpoint.update();
            telemetry.addLine("DONE. Put this in FastPath:");
            telemetry.addLine(code);
            if (!calm) telemetry.addLine("It still wobbles a bit. Check for loose wheels, pods or a loose Pinpoint, then run this again.");
            telemetry.addLine("To check, push the robot 1 m forward. X should say about 1000, and Y goes up to the left.");
            telemetry.addLine("If X goes down, the left and right motor names are mixed up. If Y goes down, it's front and back.");
            telemetry.addData("X", "%.0f", pose().getX());
            telemetry.addData("Y", "%.0f", pose().getY());
            telemetry.update();
        }
    }

    // ---- helpers

    private void setPowers(double[] way, double power) {
        for (int i = 0; i < 4; i++) motors[i].setPower(way[i] * power);
    }

    // back to the way it faced at the start, so it stays in the space it has
    private void faceForward() {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && Math.abs(heading()) > 0.05 && timer.seconds() < 3) {
            double power = Math.min(0.5, 0.2 + 0.2 * Math.abs(heading()) + 0.1 * timer.seconds());
            setPowers(COUNTERCLOCKWISE, -Math.signum(heading()) * power);
            pinpoint.update();
        }
        setPowers(COUNTERCLOCKWISE, 0);
        rest(300);
    }

    private void setBrakes(DcMotor.ZeroPowerBehavior behavior) {
        for (DcMotorEx motor : motors) motor.setZeroPowerBehavior(behavior);
    }

    private void rest(double milliseconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < milliseconds) pinpoint.update();
    }

    private void say(String step) {
        telemetry.addLine(step);
        telemetry.update();
    }

    private static GoBildaPinpointDriver.EncoderDirection direction(boolean reversed) {
        return reversed ? GoBildaPinpointDriver.EncoderDirection.REVERSED : GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }

    private Pose2d pose() {
        return new Pose2d(pinpoint.getPosX(DistanceUnit.MM), pinpoint.getPosY(DistanceUnit.MM), heading());
    }

    private double heading() {
        return pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);
    }

    private double turnSpeed() {
        return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    private double leftSpeed() {
        return pinpoint.getVelY(DistanceUnit.MM) * Math.cos(heading()) - pinpoint.getVelX(DistanceUnit.MM) * Math.sin(heading());
    }

    private double forwardSpeed() {
        return pinpoint.getVelX(DistanceUnit.MM) * Math.cos(heading()) + pinpoint.getVelY(DistanceUnit.MM) * Math.sin(heading());
    }
}
