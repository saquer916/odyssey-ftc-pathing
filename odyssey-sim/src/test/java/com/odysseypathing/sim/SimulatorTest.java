package com.odysseypathing.sim;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Collections;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public class SimulatorTest {
    // Gradle runs tests from the odyssey-sim folder.
    private static final String OPMODES = "../examples/";

    // The constants measured on the real robot, which the default simulated robot is built from.
    private static final double KS = 0.11265261;
    private static final double KV = 0.000444;
    private static final double KA = 0.000154;

    @Rule public TemporaryFolder tmp = new TemporaryFolder();

    private Class<? extends OpMode> compile(String file) throws IOException {
        return OpModeCompiler.compile(new File(file), tmp.newFolder());
    }

    private static Simulation run(Class<? extends OpMode> type, double seconds, String... settings) {
        SimConfig config = SimConfig.defaults();
        for (String s : settings) config.set(s);
        Simulation sim = new Simulation(config);
        sim.run(type, seconds);
        return sim;
    }

    private static Trace.Sample sampleAt(Simulation sim, double time) {
        Trace.Sample best = null;
        for (Trace.Sample s : sim.trace.samples) {
            if (best == null || Math.abs(s.time - time) < Math.abs(best.time - time)) best = s;
        }
        return best;
    }

    private static boolean logged(Simulation sim, String text) {
        for (String line : sim.telemetryLog()) if (line.contains(text)) return true;
        return false;
    }

    // Drives straight forward at a fixed power from START; left side reversed like the tuning OpModes.
    public static class ConstantPower extends OpMode {
        static double power = 0.5;
        private DcMotorEx[] motors;

        @Override
        public void init() {
            String[] names = {"leftFront", "rightFront", "leftBack", "rightBack"};
            motors = new DcMotorEx[4];
            for (int i = 0; i < 4; i++) motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            motors[0].setDirection(DcMotorSimple.Direction.REVERSE);
            motors[2].setDirection(DcMotorSimple.Direction.REVERSE);
        }

        @Override
        public void start() {
            for (DcMotorEx m : motors) m.setPower(power);
        }

        @Override
        public void loop() {}
    }

    public static class SendsNaN extends ConstantPower {
        @Override
        public void loop() {
            hardwareMap.get(DcMotorEx.class, "leftFront").setPower(Double.NaN);
        }
    }

    public static class WrongMotorName extends OpMode {
        @Override public void init() { hardwareMap.get(DcMotorEx.class, "frontLeft"); }
        @Override public void loop() {}
    }

    public static class LinearForward extends LinearOpMode {
        @Override
        public void runOpMode() {
            DcMotorEx[] m = {
                    hardwareMap.get(DcMotorEx.class, "leftFront"), hardwareMap.get(DcMotorEx.class, "rightFront"),
                    hardwareMap.get(DcMotorEx.class, "leftBack"), hardwareMap.get(DcMotorEx.class, "rightBack")};
            m[0].setDirection(DcMotorSimple.Direction.REVERSE);
            m[2].setDirection(DcMotorSimple.Direction.REVERSE);
            waitForStart();
            for (DcMotorEx motor : m) motor.setPower(0.5);
            sleep(1000);
            for (DcMotorEx motor : m) motor.setPower(0);
            while (opModeIsActive()) {
                idle();
            }
        }
    }


    @Test public void firstTestReachesTheEndOfItsPath() throws IOException {
        Simulation sim = run(compile(OPMODES + "FirstTest.java"), 3);
        Report report = new Report(sim, "FirstTest");
        assertNull(sim.failure());
        assertTrue(sim.nanPowerCounts().isEmpty());
        assertEquals(1, report.paths.size());
        assertTrue("ended " + report.endError + " mm from the end", report.endError < 10);
        assertTrue("strayed " + report.maxCrossTrack + " mm from the path", report.maxCrossTrack < 10);
    }

    @Test public void loopTimeComesFromHardwareCalls() throws IOException {
        // FirstTest's loop: pinpoint update 2.5 + voltage read 1.8 + 4 motor writes 1.8 + SDK 1.0 ms
        Simulation sim = run(compile(OPMODES + "FirstTest.java"), 1);
        assertEquals(12.5, sim.loopPeriodsMs.get(sim.loopPeriodsMs.size() / 2), 0.01);
    }

    @Test public void driveSignCheckPasses() throws IOException {
        Simulation sim = run(compile(OPMODES + "DriveSignCheck.java"), 6);
        assertNull(sim.failure());
        assertTrue(logged(sim, "FORWARD PASS"));
        assertTrue(logged(sim, "STRAFE_LEFT PASS"));
        assertTrue(logged(sim, "TURN_CCW PASS"));
    }

    @Test public void driveSignCheckCatchesMirroredMotors() throws IOException {
        // A chassis where the right side is the mirrored one, as main's MecanumDrive assumed.
        Simulation sim = run(compile(OPMODES + "DriveSignCheck.java"), 6,
                "mount.leftFront=1", "mount.leftBack=1", "mount.rightFront=-1", "mount.rightBack=-1");
        assertTrue(logged(sim, "FORWARD FAIL"));
    }

    @Test public void steadySpeedMatchesKsAndKv() {
        ConstantPower.power = 0.5;
        // 3 s at ~870 mm/s would hit the wall from the field center
        Simulation sim = run(ConstantPower.class, 3, "battery.openCircuitVolts=12", "battery.internalOhms=0", "field.walls=false");
        double expected = (0.5 - KS) / KV;
        assertEquals(expected, sampleAt(sim, 2.9).speed, expected * 0.01);
    }

    @Test public void timeConstantMatchesKaOverKv() {
        ConstantPower.power = 0.5;
        Simulation sim = run(ConstantPower.class, 1, "battery.openCircuitVolts=12", "battery.internalOhms=0");
        double steady = (0.5 - KS) / KV;
        assertEquals(0.632 * steady, sampleAt(sim, KA / KV).speed, steady * 0.03);
    }

    @Test public void powerBelowKsDoesNotMoveTheRobot() {
        ConstantPower.power = 0.1;
        Simulation sim = run(ConstantPower.class, 2);
        Trace.Sample last = sim.trace.samples.get(sim.trace.samples.size() - 1);
        assertTrue(Math.abs(last.trueX) < 1.0);
    }

    @Test public void turningDoesNotTurnTheMomentum() {
        // Coasting along +x while spinning, with nothing to push it: zero power on FLOAT, no friction.
        DrivePhysics robot = new DrivePhysics(SimConfig.defaults().set("motor.frictionN=0").set("field.walls=false"));
        robot.vx = 1.0;
        robot.omega = 3.0;
        for (int i = 0; i < 2000; i++) robot.step(0.0005, new double[4], new boolean[4], i * 0.0005);
        assertEquals(3.0, robot.heading, 1e-6);
        double fieldVx = robot.vx * Math.cos(robot.heading) - robot.vy * Math.sin(robot.heading);
        double fieldVy = robot.vx * Math.sin(robot.heading) + robot.vy * Math.cos(robot.heading);
        assertEquals(1.0, fieldVx, 1e-6);
        assertEquals(0.0, fieldVy, 1e-6);
    }

    @Test public void nanPowerArrivesAsZero() {
        ConstantPower.power = 0.0;
        Simulation sim = run(SendsNaN.class, 1);
        assertTrue(sim.nanPowerCounts().get("leftFront") > 0);
        Trace.Sample last = sim.trace.samples.get(sim.trace.samples.size() - 1);
        assertTrue(Math.abs(last.trueX) < 1.0);
    }

    @Test public void unknownDeviceNameFailsLikeTheSdk() {
        Simulation sim = run(WrongMotorName.class, 1);
        assertTrue(sim.failure() instanceof IllegalArgumentException);
        assertTrue(sim.failure().getMessage().contains("Unable to find a hardware device with name \"frontLeft\""));
    }

    @Test public void linearOpModesRun() {
        Simulation sim = run(LinearForward.class, 3);
        assertNull(sim.failure());
        Trace.Sample last = sim.trace.samples.get(sim.trace.samples.size() - 1);
        assertTrue(last.trueX > 300);
        assertEquals("stopped", last.phase);
    }

    @Test
    public void measuringOpModesRunWhateverTheHubIsCalled() throws IOException {
        for (String name : new String[] {"StaticCoefficientOpMode.java", "kAOpMode.java"}) {
            Class<? extends OpMode> type = compile(OPMODES + name);
            assertNull(name, run(type, 1).failure());
            assertNull(name, run(type, 1, "hw.voltageSensor=MyHub").failure());
        }
    }

    @Test public void compileErrorsAreReported() throws IOException {
        File broken = tmp.newFile("Broken.java");
        Files.write(broken.toPath(), Collections.singletonList(
                "public class Broken extends com.qualcomm.robotcore.eventloop.opmode.OpMode { int x = ; }"), StandardCharsets.UTF_8);
        try {
            OpModeCompiler.compile(broken, tmp.newFolder());
            fail("expected a compile error");
        } catch (IllegalArgumentException e) {
            assertTrue(e.getMessage().contains("Broken.java doesn't compile"));
        }
    }

    @Test(expected = IllegalArgumentException.class)
    public void settingTyposAreRejected() {
        SimConfig.defaults().set("robot.mass=12");
    }

    private interface Check {
        void on(Simulation sim, Report report);
    }

    // 1 s into the path, with both followers and both things the driver can do
    private void cutPinpointOut(double seconds, boolean losesPower, Check check) throws IOException {
        for (String name : new String[] {"FastPath", "SamplePath"}) {
            // with pod offsets, like AutoTune says to paste them
            String code = new String(Files.readAllBytes(new File(OPMODES + name + ".java").toPath()), StandardCharsets.UTF_8);
            String reset = "pinpointDriver.resetPosAndIMU();";
            assertTrue(code.contains(reset));
            File file = new File(tmp.newFolder(), name + ".java");
            Files.write(file.toPath(), code.replace(reset, "pinpointDriver.setOffsets(-84, -168, "
                    + "org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.MM);\n" + reset).getBytes(StandardCharsets.UTF_8));
            Class<? extends OpMode> type = compile(file.getPath());
            for (boolean zeros : new boolean[] {false, true}) {
                Simulation sim = run(type, 6, "pinpoint.dropoutStartSeconds=1", "pinpoint.dropoutSeconds=" + seconds,
                        "pinpoint.dropoutZeros=" + zeros, "pinpoint.dropoutLosesPower=" + losesPower);
                assertNull(sim.failure());
                assertTrue(sim.nanPowerCounts().isEmpty());
                check.on(sim, new Report(sim, name));
            }
        }
    }

    private static boolean powerIsOff(Trace.Sample s) {
        for (double p : s.power) if (p != 0) return false;
        return true;
    }

    @Test public void drivesThroughAShortPinpointDropout() throws IOException {
        cutPinpointOut(0.05, false, (sim, report) -> {
            for (double t = 1; t < 1.3; t += 0.01) assertFalse("stopped at " + t, powerIsOff(sampleAt(sim, t)));
            assertTrue("ended " + report.endError + " mm from the end", report.endError < 10);
            assertTrue("strayed " + report.maxCrossTrack + " mm from the path", report.maxCrossTrack < 10);
        });
    }

    @Test public void stopsDuringALongPinpointDropoutAndFinishesAfter() throws IOException {
        cutPinpointOut(0.5, false, (sim, report) -> {
            for (double t = 1.15; t < 1.5; t += 0.01) assertTrue("still driving at " + t, powerIsOff(sampleAt(sim, t)));
            assertTrue("ended " + report.endError + " mm from the end", report.endError < 10);
        });
    }

    @Test public void staysStoppedWhenThePinpointNeverComesBack() throws IOException {
        cutPinpointOut(20, false, (sim, report) -> assertStaysStopped(sim));
    }

    @Test public void staysStoppedWhenThePinpointLostPower() throws IOException {
        cutPinpointOut(0.5, true, (sim, report) -> assertStaysStopped(sim));
        cutPinpointOut(0.001, true, (sim, report) -> assertStaysStopped(sim)); // no bad reading at all
    }

    private static void assertStaysStopped(Simulation sim) {
        Trace.Sample cut = sampleAt(sim, 1);
        Trace.Sample end = sampleAt(sim, 6);
        assertEquals(0, end.speed, 1);
        assertEquals(sampleAt(sim, 3).trueX, end.trueX, 0.1);
        double rolled = Math.hypot(end.trueX - cut.trueX, end.trueY - cut.trueY);
        assertTrue("rolled " + rolled + " mm", rolled < 300);
    }

    // the code AutoTune writes, without the "Odyssey | " in front
    private String autoTune(String... settings) throws IOException {
        Class<? extends OpMode> type = compile(OPMODES + "AutoTune.java");
        PrintStream console = System.out;
        ByteArrayOutputStream printed = new ByteArrayOutputStream();
        System.setOut(new PrintStream(printed, true, "UTF-8"));
        try {
            Simulation sim = run(type, 60, settings);
            assertNull(sim.failure());
            for (Trace.Sample s : sim.trace.samples) {
                assertTrue("left its space: " + s.trueX + ", " + s.trueY, s.trueX > -500 && s.trueX < 1500 && Math.abs(s.trueY) < 500);
            }
        } finally {
            System.setOut(console);
        }
        return printed.toString("UTF-8").replace("Odyssey | ", "");
    }

    private static double constant(String code, String name) {
        Matcher m = Pattern.compile(name + " = ([0-9.]+);").matcher(code);
        assertTrue(name + " is missing from:\n" + code, m.find());
        return Double.parseDouble(m.group(1));
    }

    @Test
    public void autoTuneMeasuresTheRobot() throws IOException {
        String code = autoTune();
        assertEquals(KS, constant(code, "kS"), 0.005);
        assertEquals(KV, constant(code, "kV"), 0.00001);
        assertEquals(KA, constant(code, "kA"), 0.000008);
        assertEquals(140.25 + 221.75, constant(code, "lX") + constant(code, "lY"), 15);
        assertFalse("MecanumDrive already has these directions", code.contains("setDirection("));
    }

    @Test
    public void autoTuneFindsBackwardMotorsAndPods() throws IOException {
        String code = autoTune("mount.leftFront=1", "mount.rightBack=-1", "robot.massKg=9", "motor.freeSpeedMmPerSec=3200",
                "pinpoint.podsMatchCode=false", "pinpoint.xPodOffsetMm=-84", "pinpoint.yPodOffsetMm=-168", "pinpoint.xPodReversed=true");
        assertEquals(1 / 3200.0, constant(code, "kV"), 0.00001);
        assertTrue(code, code.contains("leftFront.setDirection(DcMotorEx.Direction.FORWARD)"));
        assertTrue(code, code.contains("rightFront.setDirection(DcMotorEx.Direction.FORWARD)"));
        assertTrue(code, code.contains("leftBack.setDirection(DcMotorEx.Direction.REVERSE)"));
        assertTrue(code, code.contains("rightBack.setDirection(DcMotorEx.Direction.REVERSE)"));
        assertTrue(code, code.contains("EncoderDirection.REVERSED, GoBildaPinpointDriver.EncoderDirection.FORWARD"));
        Matcher offsets = Pattern.compile("setOffsets\\(([-0-9.]+), ([-0-9.]+),").matcher(code);
        assertTrue(offsets.find());
        assertEquals(-84, Double.parseDouble(offsets.group(1)), 1);
        assertEquals(-168, Double.parseDouble(offsets.group(2)), 1);
    }

    @Test
    public void autoTuneWaitsBeforeItDrivesFarSoAPersonCanStopIt() throws IOException {
        // left and right motor names mixed up, so forward is backward
        Simulation sim = run(compile(OPMODES + "AutoTune.java"), 10, "hw.leftFront=rightFront", "hw.rightFront=leftFront",
                "hw.leftBack=rightBack", "hw.rightBack=leftBack");
        assertNull(sim.failure());
        for (double t = 7; t < 10; t += 0.1) {
            assertTrue("driving at " + t, powerIsOff(sampleAt(sim, t)));
            assertTrue("already at " + sampleAt(sim, t).trueX, sampleAt(sim, t).trueX > -200);
        }
    }

    // reacts 45 ms late, sticks when it stops and scrubs when it turns
    private static final String[] LATE = {"motor.delayMs=30", "pinpoint.delayMs=15", "drive.turnScrubNm=1",
            "motor.stiction=1.3", "robot.lXmm=150", "robot.lYmm=155", "robot.massKg=9.8", "robot.inertiaKgM2=0.25"};

    // how often the robot turns back by more than a degree after the end of FastPath
    private int swings(String fastPath) throws IOException {
        File file = new File(tmp.newFolder(), "FastPath.java");
        Files.write(file.toPath(), fastPath.getBytes(StandardCharsets.UTF_8));
        Simulation sim = run(OpModeCompiler.compile(file, tmp.newFolder()), 8, LATE);
        assertNull(sim.failure());
        int swings = 0;
        double way = 0;
        double furthest = sampleAt(sim, 5).trueHeading;
        for (Trace.Sample s : sim.trace.samples) {
            if (s.time < 5) continue;
            double off = s.trueHeading - furthest;
            if (off * way > 0) furthest = s.trueHeading;
            if (Math.abs(off) > Math.toRadians(1) && off * way <= 0) {
                swings++;
                way = Math.signum(off);
                furthest = s.trueHeading;
            }
        }
        return swings;
    }

    private static String pasted(String code, String into, String place, String part) {
        assertTrue(place + " isn't in FastPath", into.contains(place));
        Matcher m = Pattern.compile("(?m)^" + part + ".*$").matcher(code);
        assertTrue(part + " is missing from:\n" + code, m.find());
        return into.replace(place, m.group());
    }

    @Test
    public void autoTuneStopsTheWobble() throws IOException {
        String before = new String(Files.readAllBytes(new File(OPMODES + "FastPath.java").toPath()), StandardCharsets.UTF_8);
        assertTrue("this robot should wobble without AutoTune", swings(before) > 5);

        String code = autoTune(LATE);
        Matcher delay = Pattern.compile("delay\\(([0-9.]+)\\)").matcher(code);
        assertTrue(code, delay.find());
        assertEquals(0.045, Double.parseDouble(delay.group(1)), 0.01);

        String after = before;
        for (String name : new String[] {"kS", "kV", "kA", "lX", "lY"}) {
            Matcher line = Pattern.compile("private static final double " + name + " = .*;").matcher(before);
            assertTrue(line.find());
            after = pasted(code, after, line.group(), "private static final double " + name + " ");
        }
        after = pasted(code, after, "new MecanumModel(kS, kV, kA, lX, lY)", "new MecanumModel");
        after = pasted(code, after, "new FollowerGains()", "new FollowerGains");
        assertEquals(0, swings(after));
    }

    @Test
    public void autoTuneSaysWhatIsWrong() throws IOException {
        assertTrue(autoTune("motor.frictionN=16").contains("stopped: leftFront didn't turn the robot"));
        assertTrue(autoTune("hw.leftFront=leftBack", "hw.leftBack=leftFront").contains("in each other's ports"));
    }

    // FastPath, and then straight back to the start
    private Report outAndBack(boolean comesBack) throws IOException {
        String code = new String(Files.readAllBytes(new File(OPMODES + "FastPath.java").toPath()), StandardCharsets.UTF_8);
        code = replaced(code, "private MotionProfile plan;", "private MotionProfile plan; private Path back; private MotionProfile backPlan;");
        code = replaced(code, "plan = follower.plan(path, drive.getVoltage());", "plan = follower.plan(path, drive.getVoltage());"
                + "back = new Path(new BezierCurve(new Vector2d(1000, 800), new Vector2d(667, 533), new Vector2d(333, 267),"
                + " new Vector2d(0, 0), new ConstantInterpolator(Math.PI / 2)));"
                + "backPlan = follower.plan(back, drive.getVoltage());");
        if (comesBack) {
            code = replaced(code, "finishTime == 0) finishTime = timer.seconds();",
                    "finishTime == 0) { finishTime = timer.seconds(); follower.follow(backPlan); }");
        }
        File file = new File(tmp.newFolder(), "FastPath.java");
        Files.write(file.toPath(), code.getBytes(StandardCharsets.UTF_8));
        Simulation sim = run(OpModeCompiler.compile(file, tmp.newFolder()), 12);
        assertNull(sim.failure());
        Report report = new Report(sim, "OutAndBack");
        assertEquals(2, report.paths.size());
        return report;
    }

    private static String replaced(String code, String from, String to) {
        assertTrue(from + " isn't in FastPath", code.contains(from));
        return code.replace(from, to);
    }

    @Test
    public void arrivalIsWhenTheRobotGotBackAndStayed() throws IOException {
        Report report = outAndBack(true);
        assertTrue("ended " + report.endError + " mm from the end", report.endError < 10);
        assertTrue("arrived at " + report.arrivalTime, report.arrivalTime > 5 && report.arrivalTime < 11);
    }

    @Test
    public void noArrivalWhenTheRobotNeverComesBack() throws IOException {
        Report report = outAndBack(false);
        assertTrue(report.endError > 1000);
        assertTrue("arrived at " + report.arrivalTime, Double.isNaN(report.arrivalTime));
    }

    @Test
    public void arrivalOfAOneWayPathIsTheFirstTimeThere() throws IOException {
        assertEquals(4.08, new Report(run(compile(OPMODES + "FastPath.java"), 6), "FastPath").arrivalTime, 0.02);
    }
}
