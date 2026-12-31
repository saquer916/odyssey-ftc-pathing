package com.odysseypathing.tests;

import static org.junit.Assert.*;

import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.follower.FollowerGains;
import com.odysseypathing.follower.PathFollower;
import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.geometry.Velocity2d;
import com.odysseypathing.localization.Localizer;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.MotionLimits;
import com.odysseypathing.path.MotionProfile;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.heading.ConstantInterpolator;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class PathFollowerTest {
    private static final double VOLTS = 12.5;
    private static final double LOOP = 0.015;
    // mm that friction can hold the robot off until the integral builds up
    private static final double STILL = 5;

    // obeys MecanumModel, times strength (1 = the measured robot)
    private static class FakeRobot implements Localizer {
        double x, y, heading, vx, vy, omega;
        double strength = 1;
        boolean stuck;
        boolean measuresVelocity = true;
        boolean badPose;
        boolean badVelocity;

        void drive(double[] power, double seconds) {
            MecanumModel m = MecanumModelTest.MODEL;
            for (double t = 0; t < seconds - 1e-9; t += 0.0005) {
                double c = Math.cos(heading), s = Math.sin(heading);
                double forward = vx * c + vy * s, strafe = -vx * s + vy * c;
                double af = 0, as = 0, at = 0;
                for (int w = 0; w < 4; w++) {
                    double speed = m.wheelSpeed(w, forward, strafe, omega);
                    double push = strength * power[w] * VOLTS / 12 - m.kV * speed - m.frictionPower(w, speed, strafe, omega, 5);
                    af += push / 4 / m.kA;
                    as += m.accelPower(w, 0, 1, 0) / m.kA * push / 4 / m.kA;
                    at += m.accelPower(w, 0, 0, 1) / m.kATurn * push / 4 / m.kATurn;
                }
                vx += (af * c - as * s) * 0.0005;
                vy += (af * s + as * c) * 0.0005;
                omega += at * 0.0005;
                if (stuck) vx = vy = omega = 0;
                x += vx * 0.0005;
                y += vy * 0.0005;
                heading += omega * 0.0005;
            }
        }

        @Override public Pose2d getPose() { return new Pose2d(badPose ? Double.NaN : x, y, heading); }
        @Override public void update() {}
        @Override public Velocity2d getVelocity() {
            return measuresVelocity ? new Velocity2d(badVelocity ? Double.NaN : vx, vy, omega) : null;
        }
    }

    private final FakeRobot robot = new FakeRobot();
    private double time;

    private PathFollower follower() {
        return new PathFollower(robot, MecanumModelTest.MODEL, new MotionLimits(), new FollowerGains());
    }

    // returns the furthest it got from the path
    private double run(PathFollower f, double seconds) {
        double worst = 0;
        for (double end = time + seconds; time < end; time += LOOP) {
            double[] p = f.update(time, VOLTS);
            for (double q : p) assertTrue("power " + q, Math.abs(q) <= 1 + 1e-9);
            robot.drive(p, LOOP);
            Vector2d at = robot.getPose().getPosition();
            worst = Math.max(worst, PathTableTest.samplePath().getPointOnPath(PathTableTest.samplePath().getDistanceOnPath(at)).getPosition().subtract(at).getMagnitude());
        }
        return worst;
    }

    private void assertAtEnd(double mm, double degrees) {
        assertEquals(1000, robot.x, mm);
        assertEquals(800, robot.y, mm);
        assertEquals(90, Math.toDegrees(robot.heading), degrees);
    }

    @Test public void drivesThePathAndStopsAtTheEnd() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        double worst = run(f, 2.5);
        assertTrue("strayed " + worst + " mm", worst < 12);
        assertAtEnd(STILL, 0.5);
        assertTrue(f.isDone());
        assertEquals(0, f.getDistanceRemaining(), STILL);
        assertEquals(1, f.getProgress(), 0.005);
    }

    @Test public void worksWithoutAVelocitySensor() {
        robot.measuresVelocity = false;
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        assertTrue(run(f, 2.5) < 20);
        assertAtEnd(4, 1);
    }

    @Test public void weakRobotStillGetsThereOnThePath() {
        robot.strength = 0.75;
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        assertTrue(run(f, 4) < 25);
        assertAtEnd(5, 1);
    }

    @Test public void waitsForARobotThatCannotMove() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        robot.stuck = true;
        run(f, 1.5);
        assertEquals("it never moved", 0, f.getDistance(), 1);
        assertFalse(f.isDone());
        robot.stuck = false;
        assertTrue(run(f, 2.5) < 25);
        assertAtEnd(STILL, 0.5);
    }

    // was stuck 12-14 mm short: the clock waited while the plan's braking cancelled the push
    @Test public void impatientFollowerStillFinishesWhenItFallsBehindWhileBraking() {
        PathFollower f = new PathFollower(robot, MecanumModelTest.MODEL, new MotionLimits().maxBrake(5000),
                new FollowerGains().patience(5, 20));
        f.follow(PathTableTest.samplePath(), VOLTS);
        while (f.getDistanceRemaining() > 60) run(f, LOOP);
        robot.y -= 25;
        run(f, 2);
        assertAtEnd(5, 1);
        assertTrue(f.isDone());
    }

    @Test public void comesBackAfterBeingPushedOff() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        run(f, 0.5);
        robot.y -= 150;
        robot.heading += 0.4;
        run(f, 3);
        assertAtEnd(STILL, 0.5);
    }

    @Test public void holdsTheEndPose() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        run(f, 2.5);
        robot.x += 40;
        run(f, LOOP);
        assertFalse(f.isDone());
        run(f, 1);
        assertAtEnd(STILL, 0.5);
        assertTrue(f.isDone());
    }

    @Test public void holdGoesToAPose() {
        PathFollower f = follower();
        f.hold(new Pose2d(60, -40, 0.3));
        run(f, 1.5);
        assertEquals(60, robot.x, STILL);
        assertEquals(-40, robot.y, STILL);
        assertEquals(0.3, robot.heading, Math.toRadians(1));
        assertTrue(f.isDone());
    }

    @Test public void doesNothingBeforeItHasAPath() {
        for (double p : follower().update(0, VOLTS)) assertEquals(0, p, 0);
    }

    @Test public void canFollowASecondPathStraightAfter() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        run(f, 2.5);
        assertTrue(f.isDone());
        f.follow(PathTableTest.samplePath(), VOLTS); // starts far off, so not done
        run(f, LOOP);
        assertFalse(f.isDone());
    }

    @Test public void distanceIsWhereTheRobotReallyIs() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        assertEquals(0, f.getDistance(), 0);
        double before = 0;
        for (int i = 0; i < 100; i++) {
            Pose2d pose = robot.getPose(); // what update() is about to read
            run(f, LOOP);
            assertEquals(PathTableTest.samplePath().getDistanceOnPath(pose.getPosition()), f.getDistance(), 3);
            assertTrue(f.getDistance() >= before);
            before = f.getDistance();
        }
    }

    // out 800 mm and back 60 mm to the side, so the two halves are easy to mix up
    @Test public void distanceIsRightWhereThePathTurnsBack() {
        ConstantInterpolator ahead = new ConstantInterpolator(0);
        Path path = new Path(
                new BezierCurve(new Vector2d(0, 0), new Vector2d(300, 0), new Vector2d(500, 0), new Vector2d(800, 0), ahead),
                new BezierCurve(new Vector2d(800, 0), new Vector2d(840, 0), new Vector2d(840, 60), new Vector2d(800, 60), ahead),
                new BezierCurve(new Vector2d(800, 60), new Vector2d(500, 60), new Vector2d(300, 60), new Vector2d(0, 60), ahead));
        PathFollower f = follower();
        f.follow(path, VOLTS);
        while (!f.isDone() && time < 10) {
            double x = robot.x, y = robot.y;
            run(f, LOOP);
            if (x > 780) continue; // in the turn
            double real = y < 30 ? x : path.getTotalLength() - x;
            assertEquals(real, f.getDistance(), 15);
        }
        assertTrue(f.isDone());
    }

    @Test public void actionsRunOnceInOrderWhereTheyShould() {
        List<String> ran = new ArrayList<>();
        PathFollower f = follower();
        MotionProfile plan = f.plan(PathTableTest.samplePath(), VOLTS);
        double length = plan.getTable().getLength();
        plan.at(length, () -> ran.add("end"))
                .at(600, () -> ran.add("600 at " + Math.round(f.getDistance() / 30) * 30))
                .at(0, () -> ran.add("start"));
        f.follow(plan);
        run(f, LOOP);
        assertEquals(Arrays.asList("start"), ran);
        run(f, 2.5);
        assertEquals(Arrays.asList("start", "600 at 600", "end"), ran);
        run(f, 0.5);
        assertEquals(3, ran.size());
    }

    @Test public void actionsWaitForARobotThatIsStuck() {
        int[] ran = new int[1];
        PathFollower f = follower();
        f.follow(f.plan(PathTableTest.samplePath(), VOLTS).at(50, () -> ran[0]++));
        robot.stuck = true;
        run(f, 1.5);
        assertEquals(0, ran[0]);
        robot.stuck = false;
        run(f, 1);
        assertEquals(1, ran[0]);
    }

    @Test public void actionCanStartAnotherPath() {
        List<String> ran = new ArrayList<>();
        PathFollower f = follower();
        MotionProfile next = f.plan(PathTableTest.samplePath(), VOLTS);
        next.at(0, () -> ran.add("next"));
        f.follow(f.plan(PathTableTest.samplePath(), VOLTS)
                .at(0, () -> f.follow(next)).at(0, () -> ran.add("old")));
        run(f, 3 * LOOP);
        assertEquals(Arrays.asList("next"), ran);
    }

    private void drive(PathFollower f, double volts) {
        double[] p = f.update(time, volts);
        for (double q : p) assertTrue("power " + q, Math.abs(q) <= 1 + 1e-9); // false for NaN
        robot.drive(p, LOOP);
        time += LOOP;
    }

    private void finishesAfterABadLoop(Runnable badLoop, PathFollower f) {
        f.follow(PathTableTest.samplePath(), VOLTS);
        run(f, 0.5);
        badLoop.run();
        robot.badPose = false;
        robot.badVelocity = false;
        assertTrue(run(f, 2) < 12);
        assertAtEnd(STILL, 0.5);
        assertTrue(f.isDone());
    }

    @Test public void oneBadPoseDoesNotStopTheRobot() {
        PathFollower f = follower();
        finishesAfterABadLoop(() -> { robot.badPose = true; drive(f, VOLTS); }, f);
    }

    @Test public void oneBadVelocityDoesNotStopTheRobot() {
        PathFollower f = follower();
        finishesAfterABadLoop(() -> { robot.badVelocity = true; drive(f, VOLTS); }, f);
    }

    @Test public void aMissedVoltageReadingDoesNotStopTheRobot() {
        PathFollower f = follower();
        finishesAfterABadLoop(() -> drive(f, 0), f);
    }

    @Test public void stopsWhileThePoseIsGoneAndFinishesAfter() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        run(f, 0.5);
        robot.badPose = true;
        for (int i = 0; i < 20; i++) drive(f, VOLTS);
        for (double p : f.update(time, VOLTS)) assertEquals(0, p, 0);
        robot.badPose = false;
        run(f, 3);
        assertAtEnd(STILL, 0.5);
    }

    @Test public void doesNotReuseOldPowersWhenTheFirstPoseIsBad() {
        PathFollower f = follower();
        f.follow(PathTableTest.samplePath(), VOLTS);
        run(f, 0.3);
        f.follow(PathTableTest.samplePath(), VOLTS);
        robot.badPose = true;
        for (double p : f.update(time, VOLTS)) assertEquals(0, p, 0);
    }

    @Test public void planningWithAMissedVoltageReadingIsNotSlow() {
        double normal = follower().plan(PathTableTest.samplePath(), 12).getDuration();
        assertEquals(normal, follower().plan(PathTableTest.samplePath(), 0).getDuration(), 1e-9);
        assertEquals(normal, follower().plan(PathTableTest.samplePath(), Double.NaN).getDuration(), 1e-9);
    }

    // the speed came out 4 times too high after a 0.4 s loop, and the robot braked for it
    @Test public void slowLoopDoesNotLookLikeSpeed() {
        robot.measuresVelocity = false;
        assertTrue(Math.abs(powerAfterOneLoop(0.4)) < Math.abs(powerAfterOneLoop(LOOP)) + 0.02);
    }

    // for a robot going 100 mm/s, right on the pose it should hold
    private double powerAfterOneLoop(double loop) {
        PathFollower f = new PathFollower(robot, MecanumModelTest.MODEL, new MotionLimits(), new FollowerGains().prediction(0, 0));
        f.hold(new Pose2d(0, 0, 0));
        robot.x = -100 * loop;
        f.update(0, VOLTS);
        robot.x = 0;
        return f.update(loop, VOLTS)[0];
    }

    // turning power for being 5 degrees off
    private double turnPower(double loop, double delay) {
        FakeRobot still = new FakeRobot();
        PathFollower f = new PathFollower(still, MecanumModelTest.MODEL, new MotionLimits(), new FollowerGains().delay(delay));
        f.hold(new Pose2d(0, 0, 0));
        still.heading = Math.toRadians(5);
        f.update(0, VOLTS);
        return Math.abs(f.update(loop, VOLTS)[0]);
    }

    @Test
    public void correctsSofterWhenTheRobotReactsLate() {
        double quick = turnPower(0.01, 0);
        assertEquals("a small delay shouldn't change anything", quick, turnPower(0.01, 0.01), 1e-9);
        assertTrue(turnPower(0.01, 0.05) < 0.8 * quick);
        assertTrue(turnPower(0.01, 0.1) < turnPower(0.01, 0.05));
        assertTrue("a slow loop is a delay too", turnPower(0.05, 0) < 0.8 * quick);
    }

    @Test
    public void endErrorIsForTheNewPathRightAway() {
        PathFollower f = follower();
        f.follow(straight(0, 500), VOLTS);
        run(f, 3);
        assertTrue(f.isDone());
        f.follow(straight(500, 2000), VOLTS);
        assertEquals(1500, f.getEndError(), 15);
        f.hold(new Pose2d(robot.x, robot.y + 200, 0));
        assertEquals(200, f.getEndError(), 1e-6);
    }

    @Test
    public void endErrorIsNotAnOldNumberWithoutAPose() {
        PathFollower f = follower();
        f.follow(straight(0, 500), VOLTS);
        run(f, 3);
        robot.badPose = true;
        f.follow(straight(500, 2000), VOLTS);
        assertTrue(Double.isNaN(f.getEndError()));
    }

    private static Path straight(double from, double to) {
        double third = (to - from) / 3;
        return new Path(new BezierCurve(new Vector2d(from, 0), new Vector2d(from + third, 0),
                new Vector2d(to - third, 0), new Vector2d(to, 0), new ConstantInterpolator(0)));
    }
}
