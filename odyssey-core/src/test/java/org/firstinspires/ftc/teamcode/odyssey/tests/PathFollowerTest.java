package org.firstinspires.ftc.teamcode.odyssey.tests;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.odyssey.control.MecanumModel;
import org.firstinspires.ftc.teamcode.odyssey.follower.FollowerGains;
import org.firstinspires.ftc.teamcode.odyssey.follower.PathFollower;
import org.firstinspires.ftc.teamcode.odyssey.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.odyssey.geometry.Vector2d;
import org.firstinspires.ftc.teamcode.odyssey.geometry.Velocity2d;
import org.firstinspires.ftc.teamcode.odyssey.localization.Localizer;
import org.firstinspires.ftc.teamcode.odyssey.path.MotionLimits;
import org.junit.Test;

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

        @Override public Pose2d getPose() { return new Pose2d(x, y, heading); }
        @Override public void update() {}
        @Override public Velocity2d getVelocity() { return measuresVelocity ? new Velocity2d(vx, vy, omega) : null; }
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
        assertEquals(0, f.getDistanceRemaining(), 1e-6);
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
        assertTrue("the plan ran away to " + f.getDistance(), f.getDistance() < 120);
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
}
