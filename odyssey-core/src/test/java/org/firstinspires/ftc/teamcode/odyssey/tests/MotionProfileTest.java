package org.firstinspires.ftc.teamcode.odyssey.tests;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.odyssey.control.MecanumModel;
import org.firstinspires.ftc.teamcode.odyssey.geometry.Vector2d;
import org.firstinspires.ftc.teamcode.odyssey.path.BezierCurve;
import org.firstinspires.ftc.teamcode.odyssey.path.MotionLimits;
import org.firstinspires.ftc.teamcode.odyssey.path.MotionProfile;
import org.firstinspires.ftc.teamcode.odyssey.path.Path;
import org.firstinspires.ftc.teamcode.odyssey.path.heading.ConstantInterpolator;
import org.junit.Test;

public class MotionProfileTest {

    private static Path line(double x, double y) {
        return new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(x / 3, y / 3),
                new Vector2d(2 * x / 3, 2 * y / 3), new Vector2d(x, y), new ConstantInterpolator(0)));
    }

    private static MotionProfile plan(Path path, MotionLimits limits, double volts) {
        return new MotionProfile(path, MecanumModelTest.MODEL, limits, volts);
    }

    private static double topSpeed(MotionProfile p) {
        double top = 0;
        for (double t = 0; t < p.getDuration(); t += 0.002) top = Math.max(top, p.getSpeed(t));
        return top;
    }

    @Test public void startsAndEndsAtRest() {
        MotionProfile p = plan(PathTableTest.samplePath(), new MotionLimits(), 12.5);
        assertEquals(0, p.getSpeed(0), 1e-9);
        assertTrue("starts by speeding up", p.getAcceleration(0) > 1000);
        assertEquals(0, p.getSpeed(p.getDuration()), 1e-9);
        assertEquals(p.getTable().getLength(), p.getDistance(p.getDuration()), 1e-9);
        assertTrue(p.getSpeed(p.getDuration() - 0.01) < 60);
    }

    @Test public void carriesOnFromAMovingStart() {
        Path path = PathTableTest.samplePath();
        MotionProfile rest = plan(path, new MotionLimits(), 12.5);
        MotionProfile moving = new MotionProfile(path, MecanumModelTest.MODEL, new MotionLimits(), 12.5, 700);
        assertEquals(700, moving.getSpeed(0), 1e-6);
        assertTrue("no slower than from rest", moving.getDuration() < rest.getDuration() - 0.05);
        assertEquals(0, moving.getSpeed(moving.getDuration()), 1e-9);
        // 100 mm is too short to stop from 2 m/s
        MotionProfile brake = new MotionProfile(line(100, 0), MecanumModelTest.MODEL, new MotionLimits(), 12.5, 2000);
        assertTrue(brake.getSpeed(0) < Math.sqrt(2 * 4500 * 100) + 1);
        assertTrue(brake.getSpeed(0) > 500);
        MotionProfile slowMotion = new MotionProfile(path, MecanumModelTest.MODEL, new MotionLimits().pace(0.4), 12.5, 300);
        assertEquals(300, slowMotion.getSpeed(0), 1e-6);
    }

    @Test public void distanceSpeedAndTimeAgree() {
        MotionProfile p = plan(PathTableTest.samplePath(), new MotionLimits(), 12.5);
        double dt = 1e-4;
        double before = 0;
        for (double t = dt; t < p.getDuration(); t += dt) {
            double now = p.getDistance(t);
            assertTrue(now >= before);
            assertEquals(p.getSpeed(t - dt / 2), (now - before) / dt, 5);
            before = now;
        }
        for (double s = 1; s < p.getTable().getLength(); s += 50) assertEquals(s, p.getDistance(p.getTimeAt(s)), 1e-3);
    }

    @Test public void keepsToTheLimits() {
        MotionLimits limits = new MotionLimits().maxVelocity(900).maxAccel(2000).maxBrake(1500).maxCentripetal(1200);
        MotionProfile p = plan(PathTableTest.samplePath(), limits, 13);
        for (double t = 0; t < p.getDuration(); t += 0.002) {
            double v = p.getSpeed(t);
            double curvature = Math.abs(p.getTable().getCurvature(p.getDistance(t)));
            assertTrue(v <= 900 + 1e-6);
            assertTrue(p.getAcceleration(t) <= 2000 + 1e-6);
            assertTrue(p.getAcceleration(t) >= -1500 - 60);
            assertTrue("curve speed at " + t, v * v * curvature <= 1200 * 1.03);
        }
    }

    @Test public void neverAsksAWheelForPowerItDoesNotHave() {
        MotionLimits limits = new MotionLimits().maxPower(0.9).batterySag(0).maxAccel(1e6).maxBrake(1e6).maxCentripetal(1e6);
        MotionProfile p = plan(line(2000, 0), limits, 12);
        for (double t = 0.001; t < p.getDuration(); t += 0.002) {
            double power = MecanumModelTest.KS + MecanumModelTest.KV * p.getSpeed(t) + MecanumModelTest.KA * p.getAcceleration(t);
            // the first and last 5 mm are only one step each
            double toEnd = Math.min(p.getDistance(t), 2000 - p.getDistance(t));
            if (toEnd < 5) continue;
            assertTrue("power " + power + " at " + t, Math.abs(power) <= 0.9 + 0.03);
        }
    }

    // a curve that tightens needs more power at the same speed
    @Test public void slowsDownWhereTheMotorsCannotHoldTheSpeed() {
        Path tightening = new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(1600, 0),
                new Vector2d(2200, 0), new Vector2d(2200, 900), new ConstantInterpolator(0)));
        MotionLimits limits = new MotionLimits().maxPower(0.9).batterySag(0).maxAccel(1e6).maxBrake(1e6).maxCentripetal(1e6);
        MotionProfile p = plan(tightening, limits, 12);
        for (double t = 0.02; t < p.getDuration() - 0.02; t += 0.005) {
            double s = p.getDistance(t), v = p.getSpeed(t), a = p.getAcceleration(t);
            double dx = p.getTable().getDirection(s).getX(), dy = p.getTable().getDirection(s).getY();
            double curve = v * v * p.getTable().getCurvature(s);
            double[] power = new double[4];
            for (int w = 0; w < 4; w++) {
                double wheel = MecanumModelTest.MODEL.wheelSpeed(w, dx * v, dy * v, 0);
                power[w] = MecanumModelTest.MODEL.kV * wheel + MecanumModelTest.MODEL.frictionPower(w, wheel / v, dy, 0, 0.05)
                        + MecanumModelTest.MODEL.accelPower(w, dx * a - dy * curve, dy * a + dx * curve, 0);
            }
            for (int k = 0; k < MecanumModel.PAIRS.length; k++) {
                double both = power[MecanumModel.PAIRS[k][0]] + MecanumModel.PAIR_SIGN[k] * power[MecanumModel.PAIRS[k][1]];
                assertTrue("pair needs " + both + " at " + s + " mm", Math.abs(both) <= 1.8 * (Math.min(s, p.getTable().getLength() - s) < 20 ? 1.07 : 1.03));
            }
        }
    }

    @Test public void tiredBatteryGetsASlowerPlan() {
        Path path = line(2400, 0);
        assertTrue(plan(path, new MotionLimits(), 11.5).getDuration() > plan(path, new MotionLimits(), 13).getDuration() + 0.03);
    }

    @Test public void strafingIsPlannedSlowerThanDriving() {
        assertTrue(topSpeed(plan(line(0, 2000), new MotionLimits(), 12.5)) < topSpeed(plan(line(2000, 0), new MotionLimits(), 12.5)) - 100);
    }

    @Test public void halfPaceTakesTwiceAsLong() {
        MotionProfile full = plan(PathTableTest.samplePath(), new MotionLimits(), 12.5);
        MotionProfile half = plan(PathTableTest.samplePath(), new MotionLimits().pace(0.5), 12.5);
        assertEquals(2 * full.getDuration(), half.getDuration(), 1e-6);
        assertEquals(full.getDistance(0.4), half.getDistance(0.8), 1e-6);
    }

    @Test public void tinyMoveStillWorks() {
        MotionProfile p = plan(line(8, 0), new MotionLimits(), 12.5);
        assertTrue(p.getDuration() > 0.02 && p.getDuration() < 0.5);
        assertEquals(8, p.getDistance(p.getDuration()), 1e-9);
    }
}
