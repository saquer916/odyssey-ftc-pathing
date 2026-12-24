package com.odysseypathing.tests;

import static org.junit.Assert.*;

import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.MotionLimits;
import com.odysseypathing.path.MotionProfile;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.heading.ConstantInterpolator;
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

    private static double cornerSpeed(MotionProfile p, double mm) {
        return p.getSpeed(p.getTimeAt(mm));
    }

    private static double cornerSpeed(double degrees, MotionLimits limits) {
        return cornerSpeed(plan(PathTableTest.corner(600, 600, degrees), limits, 12.5), 600);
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

    @Test public void almostStopsAtASharpCorner() {
        for (double first : new double[] {600, 603.3}) {
            MotionProfile p = plan(PathTableTest.corner(first, 600, 90), new MotionLimits(), 12.5);
            assertEquals(100, cornerSpeed(p, first), 15);
            assertTrue("fast up to the corner", topSpeed(p) > 1000);
        }
        assertEquals(185, cornerSpeed(45, new MotionLimits()), 25);
        assertEquals("right turns too", cornerSpeed(90, new MotionLimits()), cornerSpeed(-90, new MotionLimits()), 1e-6);
    }

    @Test public void smallAnglesSlowDownLess() {
        double before = 0;
        for (double degrees : new double[] {180, 90, 45, 20, 10}) {
            double speed = cornerSpeed(degrees, new MotionLimits());
            assertTrue(degrees + " degrees at " + speed, speed > before + 10);
            before = speed;
        }
        double straight = cornerSpeed(0, new MotionLimits());
        assertTrue(before < straight - 300);
        assertEquals(straight, cornerSpeed(2, new MotionLimits()), 1);
    }

    @Test public void smoothJoinDoesNotChangeThePlan() {
        Path split = new Path(PathTableTest.line(new Vector2d(0, 0), new Vector2d(700, 0)),
                PathTableTest.line(new Vector2d(700, 0), new Vector2d(1500, 0)));
        assertSamePlan(plan(line(1500, 0), new MotionLimits(), 12.5), plan(split, new MotionLimits(), 12.5));

        // the same curve in one piece and cut in half
        Path whole = new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(400, 0),
                new Vector2d(800, 400), new Vector2d(800, 800), new ConstantInterpolator(0)));
        Path halves = new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(200, 0),
                new Vector2d(400, 100), new Vector2d(550, 250), new ConstantInterpolator(0)),
                new BezierCurve(new Vector2d(550, 250), new Vector2d(700, 400),
                        new Vector2d(800, 600), new Vector2d(800, 800), new ConstantInterpolator(0)));
        assertSamePlan(plan(whole, new MotionLimits(), 12.5), plan(halves, new MotionLimits(), 12.5));
    }

    private static void assertSamePlan(MotionProfile expected, MotionProfile actual) {
        assertEquals(expected.getDuration(), actual.getDuration(), 1e-4);
        for (double t = 0; t < expected.getDuration(); t += 0.01) assertEquals(expected.getSpeed(t), actual.getSpeed(t), 1);
    }

    @Test public void neverGetsStuckAtACorner() {
        Vector2d[] zigzag = {new Vector2d(0, 0), new Vector2d(400, 0), new Vector2d(400, 303), new Vector2d(100, 0),
                new Vector2d(103, 0), new Vector2d(103, 500), new Vector2d(103, 200)};
        BezierCurve[] lines = new BezierCurve[zigzag.length - 1];
        for (int i = 0; i < lines.length; i++) lines[i] = PathTableTest.line(zigzag[i], zigzag[i + 1]);
        MotionProfile p = plan(new Path(lines), new MotionLimits(), 12.5);
        for (double s = 5; s < p.getTable().getLength() - 5; s += 1) {
            assertTrue("stuck at " + s, cornerSpeed(p, s) > 50);
        }
        assertTrue(p.getDuration() < 5);
    }

    @Test public void cornerCutRoundsTheCornerInstead() {
        Path path = PathTableTest.corner(600, 600, 90);
        MotionProfile sharp = plan(path, new MotionLimits(), 12.5);
        MotionProfile rounded = plan(path, new MotionLimits().cornerCut(20), 12.5);
        assertTrue(rounded.getDuration() < sharp.getDuration() - 0.05);
        assertTrue(cornerSpeed(rounded, rounded.getTable().getLength() / 2) > 300);
        // 1 mm is too little to round it
        assertEquals(sharp.getDuration(), plan(path, new MotionLimits().cornerCut(1), 12.5).getDuration(), 1e-9);
    }

    @Test public void cornersAreSlowerWithLessGripOrPower() {
        double normal = cornerSpeed(90, new MotionLimits());
        assertTrue(cornerSpeed(90, new MotionLimits().maxCentripetal(1200)) < 0.6 * normal);
        assertTrue(cornerSpeed(90, new MotionLimits().maxPower(0.5)) < 0.8 * normal);
        // the motors still limit it when nothing else does
        assertTrue(cornerSpeed(90, new MotionLimits().maxCentripetal(1e6)) < 1.1 * normal);
    }

    @Test public void slowsDownForACornerFromAMovingStart() {
        MotionProfile p = new MotionProfile(PathTableTest.corner(600, 600, 90), MecanumModelTest.MODEL, new MotionLimits(), 12.5, 800);
        assertEquals(800, p.getSpeed(0), 1e-6);
        assertEquals(100, cornerSpeed(p, 600), 15);
        // 20 mm is too short to slow down from 800
        MotionProfile close = new MotionProfile(PathTableTest.corner(20, 600, 90), MecanumModelTest.MODEL, new MotionLimits(), 12.5, 800);
        assertTrue(close.getSpeed(0) < Math.sqrt(110 * 110 + 2 * 4500 * 20));
        assertTrue(close.getSpeed(0) > 300);
        assertEquals(100, cornerSpeed(close, 20), 15);
    }
}
