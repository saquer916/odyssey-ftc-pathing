package com.odysseypathing.tests;

import static org.junit.Assert.*;

import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.MotionLimits;
import com.odysseypathing.path.MotionProfile;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.PathTable;
import com.odysseypathing.path.heading.ConstantInterpolator;
import com.odysseypathing.path.heading.LinearInterpolator;
import org.junit.Test;

public class PathTableTest {

    // SamplePath's path: straight, left curve turning 0 -> 90 degrees, straight.
    static Path samplePath() {
        return new Path(
                new BezierCurve(new Vector2d(0, 0), new Vector2d(200, 0),
                        new Vector2d(400, 0), new Vector2d(600, 0), new ConstantInterpolator(0)),
                new BezierCurve(new Vector2d(600, 0), new Vector2d(850, 0),
                        new Vector2d(1000, 150), new Vector2d(1000, 400), new LinearInterpolator(0, Math.PI / 2)),
                new BezierCurve(new Vector2d(1000, 400), new Vector2d(1000, 533),
                        new Vector2d(1000, 667), new Vector2d(1000, 800), new ConstantInterpolator(Math.PI / 2)));
    }

    static BezierCurve line(Vector2d from, Vector2d to) {
        Vector2d third = to.subtract(from).scale(1.0 / 3);
        return new BezierCurve(from, from.add(third), to.subtract(third), to, new ConstantInterpolator(0));
    }

    // straight ahead, then straight on at an angle
    static Path corner(double first, double second, double degrees) {
        Vector2d middle = new Vector2d(first, 0);
        Vector2d end = middle.add(new Vector2d(second, 0).rotateVector(Math.toRadians(degrees)));
        return new Path(line(new Vector2d(0, 0), middle), line(middle, end));
    }

    private static double biggestTurn(PathTable table, double from, double to) {
        double biggest = 0;
        for (double s = from; s < to; s += 1) biggest = Math.max(biggest, table.getTurn(s));
        return Math.toDegrees(biggest);
    }

    private static double distanceTo(Path path, Vector2d point) {
        return path.getPointOnPath(path.getDistanceOnPath(point)).getPosition().subtract(point).getMagnitude();
    }

    @Test public void matchesThePathItCameFrom() {
        Path path = samplePath();
        PathTable table = new PathTable(path, 5, 0, 0);
        assertEquals(path.getTotalLength(), table.getLength(), 1e-6);
        for (double s = 0; s <= table.getLength(); s += 37) {
            Vector2d expected = path.getPointOnPath(s).getPosition();
            assertEquals("point at " + s, 0, table.getPoint(s).subtract(expected).getMagnitude(), 0.05);
            // the lookup blurs the jumps where curves join
            assertEquals("curvature at " + s, path.getCurvatureFromPathDistance(s), table.getCurvature(s), 2e-4);
        }
    }

    @Test public void curvatureIsPositiveForLeftAndNegativeForRight() {
        PathTable left = new PathTable(new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(300, 0),
                new Vector2d(600, 300), new Vector2d(600, 600), new ConstantInterpolator(0))), 5, 0, 0);
        PathTable right = new PathTable(new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(300, 0),
                new Vector2d(600, -300), new Vector2d(600, -600), new ConstantInterpolator(0))), 5, 0, 0);
        assertTrue(left.getCurvature(400) > 0);
        assertTrue(right.getCurvature(400) < 0);
    }

    @Test public void headingSlackIsRespectedAndEndsStayExact() {
        double slack = Math.toRadians(3);
        PathTable exact = new PathTable(samplePath(), 5, 0, 0);
        PathTable eased = new PathTable(samplePath(), 5, 0, slack);
        double biggestRate = 0;
        double easedRate = 0;
        for (double s = 0; s <= exact.getLength(); s += 5) {
            assertEquals(exact.getHeading(s), eased.getHeading(s), slack + 1e-6);
            biggestRate = Math.max(biggestRate, Math.abs(exact.getHeadingBend(s)));
            easedRate = Math.max(easedRate, Math.abs(eased.getHeadingBend(s)));
        }
        assertTrue("turning should start and stop more gently", easedRate < biggestRate / 3);
        assertEquals(0, eased.getHeading(0), 1e-9);
        assertEquals(Math.PI / 2, eased.getHeading(eased.getLength()), 1e-9);
    }

    @Test public void cornerCutIsShorterButNeverTooFarOff() {
        Path path = samplePath();
        PathTable table = new PathTable(path, 5, 20, 0);
        assertTrue(table.getLength() < path.getTotalLength() - 1);
        for (double s = 0; s <= table.getLength(); s += 10) {
            assertTrue("off by too much at " + s, distanceTo(path, table.getPoint(s)) <= 20.5);
        }
        assertEquals(0, table.getPoint(0).getMagnitude(), 1e-9);
        assertEquals(0, table.getPoint(table.getLength()).subtract(new Vector2d(1000, 800)).getMagnitude(), 1e-6);
    }

    @Test public void findsCornersBetweenCurves() {
        for (double degrees : new double[] {90, -90, 45, 5, 180}) {
            // 603.3 mm puts the corner between two samples
            for (double first : new double[] {600, 603.3}) {
                PathTable table = new PathTable(corner(first, 500, degrees), 5, 0, 0);
                assertEquals(Math.abs(degrees), biggestTurn(table, first - 6, first + 6), 1e-6);
                assertEquals("before the corner", 0, biggestTurn(table, 0, first - 6), 1e-6);
                assertEquals("after the corner", 0, biggestTurn(table, first + 6, table.getLength()), 1e-6);
            }
        }
    }

    @Test public void smoothJoinsAndRoundedCornersHaveNoBigTurn() {
        PathTable smooth = new PathTable(samplePath(), 5, 0, 0);
        assertTrue(biggestTurn(smooth, 0, smooth.getLength()) < 2);
        PathTable rounded = new PathTable(corner(600, 600, 90), 5, 20, 0);
        assertTrue(biggestTurn(rounded, 0, rounded.getLength()) < 20);
        // too little to round anything, so the corner is still there
        PathTable sharp = new PathTable(corner(600, 600, 90), 5, 1, 0);
        assertEquals(90, biggestTurn(sharp, 0, sharp.getLength()), 1e-6);
    }

    @Test public void turnsTheShortWayAcrossTheWrap() {
        PathTable table = new PathTable(new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(300, 0),
                new Vector2d(600, 0), new Vector2d(900, 0),
                new LinearInterpolator(Math.toRadians(170), Math.toRadians(-170)))), 5, 0, 0);
        assertEquals(Math.toRadians(20), table.getHeading(900) - table.getHeading(0), 1e-6);
    }

    @Test public void closestDistanceStaysInItsWindow() {
        // out and back, (500, 0) is close to both halves
        Path outAndBack = new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(1400, 0),
                new Vector2d(1400, 60), new Vector2d(0, 60), new ConstantInterpolator(0)));
        PathTable table = new PathTable(outAndBack, 5, 0, 0);
        double length = table.getLength();
        assertTrue(table.getClosestDistance(500, 30, 0, length / 2) < length / 2);
        assertTrue(table.getClosestDistance(500, 30, length / 2, length) > length / 2);
    }

    @Test public void doubledControlPointsStillGiveADirection() {
        PathTable table = new PathTable(new Path(new BezierCurve(new Vector2d(0, 0), new Vector2d(0, 0),
                new Vector2d(500, 0), new Vector2d(500, 0), new ConstantInterpolator(0))), 5, 0, 0);
        for (double s = 0; s <= 500; s += 25) {
            assertEquals(1, table.getDirection(s).getX(), 1e-6);
            assertEquals(s, table.getPoint(s).getX(), 0.05);
            assertEquals(0, table.getCurvature(s), 1e-9);
        }
    }

    // Both curves are equally long, so a sample lands almost exactly on the join, where the curvature is infinite.
    @Test public void curvesThatMeetAtDoubledPointsAreNotASharpCorner() {
        Vector2d join = new Vector2d(500, 500);
        Path path = new Path(
                new BezierCurve(new Vector2d(0, 0), new Vector2d(250, 0), join, join, new ConstantInterpolator(0)),
                new BezierCurve(join, join, new Vector2d(750, 1000), new Vector2d(1000, 1000), new ConstantInterpolator(0)));
        PathTable table = new PathTable(path, 5, 0, 0);
        for (double s = 0; s <= table.getLength(); s += 1) {
            assertTrue("curvature " + table.getCurvature(s) + " at " + s, Math.abs(table.getCurvature(s)) < 0.02);
        }
        MotionProfile plan = new MotionProfile(path, new MecanumModel(0.1127, 0.000444, 0.000154, 140.25, 221.75),
                new MotionLimits(), 12.5);
        assertTrue("takes " + plan.getDuration() + " s", plan.getDuration() < 2);
    }

    @Test(expected = IllegalArgumentException.class) public void pathWithoutLengthIsRefused() {
        Vector2d p = new Vector2d(5, 5);
        new PathTable(new Path(new BezierCurve(p, p, p, p, new ConstantInterpolator(0))), 5, 0, 0);
    }
}
