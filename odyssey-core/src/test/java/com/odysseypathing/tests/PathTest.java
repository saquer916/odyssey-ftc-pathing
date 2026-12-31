package com.odysseypathing.tests;

import static org.junit.Assert.*;

import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.heading.FaceTargetInterpolator;
import com.odysseypathing.path.heading.LinearInterpolator;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.PathTable;
import org.junit.Test;

public class PathTest {

    private static final double EPS = 1e-6;

    private BezierCurve quarterTurn() {
        return new BezierCurve(
                new Vector2d(0, 0), new Vector2d(1, 0),
                new Vector2d(2, 0), new Vector2d(3, 0),
                new LinearInterpolator(0.0, Math.PI / 2));
    }

    private BezierCurve wraparound() {
        return new BezierCurve(
                new Vector2d(0, 0), new Vector2d(1, 0),
                new Vector2d(2, 0), new Vector2d(3, 0),
                new LinearInterpolator(Math.toRadians(170), Math.toRadians(-170)));
    }


    @Test public void headingAtStartIsStartHeading() {
        assertEquals(0.0, quarterTurn().getHeadingAtT(0), EPS);
    }

    @Test public void headingAtEndIsEndHeading() {
        assertEquals(Math.PI / 2, quarterTurn().getHeadingAtT(1), EPS);
    }

    @Test public void headingAtMidpointIsHalfway() {
        assertEquals(Math.PI / 4, quarterTurn().getHeadingAtT(0.5), EPS);
    }

    @Test public void headingInterpolatesLinearlyWithT() {
        BezierCurve c = quarterTurn();
        assertEquals(Math.PI / 8, c.getHeadingAtT(0.25), EPS);
        assertEquals(3 * Math.PI / 8, c.getHeadingAtT(0.75), EPS);
    }


    @Test public void wraparoundTakesShortestPath() {
        double midHeading = wraparound().getHeadingAtT(0.5);
        assertEquals(Math.PI, Math.abs(midHeading), EPS);
    }

    @Test public void wraparoundEndpointsAreExact() {
        BezierCurve c = wraparound();
        assertEquals(Math.toRadians(170), c.getHeadingAtT(0), EPS);
        assertEquals(Math.toRadians(-170), c.getHeadingAtT(1), EPS);
    }


    @Test public void pathUsesPerCurveHeadingNotGlobalSweep() {
        BezierCurve a = new BezierCurve(
                new Vector2d(0, 0), new Vector2d(1, 0),
                new Vector2d(2, 0), new Vector2d(3, 0),
                new LinearInterpolator(0.0, 0.0));
        BezierCurve b = new BezierCurve(
                new Vector2d(3, 0), new Vector2d(4, 0),
                new Vector2d(5, 0), new Vector2d(6, 0),
                new LinearInterpolator(Math.PI / 2, Math.PI / 2));
        Path path = new Path(a, b);

        double justBeforeSeam = path.getPointOnPath(2.999).getHeading();
        double justAfterSeam  = path.getPointOnPath(3.001).getHeading();

        assertEquals(0.0, justBeforeSeam, 1e-3);
        assertEquals(Math.PI / 2, justAfterSeam, 1e-3);
    }

    @Test public void matchedSeamHeadingIsContinuous() {
        BezierCurve a = new BezierCurve(
                new Vector2d(0, 0), new Vector2d(1, 0),
                new Vector2d(2, 0), new Vector2d(3, 0),
                new LinearInterpolator(0.0, Math.PI / 4));
        BezierCurve b = new BezierCurve(
                new Vector2d(3, 0), new Vector2d(4, 0),
                new Vector2d(5, 0), new Vector2d(6, 0),
                new LinearInterpolator(Math.PI / 4, Math.PI / 2));
        Path path = new Path(a, b);

        double atSeam = path.getPointOnPath(3.0).getHeading();
        assertEquals(Math.PI / 4, atSeam, EPS);
    }

    // a straight line from the start, in the direction of angle
    private static Path straight(double angle, double length, Vector2d target) {
        Vector2d d = new Vector2d(Math.cos(angle), Math.sin(angle));
        return new Path(new BezierCurve(new Vector2d(0, 0), d.scale(length / 3), d.scale(2 * length / 3), d.scale(length),
                new FaceTargetInterpolator(target)));
    }

    private static void assertSameAngle(double expected, double actual) {
        assertEquals(1, Math.cos(expected - actual), 1e-6);
    }

    @Test public void keepsFacingATargetAtTheEnd() {
        for (int degrees = -170; degrees <= 180; degrees += 35) {
            double angle = Math.toRadians(degrees);
            Path path = straight(angle, 800, new Vector2d(800 * Math.cos(angle), 800 * Math.sin(angle)));
            for (double left : new double[] {400, 5, 0.01, 0}) {
                assertSameAngle(angle, path.getPointOnPath(path.getTotalLength() - left).getHeading());
            }
            PathTable table = new PathTable(path, 5, 0, 0);
            assertSameAngle(angle, table.getHeading(table.getLength()));
            assertSameAngle(angle, table.getHeading(table.getLength() - 2));
        }
    }

    @Test public void facesATargetAtTheStartBackward() {
        for (int degrees = -170; degrees <= 180; degrees += 35) {
            double angle = Math.toRadians(degrees);
            Path path = straight(angle, 800, new Vector2d(0, 0));
            for (double distance : new double[] {0, 0.01, 5, 400}) {
                assertSameAngle(angle + Math.PI, path.getPointOnPath(distance).getHeading());
            }
        }
    }

    @Test public void keepsFacingATargetAtTheEndOfABend() {
        Vector2d end = new Vector2d(600, 600);
        BezierCurve bend = new BezierCurve(new Vector2d(0, 0), new Vector2d(400, 0), new Vector2d(600, 200), end,
                new FaceTargetInterpolator(end));
        BezierCurve doubled = new BezierCurve(new Vector2d(0, 0), new Vector2d(400, 0), end, end, new FaceTargetInterpolator(end));
        for (BezierCurve curve : new BezierCurve[] {bend, doubled}) {
            assertEquals(curve.getHeadingAtT(0.999), curve.getHeadingAtT(1), 0.01);
        }
    }
}
