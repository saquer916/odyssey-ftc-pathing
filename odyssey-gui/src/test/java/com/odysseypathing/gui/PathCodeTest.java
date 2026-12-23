package com.odysseypathing.gui;

import static org.junit.Assert.*;
import org.junit.Test;
import com.odysseypathing.geometry.Vector2d;

public class PathCodeTest {
    private final PathPoints points = new PathPoints(3590, new Vector2d(500, 500), new Vector2d(500, 1500),
            new Vector2d(900, 2000), new Vector2d(1700, 2000));

    @Test
    public void pointsAreMeasuredFromTheStart() {
        String code = PathCode.of(points, 0);
        assertTrue(code, code.contains("new Vector2d(0, 0), new Vector2d(0, 1000),"));
        assertTrue(code, code.contains("new Vector2d(400, 1500), new Vector2d(1200, 1500),"));
    }

    @Test
    public void facingUpMakesUpTheRobotsForward() {
        String code = PathCode.of(points, Math.PI / 2);
        assertTrue(code, code.contains("new Vector2d(0, 0), new Vector2d(1000, 0),"));
        assertTrue(code, code.contains("new Vector2d(1500, -400), new Vector2d(1500, -1200),"));
    }

    @Test
    public void everyCurveIsInTheCode() {
        points.addCurve();
        points.addCurve();
        String code = PathCode.of(points, 0);
        assertEquals(3, code.split("new BezierCurve", -1).length - 1);
        assertEquals(12, code.split("new Vector2d", -1).length - 1);
        assertTrue(code, code.endsWith("new ConstantInterpolator(0)));"));
    }
}
