package com.odysseypathing.gui;

import static org.junit.Assert.*;
import org.junit.Test;
import com.odysseypathing.geometry.Vector2d;

public class PathCodeTest {
    private final Vector2d p0 = new Vector2d(500, 500);
    private final Vector2d p1 = new Vector2d(500, 1500);
    private final Vector2d p2 = new Vector2d(900, 2000);
    private final Vector2d p3 = new Vector2d(1700, 2000);

    @Test
    public void pointsAreMeasuredFromTheStart() {
        String code = PathCode.of(p0, p1, p2, p3, 0);
        assertTrue(code, code.contains("new Vector2d(0, 0), new Vector2d(0, 1000),"));
        assertTrue(code, code.contains("new Vector2d(400, 1500), new Vector2d(1200, 1500),"));
    }

    @Test
    public void facingUpMakesUpTheRobotsForward() {
        String code = PathCode.of(p0, p1, p2, p3, Math.PI / 2);
        assertTrue(code, code.contains("new Vector2d(0, 0), new Vector2d(1000, 0),"));
        assertTrue(code, code.contains("new Vector2d(1500, -400), new Vector2d(1500, -1200),"));
    }
}
