package com.odysseypathing.gui;

import static org.junit.Assert.*;
import org.junit.Test;
import com.odysseypathing.geometry.Vector2d;

import java.util.Random;

public class PathPointsTest {
    private static final double SIZE = 3590;

    private PathPoints start() {
        return new PathPoints(SIZE, new Vector2d(500, 500), new Vector2d(500, 1300),
                new Vector2d(500, 2000), new Vector2d(500, 2700));
    }

    private void assertUsable(PathPoints p) {
        for (int i = 0; i < p.size(); i++) {
            assertTrue(p.get(i).getX() >= -1e-6 && p.get(i).getX() <= SIZE + 1e-6);
            assertTrue(p.get(i).getY() >= -1e-6 && p.get(i).getY() <= SIZE + 1e-6);
        }
        for (int join = 3; join < p.size() - 1; join += 3) {
            Vector2d in = p.get(join).subtract(p.get(join - 1));
            Vector2d out = p.get(join + 1).subtract(p.get(join));
            if (in.getMagnitude() < 1 || out.getMagnitude() < 1) continue; // against a wall
            assertEquals("corner at " + join, 1, in.normalize().dotProduct(out.normalize()), 1e-6);
        }
        assertTrue(p.getPath().getTotalLength() > 0);
    }

    @Test
    public void addingAndRemovingCurves() {
        PathPoints p = start();
        for (int curves = 1; curves < 6; curves++) {
            assertEquals(curves, p.getCurveCount());
            assertUsable(p);
            p.addCurve();
        }
        for (int i = 0; i < 10; i++) p.removeCurve();
        assertEquals(1, p.getCurveCount());
    }

    @Test
    public void movingAJoinTakesItsControlsAlong() {
        PathPoints p = start();
        p.addCurve();
        Vector2d before = p.get(2).subtract(p.get(3));
        p.move(3, new Vector2d(900, 2400));
        assertEquals(0, p.get(2).subtract(p.get(3)).subtract(before).getMagnitude(), 1e-6);
        assertUsable(p);
    }

    @Test
    public void staysSmoothAndOnTheFieldWhateverYouDrag() {
        Random random = new Random(3);
        for (int k = 0; k < 200; k++) {
            PathPoints p = start();
            for (int c = random.nextInt(4); c > 0; c--) p.addCurve();
            for (int n = 0; n < 30; n++) {
                p.move(random.nextInt(p.size()), new Vector2d(random.nextDouble() * 5000 - 700, random.nextDouble() * 5000 - 700));
                assertUsable(p);
            }
        }
    }

    // like the mouse does it, in small steps
    private static void drag(PathPoints p, int i, Vector2d... stops) {
        p.grab();
        for (Vector2d stop : stops) {
            Vector2d from = p.get(i);
            for (int n = 1; n <= 20; n++) p.move(i, from.add(stop.subtract(from).scale(n / 20.0)));
        }
    }

    @Test
    public void draggingToAnyEdgeAndBackChangesNothing() {
        Vector2d[] outside = {new Vector2d(500, 5000), new Vector2d(500, -900), new Vector2d(-900, 1500),
                new Vector2d(5000, 1500), new Vector2d(5000, 5000)};
        for (Vector2d out : outside) {
            PathPoints p = start();
            p.addCurve();
            p.addCurve();
            for (int i = 0; i < p.size(); i++) {
                PathPoints before = start();
                before.addCurve();
                before.addCurve();
                drag(p, i, out, before.get(i));
                assertUsable(p);
                for (int k = 0; k < p.size(); k++) {
                    assertEquals("point " + k + " after dragging " + i, 0, p.get(k).subtract(before.get(k)).getMagnitude(), 1e-6);
                }
            }
        }
    }

    @Test
    public void theNextDragStartsFromWhereTheLastOneEnded() {
        PathPoints p = start();
        p.addCurve();
        drag(p, 3, new Vector2d(900, 2400));
        Vector2d control = p.get(2);
        drag(p, 6, new Vector2d(1500, 1500));
        assertEquals(0, p.get(3).subtract(new Vector2d(900, 2400)).getMagnitude(), 1e-6);
        assertEquals(0, p.get(2).subtract(control).getMagnitude(), 1e-6);
    }
}
