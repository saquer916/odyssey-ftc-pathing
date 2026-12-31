package com.odysseypathing.gui;

import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.heading.ConstantInterpolator;

import java.util.ArrayList;
import java.util.List;

// The points being edited, in mm: start, control, control, end, control, control, end, ... Where two curves meet, the
// controls on both sides stay in one line, otherwise the robot has to slow down for a corner.
public class PathPoints {

    private final double size; // of the field
    private final List<Vector2d> points = new ArrayList<>();
    private List<Vector2d> grabbed; // the points when the drag started

    public PathPoints(double size, Vector2d p0, Vector2d p1, Vector2d p2, Vector2d p3) {
        this.size = size;
        points.add(p0);
        points.add(p1);
        points.add(p2);
        points.add(p3);
    }

    public int size() {
        return points.size();
    }

    public Vector2d get(int i) {
        return points.get(i);
    }

    // the path goes through these, the others only bend it
    public static boolean isOnPath(int i) {
        return i % 3 == 0;
    }

    public int getCurveCount() {
        return points.size() / 3;
    }

    // carries on a sixth of the way around the field, so it doesn't start out through the hive in the middle
    public void addCurve() {
        grabbed = null;
        Vector2d end = points.get(points.size() - 1);
        Vector2d control = opposite(end, points.get(points.size() - 2), 500);
        Vector2d middle = new Vector2d(size / 2, size / 2);
        Vector2d out = end.subtract(middle);
        if (out.getMagnitude() < 1) out = new Vector2d(0, -1);
        double around = out.crossProduct(control.subtract(end)) > 0 ? 1 : -1; // 1 = counterclockwise
        double radius = Math.max(0.35 * size, Math.min(0.42 * size, out.getMagnitude()));
        Vector2d newOut = out.normalize().rotateVector(around * Math.PI / 3);
        Vector2d newEnd = middle.add(newOut.scale(radius));
        points.add(control);
        points.add(inside(newEnd.add(newOut.rotateVector(-around * Math.PI / 2).scale(500))));
        points.add(inside(newEnd));
    }

    public void removeCurve() {
        if (getCurveCount() < 2) return;
        grabbed = null;
        for (int i = 0; i < 3; i++) points.remove(points.size() - 1);
    }

    // Call when a drag starts. Until the next one, every move() is from here, so what the edge of the field cuts off
    // comes back when you drag back.
    public void grab() {
        grabbed = new ArrayList<>(points);
    }

    public void move(int i, Vector2d to) {
        if (grabbed != null) {
            for (int k = 0; k < points.size(); k++) points.set(k, grabbed.get(k));
        }
        Vector2d old = points.get(i);
        Vector2d now = inside(to);
        points.set(i, now);
        if (isOnPath(i)) {
            // take its controls along
            Vector2d moved = now.subtract(old);
            if (i > 0) points.set(i - 1, inside(points.get(i - 1).add(moved)));
            if (i < points.size() - 1) points.set(i + 1, inside(points.get(i + 1).add(moved)));
            if (i > 0 && i < points.size() - 1) line(i, i - 1, i + 1);
        } else {
            int join = i % 3 == 1 ? i - 1 : i + 1;
            int other = 2 * join - i;
            if (other > 0 && other < points.size()) line(join, i, other);
        }
    }

    // puts other in line with fixed, on the other side of join
    private void line(int join, int fixed, int other) {
        double length = points.get(other).subtract(points.get(join)).getMagnitude();
        points.set(other, opposite(points.get(join), points.get(fixed), Math.max(length, 100)));
    }

    // length gets cut where the field ends
    private Vector2d opposite(Vector2d join, Vector2d from, double length) {
        Vector2d direction = join.subtract(from);
        if (direction.getMagnitude() < 1) return join;
        direction = direction.normalize();
        length = Math.min(length, room(join.getX(), direction.getX()));
        length = Math.min(length, room(join.getY(), direction.getY()));
        return join.add(direction.scale(length));
    }

    private double room(double at, double direction) {
        if (Math.abs(direction) < 1e-9) return Double.MAX_VALUE;
        return Math.max(0, (direction > 0 ? size - at : -at) / direction);
    }

    private Vector2d inside(Vector2d p) {
        return new Vector2d(Math.max(0, Math.min(size, p.getX())), Math.max(0, Math.min(size, p.getY())));
    }

    public BezierCurve getCurve(int c) {
        return new BezierCurve(points.get(3 * c), points.get(3 * c + 1), points.get(3 * c + 2), points.get(3 * c + 3),
                new ConstantInterpolator(0));
    }

    public Path getPath() {
        BezierCurve[] curves = new BezierCurve[getCurveCount()];
        for (int c = 0; c < curves.length; c++) curves[c] = getCurve(c);
        return new Path(curves);
    }
}
