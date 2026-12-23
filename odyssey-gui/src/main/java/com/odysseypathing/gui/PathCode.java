package com.odysseypathing.gui;

import com.odysseypathing.geometry.Vector2d;

// Writes the curve as code for an OpMode. resetPosAndIMU() makes the robot's start (0, 0) and the way it faces +X,
// so the points are turned to match.
public class PathCode {

    // facing: which way the robot faces at the start, radians, 0 = right on the picture
    public static String of(Vector2d p0, Vector2d p1, Vector2d p2, Vector2d p3, double facing) {
        return "path = new Path(\n"
                + "        new BezierCurve(\n"
                + "                " + point(p0, p0, facing) + ", " + point(p1, p0, facing) + ",\n"
                + "                " + point(p2, p0, facing) + ", " + point(p3, p0, facing) + ",\n"
                + "                new ConstantInterpolator(0)));";
    }

    private static String point(Vector2d p, Vector2d start, double facing) {
        Vector2d fromStart = p.subtract(start).rotateVector(-facing);
        return "new Vector2d(" + Math.round(fromStart.getX()) + ", " + Math.round(fromStart.getY()) + ")";
    }
}
