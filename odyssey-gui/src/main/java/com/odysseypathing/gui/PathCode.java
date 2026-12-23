package com.odysseypathing.gui;

import com.odysseypathing.geometry.Vector2d;

// Writes the path as code for an OpMode. resetPosAndIMU() makes the robot's start (0, 0) and the way it faces +X,
// so the points are turned to match.
public class PathCode {

    // facing: which way the robot faces at the start, radians, 0 = right on the picture
    public static String of(PathPoints points, double facing) {
        StringBuilder code = new StringBuilder("path = new Path(");
        for (int c = 0; c < points.getCurveCount(); c++) {
            code.append(c == 0 ? "\n" : ",\n");
            code.append("        new BezierCurve(\n");
            code.append("                ").append(point(points, 3 * c, facing)).append(", ");
            code.append(point(points, 3 * c + 1, facing)).append(",\n");
            code.append("                ").append(point(points, 3 * c + 2, facing)).append(", ");
            code.append(point(points, 3 * c + 3, facing)).append(",\n");
            code.append("                new ConstantInterpolator(0))");
        }
        return code.append(");").toString();
    }

    private static String point(PathPoints points, int i, double facing) {
        Vector2d fromStart = points.get(i).subtract(points.get(0)).rotateVector(-facing);
        return "new Vector2d(" + Math.round(fromStart.getX()) + ", " + Math.round(fromStart.getY()) + ")";
    }
}
