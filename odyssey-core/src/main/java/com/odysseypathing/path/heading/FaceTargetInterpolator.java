package com.odysseypathing.path.heading;

import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.path.BezierCurve;

public class FaceTargetInterpolator implements HeadingInterpolator {
    private final Vector2d target;

    public FaceTargetInterpolator(Vector2d target) {
        this.target = target;
    }

    @Override
    public double getHeading(double t, BezierCurve curve) {
        Vector2d toTarget = target.subtract(curve.getPoint(t));
        if (toTarget.getMagnitude() < 1e-3) {
            // Right on the target there's no direction to it, so use the one from just before, or just after at the start.
            Vector2d travel = curve.getTangentDirection(t);
            toTarget = t < 0.5 ? travel.scale(-1) : travel;
        }
        return Math.atan2(toTarget.getY(), toTarget.getX());
    }
}
