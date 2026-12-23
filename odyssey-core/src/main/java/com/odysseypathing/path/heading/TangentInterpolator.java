package com.odysseypathing.path.heading;

import com.odysseypathing.path.BezierCurve;

public class TangentInterpolator implements HeadingInterpolator {

    public TangentInterpolator() {}
    @Override
    public double getHeading(double t, BezierCurve curve) {
        return curve.getTangentAngle(t);
    }
}
