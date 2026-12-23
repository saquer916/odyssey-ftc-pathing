package com.odysseypathing.path.heading;

import com.odysseypathing.path.BezierCurve;

public interface HeadingInterpolator {
    double getHeading(double t, BezierCurve curve);
}
