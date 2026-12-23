package org.firstinspires.ftc.teamcode.odyssey.path;

import static org.firstinspires.ftc.teamcode.odyssey.utils.MathUtils.normalizeAngle;
import static org.firstinspires.ftc.teamcode.odyssey.utils.MathUtils.precisionEPS;

import org.apache.commons.math3.analysis.UnivariateFunction;
import org.apache.commons.math3.analysis.solvers.BrentSolver;
import org.firstinspires.ftc.teamcode.odyssey.geometry.Vector2d;
import org.firstinspires.ftc.teamcode.odyssey.path.heading.HeadingInterpolator;

public class BezierCurve {
    private static final int LENGTH_PIECES = 100;

    private final Vector2d p0;
    private final Vector2d p1;
    private final Vector2d p2;
    private final Vector2d p3;
    private final Vector2d a;
    private final Vector2d b;
    private final Vector2d c;
    private final Vector2d d;

    private HeadingInterpolator headingInterpolator;

    public BezierCurve(Vector2d p0, Vector2d p1, Vector2d p2, Vector2d p3, HeadingInterpolator headingInterpolator) {
        this.p0 = p0;
        this.p1 = p1;
        this.p2 = p2;
        this.p3 = p3;
        this.headingInterpolator = headingInterpolator;
        this.a = p0.scale(-1).add(p1.scale(3)).subtract(p2.scale(3)).add(p3);
        this.b = p0.scale(3).subtract(p1.scale(6)).add(p2.scale(3));
        this.c = p0.scale(-3).add(p1.scale(3));
        this.d = p0;
    }


    public Vector2d getPoint(double t) {
        Vector2d vecp0 = p0.scale((1-t)*(1-t)*(1-t));
        Vector2d vecp1 = p1.scale(3*t*(1-t)*(1-t));
        Vector2d vecp2 = p2.scale(3*(1-t)*t*t);
        Vector2d vecp3 = p3.scale(t*t*t);
        Vector2d sump0p1 = vecp0.add(vecp1);
        Vector2d sump2p3 = vecp2.add(vecp3);
        return sump0p1.add(sump2p3);
    }

    public Vector2d getTangentVector(double t) { // tangent finds heading - derivative of original equation
        Vector2d vecp1p0 = (p1.subtract(p0)).scale(3*(1-t)*(1-t));
        Vector2d vecp2p1 = (p2.subtract(p1)).scale(6*(1-t)*t);
        Vector2d vecp3p2 = (p3.subtract(p2)).scale(3*t*t);
        Vector2d sump1p0p2p1 = vecp2p1.add(vecp1p0);
        return sump1p0p2p1.add(vecp3p2);
    }

    public double getTangentAngle(double t) { // only use if dont need vector and only angle - you can just use getAngleFromCur on the known vector for more efficiency.
        return getTangentDirection(t).getAngleFromCur();
    }

    // Unit direction of travel at t. getTangentVector(t) is exactly zero at an endpoint whose
    // control point is doubled (p0 == p1 or p2 == p3, a common way to write a straight line), and
    // normalizing that gives (0, 0) instead of a direction. The curve still leaves / arrives along
    // the first non-zero chord below, which is the limit of B'(t) / |B'(t)| at that endpoint.
    public Vector2d getTangentDirection(double t) {
        Vector2d tangentVec = getTangentVector(t);
        if (tangentVec.getMagnitude() > precisionEPS) {
            return tangentVec.normalize();
        }
        Vector2d[] chords = (t < 0.5)
                ? new Vector2d[] {p1.subtract(p0), p2.subtract(p0), p3.subtract(p0)}
                : new Vector2d[] {p3.subtract(p2), p3.subtract(p1), p3.subtract(p0)};
        for (Vector2d chord : chords) {
            if (chord.getMagnitude() > precisionEPS) {
                return chord.normalize();
            }
        }
        return new Vector2d(0, 0);
    }

    // Three-point Gauss-Legendre on short pieces. IterativeLegendreGaussIntegrator throws on tight hairpins,
    // where B'(t) almost drops to zero, and that ends the OpMode.
    public double getLength(double b) {
        if (b <= 0) return 0;
        double half = b / LENGTH_PIECES / 2;
        double offset = half * Math.sqrt(0.6);
        double sum = 0;
        for (int i = 0; i < LENGTH_PIECES; i++) {
            double mid = (2 * i + 1) * half;
            sum += 5 * getTangentVector(mid - offset).getMagnitude()
                    + 8 * getTangentVector(mid).getMagnitude()
                    + 5 * getTangentVector(mid + offset).getMagnitude();
        }
        return sum * half / 9;
    }

    public double getTAtDistance(double dist) {
        if (dist <= 0) return 0;
        if (dist >= getLength(1)) return 1;
        UnivariateFunction brent = b -> getLength(b) - dist;

        BrentSolver solver = new BrentSolver(1e-9, 1e-9);
        return solver.solve(1000, brent, 0, 1);
    }

    public double getHeadingAtT(double t) {
        return headingInterpolator.getHeading(t, this);
    }

    public double getClosestT(Vector2d pose, double coarseStep, double fineStep) {
        double bestT = 0.0;
        double minSqDist = getSquaredDistanceAtT(bestT, pose);
        double distAtOne = getSquaredDistanceAtT(1.0, pose);


        for (double t = 0.0; t <= 1.0; t += coarseStep) {
            double sqDist = getSquaredDistanceAtT(t, pose);
            if (sqDist < minSqDist) {
                minSqDist = sqDist;
                bestT = t;
            }
        }

        if (distAtOne < minSqDist) {
            minSqDist = distAtOne;
            bestT = 1.0;
        }

        double lo = Math.max(0.0, bestT - coarseStep);
        double hi = Math.min(1.0, bestT + coarseStep);

        for (double refinedT = lo; refinedT <= hi; refinedT += fineStep) {
            double sqDist = getSquaredDistanceAtT(refinedT, pose);
            if (sqDist < minSqDist) {
                minSqDist = sqDist;
                bestT = refinedT;
            }
        }

        return bestT;
    }

    public double getClosestT(Vector2d pose) {
        return getClosestT(pose, 0.01, 1e-5);
    }

    public double getSquaredDistanceAtT(double t, Vector2d pose) {

        Vector2d bt = a.scale(t * t * t).add(b.scale(t * t)).add(c.scale(t)).add(d);
        Vector2d delta = bt.subtract(pose);
        return delta.dotProduct(delta);

    }

    public Vector2d getSecondDerivative(double t) {
        return p2.subtract(p1.scale(2)).add(p0).scale(6*(1-t)).add(p3.subtract(p2.scale(2)).add(p1).scale(6*t));

    }
    public double getCurvature(double t) {
        Vector2d first = getTangentVector(t);
        // |B'| == 0 at a doubled control point: the formula is 0/0 (NaN), treat the point as straight.
        if (first.getMagnitude() < precisionEPS) return 0;
        Vector2d second = getSecondDerivative(t);
        return Math.abs(first.crossProduct(second)) / Math.pow(first.getMagnitude(), 3);
    }

    public Vector2d getCentripetalVector(double t) {
        Vector2d v = getTangentVector(t);
        if (v.getMagnitude() < precisionEPS) return new Vector2d(0, 0); // see getCurvature
        Vector2d e = getSecondDerivative(t);
        return e.subtract(v.scale(e.dotProduct(v)/(v.getMagnitude()*v.getMagnitude())));
    }
}
