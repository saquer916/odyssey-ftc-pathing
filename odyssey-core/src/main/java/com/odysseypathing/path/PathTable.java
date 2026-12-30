package com.odysseypathing.path;

import static com.odysseypathing.utils.MathUtils.normalizeAngle;

import com.odysseypathing.geometry.Vector2d;

// A Path sampled once at even distances. Path solves for t again on every query, which is too slow to do
// several times per loop.
public class PathTable {
    private static final int LENGTH_STEPS = 200; // per curve

    final int last;      // index
    final double step;   // mm between samples
    final double length;
    final double[] x, y;
    final double[] tx, ty;       // unit tangent
    final double[] curvature;    // 1/mm, + turns left
    final double[] turn;         // change in direction up to the next sample, big at a corner, rad
    final double[] heading;      // not wrapped
    final double[] headingRate;  // rad per mm
    final double[] headingBend;  // rad per mm^2

    // cornerCut (mm) and headingSlack (rad) are how far the table may differ from the drawn path. Going from a
    // constant heading straight into a turning curve is an instant jump in turn rate; with slack the turn
    // starts a bit early instead of finishing late. The start and end pose are always exact.
    public PathTable(Path path, double spacing, double cornerCut, double headingSlack) {
        double drawnLength = path.getTotalLength();
        if (!(drawnLength > 0)) throw new IllegalArgumentException("Path has no length");
        last = Math.max(8, (int) Math.ceil(drawnLength / spacing));
        int n = last + 1;
        x = new double[n];
        y = new double[n];
        tx = new double[n];
        ty = new double[n];
        curvature = new double[n];
        turn = new double[n];
        heading = new double[n];
        headingRate = new double[n];
        headingBend = new double[n];
        double drawnStep = drawnLength / last;

        BezierCurve[] curves = path.getCurves();
        double curveStart = 0;
        int i = 0;
        for (int c = 0; c < curves.length; c++) {
            BezierCurve curve = curves[c];
            double[] lengths = cumulativeLength(curve);
            double curveLength = lengths[LENGTH_STEPS];
            boolean lastCurve = c == curves.length - 1;
            while (i < n && (lastCurve || i * drawnStep <= curveStart + curveLength)) {
                double along = i == last ? curveLength : i * drawnStep - curveStart;
                sample(i, curve, tAtDistance(curve, lengths, along));
                i++;
            }
            curveStart += curveLength;
        }
        for (int j = 1; j < n; j++) heading[j] = heading[j - 1] + normalizeAngle(heading[j] - heading[j - 1]);

        if (headingSlack > 0) smoothWithin(headingSlack, heading);
        if (cornerCut > 0 && smoothWithin(cornerCut, x, y)) {
            length = respace();
        } else {
            length = drawnLength;
        }
        step = length / last;
        for (int j = 0; j < last; j++) {
            double cross = tx[j] * ty[j + 1] - ty[j] * tx[j + 1];
            double dot = tx[j] * tx[j + 1] + ty[j] * ty[j + 1];
            turn[j] = Math.abs(Math.atan2(cross, dot));
        }
        // Right next to a doubled control point the curvature goes to infinity, but only for a tiny bit. So it can't be
        // more than what the direction really changes from one sample to the next.
        for (int j = 0; j <= last; j++) {
            double most = Math.max(turn[Math.min(j, last - 1)], turn[Math.max(0, j - 1)]) / step;
            curvature[j] = Math.max(-most, Math.min(most, curvature[j]));
        }
        differentiate(heading, headingRate);
        differentiate(headingRate, headingBend);
    }

    // Smooths as much as it can without moving any point further than allowed. Returns whether it changed any.
    private boolean smoothWithin(double allowed, double[]... values) {
        double[][] best = null;
        int lo = 0;
        int hi = last / 3;
        while (lo < hi) {
            int half = (lo + hi + 1) / 2;
            double[][] tried = new double[values.length][];
            for (int k = 0; k < values.length; k++) {
                // twice, so the slope of the rate has no jumps either
                tried[k] = smoothed(smoothed(values[k], half), half);
            }
            if (biggestMove(values, tried) <= allowed) {
                best = tried;
                lo = half;
            } else {
                hi = half - 1;
            }
        }
        if (best == null) return false;
        for (int k = 0; k < values.length; k++) System.arraycopy(best[k], 0, values[k], 0, last + 1);
        return true;
    }

    private double biggestMove(double[][] from, double[][] to) {
        double biggest = 0;
        for (int i = 0; i <= last; i++) {
            double squared = 0;
            for (int k = 0; k < from.length; k++) squared += (to[k][i] - from[k][i]) * (to[k][i] - from[k][i]);
            biggest = Math.max(biggest, squared);
        }
        return Math.sqrt(biggest);
    }

    // smoothing x and y leaves the points unevenly spaced
    private double respace() {
        double[] along = new double[last + 1];
        for (int i = 1; i <= last; i++) along[i] = along[i - 1] + Math.hypot(x[i] - x[i - 1], y[i] - y[i - 1]);
        double newLength = along[last];
        double[][] old = {x.clone(), y.clone(), heading.clone()};
        double[][] out = {x, y, heading};
        int from = 0;
        for (int i = 1; i < last; i++) {
            double target = newLength * i / last;
            while (along[from + 1] < target) from++;
            double share = (target - along[from]) / (along[from + 1] - along[from]);
            for (int k = 0; k < 3; k++) out[k][i] = old[k][from] + share * (old[k][from + 1] - old[k][from]);
        }
        double[] angle = new double[last + 1];
        for (int i = 0; i <= last; i++) {
            int a = Math.max(0, i - 1);
            int b = Math.min(last, i + 1);
            angle[i] = Math.atan2(y[b] - y[a], x[b] - x[a]);
            if (i > 0) angle[i] = angle[i - 1] + normalizeAngle(angle[i] - angle[i - 1]);
            tx[i] = Math.cos(angle[i]);
            ty[i] = Math.sin(angle[i]);
        }
        double newStep = newLength / last;
        for (int i = 0; i <= last; i++) {
            int a = Math.max(0, i - 2);
            int b = Math.min(last, i + 2);
            curvature[i] = (angle[b] - angle[a]) / ((b - a) * newStep);
        }
        return newLength;
    }

    private void sample(int i, BezierCurve curve, double t) {
        Vector2d point = curve.getPoint(t);
        Vector2d direction = curve.getTangentDirection(t);
        Vector2d first = curve.getTangentVector(t);
        x[i] = point.getX();
        y[i] = point.getY();
        tx[i] = direction.getX();
        ty[i] = direction.getY();
        curvature[i] = curve.getCurvature(t) * Math.signum(first.crossProduct(curve.getSecondDerivative(t)));
        heading[i] = curve.getHeadingAtT(t);
    }

    private static double[] cumulativeLength(BezierCurve curve) {
        double[] lengths = new double[LENGTH_STEPS + 1];
        for (int i = 1; i <= LENGTH_STEPS; i++) {
            lengths[i] = lengths[i - 1] + lengthBetween(curve, (i - 1.0) / LENGTH_STEPS, (double) i / LENGTH_STEPS);
        }
        return lengths;
    }

    // three-point Gauss-Legendre, same as BezierCurve.getLength()
    private static double lengthBetween(BezierCurve curve, double from, double to) {
        double mid = (from + to) / 2;
        double half = (to - from) / 2;
        double offset = half * Math.sqrt(0.6);
        return half * (5 * curve.getTangentVector(mid - offset).getMagnitude()
                + 8 * curve.getTangentVector(mid).getMagnitude()
                + 5 * curve.getTangentVector(mid + offset).getMagnitude()) / 9;
    }

    private static double tAtDistance(BezierCurve curve, double[] lengths, double distance) {
        if (distance <= 0) return 0;
        if (distance >= lengths[LENGTH_STEPS]) return 1;
        int lo = 0;
        int hi = LENGTH_STEPS;
        while (hi - lo > 1) {
            int mid = (lo + hi) / 2;
            if (lengths[mid] <= distance) lo = mid; else hi = mid;
        }
        double start = (double) lo / LENGTH_STEPS;
        double end = (double) hi / LENGTH_STEPS;
        double t = start + (end - start) * (distance - lengths[lo]) / (lengths[hi] - lengths[lo]);
        for (int i = 0; i < 3; i++) {
            double speed = curve.getTangentVector(t).getMagnitude();
            if (speed < 1e-6) break; // doubled control point
            t -= (lengths[lo] + lengthBetween(curve, start, t) - distance) / speed;
            t = Math.max(start, Math.min(end, t));
        }
        return t;
    }

    // moving average, mirrored past the ends so both ends stay exact
    private static double[] smoothed(double[] in, int half) {
        int last = in.length - 1;
        double[] out = new double[last + 1];
        double sum = 0;
        for (int j = -half; j <= half; j++) sum += mirrored(in, j, last);
        for (int i = 0; i <= last; i++) {
            out[i] = sum / (2 * half + 1);
            sum += mirrored(in, i + half + 1, last) - mirrored(in, i - half, last);
        }
        out[0] = in[0];
        out[last] = in[last];
        return out;
    }

    private static double mirrored(double[] values, int i, int last) {
        if (i < 0) return 2 * values[0] - values[Math.min(last, -i)];
        if (i > last) return 2 * values[last] - values[Math.max(0, 2 * last - i)];
        return values[i];
    }

    private void differentiate(double[] values, double[] out) {
        for (int i = 1; i < last; i++) out[i] = (values[i + 1] - values[i - 1]) / (2 * step);
        out[0] = (values[1] - values[0]) / step;
        out[last] = (values[last] - values[last - 1]) / step;
    }

    public double getLength() {
        return length;
    }

    double at(double[] values, double distance) {
        double position = distance / step;
        if (position <= 0) return values[0];
        if (position >= last) return values[last];
        int i = (int) position;
        return values[i] + (position - i) * (values[i + 1] - values[i]);
    }

    public Vector2d getPoint(double distance) {
        return new Vector2d(at(x, distance), at(y, distance));
    }

    public Vector2d getDirection(double distance) {
        return new Vector2d(at(tx, distance), at(ty, distance)).normalize();
    }

    public double getCurvature(double distance) {
        return at(curvature, distance);
    }

    // how much the direction changes between the two samples around this distance, rad
    public double getTurn(double distance) {
        return turn[Math.max(0, Math.min(last - 1, (int) (distance / step)))];
    }

    // not wrapped to +-pi
    public double getHeading(double distance) {
        return at(heading, distance);
    }

    public double getHeadingRate(double distance) {
        return at(headingRate, distance);
    }

    public double getHeadingBend(double distance) {
        return at(headingBend, distance);
    }

    // Only looks between from and to, otherwise the robot could jump ahead on a path that crosses itself.
    public double getClosestDistance(double px, double py, double from, double to) {
        int lo = Math.max(0, (int) Math.floor(from / step));
        int hi = Math.min(last, (int) Math.ceil(to / step));
        int best = lo;
        double bestSquared = Double.MAX_VALUE;
        for (int i = lo; i <= hi; i++) {
            double dx = px - x[i];
            double dy = py - y[i];
            double squared = dx * dx + dy * dy;
            if (squared < bestSquared) {
                bestSquared = squared;
                best = i;
            }
        }
        double along = (px - x[best]) * tx[best] + (py - y[best]) * ty[best];
        return Math.max(0, Math.min(length, best * step + Math.max(-step, Math.min(step, along))));
    }
}
