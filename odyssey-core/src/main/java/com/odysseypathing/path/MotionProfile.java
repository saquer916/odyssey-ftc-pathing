package com.odysseypathing.path;

import com.odysseypathing.control.MecanumModel;

import java.util.ArrayList;
import java.util.List;

// VelocityProfile has one top speed and one acceleration for the whole path. This one asks MecanumModel at
// every point what the motors have left, so it's slower sideways, in turns and near top speed (TOPP-RA).
public class MotionProfile {
    private final PathTable table;
    private final MecanumModel model;
    private final MotionLimits limits;
    private final double power; // max per wheel, fraction of 12 V
    private final double cornerAccel; // what grip and motors allow, mm/s^2
    private final double[] speed;
    private final double[] time;

    // per wheel: power = friction + kV * speedShare * v + accelShare * a + curveShare * v^2
    private final double[] friction = new double[4];
    private final double[] speedShare = new double[4];
    private final double[] accelShare = new double[4];
    private final double[] curveShare = new double[4];
    private final double[] fixed = new double[4]; // all but the accelShare part
    private double leastAccel;
    private double mostAccel;

    private final List<Double> actionDistances = new ArrayList<>(); // mm, in order
    private final List<Runnable> actions = new ArrayList<>();

    private static final double TABLE_SPACING = 5; // mm
    private static final double CORNER_MISS = 2;   // how far off the path a corner may take the robot, mm

    public MotionProfile(Path path, MecanumModel model, MotionLimits limits, double batteryVolts) {
        this(path, model, limits, batteryVolts, 0);
    }

    // startSpeed is mm/s along the path, for a robot that is already moving
    public MotionProfile(Path path, MecanumModel model, MotionLimits limits, double batteryVolts, double startSpeed) {
        this(new PathTable(path, TABLE_SPACING, limits.cornerCut, limits.headingSlack), model, limits, batteryVolts, startSpeed);
    }

    public MotionProfile(PathTable table, MecanumModel model, MotionLimits limits, double batteryVolts, double startSpeed) {
        this.table = table;
        this.model = model;
        this.limits = limits;
        this.power = limits.maxPower * batteryVolts / 12.0;
        double motorAccel = (power / (1 + limits.batterySag) - model.kS) / model.kA;
        this.cornerAccel = Math.max(0, Math.min(limits.maxCentripetal, motorAccel));
        int last = table.last;
        speed = new double[last + 1];
        time = new double[last + 1];

        // backward: fastest speed (squared) that can still brake in time
        double[] reachable = new double[last + 1];
        for (int i = last - 1; i >= 0; i--) {
            load(i);
            double cap = speedCap(i);
            double next = reachable[i + 1];
            double lo = 0;
            double hi = cap * cap;
            if (canReach(hi, next)) {
                reachable[i] = hi;
                continue;
            }
            for (int k = 0; k < 24; k++) {
                double mid = (lo + hi) / 2;
                if (canReach(mid, next)) lo = mid; else hi = mid;
            }
            reachable[i] = lo;
        }

        // forward: speed up as hard as the motors allow. The plan gets slowed down by pace afterwards, so
        // startSpeed has to be raised by as much here.
        double start = Math.max(0, startSpeed) / limits.pace;
        double squared = Math.min(start * start, reachable[0]);
        for (int i = 0; i < last; i++) {
            load(i);
            speed[i] = Math.sqrt(squared);
            // mostAccel is negative where the motors can't even hold this speed (a curve that tightens).
            accelRange(speed[i]);
            double faster = Math.max(0, squared + 2 * table.step * mostAccel);
            // redo the step with the speed halfway through it, it changes a lot in the first few mm
            accelRange((speed[i] + Math.sqrt(faster)) / 2);
            faster = squared + 2 * table.step * mostAccel;
            // At least 1 mm/s, otherwise the plan never leaves a sharp corner.
            squared = Math.max(Math.min(faster, reachable[i + 1]), i + 1 < last ? 1 : 0);
        }
        speed[last] = 0;
        for (int i = 0; i < last; i++) speed[i] *= limits.pace;
        for (int i = 1; i <= last; i++) time[i] = time[i - 1] + 2 * table.step / (speed[i] + speed[i - 1]);
    }

    private boolean canReach(double squaredHere, double squaredNext) {
        accelRange(Math.sqrt(squaredHere));
        if (leastAccel > mostAccel) return false;
        if (squaredHere <= squaredNext) return squaredHere + 2 * table.step * leastAccel <= squaredNext;
        // motors brake less at low speed, so use the speed halfway
        accelRange((Math.sqrt(squaredHere) + Math.sqrt(squaredNext)) / 2);
        return squaredHere + 2 * table.step * leastAccel <= squaredNext;
    }

    private void load(int i) {
        double cos = Math.cos(table.heading[i]);
        double sin = Math.sin(table.heading[i]);
        double forward = table.tx[i] * cos + table.ty[i] * sin;
        double strafe = -table.tx[i] * sin + table.ty[i] * cos;
        for (int w = 0; w < 4; w++) {
            speedShare[w] = model.wheelSpeed(w, forward, strafe, table.headingRate[i]);
            friction[w] = model.frictionPower(w, speedShare[w], strafe, table.headingRate[i], 0.05);
            accelShare[w] = model.accelPower(w, forward, strafe, table.headingRate[i]);
            // centripetal, and the turn speeding up
            curveShare[w] = model.accelPower(w, -strafe * table.curvature[i], forward * table.curvature[i], table.headingBend[i]);
        }
    }

    private double speedCap(int i) {
        double cap = Math.min(limits.maxVelocity, 1.2 / model.kV);
        double curvature = Math.abs(table.curvature[i]);
        if (curvature > 1e-9) cap = Math.min(cap, Math.sqrt(limits.maxCentripetal / curvature));
        // at a corner the velocity jumps by speed * change, the robot has to manage that within CORNER_MISS
        double change = 2 * Math.sin(Math.max(table.turn[i], i > 0 ? table.turn[i - 1] : 0) / 2);
        if (change > 1e-9) cap = Math.min(cap, Math.sqrt(2 * cornerAccel * CORNER_MISS) / change);
        double rate = Math.abs(table.headingRate[i]);
        if (rate > 1e-9) cap = Math.min(cap, limits.maxTurnRate / rate);
        // fastest speed the wheels can hold here
        double lo = 0;
        double hi = cap;
        accelRange(hi);
        if (leastAccel <= mostAccel) return hi;
        for (int k = 0; k < 20; k++) {
            double mid = (lo + hi) / 2;
            accelRange(mid);
            if (leastAccel <= mostAccel) lo = mid; else hi = mid;
        }
        return lo;
    }

    // sets leastAccel and mostAccel at speed v
    private void accelRange(double v) {
        leastAccel = -limits.maxBrake;
        mostAccel = limits.maxAccel;
        for (int w = 0; w < 4; w++) {
            // No sag on the kV part: that power only matches back-EMF and draws almost no current.
            fixed[w] = model.kV * speedShare[w] * v + (1 + limits.batterySag) * (friction[w] + curveShare[w] * v * v);
        }
        // pairs because front and back wheels can share work, see MecanumModel
        for (int p = 0; p < MecanumModel.PAIRS.length; p++) {
            int one = MecanumModel.PAIRS[p][0];
            int two = MecanumModel.PAIRS[p][1];
            double sign = MecanumModel.PAIR_SIGN[p];
            double used = fixed[one] + sign * fixed[two];
            double share = (1 + limits.batterySag) * (accelShare[one] + sign * accelShare[two]);
            if (Math.abs(share) < 1e-12) {
                if (Math.abs(used) > 2 * power) mostAccel = leastAccel - 1;
                continue;
            }
            double a = (-2 * power - used) / share;
            double b = (2 * power - used) / share;
            leastAccel = Math.max(leastAccel, Math.min(a, b));
            mostAccel = Math.min(mostAccel, Math.max(a, b));
        }
    }

    public double getDuration() {
        return time[table.last];
    }

    public PathTable getTable() {
        return table;
    }

    private int segmentAt(double t) {
        int lo = 0;
        int hi = table.last;
        while (hi - lo > 1) {
            int mid = (lo + hi) / 2;
            if (time[mid] <= t) lo = mid; else hi = mid;
        }
        return lo;
    }

    public double getDistance(double t) {
        if (t <= 0) return 0;
        if (t >= getDuration()) return table.length;
        int i = segmentAt(t);
        double dt = t - time[i];
        return i * table.step + speed[i] * dt + 0.5 * accelIn(i) * dt * dt;
    }

    public double getSpeed(double t) {
        if (t < 0 || t >= getDuration()) return 0;
        int i = segmentAt(t);
        return Math.max(0, speed[i] + accelIn(i) * (t - time[i]));
    }

    public double getAcceleration(double t) {
        if (t < 0 || t >= getDuration()) return 0;
        return accelIn(segmentAt(t));
    }

    private double accelIn(int i) {
        return (speed[i + 1] - speed[i]) / (time[i + 1] - time[i]);
    }

    public double getTimeAt(double distance) {
        if (distance <= 0) return 0;
        if (distance >= table.length) return getDuration();
        int i = Math.min(table.last - 1, (int) (distance / table.step));
        double into = distance - i * table.step;
        double a = accelIn(i);
        double v = Math.sqrt(Math.max(0, speed[i] * speed[i] + 2 * a * into));
        return time[i] + 2 * into / Math.max(1e-6, speed[i] + v);
    }

    // Runs action once when the robot gets mm along the path (lower the intake at 600 mm). It runs inside
    // PathFollower.update(), so keep it short: set a motor or servo, don't wait for it.
    public MotionProfile at(double mm, Runnable action) {
        int i = actionDistances.size();
        while (i > 0 && actionDistances.get(i - 1) > mm) i--;
        actionDistances.add(i, mm);
        actions.add(i, action);
        return this;
    }

    public int getActionCount() {
        return actions.size();
    }

    public double getActionDistance(int i) {
        return actionDistances.get(i);
    }

    public void runAction(int i) {
        actions.get(i).run();
    }
}
