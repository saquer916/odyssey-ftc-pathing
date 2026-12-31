package com.odysseypathing.follower;

import static com.odysseypathing.utils.MathUtils.normalizeAngle;

import com.odysseypathing.control.BatteryVoltage;
import com.odysseypathing.control.MecanumModel;
import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.geometry.Velocity2d;
import com.odysseypathing.localization.Localizer;
import com.odysseypathing.path.MotionLimits;
import com.odysseypathing.path.MotionProfile;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.PathTable;

// Follows a MotionProfile: feedforward from the plan plus PID on where the robot should be by now. The plan's
// clock waits when the robot falls behind and skips forward when it gets ahead, so the robot never cuts a
// corner to catch up. Holds the end pose when the path is done.
public class PathFollower {
    private static final double LONGEST_LOOP = 0.1; // s

    private final Localizer localizer;
    private final MecanumModel model;
    private final MotionLimits limits;
    private final FollowerGains gains;
    private final BatteryVoltage battery = new BatteryVoltage();
    private final double[] powers = new double[4];

    private PathTable table;
    private MotionProfile profile;
    private Pose2d holdPose;
    private double clock;         // s into the plan
    private double traveled;      // mm along the path, where the robot really is
    private int nextAction;
    private double previousTime = Double.NaN;
    private double loopTime;      // smoothed, s
    private Pose2d previousPose;
    private double velocityX;
    private double velocityY;
    private double velocityTurn;
    private double plannedX;      // acceleration of the last loop, mm/s^2 and rad/s^2
    private double plannedY;
    private double plannedTurn;
    private double sumX;          // integral terms, mm/s^2 and rad/s^2
    private double sumY;
    private double sumTurn;
    private double settledSince = Double.NaN;
    private double positionError;
    private double headingError;

    public PathFollower(Localizer localizer, MecanumModel model, MotionLimits limits, FollowerGains gains) {
        this.localizer = localizer;
        this.model = model;
        this.limits = limits;
        this.gains = gains;
    }

    // plans first, which takes a few ms
    public void follow(Path path, double batteryVolts) {
        follow(plan(path, batteryVolts));
    }

    // call in init() for every path of the auto
    public MotionProfile plan(Path path, double batteryVolts) {
        return plan(path, batteryVolts, 0);
    }

    // startSpeed is mm/s along the path, for a robot that is still moving
    public MotionProfile plan(Path path, double batteryVolts, double startSpeed) {
        return new MotionProfile(path, model, limits, battery.check(batteryVolts), startSpeed);
    }

    public void follow(MotionProfile plan) {
        profile = plan;
        table = plan.getTable();
        holdPose = null;
        clock = 0;
        traveled = 0;
        nextAction = 0;
        restart();
    }

    // only for small moves, use a path for anything longer
    public void hold(Pose2d pose) {
        profile = null;
        table = null;
        holdPose = pose;
        restart();
    }

    private void restart() {
        previousTime = Double.NaN;
        previousPose = null;
        velocityX = 0;
        velocityY = 0;
        velocityTurn = 0;
        plannedX = 0;
        plannedY = 0;
        plannedTurn = 0;
        sumX = 0;
        sumY = 0;
        sumTurn = 0;
        settledSince = Double.NaN;
        measureEndError(localizer.getPose()); // otherwise it's still the old path's
    }

    // Call localizer.update() first. Returns powers for MecanumDrive.setPowers(), in an array the next call reuses.
    public double[] update(double timeSeconds, double batteryVolts) {
        if (profile == null && holdPose == null) return stopped();
        batteryVolts = battery.check(batteryVolts);
        Pose2d pose = localizer.getPose();
        double elapsed = Double.isNaN(previousTime) ? 0 : Math.max(0, timeSeconds - previousTime);
        if (!isNumber(pose.getX(), pose.getY(), pose.getHeading())) {
            // A bad reading would stay in the integral and the clock for good. Keep going through a short one, but
            // don't drive blind.
            return previousPose != null && elapsed <= LONGEST_LOOP ? powers : stopped();
        }
        double dt = Math.min(LONGEST_LOOP, elapsed);
        previousTime = timeSeconds;
        if (dt > 0) loopTime = loopTime == 0 ? dt : loopTime + 0.2 * (dt - loopTime);
        measureVelocity(pose, dt, elapsed);

        // where the robot will be when these powers arrive
        double lead = gains.sensorDelay + gains.loopLead * loopTime;
        double heading = pose.getHeading() + velocityTurn * lead;
        double x = pose.getX() + (velocityX + 0.5 * plannedX * lead) * lead;
        double y = pose.getY() + (velocityY + 0.5 * plannedY * lead) * lead;
        double soonX = velocityX + plannedX * lead;
        double soonY = velocityY + plannedY * lead;
        double soonTurn = velocityTurn + plannedTurn * lead;

        // plan
        double refX;
        double refY;
        double refHeading;
        double speed = 0;
        double dirX = 0;
        double dirY = 0;
        double refTurn = 0;
        double refAccel = 0;
        double curveX = 0;
        double curveY = 0;
        double refTurnAccel = 0;
        if (profile != null) {
            double rate = clockRate(x, y, dt);
            clock = Math.min(profile.getDuration(), clock + dt * rate);
            double distance = profile.getDistance(clock);
            Vector2d point = table.getPoint(distance);
            refX = point.getX();
            refY = point.getY();
            refHeading = table.getHeading(distance);

            // The powers stay on until the next loop, so aim for the middle of it.
            double ahead = clock + 0.5 * loopTime * rate;
            double aheadDistance = profile.getDistance(ahead);
            speed = profile.getSpeed(ahead);
            refAccel = profile.getAcceleration(ahead);
            // Braking has to wait along with the clock, otherwise it cancels the push toward the end and the
            // robot stalls short of it.
            if (refAccel < 0) refAccel *= rate * rate;
            Vector2d direction = table.getDirection(aheadDistance);
            dirX = direction.getX();
            dirY = direction.getY();
            // centripetal and heading feedforward, for the speed the robot really has
            double real = Math.max(0, Math.min(speed, soonX * dirX + soonY * dirY));
            double curvature = table.getCurvature(aheadDistance);
            curveX = -dirY * real * real * curvature;
            curveY = dirX * real * real * curvature;
            refTurn = table.getHeadingRate(aheadDistance) * real;
            refTurnAccel = table.getHeadingRate(aheadDistance) * refAccel + table.getHeadingBend(aheadDistance) * real * real;
        } else {
            refX = holdPose.getX();
            refY = holdPose.getY();
            refHeading = holdPose.getHeading();
        }

        // pid
        double errorX = refX - x;
        double errorY = refY - y;
        double errorTurn = normalizeAngle(refHeading - heading);
        double late = Math.max(gains.delay, FollowerGains.USUAL_DELAY) + loopTime;
        double calm = FollowerGains.calm(gains.kP, late);
        double calmTurn = FollowerGains.calm(gains.kPTurn, late);
        double kP = gains.kP * calm * calm;
        double kD = gains.kD * calm;
        double kPTurn = gains.kPTurn * calmTurn * calmTurn;
        double kDTurn = gains.kDTurn * calmTurn;
        double pushX = kP * errorX + kD * (dirX * speed - soonX) + sumX;
        double pushY = kP * errorY + kD * (dirY * speed - soonY) + sumY;
        double pushTurn = kPTurn * errorTurn + kDTurn * (refTurn - soonTurn) + sumTurn;
        double pushSize = Math.hypot(pushX, pushY);
        if (pushSize > gains.maxPush) {
            pushX *= gains.maxPush / pushSize;
            pushY *= gains.maxPush / pushSize;
        }
        double alongPush = pushX * dirX + pushY * dirY;

        boolean limited = applyPowers(heading + 0.5 * loopTime * velocityTurn, batteryVolts,
                dirX * speed, dirY * speed, refTurn,
                curveX + pushX - alongPush * dirX, curveY + pushY - alongPush * dirY, refTurnAccel + pushTurn,
                (refAccel + alongPush) * dirX, (refAccel + alongPush) * dirY);

        plannedX = refAccel * dirX + curveX;
        plannedY = refAccel * dirY + curveY;
        plannedTurn = refTurnAccel;

        // no windup while a wheel is at its limit
        if (!limited) {
            double kI = gains.kI * calm;
            double kITurn = gains.kITurn * calmTurn;
            sumX = clamp(sumX + kI * errorX * dt, gains.maxIntegral);
            sumY = clamp(sumY + kI * errorY * dt, gains.maxIntegral);
            sumTurn = clamp(sumTurn + kITurn * errorTurn * dt, gains.maxIntegralTurn);
        }
        checkSettled(pose, timeSeconds);
        if (profile != null) {
            measureTraveled(pose);
            runActions();
        }
        return powers;
    }

    private double[] stopped() {
        for (int w = 0; w < 4; w++) powers[w] = 0;
        return powers;
    }

    private static boolean isNumber(double a, double b, double c) {
        double sum = a + b + c;
        return !Double.isNaN(sum) && !Double.isInfinite(sum);
    }

    // Only goes up, so a bump backward doesn't undo it. The clock waits for the robot, so it's always close to the
    // plan. Looking further away could find the wrong part of a path that crosses itself or turns back.
    private void measureTraveled(Pose2d pose) {
        double planned = profile.getDistance(clock);
        double from = Math.max(traveled, planned - 3 * gains.patienceBehind);
        double to = planned + gains.patienceBehind;
        if (to > from) traveled = Math.max(from, table.getClosestDistance(pose.getX(), pose.getY(), from, to));
    }

    private void runActions() {
        MotionProfile plan = profile;
        // The robot can stop a few mm short, so the ones at the very end also run when the path is done. An
        // action may start another path, then the rest of this one's don't count anymore.
        while (profile == plan && nextAction < plan.getActionCount()
                && (traveled >= plan.getActionDistance(nextAction) || isDone())) {
            plan.runAction(nextAction++);
        }
    }

    // elapsed is the real time since the last pose, dt stops at LONGEST_LOOP
    private void measureVelocity(Pose2d pose, double dt, double elapsed) {
        Velocity2d measured = localizer.getVelocity();
        if (measured != null && !isNumber(measured.getX(), measured.getY(), measured.getOmega())) measured = null;
        if (previousPose == null || dt <= 0) {
            if (measured != null) {
                velocityX = measured.getX();
                velocityY = measured.getY();
                velocityTurn = measured.getOmega();
            }
        } else {
            double newX = measured != null ? measured.getX() : (pose.getX() - previousPose.getX()) / elapsed;
            double newY = measured != null ? measured.getY() : (pose.getY() - previousPose.getY()) / elapsed;
            double newTurn = measured != null ? measured.getOmega() : normalizeAngle(pose.getHeading() - previousPose.getHeading()) / elapsed;
            // Filters around the planned change in speed, because plain smoothing always lags behind.
            velocityX = filtered(velocityX + plannedX * dt, newX);
            velocityY = filtered(velocityY + plannedY * dt, newY);
            velocityTurn = filtered(velocityTurn + plannedTurn * dt, newTurn);
        }
        previousPose = pose;
    }

    private double filtered(double expected, double reading) {
        return expected + gains.velocityFilter * (reading - expected);
    }

    // 1 normally, toward 0 as the robot falls behind or gets knocked off the path
    private double clockRate(double x, double y, double dt) {
        double distance = profile.getDistance(clock);
        Vector2d point = table.getPoint(distance);
        Vector2d direction = table.getDirection(distance);
        double dx = point.getX() - x;
        double dy = point.getY() - y;
        double behind = dx * direction.getX() + dy * direction.getY();
        double aside = Math.abs(dx * direction.getY() - dy * direction.getX());
        if (behind < -gains.patienceBehind && aside < gains.patienceBeside && clock > 0) {
            // ahead of the plan: skip to where the robot is
            double here = table.getClosestDistance(x, y, distance, distance - 2 * behind);
            clock = Math.max(clock, profile.getTimeAt(here - gains.patienceBehind));
            return 1;
        }
        // Beside the path the clock only slows: the robot can get back on and keep going at the same time.
        double wait = Math.max(0, Math.min(1, 2 - behind / gains.patienceBehind));
        return wait / (1 + Math.max(0, aside / gains.patienceBeside - 1));
    }

    // Field frame. alongX and alongY are the acceleration along the path, which gets cut first when a wheel runs
    // out of power. Returns whether anything was cut.
    private boolean applyPowers(double heading, double batteryVolts, double velX, double velY, double turn,
                                double accX, double accY, double accTurn, double alongX, double alongY) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double forward = velX * cos + velY * sin;
        double strafe = -velX * sin + velY * cos;
        double accForward = accX * cos + accY * sin;
        double accStrafe = -accX * sin + accY * cos;
        double alongForward = alongX * cos + alongY * sin;
        double alongStrafe = -alongX * sin + alongY * cos;
        double volts = 12.0 / batteryVolts;

        // kS goes by where the push is about to send the robot, so it also helps from a standstill.
        double soon = gains.frictionLead;
        double frictionForward = forward + soon * (accForward + alongForward);
        double frictionStrafe = strafe + soon * (accStrafe + alongStrafe);
        double frictionTurn = turn + soon * accTurn;

        // how much of the along-path part fits
        double keepLow = 0;
        double keepHigh = 1;
        double[] along = new double[4];
        for (int w = 0; w < 4; w++) {
            double friction = model.frictionPower(w, model.wheelSpeed(w, frictionForward, frictionStrafe, frictionTurn),
                    frictionStrafe, frictionTurn, gains.frictionFade);
            powers[w] = volts * (friction + model.kV * model.wheelSpeed(w, forward, strafe, turn)
                    + model.accelPower(w, accForward, accStrafe, accTurn));
            along[w] = volts * model.accelPower(w, alongForward, alongStrafe, 0);
        }
        for (int p = 0; p < MecanumModel.PAIRS.length; p++) {
            int one = MecanumModel.PAIRS[p][0];
            int two = MecanumModel.PAIRS[p][1];
            double sign = MecanumModel.PAIR_SIGN[p];
            double share = along[one] + sign * along[two];
            if (Math.abs(share) < 1e-9) continue;
            double used = powers[one] + sign * powers[two];
            double a = (-2 - used) / share;
            double b = (2 - used) / share;
            keepLow = Math.max(keepLow, Math.min(a, b));
            keepHigh = Math.min(keepHigh, Math.max(a, b));
        }
        double keep = keepLow <= keepHigh ? keepHigh : 1;
        for (int w = 0; w < 4; w++) powers[w] += keep * along[w];
        // braking presses the front wheels down, so they do more of the work
        double forwardPush = volts * model.kA * (accForward + keep * alongForward);
        double shifted = Math.min(0.8, Math.abs(accForward + keep * alongForward) * gains.weightShift / 9810);
        MecanumModel.shareWork(powers, -Math.abs(forwardPush) * shifted);
        double biggest = 1;
        for (int w = 0; w < 4; w++) biggest = Math.max(biggest, Math.abs(powers[w]));
        for (int w = 0; w < 4; w++) powers[w] /= biggest;
        return keep < 1 || biggest > 1;
    }

    // NaN without a good pose
    private void measureEndError(Pose2d pose) {
        if (pose == null) pose = new Pose2d(Double.NaN, Double.NaN, Double.NaN);
        double endX;
        double endY;
        double endHeading;
        if (profile != null) {
            Vector2d end = table.getPoint(table.getLength());
            endX = end.getX();
            endY = end.getY();
            endHeading = table.getHeading(table.getLength());
        } else {
            endX = holdPose.getX();
            endY = holdPose.getY();
            endHeading = holdPose.getHeading();
        }
        positionError = Math.hypot(endX - pose.getX(), endY - pose.getY());
        headingError = Math.abs(normalizeAngle(endHeading - pose.getHeading()));
    }

    private void checkSettled(Pose2d pose, double time) {
        measureEndError(pose);
        // A path can end where it starts, so the plan has to be at the end too.
        boolean planned = profile == null || clock >= profile.getDuration();
        boolean there = planned && positionError < gains.doneDistance && headingError < gains.doneHeading
                && Math.hypot(velocityX, velocityY) < gains.doneSpeed;
        if (!there) settledSince = Double.NaN;
        else if (Double.isNaN(settledSince)) settledSince = time;
    }

    private static double clamp(double value, double limit) {
        return Math.max(-limit, Math.min(limit, value));
    }

    // at the end pose and stopped, keep calling update() to hold it
    public boolean isDone() {
        return !Double.isNaN(settledSince);
    }

    // mm the robot has really driven along the path, see MotionProfile.at() to do something on the way
    public double getDistance() {
        return profile == null ? 0 : traveled;
    }

    // 0 at the start of the path, 1 at the end
    public double getProgress() {
        return profile == null || table.getLength() == 0 ? 0 : traveled / table.getLength();
    }

    public double getDistanceRemaining() {
        return profile == null ? 0 : table.getLength() - getDistance();
    }

    public double getEndError() {
        return positionError;
    }
}
