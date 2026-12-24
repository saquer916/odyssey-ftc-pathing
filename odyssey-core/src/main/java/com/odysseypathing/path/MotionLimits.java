package com.odysseypathing.path;

// Limits for grip and safety. The motors' own limits come from MecanumModel. Defaults were chosen in
// simulation with a tired battery, a heavy robot and slippery tiles.
public class MotionLimits {
    double maxVelocity = Double.MAX_VALUE; // mm/s
    double maxAccel = 5000;                // mm/s^2
    double maxBrake = 4500;                // mm/s^2
    double maxCentripetal = 5000;          // mm/s^2
    double maxTurnRate = Double.MAX_VALUE; // rad/s
    double maxPower = 0.92;                // leaves 8% of the battery for corrections
    double batterySag = 0.1;               // plan for 10% more power, the voltage drops while the motors push
    double cornerCut = 0;                  // mm
    double headingSlack = Math.toRadians(3);
    double pace = 1;

    public MotionLimits maxVelocity(double value) {
        maxVelocity = value;
        return this;
    }

    public MotionLimits maxAccel(double value) {
        maxAccel = value;
        return this;
    }

    public MotionLimits maxBrake(double value) {
        maxBrake = value;
        return this;
    }

    public MotionLimits maxCentripetal(double value) {
        maxCentripetal = value;
        return this;
    }

    public MotionLimits maxTurnRate(double value) {
        maxTurnRate = value;
        return this;
    }

    public MotionLimits maxPower(double value) {
        maxPower = value;
        return this;
    }

    public MotionLimits batterySag(double value) {
        batterySag = value;
        return this;
    }

    // how far the robot may leave the path to round off corners, 0 drives it as drawn and slows down for them
    public MotionLimits cornerCut(double mm) {
        cornerCut = mm;
        return this;
    }

    // how far the heading may be off to start and finish turns smoothly
    public MotionLimits headingSlack(double radians) {
        headingSlack = radians;
        return this;
    }

    // slow motion for the first runs on a robot: 0.5 takes twice as long
    public MotionLimits pace(double share) {
        pace = share;
        return this;
    }
}
