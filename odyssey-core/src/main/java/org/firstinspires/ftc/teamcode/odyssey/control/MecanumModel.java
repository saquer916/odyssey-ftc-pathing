package org.firstinspires.ftc.teamcode.odyssey.control;

// Wheel powers for a robot motion: MecanumDrive's kS / kV / kA, plus the extra it takes to strafe and
// turn. Powers are for a 12 V battery. Wheel order: left front, right front, left back, right back.
public class MecanumModel {
    static final double[] STRAFE = {-1, 1, 1, -1};
    static final double[] TURN = {-1, 1, -1, 1};

    public final double kS;
    public final double kV;
    public final double kA;
    public final double kSStrafe;
    public final double kSTurn;
    public final double kATurn;
    public final double wheelRadiusToCenter;

    // kSStrafe and kSTurn are on top of kS, kATurn is power per rad/s^2. Measure them like kS and kA, but
    // strafing / spinning.
    public MecanumModel(double kS, double kV, double kA, double lX, double lY, double kSStrafe, double kSTurn, double kATurn) {
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
        this.kSStrafe = kSStrafe;
        this.kSTurn = kSTurn;
        this.kATurn = kATurn;
        this.wheelRadiusToCenter = lX + lY;
    }

    // estimates the other three from the measured constants
    public MecanumModel(double kS, double kV, double kA, double lX, double lY) {
        this(kS, kV, kA, lX, lY, kS, kS / 2, kA * estimateTurnArm(lX, lY));
    }

    // moment of inertia / mass / lever arm, for an evenly loaded square robot
    private static double estimateTurnArm(double lX, double lY) {
        double side = 1.2 * 2 * Math.max(lX, lY); // the frame reaches a bit past the wheels
        return side * side / 6 / (lX + lY);
    }

    public double wheelSpeed(int wheel, double forward, double strafe, double turn) {
        return forward + STRAFE[wheel] * strafe + TURN[wheel] * wheelRadiusToCenter * turn;
    }

    public double accelPower(int wheel, double forward, double strafe, double turn) {
        return kA * (forward + STRAFE[wheel] * strafe) + kATurn * TURN[wheel] * turn;
    }

    // Fades out below fadeSpeed instead of flipping sign, so a robot holding still doesn't buzz.
    public double frictionPower(int wheel, double wheelSpeed, double strafe, double turn, double fadeSpeed) {
        return kS * fade(wheelSpeed, fadeSpeed) + STRAFE[wheel] * kSStrafe * fade(strafe, fadeSpeed)
                + TURN[wheel] * kSTurn * fade(wheelRadiusToCenter * turn, fadeSpeed);
    }

    private static double fade(double speed, double fadeSpeed) {
        return speed / (Math.abs(speed) + fadeSpeed);
    }

    // More power on both front wheels and equally less on both back wheels moves the robot the same way,
    // so a wheel at its limit can hand work to another. A motion is possible if every pair here adds up to
    // (or for sign -1, differs by) at most twice the limit.
    public static final int[][] PAIRS = {{0, 2}, {0, 3}, {1, 2}, {1, 3}, {0, 1}, {2, 3}};
    public static final double[] PAIR_SIGN = {1, 1, 1, 1, -1, -1};

    // as close to preferToFront as keeps every power within +-1
    public static void shareWork(double[] powers, double preferToFront) {
        double front = Math.max(powers[0], powers[1]);
        double frontLow = Math.min(powers[0], powers[1]);
        double back = Math.max(powers[2], powers[3]);
        double backLow = Math.min(powers[2], powers[3]);
        double lowest = Math.max(-1 - frontLow, back - 1);
        double highest = Math.min(1 - front, backLow + 1);
        double shift = lowest <= highest
                ? Math.max(lowest, Math.min(highest, preferToFront))
                : (lowest + highest) / 2;
        powers[0] += shift;
        powers[1] += shift;
        powers[2] -= shift;
        powers[3] -= shift;
    }
}
