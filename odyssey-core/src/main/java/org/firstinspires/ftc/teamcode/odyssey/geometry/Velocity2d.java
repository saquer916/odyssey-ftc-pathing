package org.firstinspires.ftc.teamcode.odyssey.geometry;

// mm/s and rad/s. Not a Pose2d because that wraps its heading to +-pi, and a turn rate must not wrap.
public class Velocity2d {
    private final double x;
    private final double y;
    private final double omega;

    public Velocity2d(double x, double y, double omega) {
        this.x = x;
        this.y = y;
        this.omega = omega;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getOmega() {
        return omega;
    }

    @Override
    public String toString() {
        return "Velocity2d(x=" + x + ", y=" + y + ", omega=" + omega + ")";
    }
}
