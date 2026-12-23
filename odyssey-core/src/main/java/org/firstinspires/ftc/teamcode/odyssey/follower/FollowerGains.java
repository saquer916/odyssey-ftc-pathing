package org.firstinspires.ftc.teamcode.odyssey.follower;

// Defaults were tuned in simulation on light and heavy robots, so start with them. The gains turn an error
// into an acceleration, not a power: kA already covers the robot's weight.
public class FollowerGains {
    double kP = 140;              // mm/s^2 per mm
    double kD = 25;               // mm/s^2 per mm/s
    double kI = 80;
    double kPTurn = 280;          // rad/s^2 per rad
    double kDTurn = 26;
    double kITurn = 200;
    double maxPush = 6000;        // mm/s^2
    double maxIntegral = 800;     // mm/s^2
    double maxIntegralTurn = 6;   // rad/s^2
    double patienceBehind = 12;   // mm
    double patienceBeside = 20;   // mm
    double velocityFilter = 0.85; // 1 = no filtering
    double sensorDelay = 0.003;   // s
    double loopLead = 0.5;        // loops
    double frictionLead = 0.02;   // s
    double frictionFade = 30;     // mm/s
    double weightShift = 0.7;     // center of mass height / lX
    double doneDistance = 12;     // mm
    double doneHeading = Math.toRadians(2);
    double doneSpeed = 60;        // mm/s

    public FollowerGains translation(double kP, double kD, double kI) {
        this.kP = kP;
        this.kD = kD;
        this.kI = kI;
        return this;
    }

    public FollowerGains heading(double kP, double kD, double kI) {
        this.kPTurn = kP;
        this.kDTurn = kD;
        this.kITurn = kI;
        return this;
    }

    // mm off before the plan slows down for the robot. Behind stops it completely at twice this.
    public FollowerGains patience(double behind, double beside) {
        this.patienceBehind = behind;
        this.patienceBeside = beside;
        return this;
    }

    public FollowerGains velocityFilter(double share) {
        this.velocityFilter = share;
        return this;
    }

    public FollowerGains prediction(double sensorDelay, double loopLead) {
        this.sensorDelay = sensorDelay;
        this.loopLead = loopLead;
        return this;
    }

    public FollowerGains friction(double lead, double fade) {
        this.frictionLead = lead;
        this.frictionFade = fade;
        return this;
    }

    // 0 treats all wheels as equally loaded
    public FollowerGains weightShift(double ratio) {
        this.weightShift = ratio;
        return this;
    }

    // for isDone()
    public FollowerGains tolerance(double mm, double radians, double mmPerSecond) {
        this.doneDistance = mm;
        this.doneHeading = radians;
        this.doneSpeed = mmPerSecond;
        return this;
    }
}
