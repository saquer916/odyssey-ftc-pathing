package com.odysseypathing.follower;

// Defaults were tuned in simulation on light and heavy robots, so start with them. The gains turn an error
// into an acceleration, not a power: kA already covers the robot's weight.
public class FollowerGains {
    private static final double CALM = 0.55; // more wobbles, less is slower to get back on the path
    static final double USUAL_DELAY = 0.02;  // s, the least it plans for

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
    double delay = 0;             // s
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

    // How long the robot takes to react to a new power, from AutoTune. The gains above are the most it uses: the
    // later the robot reacts and the slower the loop is, the softer it corrects, because pushing hard on old
    // readings makes it wobble. 0 only counts the loop.
    public FollowerGains delay(double seconds) {
        this.delay = seconds;
        return this;
    }

    // share of the gains' stiffness that stays calm when a correction is this late
    static double calm(double kP, double late) {
        return Math.min(1, CALM / (Math.sqrt(kP) * Math.max(1e-6, late)));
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
