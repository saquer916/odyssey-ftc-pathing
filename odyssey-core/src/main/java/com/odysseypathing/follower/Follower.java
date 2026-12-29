package com.odysseypathing.follower;

import static com.odysseypathing.utils.MathUtils.normalizeAngle;

import com.odysseypathing.control.PIDController;
import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.geometry.Vector2d;
import com.odysseypathing.localization.Localizer;
import com.odysseypathing.path.Path;
import com.odysseypathing.path.VelocityProfile;

public class Follower {
    private static final double LONGEST_GAP = 0.1; // s

    private final Path path;
    private final Localizer localizer;
    private final VelocityProfile velocityProfile;
    private final PIDController pidTranslational;
    private final PIDController pidHeading;

    private final double totalLength;
    private final double minDriveSpeed;
    private final double floorCutoff;
    private double lastDistanceRemaining;
    private double lastGoodTime = Double.NaN;
    private DriveSignal lastSignal;

    public Follower(Path path, Localizer localizer, VelocityProfile velocityProfile, PIDController pidTranslational, PIDController pidHeading, double minDriveSpeed, double floorCutoff) {
        this.path = path;
        this.localizer = localizer;
        this.velocityProfile = velocityProfile;
        this.pidTranslational = pidTranslational;
        this.pidHeading = pidHeading;
        this.totalLength = path.getTotalLength();
        this.lastDistanceRemaining = totalLength;
        this.minDriveSpeed = minDriveSpeed;
        // The profile starts at v = 0, so a robot sitting on the path start is commanded 0 and never
        // leaves; the floor is what gets it moving. On a path shorter than 2 * floorCutoff the cutoff
        // alone would cover the start too (FirstTest: 100 mm path, 500 mm cutoff) and the floor never
        // applies, so cap it at half the path.
        this.floorCutoff = Math.min(floorCutoff, totalLength / 2);
    }

    public DriveSignal update(double currentTime) {
        Pose2d pose = localizer.getPose();
        if (Double.isNaN(pose.getX() + pose.getY() + pose.getHeading())) {
            // It would stay in the PIDs for good. Keep going through a short one, but don't drive blind.
            if (currentTime - lastGoodTime <= LONGEST_GAP) return lastSignal;
            pidTranslational.reset();
            pidHeading.reset();
            return new DriveSignal(0, 0, 0, 0, 0);
        }
        double distance = path.getDistanceOnPath(pose.getPosition());
        Pose2d reference = path.getPointOnPath(distance);
        double distanceRemaining = totalLength - distance;
        this.lastDistanceRemaining = distanceRemaining;
        double profileSpeed = velocityProfile.getTargetVelocity(distance);
        double cmdSpeed = (distanceRemaining > floorCutoff) ? Math.max(profileSpeed, minDriveSpeed) : profileSpeed;

        // translational vector
        Vector2d offset = reference.getPosition().subtract(pose.getPosition());
        double pidOutputTranslational = pidTranslational.getOutput(currentTime, -offset.getMagnitude());
        Vector2d offsetNormalized = offset.normalize();
        Vector2d translationalVector = offsetNormalized.scale(pidOutputTranslational);

        // drive vector
        Vector2d tangent = path.getTangentFromPathDistance(distance);
        Vector2d driveVectorNormalize = tangent.normalize();
        Vector2d driveVector = driveVectorNormalize.scale(cmdSpeed);

        // heading pid
        double referenceHeading = reference.getHeading();
        double poseHeading = pose.getHeading();
        double diff = normalizeAngle(referenceHeading - poseHeading);
        double heading = pidHeading.getOutput(currentTime, -diff);

        // turning into one
        Vector2d sum = translationalVector.add(driveVector);
        Vector2d velocityVector = sum.rotateVector(-pose.getHeading());


        // accel


        // centripetal vector
        Vector2d centripetal = path.getCentripetalVectorPath(distance);
        double curvature = path.getCurvatureFromPathDistance(distance);
        Vector2d centripetalVectorNormalize = centripetal.normalize();
        Vector2d centripetalVector = centripetalVectorNormalize.scale(cmdSpeed * cmdSpeed * curvature);

        // tangential vector
        double profileAccel = velocityProfile.getTargetTangentialAcceleration(distance);
        Vector2d tangentialVector = driveVectorNormalize.scale(profileAccel);

        // turning it into one
        Vector2d accelSum = centripetalVector.add(tangentialVector);
        Vector2d accelVector = accelSum.rotateVector(-pose.getHeading());

        // applying to drive signal
        lastGoodTime = currentTime;
        lastSignal = new DriveSignal(velocityVector.getX(), velocityVector.getY(), accelVector.getX(), accelVector.getY(), heading);
        return lastSignal;
    }

    // mm the robot has driven along the path
    public double getDistance() {
        return totalLength - lastDistanceRemaining;
    }

    // As of the last update(). Reuses that call's distance query instead of making the caller run a second
    // heavy getDistanceOnPath() pass.
    public double getDistanceRemaining() {
        return lastDistanceRemaining;
    }

}
