package org.firstinspires.ftc.teamcode.odyssey.localization;


import org.firstinspires.ftc.teamcode.odyssey.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.odyssey.geometry.Velocity2d;

public interface Localizer {
    Pose2d getPose();
    void update();

    // Field frame. If the sensor doesn't measure it leave this null, and PathFollower uses the last two poses
    // (noisier).
    default Velocity2d getVelocity() {
        return null;
    }

}
