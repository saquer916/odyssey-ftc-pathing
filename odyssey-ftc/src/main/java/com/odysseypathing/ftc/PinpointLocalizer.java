package com.odysseypathing.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.geometry.Velocity2d;
import com.odysseypathing.localization.Localizer;

public class PinpointLocalizer implements Localizer {

    private GoBildaPinpointDriver pinpointDriver;

    public PinpointLocalizer(GoBildaPinpointDriver pinpointDriver) {
        this.pinpointDriver = pinpointDriver;
    }
    @Override
    public Pose2d getPose() {
        double x = pinpointDriver.getPosX(DistanceUnit.MM);
        double y = pinpointDriver.getPosY(DistanceUnit.MM);
        double heading = pinpointDriver.getHeading(AngleUnit.RADIANS);
        return new Pose2d(x, y, heading);
    }

    // The Pinpoint measures this itself, much cleaner than comparing two poses one loop apart.
    @Override
    public Velocity2d getVelocity() {
        return new Velocity2d(
                pinpointDriver.getVelX(DistanceUnit.MM),
                pinpointDriver.getVelY(DistanceUnit.MM),
                pinpointDriver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
    }

    public void resetPosAndIMU() {
        pinpointDriver.resetPosAndIMU();
    }

    public void setPose(Pose2d pose) {
        pinpointDriver.setPosX(pose.getX(), DistanceUnit.MM);
        pinpointDriver.setPosY(pose.getY(), DistanceUnit.MM);
        pinpointDriver.setHeading(pose.getHeading(), AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        pinpointDriver.update();
    }
}
