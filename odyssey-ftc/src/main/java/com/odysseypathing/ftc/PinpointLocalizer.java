package com.odysseypathing.ftc;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import com.odysseypathing.geometry.Pose2d;
import com.odysseypathing.geometry.Velocity2d;
import com.odysseypathing.localization.Localizer;

public class PinpointLocalizer implements Localizer {

    private GoBildaPinpointDriver pinpointDriver;
    private final ElapsedTime sinceUpdate = new ElapsedTime();
    private boolean badReading;
    private boolean lostPower;
    private float xOffset; // mm, what the Pinpoint had while it worked
    private float yOffset;
    private boolean offsetsKnown;
    private int goodLoops;

    public PinpointLocalizer(GoBildaPinpointDriver pinpointDriver) {
        this.pinpointDriver = pinpointDriver;
    }

    // NaN while the Pinpoint gives no good readings, or after it lost power, so PathFollower knows to stop
    @Override
    public Pose2d getPose() {
        if (badReading || lostPower) return new Pose2d(Double.NaN, Double.NaN, Double.NaN);
        double x = pinpointDriver.getPosX(DistanceUnit.MM);
        double y = pinpointDriver.getPosY(DistanceUnit.MM);
        double heading = pinpointDriver.getHeading(AngleUnit.RADIANS);
        return new Pose2d(x, y, heading);
    }

    // The Pinpoint measures this itself, much cleaner than comparing two poses one loop apart.
    @Override
    public Velocity2d getVelocity() {
        if (badReading || lostPower) return new Velocity2d(Double.NaN, Double.NaN, Double.NaN);
        return new Velocity2d(
                pinpointDriver.getVelX(DistanceUnit.MM),
                pinpointDriver.getVelY(DistanceUnit.MM),
                pinpointDriver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
    }

    public void resetPosAndIMU() {
        pinpointDriver.resetPosAndIMU();
        positionIsSet();
    }

    public void setPose(Pose2d pose) {
        pinpointDriver.setPosX(pose.getX(), DistanceUnit.MM);
        pinpointDriver.setPosY(pose.getY(), DistanceUnit.MM);
        pinpointDriver.setHeading(pose.getHeading(), AngleUnit.RADIANS);
        positionIsSet();
    }

    @Override
    public void update() {
        pinpointDriver.update();
        // The driver hides a bad reading: it keeps the old numbers, or gives zeros if the Pinpoint is unplugged and has
        // firmware 3. Only the status shows it, and only right here: getDeviceVersion() can change it.
        GoBildaPinpointDriver.DeviceStatus status = pinpointDriver.getDeviceStatus();
        boolean wasBad = badReading;
        badReading = status == GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ
                || status == GoBildaPinpointDriver.DeviceStatus.NOT_READY;
        // It calibrates for 0.25 s after it gets power, so this can't miss it in between.
        boolean mayHaveLostPower = wasBad || lostPower || status == GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                || sinceUpdate.seconds() > 0.2;
        sinceUpdate.reset();
        if (badReading) return;
        if (!offsetsKnown) learnOffsets();
        else if (mayHaveLostPower) checkPower();
    }

    // Two reads that agree, a few loops apart: one can fail, or come before the Pinpoint has the new offsets.
    private void learnOffsets() {
        goodLoops++;
        if (goodLoops % 5 != 0) return;
        float x = pinpointDriver.getXOffset(DistanceUnit.MM);
        float y = pinpointDriver.getYOffset(DistanceUnit.MM);
        offsetsKnown = goodLoops > 5 && x == xOffset && y == yOffset;
        xOffset = x;
        yOffset = y;
    }

    // Without power the Pinpoint forgets its pod offsets along with the position. With a loose data wire it keeps both.
    // A failed read gives 0 here, so this looks again every loop until the offsets are back.
    private void checkPower() {
        if (xOffset == 0 && yOffset == 0) {
            forgetOffsets(); // nothing to compare with
            return;
        }
        lostPower = pinpointDriver.getXOffset(DistanceUnit.MM) != xOffset
                || pinpointDriver.getYOffset(DistanceUnit.MM) != yOffset;
    }

    private void forgetOffsets() {
        offsetsKnown = false;
        goodLoops = 0;
    }

    // During a bad reading the Pinpoint may not have gotten it, so that doesn't count.
    private void positionIsSet() {
        if (badReading || !lostPower) return;
        lostPower = false;
        forgetOffsets();
    }
}
