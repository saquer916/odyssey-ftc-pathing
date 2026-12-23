package org.firstinspires.ftc.teamcode;


import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.odysseypathing.ftc.PinpointLocalizer;
import com.odysseypathing.geometry.Pose2d;

@TeleOp(name = "Push Test Odometry")
public class PushTest extends OpMode {
    private PinpointLocalizer localizer;
    @Override
    public void init() {
        GoBildaPinpointDriver goBildaPinpointDriver = hardwareMap.get(GoBildaPinpointDriver.class, "localizer");
        goBildaPinpointDriver.resetPosAndIMU();
        localizer = new PinpointLocalizer(goBildaPinpointDriver);
    }

    @Override
    public void loop() {
        localizer.update();
        Pose2d pose = localizer.getPose();
        telemetry.addData("X: ", pose.getX());
        telemetry.addData("Y: ", pose.getY());
        telemetry.addData("HEADING: ", pose.getHeading());
        telemetry.update();
    }
}
