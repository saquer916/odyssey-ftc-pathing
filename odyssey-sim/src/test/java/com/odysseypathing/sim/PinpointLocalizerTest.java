package com.odysseypathing.sim;

import static org.junit.Assert.*;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import com.odysseypathing.ftc.PinpointLocalizer;
import com.odysseypathing.geometry.Pose2d;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.junit.Before;
import org.junit.Test;

public class PinpointLocalizerTest {

    // Acts like the SDK's driver with a real Pinpoint behind it.
    private static class FakePinpoint extends GoBildaPinpointDriver {
        double x = 500, y = 200, heading = 1;
        double xOffset, yOffset;
        DeviceStatus state = DeviceStatus.READY;
        boolean wireIsLoose;
        boolean firmware3;
        int failedOffsetReads;

        private double readX, readY, readHeading;
        private DeviceStatus status = DeviceStatus.NOT_READY;

        void losePower() {
            x = y = heading = 0;
            xOffset = yOffset = 0;
            state = DeviceStatus.CALIBRATING;
        }

        @Override public void update() {
            if (wireIsLoose) {
                status = firmware3 ? DeviceStatus.NOT_READY : DeviceStatus.FAULT_BAD_READ;
                if (firmware3) readX = readY = readHeading = 0;
                return;
            }
            status = state;
            readX = x;
            readY = y;
            readHeading = heading;
        }

        @Override public DeviceStatus getDeviceStatus() { return status; }
        @Override public double getPosX(DistanceUnit unit) { return readX; }
        @Override public double getPosY(DistanceUnit unit) { return readY; }
        @Override public double getHeading(AngleUnit unit) { return readHeading; }
        @Override public float getXOffset(DistanceUnit unit) { return offset(xOffset); }
        @Override public float getYOffset(DistanceUnit unit) { return offset(yOffset); }

        private float offset(double value) {
            if (!firmware3) status = DeviceStatus.FAULT_BAD_READ; // it does this even when the read is fine
            return wireIsLoose || failedOffsetReads-- > 0 ? 0 : (float) value;
        }

        @Override public void setOffsets(double x, double y, DistanceUnit unit) {
            if (wireIsLoose) return;
            xOffset = x;
            yOffset = y;
        }
        @Override public void setPosX(double value, DistanceUnit unit) { if (!wireIsLoose) x = value; }
        @Override public void setPosY(double value, DistanceUnit unit) { if (!wireIsLoose) y = value; }
        @Override public void setHeading(double value, AngleUnit unit) { if (!wireIsLoose) heading = value; }
        @Override public void resetPosAndIMU() {
            if (wireIsLoose) return;
            x = y = heading = 0;
            state = DeviceStatus.CALIBRATING;
        }
    }

    private FakePinpoint pinpoint;
    private PinpointLocalizer localizer;
    private double time;

    @Before public void start() {
        new Simulation(SimConfig.defaults());
        pinpoint = new FakePinpoint();
        pinpoint.setOffsets(-84, -168, DistanceUnit.MM);
        localizer = new PinpointLocalizer(pinpoint);
    }

    private void loops(int count) {
        for (int i = 0; i < count; i++) {
            time += 0.0125;
            SimClock.set(time);
            localizer.update();
        }
    }

    private void looseWire(int loops) {
        pinpoint.wireIsLoose = true;
        loops(loops);
        assertNoPose();
        pinpoint.wireIsLoose = false;
    }

    private void calibrated() {
        loops(20);
        pinpoint.state = GoBildaPinpointDriver.DeviceStatus.READY;
        loops(1);
    }

    private void assertNoPose() {
        assertTrue(Double.isNaN(localizer.getPose().getX()));
        assertTrue(Double.isNaN(localizer.getVelocity().getX()));
    }

    private void assertAt(double x) {
        assertEquals(x, localizer.getPose().getX(), 1e-9);
    }

    private void losePower() {
        loops(30);
        assertAt(500);
        looseWire(10);
        pinpoint.losePower();
        loops(1);
        assertNoPose();
        calibrated();
        loops(100);
        assertNoPose();
    }

    @Test public void noPoseAfterAPowerLossUntilItIsSet() {
        for (boolean firmware3 : new boolean[] {false, true}) {
            start();
            pinpoint.firmware3 = firmware3;
            losePower();
            localizer.setPose(new Pose2d(700, 0, 0));
            loops(1);
            assertAt(700);
            loops(100);
            assertAt(700);
        }
    }

    @Test public void resettingAfterAPowerLossWorksToo() {
        losePower();
        localizer.resetPosAndIMU();
        loops(1);
        assertAt(0);
        calibrated();
        assertAt(0);
    }

    @Test public void noticesASecondPowerLoss() {
        losePower();
        pinpoint.setOffsets(-84, -168, DistanceUnit.MM);
        localizer.setPose(new Pose2d(500, 200, 1));
        losePower();
    }

    @Test public void noticesAPowerLossTooShortForABadReading() {
        loops(30);
        pinpoint.losePower();
        loops(1);
        assertNoPose();
        calibrated();
        assertNoPose();
    }

    @Test public void noticesAPowerLossDuringASleep() {
        loops(30);
        pinpoint.losePower();
        pinpoint.state = GoBildaPinpointDriver.DeviceStatus.READY;
        time += 0.5;
        loops(1);
        assertNoPose();
    }

    @Test public void aPositionThePinpointNeverGotDoesNotCount() {
        loops(30);
        pinpoint.wireIsLoose = true;
        pinpoint.losePower();
        loops(5);
        localizer.setPose(new Pose2d(700, 0, 0));
        pinpoint.wireIsLoose = false;
        loops(1);
        assertNoPose();
    }

    @Test public void settingEverythingOnTheDriverWorksToo() {
        losePower();
        pinpoint.setOffsets(-84, -168, DistanceUnit.MM);
        pinpoint.setPosX(700, DistanceUnit.MM);
        loops(1);
        assertAt(700);
    }

    private static final GoBildaPinpointDriver.DeviceStatus[] FAULTS = {
            GoBildaPinpointDriver.DeviceStatus.FAULT_X_POD_NOT_DETECTED,
            GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED,
            GoBildaPinpointDriver.DeviceStatus.FAULT_NO_PODS_DETECTED,
            GoBildaPinpointDriver.DeviceStatus.FAULT_IMU_RUNAWAY};

    @Test public void noPoseAfterAPodIsUnpluggedUntilItIsSet() {
        for (GoBildaPinpointDriver.DeviceStatus fault : FAULTS) {
            start();
            loops(30);
            assertAt(500);
            pinpoint.state = fault;
            loops(1);
            assertNoPose();
            loops(40);
            localizer.setPose(new Pose2d(700, 0, 0)); // the pod is still out
            loops(1);
            assertNoPose();
            pinpoint.state = GoBildaPinpointDriver.DeviceStatus.READY;
            loops(100);
            assertNoPose();
            localizer.setPose(new Pose2d(700, 0, 0));
            loops(1);
            assertAt(700);
        }
    }

    @Test public void carriesOnAfterAPodBlip() {
        for (GoBildaPinpointDriver.DeviceStatus fault : FAULTS) {
            start();
            loops(30);
            pinpoint.state = fault;
            loops(2);
            assertNoPose();
            pinpoint.state = GoBildaPinpointDriver.DeviceStatus.READY;
            loops(1);
            assertAt(500);
        }
    }

    @Test public void aPodThatIsPluggedInDuringInitIsFine() {
        pinpoint.state = GoBildaPinpointDriver.DeviceStatus.FAULT_Y_POD_NOT_DETECTED;
        loops(100);
        assertNoPose();
        pinpoint.state = GoBildaPinpointDriver.DeviceStatus.READY;
        loops(1);
        assertAt(500);
    }

    // the rest must not look like a power loss

    @Test public void aLooseWireIsNotAPowerLoss() {
        for (boolean firmware3 : new boolean[] {false, true}) {
            start();
            pinpoint.firmware3 = firmware3;
            loops(30);
            looseWire(40);
            pinpoint.x = 620;
            loops(1);
            assertAt(620);
        }
    }

    @Test public void aLooseWireCloseToZeroIsNotAPowerLoss() {
        pinpoint.x = pinpoint.y = pinpoint.heading = 0;
        loops(30);
        assertAt(0);
        looseWire(10);
        loops(1);
        assertAt(0);
    }

    @Test public void aNormalStartIsNotAPowerLoss() {
        pinpoint.x = 0;
        pinpoint.state = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
        loops(20);
        assertNoPose();
        pinpoint.state = GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
        loops(1);
        assertAt(0);
        calibrated();
        loops(100);
        assertAt(0);
    }

    @Test public void aResetOnTheDriverIsNotAPowerLoss() {
        loops(30);
        pinpoint.resetPosAndIMU();
        loops(1);
        assertAt(0);
        looseWire(1); // a bad reading during the calibration
        loops(1);
        assertAt(0);
        calibrated();
        assertAt(0);
    }

    @Test public void aSleepIsNotAPowerLoss() {
        loops(30);
        time += 0.5;
        loops(1);
        assertAt(500);
    }

    @Test public void aFailedOffsetReadIsNotAPowerLoss() {
        loops(30);
        looseWire(10);
        pinpoint.failedOffsetReads = 1;
        loops(1);
        assertNoPose();
        loops(1);
        assertAt(500);

        start();
        pinpoint.failedOffsetReads = 1; // the first time it learns them
        loops(30);
        looseWire(10);
        loops(1);
        assertAt(500);
    }

    @Test public void offsetsThatWereSetLateAreNotAPowerLoss() {
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        loops(30);
        pinpoint.setOffsets(-84, -168, DistanceUnit.MM);
        looseWire(10);
        loops(1);
        assertAt(500);
        loops(30);
        looseWire(10);
        loops(1);
        assertAt(500);
    }

    @Test public void aRobotWithoutOffsetsCarriesOn() {
        pinpoint.setOffsets(0, 0, DistanceUnit.MM);
        loops(30);
        looseWire(10);
        loops(1);
        assertAt(500);
    }
}
