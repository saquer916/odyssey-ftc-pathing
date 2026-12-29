package com.odysseypathing.sim;

import java.util.ArrayDeque;
import java.util.Iterator;
import java.util.Random;

// What the Pinpoint computes internally (~1.5 kHz, so continuously here), in its own frame, mm / rad.
// "ideal" is the robot's true pose in that frame; "est" is what the device believes (ideal plus
// pod noise and heading drift). resetPosAndIMU / setPos* move both, so the frame the OpMode works
// in can always be mapped back onto the field.
final class SimPinpoint {
    private final Random random;
    private final double noisePerSqrtMm;
    private final double headingDriftPerSecond;
    private final double readNoiseMm;
    private final double readNoiseRad;
    private final double velocityNoise;
    private final double delay;                // s
    private final ArrayDeque<double[]> past = new ArrayDeque<>(); // time, pose, velocity
    private double clock;

    double estX, estY, estH;
    double idealX, idealY, idealH;
    private double velX, velY, velH;

    // how the pods are mounted, only used when they don't just match the code
    private final boolean podsMatchCode;
    private final double mountX, mountY;       // mm
    private final double mountSignX, mountSignY;
    double codeX, codeY;                       // what the OpMode set, mm
    double codeSignX = 1, codeSignY = 1;

    private final double dropoutStart, dropoutLength; // s
    private final boolean dropoutZeros, dropoutLosesPower;
    private boolean restarted;

    // Snapshot from the last update(), which is what the driver's getters return.
    double readX, readY, readH, readVelX, readVelY, readVelH;
    SimPinpointDriver.DeviceStatus status = SimPinpointDriver.DeviceStatus.READY;

    SimPinpoint(SimConfig c, Random random) {
        this.random = random;
        noisePerSqrtMm = c.number("pinpoint.noiseMmPerSqrtM") / Math.sqrt(1000.0);
        headingDriftPerSecond = Math.toRadians(c.number("pinpoint.headingDriftDegPerMin")) / 60.0;
        readNoiseMm = c.number("pinpoint.readNoiseMm");
        readNoiseRad = Math.toRadians(c.number("pinpoint.readNoiseDeg"));
        velocityNoise = c.number("pinpoint.velocityNoiseMmPerSec");
        delay = c.number("pinpoint.delayMs") / 1000.0;
        podsMatchCode = c.flag("pinpoint.podsMatchCode");
        mountX = c.number("pinpoint.xPodOffsetMm");
        mountY = c.number("pinpoint.yPodOffsetMm");
        mountSignX = c.flag("pinpoint.xPodReversed") ? -1 : 1;
        mountSignY = c.flag("pinpoint.yPodReversed") ? -1 : 1;
        dropoutStart = c.number("pinpoint.dropoutStartSeconds");
        dropoutLength = c.number("pinpoint.dropoutSeconds");
        dropoutZeros = c.flag("pinpoint.dropoutZeros");
        dropoutLosesPower = c.flag("pinpoint.dropoutLosesPower");
    }

    // vx, vy in m/s (robot frame), omega in rad/s.
    void onPhysicsStep(double dt, double vx, double vy, double omega) {
        double dx = vx * dt * 1000.0;
        double dy = vy * dt * 1000.0;
        double dh = omega * dt;

        double gyro = dh + headingDriftPerSecond * dt;
        double noisyDx = dx + noisePerSqrtMm * Math.sqrt(Math.abs(dx)) * random.nextGaussian();
        double noisyDy = dy + noisePerSqrtMm * Math.sqrt(Math.abs(dy)) * random.nextGaussian();
        double seenDx = dx;
        double seenDy = dy;
        if (!podsMatchCode) {
            // Turning drags the pods along too. The device takes that out again using what the OpMode told it.
            double signX = mountSignX * codeSignX;
            double signY = mountSignY * codeSignY;
            noisyDx = signX * (noisyDx - mountX * dh) + codeX * gyro;
            noisyDy = signY * (noisyDy + mountY * dh) - codeY * gyro;
            seenDx = signX * (dx - mountX * dh) + codeX * gyro;
            seenDy = signY * (dy + mountY * dh) - codeY * gyro;
        }
        double mid = estH + gyro / 2;
        double c = Math.cos(mid);
        double s = Math.sin(mid);
        velX = (seenDx * c - seenDy * s) / dt;
        velY = (seenDx * s + seenDy * c) / dt;
        velH = gyro / dt;
        estX += noisyDx * c - noisyDy * s;
        estY += noisyDx * s + noisyDy * c;
        estH += gyro;

        double idealMid = idealH + dh / 2;
        idealX += dx * Math.cos(idealMid) - dy * Math.sin(idealMid);
        idealY += dx * Math.sin(idealMid) + dy * Math.cos(idealMid);
        idealH += dh;

        clock += dt;
        if (delay > 0) {
            past.add(new double[] {clock, estX, estY, estH, velX, velY, velH});
            while (past.size() > 1 && secondIsOldEnough()) past.removeFirst();
        }
    }

    private boolean secondIsOldEnough() {
        Iterator<double[]> it = past.iterator();
        it.next();
        return it.next()[0] <= clock - delay;
    }

    // time is in s since START
    void snapshot(double time) {
        double dropoutEnd = dropoutStart + dropoutLength;
        if (time >= dropoutStart && time < dropoutEnd) {
            // what the SDK's driver does when a read fails
            status = dropoutZeros ? SimPinpointDriver.DeviceStatus.NOT_READY : SimPinpointDriver.DeviceStatus.FAULT_BAD_READ;
            if (dropoutZeros) readX = readY = readH = readVelX = readVelY = readVelH = 0;
            return;
        }
        status = SimPinpointDriver.DeviceStatus.READY;
        if (dropoutLosesPower && time >= dropoutEnd) {
            if (!restarted) loseEverything();
            if (time < dropoutEnd + 0.25) status = SimPinpointDriver.DeviceStatus.CALIBRATING;
        }
        double[] seen = delay > 0 && !past.isEmpty() ? past.peekFirst() : new double[] {clock, estX, estY, estH, velX, velY, velH};
        readX = seen[1] + readNoiseMm * random.nextGaussian();
        readY = seen[2] + readNoiseMm * random.nextGaussian();
        readH = seen[3] + readNoiseRad * random.nextGaussian();
        readVelX = seen[4] + velocityNoise * random.nextGaussian();
        readVelY = seen[5] + velocityNoise * random.nextGaussian();
        readVelH = seen[6];
    }

    private void loseEverything() {
        restarted = true;
        reset();
        codeX = codeY = 0;
        codeSignX = codeSignY = 1;
    }

    void reset() {
        estX = estY = estH = 0;
        idealX = idealY = idealH = 0;
        velX = velY = velH = 0;
        past.clear();
    }

    void setX(double mm) { estX = mm; idealX = mm; past.clear(); }
    void setY(double mm) { estY = mm; idealY = mm; past.clear(); }
    void setHeading(double rad) { estH = rad; idealH = rad; past.clear(); }
}
