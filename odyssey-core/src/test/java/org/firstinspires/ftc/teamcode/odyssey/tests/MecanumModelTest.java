package org.firstinspires.ftc.teamcode.odyssey.tests;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.odyssey.control.MecanumModel;
import org.junit.Test;

import java.util.Random;

public class MecanumModelTest {
    static final double KS = 0.11265261;
    static final double KV = 0.000444;
    static final double KA = 0.000154;
    static final MecanumModel MODEL = new MecanumModel(KS, KV, KA, 140.25, 221.75);

    @Test public void wheelSignsMatchMecanumDrive() {
        // MecanumDrive: FL = f - s - k*w, FR = f + s + k*w, BL = f + s - k*w, BR = f - s + k*w
        double k = 140.25 + 221.75;
        assertEquals(1 - 2 - k * 3, MODEL.wheelSpeed(0, 1, 2, 3), 1e-9);
        assertEquals(1 + 2 + k * 3, MODEL.wheelSpeed(1, 1, 2, 3), 1e-9);
        assertEquals(1 + 2 - k * 3, MODEL.wheelSpeed(2, 1, 2, 3), 1e-9);
        assertEquals(1 - 2 + k * 3, MODEL.wheelSpeed(3, 1, 2, 3), 1e-9);
    }

    @Test public void frictionFadesOutAtRest() {
        assertEquals(0, MODEL.frictionPower(0, 0, 0, 0, 15), 0);
        assertEquals(KS, MODEL.frictionPower(0, 1e6, 0, 0, 15), 1e-4);
        assertEquals(-KS, MODEL.frictionPower(0, -1e6, 0, 0, 15), 1e-4);
    }

    @Test public void sharingWorkNeverChangesHowTheRobotMoves() {
        Random random = new Random(1);
        for (int i = 0; i < 2000; i++) {
            double[] p = new double[4];
            for (int w = 0; w < 4; w++) p[w] = random.nextDouble() * 3 - 1.5;
            double forward = p[0] + p[1] + p[2] + p[3];
            double strafe = -p[0] + p[1] + p[2] - p[3];
            double turn = -p[0] + p[1] - p[2] + p[3];
            boolean possible = true;
            for (int pair = 0; pair < MecanumModel.PAIRS.length; pair++) {
                double sum = p[MecanumModel.PAIRS[pair][0]] + MecanumModel.PAIR_SIGN[pair] * p[MecanumModel.PAIRS[pair][1]];
                if (Math.abs(sum) > 2) possible = false;
            }
            MecanumModel.shareWork(p, random.nextDouble() - 0.5);
            assertEquals(forward, p[0] + p[1] + p[2] + p[3], 1e-9);
            assertEquals(strafe, -p[0] + p[1] + p[2] - p[3], 1e-9);
            assertEquals(turn, -p[0] + p[1] - p[2] + p[3], 1e-9);
            boolean within = true;
            for (double q : p) within &= Math.abs(q) <= 1 + 1e-9;
            assertEquals("fits exactly when the pairs say it can", possible, within);
        }
    }

    @Test public void sharingWorkLeavesPowersAloneWhenTheyFit() {
        double[] p = {0.5, -0.2, 0.9, 0.1};
        MecanumModel.shareWork(p, 0);
        assertArrayEquals(new double[] {0.5, -0.2, 0.9, 0.1}, p, 1e-12);
    }
}
