package com.odysseypathing.control;

// The hub sometimes misses a voltage reading and gives 0. Everything here divides by the voltage, so use the last
// good one instead.
public class BatteryVoltage {
    private static final double LOWEST = 5; // V, the hub is off well before this
    private static final double HIGHEST = 20;

    private double lastGood = 12;

    public double check(double reading) {
        if (reading > LOWEST && reading < HIGHEST) lastGood = reading; // false for NaN
        return lastGood;
    }
}
