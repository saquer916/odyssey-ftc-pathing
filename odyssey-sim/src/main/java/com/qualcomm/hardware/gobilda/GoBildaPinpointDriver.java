package com.qualcomm.hardware.gobilda;

import com.odysseypathing.sim.SimPinpointDriver;

// odyssey-sim stand-in for the Pinpoint driver that ships in the FTC SDK (10.3+). Same class name
// and API, backed by the simulated Pinpoint.
public class GoBildaPinpointDriver extends SimPinpointDriver {
    public static final byte DEFAULT_ADDRESS = 0x31;
}
