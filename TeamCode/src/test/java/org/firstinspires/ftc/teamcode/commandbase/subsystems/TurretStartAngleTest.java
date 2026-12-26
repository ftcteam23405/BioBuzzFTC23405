package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TurretStartAngleTest {
    private static final double PERIOD = 360 / Turret.encoderGearRatio;

    // what the abs encoder alone says when the turret is really at this angle: the repeat between -98 and +98
    private static double absoluteOnly(double real) {
        return real - PERIOD * Math.ceil((real - Turret.resyncWindowTop) / PERIOD);
    }

    @Test
    public void findsTheRealAngleAnywhereInTheRange() {
        for (double real = -180; real <= 180; real += 1) {
            for (double moved = -90; moved <= 90; moved += 10) { // turned by hand while the app was off
                assertEquals(real, Turret.closestToSaved(absoluteOnly(real), real + moved), 1e-6);
            }
        }
    }

    @Test
    public void facingForwardIsRightWhateverWasSaved() {
        for (double real = -11; real <= 11; real += 1) {
            for (double saved = -180; saved <= 180; saved += 5) {
                assertEquals(real, Turret.closestToSaved(absoluteOnly(real), saved), 1e-6);
            }
        }
    }

    @Test
    public void nothingSavedUsesTheAbsoluteEncoderAlone() {
        assertEquals(60, Turret.closestToSaved(60, Double.NaN), 0);
    }
}
