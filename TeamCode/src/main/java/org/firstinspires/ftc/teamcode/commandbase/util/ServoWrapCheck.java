package org.firstinspires.ftc.teamcode.commandbase.util;

import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;

import java.util.Locale;

// finds the turret's real angle from the servo's feedback wire and the absolute encoder together, and whether the
// servo has been turned past the end of its one turn (wrapped).
//
// the feedback repeats every servo turn = 472 deg of turret. the encoder repeats every 197 deg of turret. so after a
// wrap the feedback looks normal, but the encoder reads 144 deg different from what it should for that feedback.
// a wrapped servo in position mode would drive the turret the long way round, so it must not get a position until the
// turret has been turned back by hand. the forward readings never change, they're still right once it's back
public class ServoWrapCheck {
    public enum State {
        CHECKING, // just started, don't move yet
        OK,
        WRAPPED,  // the servo is a full turn off
        NO_MATCH  // the feedback and encoder don't fit together at all: a wire, a slipped gear, or forward not set
    }

    // encoder deg the two can disagree by. neighboring servo turns are only 72 encoder deg apart, so keep it under 36
    public static final double MAX_MISMATCH = 25;
    // s a new state has to last. short, but longer than one bad reading (the encoder reads garbage for a moment as it
    // passes from 360 back to 0)
    public static final double CONFIRM_SECONDS = 0.1;
    // s everything has to look fine before the servos turn back on, so they don't start with a hand on the turret
    public static final double TURN_BACK_ON_SECONDS = 1;

    private State state = State.CHECKING;
    private State next = State.CHECKING;
    private long nextSince = 0;
    private double angle = 0;    // turret deg from forward, + = left
    private double mismatch = 0; // encoder deg

    // both readings 0-360 deg, straight from the sensors
    public void update(double feedbackDegrees, double encoderDegrees, long nanos) {
        // not wrapped at 180 on purpose: the feedback jumps from 360 to 0 exactly where the servo wraps
        double servo = (Turret.feedbackReversed ? -1 : 1) * (feedbackDegrees - Turret.feedbackForward);
        double encoder = (Turret.encoderReversed ? -1 : 1) * (encoderDegrees - Turret.encoderForward);

        int turn = 0;
        double best = Double.POSITIVE_INFINITY, bestAngle = 0;
        for (int t : new int[]{0, 1, -1}) {
            double guess = (servo + 360 * t) * Turret.turretPerServo;
            double off = GoalAngleFilter.wrap(encoder - guess * Turret.encoderPerTurret);
            if (Math.abs(off) < Math.abs(best)) {
                turn = t;
                best = off;
                bestAngle = guess + off / Turret.encoderPerTurret; // the encoder is the more exact of the two
            }
        }
        State seen = Turret.feedbackForward < 0 || Math.abs(best) > MAX_MISMATCH ? State.NO_MATCH : turn != 0 ? State.WRAPPED : State.OK;

        mismatch = best;
        if (state != State.OK || seen == State.OK) angle = bestAngle; // keep the last good angle through a bad reading

        if (seen != next) {
            next = seen;
            nextSince = nanos;
        }
        boolean turningBackOn = seen == State.OK && state != State.CHECKING;
        double needed = turningBackOn ? TURN_BACK_ON_SECONDS : CONFIRM_SECONDS;
        if (seen != state && (nanos - nextSince) / 1e9 >= needed) state = seen;
    }

    public State getState() {
        return state;
    }

    public double getAngle() {
        return angle;
    }

    // encoder deg the feedback and the encoder disagree by, ~0 when everything is right
    public double getMismatch() {
        return mismatch;
    }

    // what to tell the driver, null if nothing is wrong
    public String getWarning() {
        if (Turret.feedbackForward < 0) return "TURRET OFF: forward isn't set. Set it in TurretTester.";
        switch (state) {
            case WRAPPED:
                return String.format(Locale.US, "TURRET OFF: a servo went past its range (turret at %.0f deg). Turn it "
                        + "%.0f deg to the %s by hand, so it faces forward, and let go. It turns back on after %.0f s.",
                        angle, Math.abs(angle), angle > 0 ? "right" : "left", TURN_BACK_ON_SECONDS);
            case NO_MATCH:
                return String.format(Locale.US, "TURRET OFF: the servo feedback and the encoder don't agree (%.0f deg "
                        + "apart). Check both wires and the gears, then set forward again in TurretTester.", mismatch);
            default:
                return null;
        }
    }
}
