package org.firstinspires.ftc.teamcode.commandbase.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.HashMap;
import java.util.Map;

public class TransferTest {
    private final Map<String, Double> power = new HashMap<>();
    private final Map<String, Boolean> ball = new HashMap<>();

    // every device remembers the power it was sent and reads its state from ball
    private final Transfer transfer = new Transfer(new HardwareMap(null, null) {
        @Override
        public <T> T get(Class<? extends T> type, String name) {
            return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class[] {type}, (proxy, method, args) -> {
                if (method.getName().equals("setPower")) power.put(name, (Double) args[0]);
                if (method.getName().equals("getState")) return ball.getOrDefault(name, false);
                return null;
            }));
        }
    });

    private void assertPowers(double front, double back) {
        assertEquals(front, power.get("transferFront"), 0);
        assertEquals(back, power.get("transferBack"), 0);
    }

    @Test
    public void backOnlyRunsForwardWhileShooting() {
        transfer.transferIntake();
        assertPowers(1, 0);
        transfer.transferOn();
        assertPowers(1, 1);
        transfer.transferIntake();
        assertPowers(1, 0);
        transfer.transferReverse();
        assertPowers(-1, -1);
        transfer.transferOff();
        assertPowers(0, 0);
    }

    @Test
    public void fullNeedsABallAtBothEnds() {
        assertFalse(transfer.isFull());
        ball.put("laserFront", true);
        assertFalse(transfer.isFull());
        ball.put("laserBack", true);
        assertTrue(transfer.isFull());
        ball.put("laserFront", false);
        assertFalse(transfer.isFull());
        assertTrue(transfer.ballAtBack());
    }
}
