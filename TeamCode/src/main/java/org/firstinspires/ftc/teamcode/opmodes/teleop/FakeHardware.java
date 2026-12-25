package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.hardware.configuration.typecontainers.MotorConfigurationType;
import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;
import java.net.InetAddress;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber;

// TEST ONLY, don't merge. simulated motors, servos and sensors, so opmodes can run on a control hub with nothing
// plugged in. motors speed up toward their power. the pinpoint either drives in a circle or sits still, DRIFT
// inches off from where it was set. the hub itself and its battery voltage are real
public class FakeHardware {
    private static final double CENTER = 70.5, RADIUS = 30, TURN_RATE = 0.5; // in, in, rad/s
    private static final double DRIFT = 2; // in

    public static HardwareMap replace(HardwareMap real, boolean driving) {
        // no notifier: this map only lives as long as this opmode
        HardwareMap map = new HardwareMap(real.appContext, null);
        int n = 0;
        for (LynxModule hub : real.getAll(LynxModule.class)) map.put("hub" + n++, hub);
        for (VoltageSensor sensor : real.getAll(VoltageSensor.class)) map.put("voltage" + n++, sensor);
        for (VoltageSensor sensor : real.voltageSensor) map.voltageSensor.put("voltage" + n++, sensor);

        for (String name : new String[]{"fl", "fr", "bl", "br", "intake", "transfer", "turret"})
            map.put(name, fake(DcMotorEx.class, new FakeMotor(500)));
        map.put("shooter1", fake(DcMotorEx.class, new FakeMotor(2600)));
        for (String name : new String[]{"hood", "latch", "light", "rightFlower"})
            map.put(name, fake(Servo.class, FakeHardware::zero));
        map.put("laser", fake(DigitalChannel.class, FakeHardware::zero));
        map.put("encoder", new AnalogInput(fake(AnalogInputController.class, FakeHardware::zero), 0));
        map.put("pinpoint", new FakePinpoint(driving));
        try {
            map.put("limelight", new Limelight3A(
                    EthernetOverUsbSerialNumber.fromIpAddress("172.29.0.26", "eth0"), "limelight",
                    InetAddress.getByName("172.29.0.1")));
        } catch (Exception e) {
            throw new RuntimeException(e);
        }

        return map;
    }

    // answers every call with 0 / false / null
    private static Object zero(Object proxy, java.lang.reflect.Method method, Object[] args) {
        Class<?> type = method.getReturnType();
        if (type == boolean.class) return false;
        if (type == int.class) return 0;
        if (type == double.class) return 0.0;
        if (type == MotorConfigurationType.class) return MotorConfigurationType.getUnspecifiedMotorType();
        return null;
    }

    private static <T> T fake(Class<T> type, InvocationHandler handler) {
        return type.cast(Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, handler));
    }

    private static class FakeMotor implements InvocationHandler {
        private final double topSpeed; // ticks/s at full power
        private double power, velocity, position;
        private long last = System.nanoTime();

        FakeMotor(double topSpeed) {
            this.topSpeed = topSpeed;
        }

        private void step() {
            long now = System.nanoTime();
            double dt = Math.min(0.1, (now - last) / 1e9);
            last = now;
            velocity += (power * topSpeed - velocity) * Math.min(1, dt / 0.3);
            position += velocity * dt;
        }

        @Override
        public Object invoke(Object proxy, java.lang.reflect.Method method, Object[] args) {
            step();
            switch (method.getName()) {
                case "setPower":
                    power = (Double) args[0];
                    return null;
                case "getPower":
                    return power;
                case "getVelocity":
                    return velocity;
                case "getCurrent": // some drag, plus more while speeding up
                    return Math.abs(power) < 0.01 ? 0 : 0.4 + 0.8 * velocity / topSpeed + 3 * Math.abs(power - velocity / topSpeed);
                case "getCurrentPosition":
                    return (int) position;
                default:
                    return zero(proxy, method, args);
            }
        }
    }

    private static class FakePinpoint extends GoBildaPinpointDriver {
        private final long start = System.nanoTime();
        private final boolean driving;
        private double angle = 0;
        private double x, y, heading; // used while not driving: wherever it was set, but off by DRIFT

        FakePinpoint(boolean driving) {
            super(fake(I2cDeviceSynchSimple.class, FakeHardware::zero), false);
            this.driving = driving;
        }

        @Override
        protected synchronized boolean doInitialize() {
            return true;
        }

        @Override
        public void update() {
            angle = (System.nanoTime() - start) / 1e9 * TURN_RATE;
        }

        @Override
        public void setPosition(Pose2D pos) {
            x = pos.getX(DistanceUnit.INCH) + DRIFT;
            y = pos.getY(DistanceUnit.INCH);
            heading = pos.getHeading(AngleUnit.RADIANS);
        }

        @Override
        public double getPosX(DistanceUnit unit) {
            return unit.fromInches(driving ? CENTER + RADIUS * Math.cos(angle) : x);
        }

        @Override
        public double getPosY(DistanceUnit unit) {
            return unit.fromInches(driving ? CENTER + RADIUS * Math.sin(angle) : y);
        }

        @Override
        public double getHeading(AngleUnit unit) {
            return unit.fromRadians(driving ? angle + Math.PI / 2 : heading);
        }

        @Override
        public double getVelX(DistanceUnit unit) {
            return unit.fromInches(driving ? -RADIUS * TURN_RATE * Math.sin(angle) : 0);
        }

        @Override
        public double getVelY(DistanceUnit unit) {
            return unit.fromInches(driving ? RADIUS * TURN_RATE * Math.cos(angle) : 0);
        }

        @Override
        public double getHeadingVelocity(UnnormalizedAngleUnit unit) {
            return unit.fromRadians(driving ? TURN_RATE : 0);
        }
    }
}
