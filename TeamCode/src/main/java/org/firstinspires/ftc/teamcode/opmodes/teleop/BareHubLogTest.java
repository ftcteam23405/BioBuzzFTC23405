package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.internal.usb.EthernetOverUsbSerialNumber;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;

import java.lang.reflect.InvocationHandler;
import java.lang.reflect.Proxy;
import java.net.InetAddress;

// TEST ONLY, don't merge. runs the real blue teleop on a control hub with nothing plugged in, to check logging.
// every motor, servo and sensor is simulated: motors speed up toward their power, and the pinpoint says the
// robot is driving in a circle. the hub's battery voltage and loop times in the log are real
@TeleOp(name = "Bare Hub Log Test", group = "Test")
public class BareHubLogTest extends Teleop {
    private static final double CENTER = 70.5, RADIUS = 30, TURN_RATE = 0.5; // in, in, rad/s

    public BareHubLogTest() {
        super(Alliance.BLUE);
    }

    @Override
    public void init() {
        HardwareMap real = hardwareMap;
        // no notifier: this map only lives as long as this opmode
        hardwareMap = new HardwareMap(real.appContext, null);
        int n = 0;
        for (LynxModule hub : real.getAll(LynxModule.class)) hardwareMap.put("hub" + n++, hub);
        for (VoltageSensor sensor : real.getAll(VoltageSensor.class)) hardwareMap.put("voltage" + n++, sensor);

        for (String name : new String[]{"fl", "fr", "bl", "br", "intake", "transfer", "turret"})
            hardwareMap.put(name, fake(DcMotorEx.class, new FakeMotor(500)));
        hardwareMap.put("shooter1", fake(DcMotorEx.class, new FakeMotor(2600)));
        for (String name : new String[]{"hood", "latch", "light", "rightFlower"})
            hardwareMap.put(name, fake(Servo.class, BareHubLogTest::zero));
        hardwareMap.put("laser", fake(DigitalChannel.class, BareHubLogTest::zero));
        hardwareMap.put("encoder", new AnalogInput(fake(AnalogInputController.class, BareHubLogTest::zero), 0));
        hardwareMap.put("pinpoint", new FakePinpoint());
        try {
            hardwareMap.put("limelight", new Limelight3A(
                    EthernetOverUsbSerialNumber.fromIpAddress("172.29.0.26", "eth0"), "limelight",
                    InetAddress.getByName("172.29.0.1")));
        } catch (Exception e) {
            throw new RuntimeException(e);
        }

        super.init();
    }

    @Override
    public void start() {
        super.start();
        robot.shooter.setTargetVelocity(shooterVelocity);
    }

    // answers every call with 0 / false / null
    private static Object zero(Object proxy, java.lang.reflect.Method method, Object[] args) {
        Class<?> type = method.getReturnType();
        if (type == boolean.class) return false;
        if (type == int.class) return 0;
        if (type == double.class) return 0.0;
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
                case "getCurrentPosition":
                    return (int) position;
                default:
                    return zero(proxy, method, args);
            }
        }
    }

    private static class FakePinpoint extends GoBildaPinpointDriver {
        private final long start = System.nanoTime();
        private double angle = 0;

        FakePinpoint() {
            super(fake(I2cDeviceSynchSimple.class, BareHubLogTest::zero), false);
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
        }

        @Override
        public double getPosX(DistanceUnit unit) {
            return unit.fromInches(CENTER + RADIUS * Math.cos(angle));
        }

        @Override
        public double getPosY(DistanceUnit unit) {
            return unit.fromInches(CENTER + RADIUS * Math.sin(angle));
        }

        @Override
        public double getHeading(AngleUnit unit) {
            return unit.fromRadians(angle + Math.PI / 2);
        }

        @Override
        public double getVelX(DistanceUnit unit) {
            return unit.fromInches(-RADIUS * TURN_RATE * Math.sin(angle));
        }

        @Override
        public double getVelY(DistanceUnit unit) {
            return unit.fromInches(RADIUS * TURN_RATE * Math.cos(angle));
        }

        @Override
        public double getHeadingVelocity(UnnormalizedAngleUnit unit) {
            return unit.fromRadians(TURN_RATE);
        }
    }
}
