package org.firstinspires.ftc.teamcode.opmodes.test;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Intake;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.TransferLatch;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.commandbase.subsystems.Turret;
import org.firstinspires.ftc.teamcode.commandbase.util.Alliance;
import org.firstinspires.ftc.teamcode.commandbase.util.RobotLogger;
import org.firstinspires.ftc.teamcode.commandbase.util.ShotLog;

import java.util.List;


// hold right bumper = spin the shooter at velocity, let go = stop
// dpad up/down = velocity +/- step
// dpad right/left = hood position +/- hoodStep (servo position 0-1, also editable in panels)
// y = intake on   b = intake reverse   a = intake off (speeds are in Intake in panels)
// x = latch open / closed (it doesn't move until the first press, which opens it)
// the turret turns to 0 deg (forward) when you press start and holds there
// every run is saved for shot lab (tools/shotlab) when you press stop, and as a .wpilog like teleop's
// change velocity in panels while holding and it updates live. graph Target and Velocity in panels to watch it
@Configurable
@Config
@TeleOp
public class ShooterTester extends OpMode {
    public static double velocity = 1500; // ticks/s
    public static double step = 50;       // ticks/s per dpad press
    public static double hoodPos = Shooter.closePos; // servo position, 0-1
    public static double hoodStep = 0.01;            // per dpad press

    private List<LynxModule> hubs;
    private JoinedTelemetry joinedTelemetry;
    private Shooter shooter;
    private Intake intake;

    private Transfer transfer;
    private TransferLatch latch;
    private Turret turret;
    private final ShotLog shotLog = new ShotLog();
    private RobotLogger log;
    private long lastReadNanos = 0;

    // each hub's own voltage. the shooter motor is on the control hub, the intake and transfer on the expansion hub
    // (read twice a second, each read is its own hub command and slows the loop)
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double controlHubVolts = Double.NaN;
    private double expansionHubVolts = Double.NaN;

    @Override
    public void init() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            // one bulk read per hub per loop, cleared at the top of loop()
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        latch = new TransferLatch(hardwareMap);
        turret = new Turret(hardwareMap);
        log = new RobotLogger(Alliance.RED); // only matters for field poses, and there are none here
        joinedTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void start() {
        readHubVoltages();
        turret.setTargetDegrees(0);
        shotLog.start();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        shooter.getVelocity(); // does the bulk read, so readNanos is when the encoders were really read
        long readNanos = System.nanoTime();

        if (gamepad1.dpadUpWasPressed()) velocity += step;
        if (gamepad1.dpadDownWasPressed()) velocity = Math.max(0, velocity - step);

        if (gamepad1.dpadRightWasPressed()) hoodPos += hoodStep;
        if (gamepad1.dpadLeftWasPressed()) hoodPos -= hoodStep;
        hoodPos = Math.max(0, Math.min(1, hoodPos));
        // set every loop so changing hoodPos in panels takes effect live
        shooter.setHoodPos(hoodPos);

        // set every loop so changing velocity in panels takes effect while holding
        if (gamepad1.right_bumper)
            shooter.setTargetVelocity(velocity);
        else
            shooter.stop();

        if (gamepad1.yWasPressed()) {
            intake.intakeOn();
            transfer.transferOn();
        }
        if (gamepad1.bWasPressed())  {
            intake.intakeReverse();
            transfer.transferReverse();
        }
        if (gamepad1.aWasPressed()) {
            intake.intakeOff();
            transfer.transferOff();
        }

        if (gamepad1.xWasPressed()) {
            if (latch.isOpen()) latch.close();
            else latch.open();
        }

        turret.periodic();
        shooter.periodic();
        double current = Double.NaN;
        if (shooter.getTargetVelocity() > 0) {
            if (voltageTimer.seconds() > 0.5) readHubVoltages();
            current = shooter.getCurrent();
            // no goal here, so no distance
            shotLog.add(readNanos, shooter.getTargetVelocity(), shooter.getVelocity(), shooter.getPower(),
                    shooter.getBatteryVoltage(), shooter.getHoodPos(), Double.NaN, transfer.getBackPower() > 0,
                    turret.getAngle(), transfer.ballAtFront(), shooter.getPosition(), current,
                    controlHubVolts, expansionHubVolts);
        }
        logToFile(readNanos, current);
        addTelemetry();
    }

    // same names as Robot uses, so both kinds of log open the same way
    private void logToFile(long readNanos, double current) {
        log.number("Shooter/Target", shooter.getTargetVelocity());
        log.number("Shooter/Velocity", shooter.getVelocity());
        log.number("Shooter/Power", shooter.getPower());
        log.number("Shooter/kP", Shooter.kP);
        log.number("Shooter/kS", Shooter.kS);
        log.number("Shooter/kV", Shooter.kV);
        log.bool("Shooter/AtTarget", shooter.atTarget());
        log.number("Shooter/HoodPos", shooter.getHoodPos());
        log.number("Shooter/EncoderTicks", shooter.getPosition());
        log.number("Shooter/CurrentAmps", current); // NaN while the shooter is off, it is not read then
        log.number("Intake/Power", intake.getPower());
        log.number("Transfer/FrontPower", transfer.getFrontPower());
        log.number("Transfer/BackPower", transfer.getBackPower());
        log.bool("Transfer/BallAtFront", transfer.ballAtFront());
        log.bool("Transfer/BallAtBack", transfer.ballAtBack());
        log.bool("Transfer/Full", transfer.isFull());
        log.bool("TransferLatch/Open", latch.isOpen());
        log.number("Turret/AngleDeg", turret.getAngle());
        log.number("Turret/TargetDeg", turret.getTargetDegrees());
        log.bool("Turret/Wrapped", turret.isWrapped());
        log.number("Robot/BatteryVolts", shooter.getBatteryVoltage());
        log.number("Robot/ControlHubVolts", controlHubVolts);
        log.number("Robot/ExpansionHubVolts", expansionHubVolts);
        if (lastReadNanos != 0) log.number("Loop/TotalMs", (readNanos - lastReadNanos) / 1e6);
        lastReadNanos = readNanos;
    }

    private void readHubVoltages() {
        voltageTimer.reset();
        for (LynxModule hub : hubs) {
            double volts = hub.getInputVoltage(VoltageUnit.VOLTS);
            if (hub.isParent()) controlHubVolts = volts;
            else expansionHubVolts = volts;
        }
    }

    private void addTelemetry() {
        joinedTelemetry.addData("Set Velocity", velocity);
        joinedTelemetry.addData("Target", shooter.getTargetVelocity());
        joinedTelemetry.addData("Velocity", shooter.getVelocity());
        joinedTelemetry.addData("Error", shooter.getTargetVelocity() - shooter.getVelocity());
        joinedTelemetry.addData("At Target", shooter.atTarget());
        joinedTelemetry.addData("Power", shooter.getPower());
        joinedTelemetry.addData("Battery", String.format("%.2f V", shooter.getBatteryVoltage()));
        joinedTelemetry.addData("Hub voltages", String.format("control %.2f V, expansion %.2f V",
                controlHubVolts, expansionHubVolts));
        joinedTelemetry.addData("Hood Pos", String.format("%.3f", hoodPos));
        joinedTelemetry.addData("Latch", latch.isOpen() ? "open" : "closed");
        joinedTelemetry.addData("Turret", String.format("%.1f deg, target %.1f", turret.getAngle(), turret.getTargetDegrees()));
        if (turret.getWarning() != null) joinedTelemetry.addLine(turret.getWarning());
        joinedTelemetry.addLine();
        //joinedTelemetry.addData("Intake Full", intake.isFull());
        joinedTelemetry.addLine(intake.getCurrent());
        joinedTelemetry.addLine();
        joinedTelemetry.addData("Gains", String.format("kS %.4f  kV %.7f  kP %.6f", Shooter.kS, Shooter.kV, Shooter.kP));
        joinedTelemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        turret.stop();
        intake.intakeOff();
        shotLog.save();
    }
}
