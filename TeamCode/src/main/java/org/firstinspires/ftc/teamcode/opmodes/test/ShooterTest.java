package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.constants.ControlsConstants;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.utils.HubManager;

/**
 * Shooter RPM set live from Panels, for tuning shots on the fixed hood.
 *
 * Edit ShooterTest in Panels' Configurables: TARGET_RPM and SHOOTER_ON. The flywheel only
 * spins after Start. Hold gamepad 1's right trigger to feed (intake SHOOT state + blocker
 * open). Target/actual RPM also go to Panels telemetry, so they can be graphed.
 */
@Configurable
@TeleOp(name = "Test: Shooter", group = "Test")
public class ShooterTest extends OpMode {
    public static double TARGET_RPM = ShooterConstants.MANUAL_RPM;
    public static boolean SHOOTER_ON = true;

    private HubManager hubManager;
    private Shooter shooter;
    private Intake intake;
    private Telemetry panelsTelemetry;

    @Override
    public void init() {
        Robot.voltageScale = 1.0;  // don't carry over the last OpMode's reading
        hubManager = new HubManager(hardwareMap);
        shooter = new Shooter(hardwareMap);
        intake = new Intake(hardwareMap);
        intake.state = Intake.State.OFF;
        panelsTelemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
    }

    @Override
    public void loop() {
        // Hubs use MANUAL bulk caching, so clear it before any sensor read.
        hubManager.clearBulkCache();
        long nowNs = System.nanoTime();
        Robot.voltageScale = hubManager.getVoltageScale(nowNs);

        shooter.state = SHOOTER_ON ? Shooter.State.ENABLED : Shooter.State.DISABLED;
        shooter.shootRpmOverride = TARGET_RPM;
        shooter.update(nowNs);

        boolean feeding = gamepad1.right_trigger > ControlsConstants.TRIGGER_THRESHOLD;
        intake.state = feeding ? Intake.State.SHOOT : Intake.State.OFF;
        intake.blockerOpen = feeding;
        intake.update();

        panelsTelemetry.addData("Shooter", SHOOTER_ON ? "ON" : "OFF");
        panelsTelemetry.addData("Feeding", feeding);
        panelsTelemetry.addData("Voltage scale", "%.3f", Robot.voltageScale);
        shooter.addTelemetry(panelsTelemetry);
        intake.addTelemetry(panelsTelemetry);
        panelsTelemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop();
        intake.stop();
        hubManager.stop();
    }
}
