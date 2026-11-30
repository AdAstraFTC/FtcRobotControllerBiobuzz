package org.firstinspires.ftc.team31192.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.team31192.Hardware;

/**
 * Gamepad 1 drives. Gamepad 2 runs the intake and the launcher.
 *
 * <p>Left trigger collects and left bumper ejects. Collect wins.
 * Right trigger spins the flywheel and right bumper kicks.
 * Y sets nectar and A sets pollen. Nectar wins.
 * D-pad up extends the ramp and d-pad down retracts it. Extend wins.</p>
 */
@TeleOp(name = "FieldCentric", group = "TeleOp")
public class FieldCentric extends OpMode {

    private Hardware hardware;

    @Override
    public void init() {
        hardware = new Hardware(hardwareMap);
        hardware.resetPose();
    }

    @Override
    public void loop(){
        hardware.updatePose();

        double axial   = -gamepad1.left_stick_y;
        double lateral =  gamepad1.left_stick_x;
        double yaw     =  gamepad1.right_stick_x;

        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        boolean left = gamepad1.dpad_left || gamepad2.dpad_left;

        hardware.driveFieldCentric(axial, lateral, yaw);
        hardware.runIntake(gamepad2.left_trigger > 0.5, gamepad2.left_bumper);
        hardware.runFlywheel(gamepad2.right_trigger > 0.5);
        hardware.runKicker(gamepad2.right_bumper);
        hardware.runLauncherSpine(gamepad2.y, gamepad2.a);
        hardware.runRamp(gamepad2.dpad_up, gamepad2.dpad_down);

        hardware.addDriveTelemetry(telemetry);
        hardware.addIntakeTelemetry(telemetry);
        hardware.addPoseTelemetry(telemetry, DistanceUnit.MM, AngleUnit.DEGREES);
        telemetry.addData("Mode", "Field Centric");
        telemetry.addLine("Driver  left stick drive, right stick turn");
        telemetry.addLine("Intake  LT collect, LB eject");
        telemetry.addLine("Launch  RT flywheel, RB kick, Y nectar, A pollen");
        telemetry.addLine("Ramp    dpad up extend, dpad down retract");
        telemetry.update();
    }

    @Override
    public void stop() {
        if (hardware != null) {
            hardware.stopIntake();
            hardware.stopKicker();
            hardware.stopFlywheel();
        }
    }
}