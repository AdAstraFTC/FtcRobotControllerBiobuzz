package org.firstinspires.ftc.team31192.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.team31192.Hardware;

/**
 * Gamepad 1 drives. Gamepad 2 runs the intake, flywheel, and turret.
 *
 * <p>Left trigger collects. Right bumper reverses the intake and both kickers.
 * Collect wins. Right trigger spins the flywheel at the set power. Left bumper
 * kicks forward, and waits if the wheel is below speed.
 * D-pad right adds 0.01 flywheel power and d-pad left subtracts 0.01.
 * Gamepad 2 changes power. It starts at 0.57.
 * D-pad up extends the ramp and d-pad down retracts it. Extend wins.
 * Right stick x aims the turret. Right is clockwise. Release holds.</p>
 */
@TeleOp(name = "RobotCentric", group = "TeleOp")
public class RobotCentric extends OpMode {

    /** One d-pad edge changes flywheel power by 0.01. Stored as hundredths to avoid drift. */
    private static final int POWER_STEP_HUNDREDTHS = 1;
    private static final int START_POWER_HUNDREDTHS = 57;

    private Hardware hardware;
    private int powerHundredths = START_POWER_HUNDREDTHS;
    private boolean rightHeld = false;
    private boolean leftHeld = false;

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

        boolean right = gamepad2.dpad_right;
        boolean left = gamepad2.dpad_left;
        if (right && !left && !rightHeld) {
            bumpFlywheelPower(POWER_STEP_HUNDREDTHS);
        } else if (left && !right && !leftHeld) {
            bumpFlywheelPower(-POWER_STEP_HUNDREDTHS);
        }
        rightHeld = right;
        leftHeld = left;

        hardware.driveRobotCentric(axial, lateral, yaw);
        boolean collect = gamepad2.left_trigger > 0.5;
        boolean eject = gamepad2.right_bumper;
        hardware.runIntake(collect, eject);
        hardware.runFlywheel(gamepad2.right_trigger > 0.5, powerHundredths / 100.0);
        hardware.runKicker(gamepad2.left_bumper, collect, eject);
        hardware.runRamp(gamepad2.dpad_up, gamepad2.dpad_down);
        hardware.runTurret(gamepad2.right_stick_x);

        hardware.addDriveTelemetry(telemetry);
        hardware.addIntakeTelemetry(telemetry);
        hardware.addPoseTelemetry(telemetry, DistanceUnit.MM, AngleUnit.DEGREES);
        telemetry.addData("Mode", "Robot Centric");
        telemetry.addData("Flywheel set", "%.2f", powerHundredths / 100.0);
        telemetry.addLine("Driver  left stick drive, right stick turn");
        telemetry.addLine("Intake  LT collect, RB reverse intake and kickers");
        telemetry.addLine("Flywheel RT on, LB kick at speed");
        telemetry.addLine("Power   dpad right +0.01, dpad left -0.01");
        telemetry.addLine("Ramp    dpad up extend, dpad down retract");
        telemetry.addLine("Aim     right stick, right is clockwise");
        telemetry.update();
    }

    private void bumpFlywheelPower(int hundredths) {
        powerHundredths += hundredths;
        if (powerHundredths > 100) {
            powerHundredths = 100;
        } else if (powerHundredths < 0) {
            powerHundredths = 0;
        }
    }

    @Override
    public void stop() {
        if (hardware != null) {
            hardware.stopIntake();
            hardware.stopKicker();
            hardware.stopFlywheel();
            hardware.stopTurret();
        }
    }
}