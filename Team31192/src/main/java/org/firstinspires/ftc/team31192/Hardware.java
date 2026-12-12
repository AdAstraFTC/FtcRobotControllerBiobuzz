/* Team 31192 robot hardware.
 *
 * Drive, intake, kicker, flywheel, turret, ramp, and Pinpoint.
 * Device names must match the Driver Station configuration.
 */

package org.firstinspires.ftc.team31192;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

public class Hardware {

    /* =====================================================
     * HARDWARE OBJECTS
     * ===================================================== */
    private DcMotor frontLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intakeDrive = null;
    private CRServo topKickerDrive = null;
    private CRServo bottomKickerDrive = null;
    private DcMotorEx flywheelDrive = null;
    private boolean flywheelClosedLoop = false;
    private double flywheelCommandedPower = 0.0;
    private double flywheelTargetTicksPerSec = 0.0;
    /** True after measured speed has held the feed fraction. */
    private boolean flywheelAtSpeed = false;
    /** Reset whenever speed is below the feed fraction, so the next ball waits for a settled wheel. */
    private final ElapsedTime flywheelAtSpeedTimer = new ElapsedTime();
    private DcMotorEx turretDrive = null;
    private Servo rampDrive = null;
    private boolean turretGoalSet = false;
    private double turretGoalDegrees = 0.0;
    /** True while the turret is in RUN_TO_POSITION, including the hold after a jog. */
    private boolean turretHolding = true;
    private GoBildaPinpointDriver pinpoint = null;

    /* =====================================================
     * CONFIGURATION CONSTANTS
     *
     * These values are centralized here so they only need to be changed in one place.
     * Motor names
     * must match the Driver Station configuration exactly.
     * ===================================================== */
    public static final String FRONT_LEFT_NAME = "frontLeftDrive";
    public static final String FRONT_RIGHT_NAME = "frontRightDrive";
    public static final String BACK_LEFT_NAME = "backLeftDrive";
    public static final String BACK_RIGHT_NAME = "backRightDrive";
    public static final String INTAKE_NAME = "intakeDrive";
    public static final String KICKER_TOP_NAME = "topKickerDrive";
    public static final String KICKER_BOTTOM_NAME = "bottomKickerDrive";
    public static final String FLYWHEEL_NAME = "flywheelDrive";
    public static final String TURRET_NAME = "turretDrive";
    public static final String RAMP_SERVO_NAME = "rampDrive";
    public static final String PINPOINT_NAME = "pinpoint";

    public static final DcMotor.Direction INTAKE_DIRECTION = DcMotor.Direction.REVERSE;
    /** Top roller. Positive power continues the ball the same way positive intake does. */
    public static final CRServo.Direction KICKER_TOP_DIRECTION = CRServo.Direction.FORWARD;
    /** Bottom roller. Opposite of the top so both surfaces push the ball into the flywheel. */
    public static final CRServo.Direction KICKER_BOTTOM_DIRECTION = CRServo.Direction.REVERSE;
    public static final DcMotor.Direction FLYWHEEL_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction TURRET_DIRECTION = DcMotor.Direction.REVERSE;

    /** Match power while the operator holds the matching control. */
    public static final double INTAKE_POWER = 1.0;
    public static final double KICKER_POWER = 1.0;
    /**
     * 5203-series 6000 RPM. The encoder reports 28 counts per output revolution.
     * Power 1.0 is 6000 RPM. Power 0 keeps the velocity loop on and holds stopped.
     */
    public static final double FLYWHEEL_RPM = 6000.0;
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0;
    public static final double FLYWHEEL_MAX_TICKS_PER_SEC =
            FLYWHEEL_RPM / 60.0 * FLYWHEEL_TICKS_PER_REV;
    /** Flywheel power as a fraction of {@link #FLYWHEEL_RPM}. Flywheel Test starts here and steps by 0.01. */
    public static final double FLYWHEEL_POWER = 0.5;
    /** Feed only while measured speed is at least this fraction of the target. */
    public static final double FLYWHEEL_FEED_FRACTION = 0.97;
    /**
     * After any dip below {@link #FLYWHEEL_FEED_FRACTION}, keep the kicker off
     * until speed has stayed up for this long. Raise it if the next ball is still short.
     */
    public static final double FLYWHEEL_RECOVER_SECONDS = 0.20;
    /** Hub motor command at full power. Feedforward is this divided by max ticks per second. */
    private static final double FLYWHEEL_FULL_POWER_COUNTS = 32767.0;
    /**
     * One hand-fed ball drops the wheel about 100 ticks per second.
     * P applies this much extra power at that dip. F/10 left the dip in place.
     * The old P, near 0.18 power at this dip, slammed the wheel.
     * Raise the power if the speed stays low. Lower it if the wheel surges.
     */
    public static final double FLYWHEEL_BALL_DIP_TICKS = 100.0;
    public static final double FLYWHEEL_BALL_DIP_POWER = 0.10;
    public static final double FLYWHEEL_F = FLYWHEEL_FULL_POWER_COUNTS / FLYWHEEL_MAX_TICKS_PER_SEC;
    public static final double FLYWHEEL_P =
            FLYWHEEL_BALL_DIP_POWER * FLYWHEEL_FULL_POWER_COUNTS / FLYWHEEL_BALL_DIP_TICKS;
    public static final double FLYWHEEL_I = FLYWHEEL_P / 10.0;
    public static final double FLYWHEEL_D = 0.0;
    /**
     * 5203-series 435 RPM reports 384.5 counts per motor-shaft revolution.
     * The 2.75:1 turret gear (SKU 3208-0004-0001) is after that encoder.
     */
    public static final double TURRET_TICKS_PER_REV = 384.5 * 2.75;
    public static final double TURRET_TOLERANCE_DEGREES = 2.0;
    /** Speed cap for aiming and for holding the turret when the stick is centered. */
    public static final double MAX_AIM_POWER = 0.2;
    /** Stick noise inside this does not jog the turret. */
    public static final double TURRET_STICK_DEADBAND = 0.05;
    private static final int TURRET_TOLERANCE_TICKS =
            (int) Math.round(TURRET_TOLERANCE_DEGREES / 360.0 * TURRET_TICKS_PER_REV);
    public static final double RAMP_RETRACTED = 0.20; //0.21
    public static final double RAMP_EXTENDED = 0.95; // 1.0
    public static final DcMotor.Direction FRONT_LEFT_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction FRONT_RIGHT_DIRECTION = DcMotor.Direction.FORWARD;
    public static final DcMotor.Direction BACK_LEFT_DIRECTION = DcMotor.Direction.REVERSE;
    public static final DcMotor.Direction BACK_RIGHT_DIRECTION = DcMotor.Direction.FORWARD;

    /*
     * PINPOINT POD OFFSETS (millimeters)
     *
     * These are the odometry pods relative to the center of rotation, not the
     * Pinpoint computer. Official goBILDA setOffsets(xOffset, yOffset):
     *   xOffset = how far sideways the FORWARD pod is. Left +, right -.
     *   yOffset = how far forward the STRAFE pod is. Forward +, back -.
     *
     * initPinpoint passes them to setOffsets in this order. Pedro Constants reads the same fields.
     */
    public static final double FORWARD_POD_Y_MM = -153.50;
    public static final double STRAFE_POD_X_MM = 56.00;
    public static final GoBildaOdometryPods PODS = GoBildaOdometryPods.goBILDA_4_BAR_POD;

    /*
     * ENCODER DIRECTIONS
     *
     * The forward pod should increase when the robot moves forward.
     * The strafe pod should increase when the robot moves left.
     */
    public static final EncoderDirection FORWARD_ENCODER_DIRECTION = EncoderDirection.FORWARD;
    public static final EncoderDirection STRAFE_ENCODER_DIRECTION = EncoderDirection.REVERSED;

    /* =====================================================
     * CONSTRUCTOR
     * ===================================================== */
    public Hardware(HardwareMap hardwareMap) {
        initDriveMotors(hardwareMap);
        initIntakeMotor(hardwareMap);
        initKicker(hardwareMap);
        initFlywheelMotors(hardwareMap);
        initTurretMotor(hardwareMap);
        initRampServo(hardwareMap);
        initPinpoint(hardwareMap);
    }

    /* =====================================================
     * INITIALIZATION
     * ===================================================== */

    private void initDriveMotors (HardwareMap hardwareMap) {
        frontLeftDrive = hardwareMap.get(DcMotor.class, FRONT_LEFT_NAME);
        frontRightDrive = hardwareMap.get(DcMotor.class, FRONT_RIGHT_NAME);
        backLeftDrive = hardwareMap.get(DcMotor.class, BACK_LEFT_NAME);
        backRightDrive = hardwareMap.get(DcMotor.class, BACK_RIGHT_NAME);

        /*
         * MOTOR DIRECTIONS FOR STANDARD MECANUM (X-drive pattern)
         *
         * Viewed from above, the wheels should form an "X" roller pattern.
         * These directions assume direct drive (no extra gearing that reverses rotation).
         *
         * TEST PROCEDURE:
         *   Push the left stick forward
         *   - If the robot drives backward, flip the direction of ALL four motors.
         *   - If strafing is wrong, adjust the left vs right pairs.
         */
        frontLeftDrive.setDirection(FRONT_LEFT_DIRECTION);
        frontRightDrive.setDirection(FRONT_RIGHT_DIRECTION);
        backLeftDrive.setDirection(BACK_LEFT_DIRECTION);
        backRightDrive.setDirection(BACK_RIGHT_DIRECTION);

        // Brake is more predictable than coast when using odometry for positioning.
        frontLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // We rely on the Pinpoint for Position, not the motor encoders.
        frontLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    private void initIntakeMotor(HardwareMap hardwareMap) {
        intakeDrive = hardwareMap.get(DcMotor.class, INTAKE_NAME);

        intakeDrive.setDirection(INTAKE_DIRECTION);

        // Coast if a piece jams the roller.
        intakeDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intakeDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /**
     * Two continuous-rotation servos at the flywheel neck.
     * Power 0 holds the neutral pulse and stops both servos.
     * The bottom direction is the opposite of the top.
     */
    private void initKicker(HardwareMap hardwareMap) {
        topKickerDrive = hardwareMap.get(CRServo.class, KICKER_TOP_NAME);
        bottomKickerDrive = hardwareMap.get(CRServo.class, KICKER_BOTTOM_NAME);
        topKickerDrive.setDirection(KICKER_TOP_DIRECTION);
        bottomKickerDrive.setDirection(KICKER_BOTTOM_DIRECTION);
        topKickerDrive.setPower(0.0);
        bottomKickerDrive.setPower(0.0);
    }
    private void initFlywheelMotors (HardwareMap hardwareMap) {
        flywheelDrive = hardwareMap.get(DcMotorEx.class, FLYWHEEL_NAME);
        flywheelDrive.setDirection(FLYWHEEL_DIRECTION);
        flywheelDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        // Hold stopped. A non-zero target with the encoder unplugged drives the motor hard.
        flywheelDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        configureFlywheelVelocityPid();
        flywheelClosedLoop = true;
        flywheelDrive.setVelocity(0.0);
    }

    private void configureFlywheelVelocityPid() {
        flywheelDrive.setVelocityPIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);
    }

    /**
     * Holds the angle the turret already has. The encoder stays where it is;
     * forward is unknown until {@link #resetTurretAngle()}.
     */
    private void initTurretMotor(HardwareMap hardwareMap) {
        turretDrive = hardwareMap.get(DcMotorEx.class, TURRET_NAME);
        turretDrive.setDirection(TURRET_DIRECTION);
        turretDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretDrive.setTargetPositionTolerance(TURRET_TOLERANCE_TICKS);
        turretDrive.setTargetPosition(turretDrive.getCurrentPosition());
        turretDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretDrive.setPower(MAX_AIM_POWER);
    }

    private void initRampServo(HardwareMap hardwareMap) {
        rampDrive = hardwareMap.get(Servo.class, RAMP_SERVO_NAME);
        rampDrive.setPosition(RAMP_RETRACTED);
    }


    private void initPinpoint (HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        pinpoint.setOffsets(FORWARD_POD_Y_MM, STRAFE_POD_X_MM, DistanceUnit.MM);
        pinpoint.setEncoderResolution(PODS);
        pinpoint.setEncoderDirections(FORWARD_ENCODER_DIRECTION, STRAFE_ENCODER_DIRECTION);

        /*
         * Reset position and IMU at the start of every match / OpMode.
         *
         * In Iterative OpMode Style, any IMU setting time should be handled
         * explicitly in the init_loop() rather than with a blocking sleep here.
         * This keeps the hardware class lightweight during initialization.
         */
        pinpoint.resetPosAndIMU();
    }

    /* =====================================================
     * PUBLIC DRIVE API
     * ===================================================== */

    /**
     * Drives the robot in a **robot-centric** manner.
     * Movement is relative to the robot's current orientation.
     *
     * @param axial   Forward (+) / backward (-) power [-1.0, 1.0]
     * @param lateral Right (+) / left (-) strafe power [-1.0, 1.0]
     *                (same sign as {@code gamepad.left_stick_x})
     * @param yaw     Clockwise (+) / counter-clockwise (-) rotation power [-1.0, 1.0]
     *                (same sign as {@code gamepad.right_stick_x})
     */
    public void driveRobotCentric(double axial, double lateral, double yaw) {
        double frontLeftPower  = axial + lateral + yaw;
        double frontRightPower = axial - lateral - yaw;
        double backLeftPower   = axial - lateral + yaw;
        double backRightPower  = axial + lateral - yaw;

        /*
         * Normalize wheel powers so no individual wheel exceeds ±1.0.
         * This preserves the intended direction of travel even when
         * the combined request would otherwise saturate one or more motors.
         */
        double max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
        max = Math.max(max, Math.abs(backLeftPower));
        max = Math.max(max, Math.abs(backRightPower));

        if (max > 1.0) {
            frontLeftPower  /= max;
            frontRightPower /= max;
            backLeftPower   /= max;
            backRightPower  /= max;
        }

        setDrivePower(frontLeftPower, frontRightPower, backLeftPower, backRightPower);
    }

    /**
     * Drives the robot field-relatively using the current Pinpoint heading.
     *
     * <p>"Forward" is the heading-zero direction — the way the robot faced when
     * pose was last reset — not automatically FTC field +Y.</p>
     *
     * @param axial   Forward (+) / backward (-) in the heading-zero frame [-1.0, 1.0]
     * @param lateral Right (+) / left (-) strafe in the heading-zero frame [-1.0, 1.0]
     *                (same sign as {@code gamepad.left_stick_x})
     * @param yaw     Clockwise (+) / counter-clockwise (-) rotation power [-1.0, 1.0]
     *                (same sign as {@code gamepad.right_stick_x})
     */
    public void driveFieldCentric(double axial, double lateral, double yaw) {
        double theta = Math.atan2(axial, lateral);
        double r = Math.hypot(lateral, axial);
        theta = AngleUnit.normalizeRadians(theta - getHeading(AngleUnit.RADIANS));

        // Rotate translational inputs by the inverse of the robot's current heading
        double rotatedAxial   = r * Math.sin(theta);
        double rotatedLateral = r * Math.cos(theta);

        driveRobotCentric(rotatedAxial, rotatedLateral, yaw);
    }

    /**
     * Directly sets power to each of the four drive motors.
     * Useful for debugging or when fine-grained control is needed.
     */
    public void setDrivePower(double frontLeft, double frontRight, double backLeft, double backRight) {
        frontLeftDrive.setPower(Range.clip(frontLeft, -1.0, 1.0));
        frontRightDrive.setPower(Range.clip(frontRight, -1.0, 1.0));
        backLeftDrive.setPower(Range.clip(backLeft, -1.0, 1.0));
        backRightDrive.setPower(Range.clip(backRight, -1.0, 1.0));
    }

    public void stopDrive() {
        setDrivePower(0.0, 0.0, 0.0, 0.0);
    }

    /* =====================================================
     * PUBLIC INTAKE API
     * ===================================================== */

    /**
     * Positive power collects. Negative power ejects.
     * The OpMode decides the sign. This method only applies power.
     */
    public void setIntakePower(double power) {
        intakeDrive.setPower(Range.clip(power, -1.0, 1.0));
    }

    /**
     * Positive power feeds the ball into the flywheel. Negative power runs both servos backward.
     * The bottom servo's direction is already reversed, so one power pinches the ball.
     */
    public void setKickerPower(double power) {
        double clipped = Range.clip(power, -1.0, 1.0);
        topKickerDrive.setPower(clipped);
        bottomKickerDrive.setPower(clipped);
    }

    /**
     * Collect wins over eject. The intake runs at {@link #INTAKE_POWER} while held.
     */
    public void runIntake(boolean collect, boolean eject) {
        double intakePower = 0.0;
        if (collect) {
            intakePower = INTAKE_POWER;
        } else if (eject) {
            intakePower = -INTAKE_POWER;
        }
        setIntakePower(intakePower);
    }

    /**
     * Forward runs at {@link #KICKER_POWER} while held.
     * While the flywheel is spinning, a dip below the feed speed stops a forward kick
     * immediately. The next ball waits until speed has held for
     * {@link #FLYWHEEL_RECOVER_SECONDS}. A forward kick still runs while the flywheel is off.
     * Reverse runs immediately and wins over a forward kick. Collect wins over reverse.
     */
    public void runKicker(boolean kick, boolean collect, boolean eject) {
        if (eject && !collect) {
            setKickerPower(-KICKER_POWER);
        } else if (kick && flywheelReadyToFeed()) {
            setKickerPower(KICKER_POWER);
        } else {
            setKickerPower(0.0);
        }
    }

    /**
     * True when the flywheel is off, or measured speed has stayed at the feed
     * fraction long enough for the next ball.
     */
    private boolean flywheelReadyToFeed() {
        if (!flywheelClosedLoop || flywheelTargetTicksPerSec == 0.0) {
            return true;
        }
        return flywheelAtSpeed;
    }

    /**
     * Samples every flywheel command. Hand feeding never presses the kicker,
     * so this cannot live inside {@link #runKicker(boolean, boolean, boolean)}.
     */
    private void updateFlywheelAtSpeed() {
        if (!flywheelClosedLoop || flywheelTargetTicksPerSec == 0.0) {
            flywheelAtSpeedTimer.reset();
            flywheelAtSpeed = false;
            return;
        }
        double ratio = flywheelDrive.getVelocity() / flywheelTargetTicksPerSec;
        if (ratio < FLYWHEEL_FEED_FRACTION) {
            flywheelAtSpeedTimer.reset();
            flywheelAtSpeed = false;
            return;
        }
        flywheelAtSpeed = flywheelAtSpeedTimer.seconds() >= FLYWHEEL_RECOVER_SECONDS;
    }

    public void stopIntake() {
        setIntakePower(0.0);
    }

    public void stopKicker() {
        setKickerPower(0.0);
    }

    /**
     * {@code power} is a fraction of {@link #FLYWHEEL_RPM}. The hub holds that
     * speed. Power 0 commands zero ticks per second and holds the wheel stopped.
     */
    public void setFlywheelPower(double power) {
        double clipped = Range.clip(power, -1.0, 1.0);
        if (!flywheelClosedLoop) {
            flywheelDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            configureFlywheelVelocityPid();
            flywheelClosedLoop = true;
        }
        flywheelCommandedPower = clipped;
        flywheelTargetTicksPerSec = clipped * FLYWHEEL_MAX_TICKS_PER_SEC;
        flywheelDrive.setVelocity(flywheelTargetTicksPerSec);
        updateFlywheelAtSpeed();
    }

    /**
     * Spins the flywheel at {@link #FLYWHEEL_POWER} while held. Release holds stopped.
     */
    public void runFlywheel(boolean spin) {
        runFlywheel(spin, FLYWHEEL_POWER);
    }

    /**
     * Spins the flywheel at {@code power} while held. Release holds stopped.
     */
    public void runFlywheel(boolean spin, double power) {
        if (spin) {
            setFlywheelPower(power);
        } else {
            stopFlywheel();
        }
    }

    public void stopFlywheel() {
        setFlywheelPower(0.0);
    }

    public void setRampPosition(double position) {
        rampDrive.setPosition(Range.clip(position, 0.0, 1.0));
    }

    public void runRamp(boolean extend, boolean retract) {
        if (extend) {
            setRampPosition(RAMP_EXTENDED);
        } else if (retract) {
            setRampPosition(RAMP_RETRACTED);
        }
    }

    /* =====================================================
     * PUBLIC TURRET AIM API
     * ===================================================== */

    /**
     * Aims the turret at {@code degrees}. Clockwise is positive and 0 is forward.
     * 360 is the same shot as 0. The hub target is the current ticks plus the
     * short-way error, so a move across the seam does not unwind a full turn.
     * The same angle leaves that tick target alone and still applies {@link #MAX_AIM_POWER}.
     */
    public void setTurretAngle(double degrees) {
        double goal = wrapTurretDegrees(degrees);
        if (!turretGoalSet || turretGoalDegrees != goal) {
            int currentTicks = turretDrive.getCurrentPosition();
            double currentDegrees = ticksToTurretDegrees(currentTicks);
            double error = AngleUnit.normalizeDegrees(goal - currentDegrees);
            int deltaTicks = (int) Math.round(error / 360.0 * TURRET_TICKS_PER_REV);
            turretDrive.setTargetPosition(currentTicks + deltaTicks);
            turretDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
            turretGoalSet = true;
            turretGoalDegrees = goal;
        }
        turretHolding = true;
        turretDrive.setPower(MAX_AIM_POWER);
    }

    /**
     * Jogs the turret from a stick. Positive is clockwise.
     * {@code RUN_TO_POSITION} treats power as a speed cap, so a jog uses
     * {@code RUN_WITHOUT_ENCODER}. Releasing the stick captures the current
     * ticks once and holds them at {@link #MAX_AIM_POWER}. A centered stick
     * does not pick a new target.
     */
    public void runTurret(double stick) {
        double power = Range.clip(stick, -1.0, 1.0);
        if (Math.abs(power) < TURRET_STICK_DEADBAND) {
            if (!turretHolding) {
                holdTurretHere();
            }
            return;
        }
        if (turretHolding) {
            turretDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            turretHolding = false;
            turretGoalSet = false;
        }
        turretDrive.setPower(power * MAX_AIM_POWER);
    }

    private void holdTurretHere() {
        turretDrive.setTargetPosition(turretDrive.getCurrentPosition());
        turretDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretDrive.setPower(MAX_AIM_POWER);
        turretHolding = true;
    }

    /** Measured turret angle in [0, 360). */
    public double getTurretAngle() {
        return ticksToTurretDegrees(turretDrive.getCurrentPosition());
    }

    /**
     * True when a goal is set and the wrapped degree error is within
     * {@link #TURRET_TOLERANCE_DEGREES}. 359° counts as on a 0° shot.
     */
    public boolean isTurretAtAngle() {
        if (!turretGoalSet) {
            return false;
        }
        double error = AngleUnit.normalizeDegrees(turretGoalDegrees - getTurretAngle());
        return Math.abs(error) <= TURRET_TOLERANCE_DEGREES;
    }

    /**
     * Zeros the encoder. Call only while the turret is physically aimed forward.
     */
    public void resetTurretAngle() {
        turretGoalSet = false;
        turretHolding = true;
        turretDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretDrive.setTargetPosition(0);
        turretDrive.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        turretDrive.setPower(MAX_AIM_POWER);
    }

    public void stopTurret() {
        turretDrive.setPower(0.0);
    }

    private static double ticksToTurretDegrees(int ticks) {
        return wrapTurretDegrees(ticks * 360.0 / TURRET_TICKS_PER_REV);
    }

    /** Folds degrees into [0, 360). 360 and -360 become 0. */
    private static double wrapTurretDegrees(double degrees) {
        double wrapped = degrees % 360.0;
        if (wrapped < 0.0) {
            wrapped += 360.0;
        }
        if (wrapped >= 360.0) {
            wrapped = 0.0;
        }
        return wrapped;
    }

    /* =====================================================
     * PUBLIC ODOMETRY / PINPOINT API
     * ===================================================== */

    /**
     * Updates the Pinpoint's internal pose calculations from the pods and IMU.
     * Must be called every loop iteration before reading pose data.
     */
    public void updatePose() {
        if (pinpoint != null) {
            pinpoint.update();
        }
    }

    public Pose2D getPose() {
        if (pinpoint != null) {
            return pinpoint.getPosition();
        }
        return new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0);
    }

    public double getX(DistanceUnit unit) {
        return getPose().getX(unit);
    }

    public double getY(DistanceUnit unit) {
        return getPose().getY(unit);
    }

    public double getHeading(AngleUnit unit) {
        return getPose().getHeading(unit);
    }

    /**
     * Resets the Pinpoint position and IMU heading to zero.
     * Call this at the start of autonomous or whenever re-zeroing is desired.
     */
    public void resetPose() {
        if (pinpoint != null) {
            pinpoint.resetPosAndIMU();
        }
    }

    /**
     * Returns true if the Pinpoint has completed IMU calibration and is ready
     * to provide high-accuracy pose data.
     *
     * <p>In an Iterative OpMode, this can be polled inside init_loop() after
     * calling resetPose() when guaranteed IMU readiness is required before starting</p>
     */
    public boolean isPinpointReady() {
        if (pinpoint == null) return false;
        return pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /**
     * Triggers a fresh position + IMU recalibration on the Pinpoint.
     * Useful after disturbances or when re-zeroing is needed mid-match.
     */
    public void recalibratePinpoint() {
        if (pinpoint != null) {
            pinpoint.resetPosAndIMU();
        }
    }

    /**
     * Returns the raw GoBildaPinpointDriver for advanced use cases.
     * Most students should use the higher-level methods above instead.
     */
    public GoBildaPinpointDriver getPinpoint() {
        return pinpoint;
    }

    /* =====================================================
     * TELEMETRY HELPERS
     * ===================================================== */

    public void addIntakeTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        telemetry.addData("Intake", "%.2f", intakeDrive.getPower());
        telemetry.addData("Kicker", "top %.2f  bottom %.2f",
                topKickerDrive.getPower(), bottomKickerDrive.getPower());
        telemetry.addData("Flywheel", "%.2f", flywheelCommandedPower);
        telemetry.addData("Flywheel vel", "%.0f / %.0f", flywheelDrive.getVelocity(), flywheelTargetTicksPerSec);
        if (flywheelTargetTicksPerSec != 0.0) {
            telemetry.addData("Feed", flywheelAtSpeed ? "READY" : "WAIT");
        }
        telemetry.addData("Ramp", "%.2f", rampDrive.getPosition());
        telemetry.addData("Turret", "%.1f", getTurretAngle());
        if (turretGoalSet) {
            telemetry.addData("Turret goal", "%.1f", turretGoalDegrees);
        }
    }

    public void addDriveTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry) {
        telemetry.addData("Drive", "FL %.2f FR %.2f BL %.2f BR %.2f",
                frontLeftDrive.getPower(),
                frontRightDrive.getPower(),
                backLeftDrive.getPower(),
                backRightDrive.getPower());
    }

    public void addPoseTelemetry(org.firstinspires.ftc.robotcore.external.Telemetry telemetry,
                                 DistanceUnit distUnit, AngleUnit angleUnit) {
        Pose2D pose = getPose();
        telemetry.addData("Pose", "X %.2f Y %.2f H %.1f",
                pose.getX(distUnit),
                pose.getY(distUnit),
                pose.getHeading(angleUnit));
    }

    /**
     * Pinpoint calibration status for {@code init_loop()}. Wait until READY
     * before pressing START if field-centric heading is required.
     */
    public void addInitTelemetry(Telemetry telemetry) {
        GoBildaPinpointDriver.DeviceStatus status = pinpoint.getDeviceStatus();
        telemetry.addData("Pinpoint", isPinpointReady() ? "READY - press START" : status.toString());
        addPoseTelemetry(telemetry, DistanceUnit.MM, AngleUnit.DEGREES);
    }
}