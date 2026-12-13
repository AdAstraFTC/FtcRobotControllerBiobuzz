/* Copyright (c) 2026 Coach Chris Lemoine - Team00000 Mentor Bot
 *
 * Team00000 is a reference and demonstration platform, not a library for direct use.
 * Study this OpMode and recreate it in your own team's module.
 */

package org.firstinspires.ftc.team31192.autonomous;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.team31192.Hardware;

import java.util.ArrayList;
import java.util.List;

/**
 * Follow a route of straight lines and turns, then hold, using the Pinpoint pose.
 *
 * <p>Edit {@link #buildPath()} to stack the route. {@code linear} adds one straight
 * line. Its angle is {@code travelDegrees}: where the robot goes, not which way
 * it faces. {@code linear} with {@code turnDegrees} drives that same line and
 * rotates the robot across the distance. {@code turn} rotates in place.
 * {@code pause} holds the pose where the previous path ended. The next path
 * starts where the previous one ended. {@code spin} latches the flywheel onto
 * every following path. {@code aim} moves the turret that many degrees from
 * where it is when the next path starts. Positive is clockwise. The turret
 * holds the new angle until the next {@code aim}. {@code shoot(true)} runs
 * the intake and both kickers until {@code shoot(false)}. {@code intake(true)}
 * collects without kicking.</p>
 *
 * <p>Constructs {@link Hardware} only. Hardware already owns the drive motors
 * and the Pinpoint. Leave Pedro's {@code Follower} out of this OpMode.</p>
 *
 * <p>The route is robot-start-relative. Pinpoint +X is the direction the
 * robot faced when pose was reset, +Y is left, and heading increases
 * counter-clockwise. {@code travelDegrees} is clockwise from the path heading
 * at the start of that segment: 0 is forward, 90 is right, and 180 is back.
 * {@code turnDegrees} rotates the robot, positive clockwise. Leave room for
 * every segment.</p>
 *
 * <p>Gains are starting values. Tune them from Panels on the field.</p>
 */
@Configurable
@Autonomous(name = "Three Tip Park Solo", group = "Autonomous")
@SuppressWarnings("unused") // Instantiated by the FTC SDK from the @Autonomous annotation.
public class ThreeTipParkSolo extends OpMode {

    /** Cruise power while the target is farther than {@link #SLOW_DOWN_INCHES}. */
    public static double MAX_POWER = 1.0;

    /**
     * Inside this distance, translation power falls from {@link #MAX_POWER}
     * toward {@link #MIN_POWER}. Raise it if the robot overshoots.
     */
    public static double SLOW_DOWN_INCHES = 24.0;

    /** Translation power floor outside the position tolerance, so friction does not stall the approach. */
    public static double MIN_POWER = 0.12;

    /** Heading correction in power per radian. The command is clockwise-positive, matching {@link Hardware#driveFieldCentric}. */
    public static double YAW_GAIN = 1.5;

    /** Cap on heading power so a large heading error cannot steal the whole drive. */
    public static double MAX_YAW_POWER = 1.0;

    /** Heading power floor outside the heading tolerance. */
    public static double MIN_YAW_POWER = 0.10;

    /** Stop translating when the planar error is inside this radius, in inches. */
    public static double POSITION_TOLERANCE_INCHES = 1.0;

    /** Stop turning when the heading error is inside this many degrees. */
    public static double HEADING_TOLERANCE_DEGREES = 3.0;
    private Hardware hardware;

    private int segmentIndex;
    private int pauseSegment = -1;
    private long pauseStartNanos;
    private double pauseElapsedSeconds;
    private double axial;
    private double lateral;
    private double yaw;
    private double headingGoalRadians;
    private boolean holding;
    private boolean pausing;
    private boolean calibrating;
    /** Last {@code aim} already added. Zero means the turret is still on the init zero. */
    private int appliedAimSerial;
    /** Absolute degree goal after the relative aims applied so far. */
    private double heldAimDegrees;
    private boolean holdingAim;

    /**
     * Stack the autonomous here. Each call adds one path, in order.
     *
     * <p>{@code linear(24, 0).pause(1.0).turn(90).linear(24, 45)} drives forward
     * 24 in, holds that pose for 1 second, turns 90 degrees clockwise in place,
     * then drives 24 in at 45 degrees to the robot's right. The robot does not
     * rotate on that last line. {@code linear(24, 0, 90)} drives forward 24 in
     * and rotates 90 degrees clockwise across that distance. A turn takes the
     * short way, so keep each {@code turnDegrees} inside 180 degrees and chain
     * turns for a larger rotation. {@code pause} does not move the target. Its
     * clock starts once the robot is inside the tolerances, and the drive keeps
     * correcting until the time is up.</p>
     *
     * <p>{@code spin}, {@code shoot}, and {@code intake} do not add a pose. They
     * latch onto every path after them. {@code aim} adds its degrees to the
     * turret angle once, when the next path starts, and that angle is held
     * until the next {@code aim}. This runs every loop. Read constants here,
     * not the live pose, so a Panels edit moves the targets without restarting
     * the route.</p>
     */
    private PathBuilder buildPath() {
        return new PathBuilder()
                .spin(0.4)
                .aim(-80)
                // Shoot preloaded POLLEN (TIP 1)
                .shoot(true)
                .pause(2.0)
                .shoot(false)
                // Intake from GARDEN
                .intake(true)
                .linear(23, 0)
                .intake(false)
                // Move to left FLOWER. Another 20 degrees counterclockwise from where the turret is.
                .aim(-20)
                .linear(120, 108, 90)
                // Shoot POLLEN and intake from FLOWER (TIP 2)
                .shoot(true)
                .pause(4.0)
                .shoot(false)
                .linear(83, 204, -90)
                .pause(2.0)
                .linear(48, -128, -180)
                .pause(4.0)
                .linear(90, -108, 0)
                ;
    }

    @Override
    public void init() {
        hardware = new Hardware(hardwareMap);
        // Zero only while the turret is physically aimed forward.
        hardware.resetTurretAngle();
    }

    @Override
    public void init_loop() {
        hardware.updatePose();
        List<Target> targets = buildPath().resolve();
        commandShooter(targets, false, false);
        hardware.addInitTelemetry(telemetry);
        hardware.addIntakeTelemetry(telemetry);
        addRouteTelemetry(targets);
        telemetry.addLine("Aim the turret forward before INIT. Flywheel starts at START.");
        telemetry.update();
    }

    @Override
    public void loop() {
        hardware.updatePose();
        List<Target> targets = buildPath().resolve();

        if (!hardware.isPinpointReady()) {
            hardware.stopDrive();
            axial = 0.0;
            lateral = 0.0;
            yaw = 0.0;
            holding = false;
            pausing = false;
            calibrating = true;
            commandShooter(targets, false, true);
            telemetry.addLine("Pinpoint is still calibrating. Holding still.");
            addTelemetry(targets);
            telemetry.update();
            return;
        }
        calibrating = false;

        double x = hardware.getX(DistanceUnit.INCH);
        double y = hardware.getY(DistanceUnit.INCH);
        double heading = hardware.getHeading(AngleUnit.RADIANS);
        Target target = selectTarget(targets, x, y, heading);

        axial = 0.0;
        lateral = 0.0;
        yaw = 0.0;

        if (target == null) {
            holding = true;
            pausing = false;
            hardware.stopDrive();
            commandShooter(targets, true, true);
            addTelemetry(targets);
            telemetry.update();
            return;
        }

        // Pinpoint field frame: +X forward at reset, +Y left, heading CCW.
        double forwardError = target.xInches - x;
        double leftError = target.yInches - y;
        headingGoalRadians = commandHeading(target, x, y);
        double headingError = AngleUnit.normalizeRadians(headingGoalRadians - heading);
        double finalHeadingError = AngleUnit.normalizeRadians(target.headingRadians - heading);
        double distance = Math.hypot(forwardError, leftError);
        boolean onTarget = distance <= POSITION_TOLERANCE_INCHES
                && Math.abs(Math.toDegrees(finalHeadingError)) <= HEADING_TOLERANCE_DEGREES;
        pausing = target.pauseSeconds > 0.0
                && pauseSegment == segmentIndex
                && pauseElapsedSeconds < target.pauseSeconds;
        holding = segmentIndex == targets.size() - 1 && onTarget && !pausing;

        if (distance > POSITION_TOLERANCE_INCHES) {
            double slowDown = Math.max(SLOW_DOWN_INCHES, 0.1);
            double power = MAX_POWER * Math.min(1.0, distance / slowDown);
            power = Range.clip(Math.max(power, MIN_POWER), 0.0, 1.0);
            axial = power * forwardError / distance;
            // leftError is Pinpoint +Y. driveFieldCentric lateral is right-positive.
            lateral = power * (-leftError) / distance;
        }

        if (Math.abs(Math.toDegrees(headingError)) > HEADING_TOLERANCE_DEGREES) {
            // headingError is CCW-positive. driveFieldCentric yaw is clockwise-positive.
            double yawCommand = -headingError * YAW_GAIN;
            double yawCap = Range.clip(Math.abs(MAX_YAW_POWER), 0.0, 1.0);
            yaw = Range.clip(yawCommand, -yawCap, yawCap);
            if (Math.abs(yaw) < MIN_YAW_POWER) {
                yaw = Math.copySign(MIN_YAW_POWER, yawCommand);
            }
        }

        if (holding) {
            hardware.stopDrive();
        } else {
            hardware.driveFieldCentric(axial, lateral, yaw);
        }

        commandShooter(targets, true, true);
        addTelemetry(targets);
        telemetry.update();
    }

    /**
     * The turret follows the current path from INIT. The flywheel stays stopped
     * until {@code spin} is true, which starts at START. Intake and kickers run
     * only after START, and only on a path that asked.
     * {@link Hardware#setFlywheelPower} is what samples flywheel speed, so the
     * kickers stay off until this runs every loop and the wheel has held speed.
     */
    private void commandShooter(List<Target> targets, boolean feed, boolean spin) {
        if (targets.isEmpty()) {
            hardware.stopFlywheel();
            hardware.stopIntake();
            hardware.stopKicker();
            return;
        }
        int index = Math.max(0, Math.min(segmentIndex, targets.size() - 1));
        Target target = targets.get(index);
        if (spin) {
            hardware.setFlywheelPower(target.flywheelPower);
        } else {
            hardware.stopFlywheel();
        }
        holdAim(targets, index);
        boolean shoot = feed && target.shootOn;
        boolean collect = feed && (target.shootOn || target.intakeOn);
        hardware.runIntake(collect, false);
        hardware.runKicker(shoot, false, false);
    }

    /**
     * Each {@code aim} is added once. The first one starts at the measured
     * angle. The next one adds to the angle already commanded, so a slow move
     * does not drop the degrees still left. {@link #buildPath()} runs every
     * loop, so the same delta must not be added again. The result is then held.
     */
    private void holdAim(List<Target> targets, int index) {
        int serial = targets.get(index).aimSerial;
        if (serial > appliedAimSerial) {
            double degrees = holdingAim ? heldAimDegrees : hardware.getTurretAngle();
            for (int step = appliedAimSerial + 1; step <= serial; step++) {
                degrees += aimDelta(targets, step);
            }
            heldAimDegrees = degrees;
            appliedAimSerial = serial;
            holdingAim = true;
        }
        if (holdingAim) {
            hardware.setTurretAngle(heldAimDegrees);
        }
    }

    private static double aimDelta(List<Target> targets, int serial) {
        for (Target target : targets) {
            if (target.aimSerial == serial) {
                return target.aimDelta;
            }
        }
        return 0.0;
    }

    @Override
    public void stop() {
        if (hardware != null) {
            hardware.stopDrive();
            hardware.stopIntake();
            hardware.stopKicker();
            hardware.stopFlywheel();
            hardware.stopTurret();
        }
    }

    private Target selectTarget(List<Target> targets, double xInches, double yInches, double headingRadians) {
        if (targets.isEmpty()) {
            segmentIndex = 0;
            pauseSegment = -1;
            pauseElapsedSeconds = 0.0;
            return null;
        }
        if (segmentIndex < 0 || segmentIndex >= targets.size()) {
            segmentIndex = Math.max(0, Math.min(segmentIndex, targets.size() - 1));
            pauseSegment = -1;
        }
        while (segmentIndex < targets.size() - 1
                && finishedSegment(targets.get(segmentIndex), xInches, yInches, headingRadians)) {
            pauseSegment = -1;
            segmentIndex++;
        }

        Target current = targets.get(segmentIndex);
        if (current.pauseSeconds > 0.0
                && (withinTolerance(current, xInches, yInches, headingRadians) || pauseSegment == segmentIndex)) {
            pauseElapsedSeconds = runningPauseSeconds(segmentIndex);
        } else {
            pauseElapsedSeconds = 0.0;
        }
        return current;
    }

    /**
     * A motion segment is finished inside the tolerances. A pause is finished
     * only after it has also held for its full time. The clock starts the first
     * time the pose is inside the tolerances and keeps running if the robot
     * drifts, so pinpoint noise cannot restart the wait.
     */
    private boolean finishedSegment(Target target, double xInches, double yInches, double headingRadians) {
        if (!withinTolerance(target, xInches, yInches, headingRadians)) {
            return false;
        }
        if (target.pauseSeconds <= 0.0) {
            return true;
        }
        return runningPauseSeconds(segmentIndex) >= target.pauseSeconds;
    }

    private double runningPauseSeconds(int index) {
        long now = System.nanoTime();
        if (pauseSegment != index) {
            pauseSegment = index;
            pauseStartNanos = now;
        }
        return (now - pauseStartNanos) / 1.0e9;
    }

    /**
     * Heading the drive should track now. A combined segment aims partway
     * through its yaw, in proportion to distance already traveled along the
     * straight vector. Every other segment aims at its final heading.
     */
    private double commandHeading(Target target, double xInches, double yInches) {
        if (!target.turnWhileMoving) {
            return target.headingRadians;
        }
        double dx = target.xInches - target.startXInches;
        double dy = target.yInches - target.startYInches;
        double length = Math.hypot(dx, dy);
        double progress = 1.0;
        if (length > 1.0e-6) {
            double traveled = ((xInches - target.startXInches) * dx
                    + (yInches - target.startYInches) * dy) / length;
            progress = Range.clip(traveled / length, 0.0, 1.0);
        }
        return AngleUnit.normalizeRadians(
                target.startHeadingRadians + target.headingDeltaRadians * progress);
    }

    private boolean withinTolerance(Target target, double xInches, double yInches, double headingRadians) {
        double distance = Math.hypot(target.xInches - xInches, target.yInches - yInches);
        double headingError = AngleUnit.normalizeRadians(target.headingRadians - headingRadians);
        return distance <= POSITION_TOLERANCE_INCHES
                && Math.abs(Math.toDegrees(headingError)) <= HEADING_TOLERANCE_DEGREES;
    }

    private void addRouteTelemetry(List<Target> targets) {
        if (targets.isEmpty()) {
            telemetry.addLine("Route is empty. The robot will hold.");
            return;
        }
        telemetry.addLine("Route from the start pose:");
        for (int i = 0; i < targets.size(); i++) {
            Target target = targets.get(i);
            telemetry.addData("Path " + (i + 1), "%s  ->  X %.1f  Y %.1f  H %.1f deg",
                    target.description,
                    target.xInches,
                    target.yInches,
                    Math.toDegrees(target.headingRadians));
        }
    }

    private void addTelemetry(List<Target> targets) {
        if (targets.isEmpty()) {
            telemetry.addData("Segment", "none");
        } else {
            int index = Math.max(0, Math.min(segmentIndex, targets.size() - 1));
            Target target = targets.get(index);
            telemetry.addData("Segment", "%d/%d %s", index + 1, targets.size(), target.description);
            telemetry.addData("Target", "X %.1f Y %.1f H %.1f deg",
                    target.xInches,
                    target.yInches,
                    Math.toDegrees(headingGoalRadians));
            if (target.pauseSeconds > 0.0) {
                telemetry.addData("Pause", "%.1f / %.1f s", pauseElapsedSeconds, target.pauseSeconds);
            }
            if (target.shootOn) {
                telemetry.addData("Shooter", "SHOOT");
            } else if (target.intakeOn) {
                telemetry.addData("Shooter", "INTAKE");
            } else {
                telemetry.addData("Shooter", "OFF");
            }
        }
        String state = calibrating ? "CALIBRATING" : holding ? "HOLDING" : pausing ? "PAUSING" : "DRIVING";
        telemetry.addData("State", state);
        telemetry.addData("Pose (in)", "X %.2f Y %.2f H %.1f deg",
                hardware.getX(DistanceUnit.INCH),
                hardware.getY(DistanceUnit.INCH),
                hardware.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Command", "axial %.2f lateral %.2f yaw %.2f", axial, lateral, yaw);
        hardware.addDriveTelemetry(telemetry);
        hardware.addIntakeTelemetry(telemetry);
    }

    /**
     * One straight line, one line that also rotates the robot, one turn in
     * place, or one timed hold, chained from the end of the previous path.
     * Distances are inches. {@code travelDegrees} chooses the direction of
     * travel. {@code turnDegrees} chooses how far the robot rotates. Both are
     * clockwise-positive. Pause time is seconds. {@code spin}, {@code aim},
     * {@code shoot}, and {@code intake} latch onto the paths that follow them.
     */
    private static final class PathBuilder {
        private final List<Segment> segments = new ArrayList<>();
        private double flywheelPower = 0.0;
        /** 0 until the first {@code aim}. Each call uses the next number. */
        private int aimSerial = 0;
        private double aimDelta = 0.0;
        private boolean intakeOn = false;
        private boolean shootOn = false;

        /**
         * Drive straight. The robot does not rotate. {@code travelDegrees} is
         * the direction of travel from the current path heading: 0 is forward,
         * 90 is right, and 180 is back. A later {@code turn} changes the
         * heading those angles are measured from.
         */
        PathBuilder linear(double inches, double travelDegrees) {
            segments.add(stamp(Segment.linear(inches, travelDegrees)));
            return this;
        }

        /**
         * Drive a straight vector and rotate at the same time. {@code travelDegrees}
         * is the direction of travel from the heading at the start of this
         * segment, so the field path stays straight. {@code turnDegrees} is how
         * far the robot rotates, positive clockwise, spread across the distance:
         * none at the start, all of it at the end.
         */
        PathBuilder linear(double inches, double travelDegrees, double turnDegrees) {
            if (turnDegrees == 0.0) {
                return linear(inches, travelDegrees);
            }
            segments.add(stamp(Segment.move(inches, travelDegrees, turnDegrees)));
            return this;
        }

        /**
         * Rotate in place. {@code turnDegrees} is positive clockwise. The turn
         * takes the short way, so keep this inside 180 degrees.
         */
        PathBuilder turn(double turnDegrees) {
            segments.add(stamp(Segment.turn(turnDegrees)));
            return this;
        }

        /**
         * Hold the pose at the end of the previous path for this many seconds,
         * then continue. The clock starts once the robot is inside the position
         * and heading tolerances. Zero or less adds no wait.
         */
        PathBuilder pause(double seconds) {
            segments.add(stamp(Segment.pause(seconds)));
            return this;
        }

        /**
         * Hold this flywheel power on every following path. {@code power} is a
         * fraction of {@link Hardware#FLYWHEEL_RPM}. The wheel keeps that speed
         * while the robot drives. Zero holds the wheel stopped.
         */
        PathBuilder spin(double power) {
            flywheelPower = power;
            return this;
        }

        /**
         * Move the turret this many degrees from its current aim. The first call
         * starts at the measured angle. Positive is clockwise. The turret holds
         * that angle through the following paths until the next {@code aim}.
         */
        PathBuilder aim(double degrees) {
            aimSerial++;
            aimDelta = degrees;
            return this;
        }

        /**
         * Collect on every following path until {@code intake(false)}.
         * The intake runs and the kickers stay off.
         */
        PathBuilder intake(boolean on) {
            intakeOn = on;
            return this;
        }

        /**
         * Shoot on every following path until {@code shoot(false)}.
         * The intake and both kickers run. Kickers wait until the flywheel has held speed.
         */
        PathBuilder shoot(boolean on) {
            shootOn = on;
            return this;
        }

        private Segment stamp(Segment segment) {
            return segment.withFeed(flywheelPower, aimSerial, aimDelta, intakeOn, shootOn);
        }

        List<Target> resolve() {
            double xInches = 0.0;
            double yInches = 0.0;
            double headingRadians = 0.0;
            List<Target> targets = new ArrayList<>();
            for (Segment segment : segments) {
                double startX = xInches;
                double startY = yInches;
                double startHeading = headingRadians;
                double headingDelta = 0.0;
                if (segment.kind == Segment.Kind.LINEAR || segment.kind == Segment.Kind.MOVE) {
                    double[] delta = fieldDelta(segment, headingRadians);
                    xInches += delta[0];
                    yInches += delta[1];
                }
                if (segment.kind == Segment.Kind.YAW || segment.kind == Segment.Kind.MOVE) {
                    // Drive yaw is clockwise-positive. Pinpoint heading is CCW-positive.
                    headingDelta = -Math.toRadians(segment.turnDegrees);
                    headingRadians = AngleUnit.normalizeRadians(headingRadians + headingDelta);
                }
                targets.add(new Target(
                        segment.description(),
                        startX,
                        startY,
                        startHeading,
                        xInches,
                        yInches,
                        headingRadians,
                        headingDelta,
                        segment.kind == Segment.Kind.MOVE,
                        segment.pauseSeconds,
                        segment.flywheelPower,
                        segment.aimSerial,
                        segment.aimDelta,
                        segment.intakeOn,
                        segment.shootOn));
            }
            return targets;
        }

        /**
         * Travel angle is clockwise from the path heading. 0 is forward and 90
         * is right. Path heading is Pinpoint heading: 0 faces +X, positive is
         * CCW. Right is clockwise from forward, so its field vector is
         * (sin(heading), -cos(heading)). Returns the Pinpoint X and Y change.
         */
        private double[] fieldDelta(Segment segment, double headingRadians) {
            double travel = Math.toRadians(segment.travelDegrees);
            double forwardInches = segment.distanceInches * Math.cos(travel);
            double rightInches = segment.distanceInches * Math.sin(travel);
            double cosine = Math.cos(headingRadians);
            double sine = Math.sin(headingRadians);
            return new double[] {
                    forwardInches * cosine + rightInches * sine,
                    forwardInches * sine - rightInches * cosine
            };
        }
    }

    private static final class Segment {
        enum Kind { LINEAR, MOVE, YAW, PAUSE }

        final Kind kind;
        final double distanceInches;
        /** Direction of travel, clockwise from the heading at the start of the segment. */
        final double travelDegrees;
        /** How far the robot rotates, positive clockwise. Zero when the heading is held. */
        final double turnDegrees;
        final double pauseSeconds;
        final double flywheelPower;
        /** 0 until an {@code aim} covers this path. Each {@code aim} has its own number. */
        final int aimSerial;
        /** Degrees added once when this serial first becomes current. Clockwise is positive. */
        final double aimDelta;
        final boolean intakeOn;
        final boolean shootOn;

        static Segment linear(double inches, double travelDegrees) {
            return new Segment(Kind.LINEAR, inches, travelDegrees, 0.0, 0.0);
        }

        static Segment move(double inches, double travelDegrees, double turnDegrees) {
            return new Segment(Kind.MOVE, inches, travelDegrees, turnDegrees, 0.0);
        }

        static Segment turn(double turnDegrees) {
            return new Segment(Kind.YAW, 0.0, 0.0, turnDegrees, 0.0);
        }

        static Segment pause(double seconds) {
            return new Segment(Kind.PAUSE, 0.0, 0.0, 0.0, Math.max(0.0, seconds));
        }

        private Segment(Kind kind, double distanceInches, double travelDegrees, double turnDegrees, double pauseSeconds) {
            this(kind, distanceInches, travelDegrees, turnDegrees, pauseSeconds, 0.0, 0, 0.0, false, false);
        }

        private Segment(Kind kind, double distanceInches, double travelDegrees, double turnDegrees, double pauseSeconds,
                        double flywheelPower, int aimSerial, double aimDelta, boolean intakeOn, boolean shootOn) {
            this.kind = kind;
            this.distanceInches = distanceInches;
            this.travelDegrees = travelDegrees;
            this.turnDegrees = turnDegrees;
            this.pauseSeconds = pauseSeconds;
            this.flywheelPower = flywheelPower;
            this.aimSerial = aimSerial;
            this.aimDelta = aimDelta;
            this.intakeOn = intakeOn;
            this.shootOn = shootOn;
        }

        Segment withFeed(double flywheelPower, int aimSerial, double aimDelta, boolean intakeOn, boolean shootOn) {
            return new Segment(kind, distanceInches, travelDegrees, turnDegrees, pauseSeconds,
                    flywheelPower, aimSerial, aimDelta, intakeOn, shootOn);
        }

        String description() {
            String motion;
            if (kind == Kind.PAUSE) {
                motion = String.format("pause %.1f s", pauseSeconds);
            } else if (kind == Kind.YAW) {
                String direction = turnDegrees >= 0.0 ? "CW" : "CCW";
                motion = String.format("turn %.1f deg %s", Math.abs(turnDegrees), direction);
            } else {
                String direction = travelDegrees >= 0.0 ? "CW" : "CCW";
                if (kind == Kind.MOVE) {
                    String turn = turnDegrees >= 0.0 ? "CW" : "CCW";
                    motion = String.format("travel %.1f in at %.1f deg %s, turn %.1f deg %s",
                            distanceInches, Math.abs(travelDegrees), direction,
                            Math.abs(turnDegrees), turn);
                } else {
                    motion = String.format("travel %.1f in at %.1f deg %s",
                            distanceInches, Math.abs(travelDegrees), direction);
                }
            }
            if (shootOn) {
                return motion + ", shoot";
            }
            if (intakeOn) {
                return motion + ", intake";
            }
            return motion;
        }
    }

    private static final class Target {
        final String description;
        final double startXInches;
        final double startYInches;
        final double startHeadingRadians;
        final double xInches;
        final double yInches;
        final double headingRadians;
        /** Signed Pinpoint heading change, counter-clockwise, not wrapped. */
        final double headingDeltaRadians;
        final boolean turnWhileMoving;
        final double pauseSeconds;
        final double flywheelPower;
        final int aimSerial;
        final double aimDelta;
        final boolean intakeOn;
        final boolean shootOn;

        Target(String description,
               double startXInches,
               double startYInches,
               double startHeadingRadians,
               double xInches,
               double yInches,
               double headingRadians,
               double headingDeltaRadians,
               boolean turnWhileMoving,
               double pauseSeconds,
               double flywheelPower,
               int aimSerial,
               double aimDelta,
               boolean intakeOn,
               boolean shootOn) {
            this.description = description;
            this.startXInches = startXInches;
            this.startYInches = startYInches;
            this.startHeadingRadians = startHeadingRadians;
            this.xInches = xInches;
            this.yInches = yInches;
            this.headingRadians = headingRadians;
            this.headingDeltaRadians = headingDeltaRadians;
            this.turnWhileMoving = turnWhileMoving;
            this.pauseSeconds = pauseSeconds;
            this.flywheelPower = flywheelPower;
            this.aimSerial = aimSerial;
            this.aimDelta = aimDelta;
            this.intakeOn = intakeOn;
            this.shootOn = shootOn;
        }
    }
}
