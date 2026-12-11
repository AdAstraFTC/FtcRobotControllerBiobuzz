package org.firstinspires.ftc.team36103.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.team36103.Hardware;

import java.util.ArrayList;
import java.util.List;

/**
 * Follow a route of straight lines and turns, then hold, using the Pinpoint pose.
 *
 * <p>Edit {@link #buildPath()} to stack the route. {@code linear} adds one straight
 * line. Its angle is {@code travelDegrees}: where the robot goes, not which way
 * it faces. {@code linear} with {@code turnDegrees} drives that same line and
 * rotates the robot across the distance. {@code turn} rotates in place.
 * {@code pause} holds the pose where the previous path ended. {@code intake}
 * runs {@link Hardware#runIntake} from that point through the rest of the
 * route. {@code shoot} fires one catapult shot and waits for the up stroke
 * and the return. {@code flower} sets the ramps and holds that position
 * through the rest of the route. The next path starts where the previous one ended.</p>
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
@Autonomous(name = "Two Tip Park", group = "Autonomous")
@SuppressWarnings("unused") // Instantiated by the FTC SDK from the @Autonomous annotation.
public class TwoTipPark extends OpMode {

    /** Cruise power while the target is farther than {@link #SLOW_DOWN_INCHES}. */
    public static double MAX_POWER = 1.0;

    /**
     * Inside this distance, translation power falls from {@link #MAX_POWER}
     * toward {@link #MIN_POWER}. Raise it if the robot overshoots.
     */
    public static double SLOW_DOWN_INCHES = 30.0;

    /** Translation power floor outside the position tolerance, so friction does not stall the approach. */
    public static double MIN_POWER = 0.40;

    /** Heading correction in power per radian. The command is clockwise-positive, matching {@link Hardware#driveFieldCentric}. */
    public static double YAW_GAIN = 1.5;

    /** Cap on heading power so a large heading error cannot steal the whole drive. */
    public static double MAX_YAW_POWER = 1.0;

    /** Heading power floor outside the heading tolerance. */
    public static double MIN_YAW_POWER = 0.30;

    /** Stop translating when the planar error is inside this radius, in inches. */
    public static double POSITION_TOLERANCE_INCHES = 1.0;

    /** Stop turning when the heading error is inside this many degrees. */
    public static double HEADING_TOLERANCE_DEGREES = 3.0;

    /**
     * While an {@code intake(true, false)} command is latched, collect for this long,
     * then reverse briefly. The chain stalls under load and a short reverse frees it.
     */
    public static double INTAKE_FORWARD_SECONDS = 0.80;

    /** Reverse pulse between collect periods. Zero disables the pulse. */
    public static double INTAKE_REVERSE_SECONDS = 0.15;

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
    private boolean shooting;
    private boolean calibrating;
    /** Intake command latched by an {@code intake} step. It stays until the next one. */
    private boolean intakeIn;
    private boolean intakeOut;
    /** True during the short reverse that frees a stalled intake chain. */
    private boolean intakeReversing;
    private long intakePulseNanos;
    /** Flower command latched by a {@code flower} step. It stays until the next one. */
    private boolean flowerUp;
    private boolean flowerDown;
    private boolean flowerMid;
    /** Segment index whose catapult shot has been requested. -1 until then. */
    private int shotSegment = -1;

    /**
     * Stack the autonomous here. Each call adds one path, in order.
     *
     * <p>{@code intake(true, false).linear(24, 0).intake(false, false).shoot(false, false, false, true)}
     * collects through a 24 in line, stops the intake, then fires a 1-ball shot.
     * {@code shoot} arguments are 4-ball, 3-ball, 2-ball, 1-ball, and the first
     * true wins. {@code turn(90).linear(24, 45)} turns 90 degrees
     * clockwise in place, then drives 24 in at 45 degrees to the robot's right
     * without rotating. {@code linear(24, 0, 90)} drives forward 24 in and
     * rotates 90 degrees clockwise across that distance. A turn takes the
     * short way, so keep each {@code turnDegrees} inside 180 degrees and chain
     * turns for a larger rotation. {@code pause} does not move the target. Its
     * clock starts once the robot is inside the tolerances, and the drive keeps
     * correcting until the time is up.</p>
     *
     * <p>{@code flower(true, false, false)} raises the ramps,
     * {@code flower(false, true, false)} lowers them, and
     * {@code flower(false, false, true)} sets nectar mid. The ramps hold
     * that position until the next {@code flower} call. Down wins over up,
     * and up wins over mid.</p>
     *
     * <p>This runs every loop. Read constants here, not the live pose, so a
     * Panels edit moves the targets without restarting the route.</p>
     */
    private PathBuilder buildPath() {
        return new PathBuilder()
                .shoot(true, false, false, false)
                .pause(0.5)
                .linear(6.0,0.0,-90)
                .linear(6.0,-90,0.0)
                .intake(true, false)
                .linear(46,0.0, 0.0)
                .linear(118, 100,-90)
                .intake(false, false)
                .linear(25,-90,0.0)
                .linear(6,0.0,0.0)
                .linear(41,90,0)
                ;
    }

    @Override
    public void init() {
        hardware = new Hardware(hardwareMap);
    }

    @Override
    public void init_loop() {
        hardware.updatePose();
        hardware.addInitTelemetry(telemetry);
        addRouteTelemetry(buildPath().resolve());
        telemetry.addLine("Press START to follow the route and hold.");
        telemetry.update();
    }

    @Override
    public void loop() {
        hardware.updatePose();
        List<Target> targets = buildPath().resolve();

        if (!hardware.isPinpointReady()) {
            hardware.stopDrive();
            hardware.runIntake(false, false);
            hardware.runCatapult(false, false, false, false, false);
            hardware.runFlowerRamp(flowerUp, flowerDown, flowerMid);
            axial = 0.0;
            lateral = 0.0;
            yaw = 0.0;
            holding = false;
            pausing = false;
            shooting = false;
            calibrating = true;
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
            hardware.runIntake(false, false);
            hardware.runCatapult(false, false, false, false, false);
            hardware.runFlowerRamp(flowerUp, flowerDown, flowerMid);
            shooting = false;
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
        boolean shotRequested = target.commandShoot && (onTarget || shotSegment == segmentIndex);
        if (shotRequested) {
            hardware.runCatapult(target.shoot4, target.shoot3, target.shoot2, target.shoot1, false);
            if (onTarget) {
                shotSegment = segmentIndex;
            }
        } else {
            hardware.runCatapult(false, false, false, false, false);
        }
        boolean shotStarted = target.commandShoot && shotSegment == segmentIndex;
        shooting = shotStarted && hardware.isCatapultRunning();
        boolean shotDone = shotStarted && !shooting;
        holding = !pausing && !shooting
                && segmentIndex == targets.size() - 1
                && (onTarget || shotDone)
                && !(target.commandShoot && !shotStarted);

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

        if (holding || shotStarted) {
            hardware.stopDrive();
        } else {
            hardware.driveFieldCentric(axial, lateral, yaw);
        }
        runLatchedIntake();
        hardware.runFlowerRamp(flowerUp, flowerDown, flowerMid);

        addTelemetry(targets);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (hardware != null) {
            hardware.stopDrive();
            hardware.stopIntake();
            hardware.stopCatapult();
        }
    }

    /**
     * A latched collect runs forward, then reverses for {@link #INTAKE_REVERSE_SECONDS}.
     * Eject and off pass through with no pulse.
     */
    private void runLatchedIntake() {
        boolean collect = intakeIn && !intakeOut;
        if (!collect || INTAKE_REVERSE_SECONDS <= 0.0) {
            intakeReversing = false;
            intakePulseNanos = 0L;
            hardware.runIntake(intakeIn, intakeOut);
            return;
        }
        long now = System.nanoTime();
        if (intakePulseNanos == 0L) {
            intakePulseNanos = now;
        }
        double elapsed = (now - intakePulseNanos) / 1.0e9;
        double phase = intakeReversing ? INTAKE_REVERSE_SECONDS : INTAKE_FORWARD_SECONDS;
        if (elapsed >= Math.max(phase, 0.0)) {
            intakeReversing = !intakeReversing;
            intakePulseNanos = now;
        }
        hardware.runIntake(!intakeReversing, intakeReversing);
    }

    private Target selectTarget(List<Target> targets, double xInches, double yInches, double headingRadians) {
        if (targets.isEmpty()) {
            segmentIndex = 0;
            pauseSegment = -1;
            pauseElapsedSeconds = 0.0;
            intakeIn = false;
            intakeOut = false;
            flowerUp = false;
            flowerDown = false;
            flowerMid = false;
            shotSegment = -1;
            return null;
        }
        if (segmentIndex < 0 || segmentIndex >= targets.size()) {
            segmentIndex = Math.max(0, Math.min(segmentIndex, targets.size() - 1));
            pauseSegment = -1;
        }
        while (segmentIndex < targets.size() - 1
                && finishedSegment(targets.get(segmentIndex), xInches, yInches, headingRadians)) {
            latchIntake(targets.get(segmentIndex));
            latchFlower(targets.get(segmentIndex));
            pauseSegment = -1;
            segmentIndex++;
        }
        latchIntake(targets.get(segmentIndex));
        latchFlower(targets.get(segmentIndex));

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
     * only after it has also held for its full time. A shot is finished after
     * its stroke and return, even if the catapult shoves the pose outside the
     * tolerance. The pause clock starts the first time the pose is inside the
     * tolerances and keeps running if the robot drifts, so pinpoint noise
     * cannot restart the wait.
     */
    private boolean finishedSegment(Target target, double xInches, double yInches, double headingRadians) {
        if (target.commandShoot) {
            return shotSegment == segmentIndex && !hardware.isCatapultRunning();
        }
        if (!withinTolerance(target, xInches, yInches, headingRadians)) {
            return false;
        }
        if (target.pauseSeconds <= 0.0) {
            return true;
        }
        return runningPauseSeconds(segmentIndex) >= target.pauseSeconds;
    }

    /** An intake step replaces the latched command. Motion steps leave it alone. */
    private void latchIntake(Target target) {
        if (!target.commandIntake) {
            return;
        }
        intakeIn = target.intakeIn;
        intakeOut = target.intakeOut;
    }

    /** A flower step replaces the latched ramp command. Motion steps leave it alone. */
    private void latchFlower(Target target) {
        if (!target.commandFlower) {
            return;
        }
        flowerUp = target.flowerUp;
        flowerDown = target.flowerDown;
        flowerMid = target.flowerMid;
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
        }
        String state = calibrating ? "CALIBRATING"
                : holding ? "HOLDING"
                : pausing ? "PAUSING"
                : shooting ? "SHOOTING"
                : "DRIVING";
        telemetry.addData("State", state);
        telemetry.addData("Pose (in)", "X %.2f Y %.2f H %.1f deg",
                hardware.getX(DistanceUnit.INCH),
                hardware.getY(DistanceUnit.INCH),
                hardware.getHeading(AngleUnit.DEGREES));
        telemetry.addData("Command", "axial %.2f lateral %.2f yaw %.2f", axial, lateral, yaw);
        String intake = calibrating ? "off"
                : intakeReversing ? "unjam"
                : intakeOut ? "out"
                : intakeIn ? "in"
                : "off";
        telemetry.addData("Intake", intake);
        boolean flowerDownCommand = flowerDown && !(flowerUp && flowerMid);
        String flower = flowerDownCommand ? "down" : flowerUp ? "up" : flowerMid ? "mid" : "hold";
        telemetry.addData("Flower", flower);
        hardware.addMechanismTelemetry(telemetry);
        hardware.addDriveTelemetry(telemetry);
    }

    /**
     * One straight line, one line that also rotates the robot, one turn in
     * place, one timed hold, one intake command, one catapult shot, or one
     * flower-ramp command, chained from the end of the previous path.
     * Distances are inches. {@code travelDegrees} chooses the direction of
     * travel. {@code turnDegrees} chooses how far the robot rotates. Both are
     * clockwise-positive. Pause time is seconds.
     */
    private static final class PathBuilder {
        private final List<Segment> segments = new ArrayList<>();

        /**
         * Drive straight. The robot does not rotate. {@code travelDegrees} is
         * the direction of travel from the current path heading: 0 is forward,
         * 90 is right, and 180 is back. A later {@code turn} changes the
         * heading those angles are measured from.
         */
        PathBuilder linear(double inches, double travelDegrees) {
            segments.add(Segment.linear(inches, travelDegrees));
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
            segments.add(Segment.move(inches, travelDegrees, turnDegrees));
            return this;
        }

        /**
         * Rotate in place. {@code turnDegrees} is positive clockwise. The turn
         * takes the short way, so keep this inside 180 degrees.
         */
        PathBuilder turn(double turnDegrees) {
            segments.add(Segment.turn(turnDegrees));
            return this;
        }

        /**
         * Hold the pose at the end of the previous path for this many seconds,
         * then continue. The clock starts once the robot is inside the position
         * and heading tolerances. Zero or less adds no wait.
         */
        PathBuilder pause(double seconds) {
            segments.add(Segment.pause(seconds));
            return this;
        }

        /**
         * Collect, eject, or stop from here through the rest of the route.
         * Both arguments true ejects, matching {@link Hardware#runIntake}.
         * The intake keeps that command until a later {@code intake} call.
         */
        PathBuilder intake(boolean intakeIn, boolean intakeOut) {
            segments.add(Segment.intake(intakeIn, intakeOut));
            return this;
        }

        /**
         * Fire one shot at this pose, then continue. Arguments are 4-ball,
         * 3-ball, 2-ball, and 1-ball. The first true wins, matching
         * {@link Hardware#runCatapult}. The route waits until the up stroke
         * and the return finish. The drive stays stopped for that shot.
         */
        PathBuilder shoot(boolean shoot4, boolean shoot3, boolean shoot2, boolean shoot1) {
            segments.add(Segment.shoot(shoot4, shoot3, shoot2, shoot1));
            return this;
        }

        /**
         * Raise, lower, or set the nectar-mid ramp position from here on.
         * Arguments are up, down, and mid. Down wins over up, and up wins
         * over mid, matching {@link Hardware#runFlowerRamp}. The ramps hold
         * that position until a later {@code flower} call. The route does
         * not wait for the servos.
         */
        PathBuilder flower(boolean up, boolean down, boolean mid) {
            segments.add(Segment.flower(up, down, mid));
            return this;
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
                        segment.kind == Segment.Kind.INTAKE,
                        segment.intakeIn,
                        segment.intakeOut,
                        segment.kind == Segment.Kind.SHOOT,
                        segment.shoot4,
                        segment.shoot3,
                        segment.shoot2,
                        segment.shoot1,
                        segment.kind == Segment.Kind.FLOWER,
                        segment.flowerUp,
                        segment.flowerDown,
                        segment.flowerMid));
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
        enum Kind { LINEAR, MOVE, YAW, PAUSE, INTAKE, SHOOT, FLOWER }

        final Kind kind;
        final double distanceInches;
        /** Direction of travel, clockwise from the heading at the start of the segment. */
        final double travelDegrees;
        /** How far the robot rotates, positive clockwise. Zero when the heading is held. */
        final double turnDegrees;
        final double pauseSeconds;
        final boolean intakeIn;
        final boolean intakeOut;
        final boolean shoot4;
        final boolean shoot3;
        final boolean shoot2;
        final boolean shoot1;
        final boolean flowerUp;
        final boolean flowerDown;
        final boolean flowerMid;

        static Segment linear(double inches, double travelDegrees) {
            return motion(Kind.LINEAR, inches, travelDegrees, 0.0, 0.0);
        }

        static Segment move(double inches, double travelDegrees, double turnDegrees) {
            return motion(Kind.MOVE, inches, travelDegrees, turnDegrees, 0.0);
        }

        static Segment turn(double turnDegrees) {
            return motion(Kind.YAW, 0.0, 0.0, turnDegrees, 0.0);
        }

        static Segment pause(double seconds) {
            return motion(Kind.PAUSE, 0.0, 0.0, 0.0, Math.max(0.0, seconds));
        }

        private static Segment motion(Kind kind, double inches, double travelDegrees, double turnDegrees, double pauseSeconds) {
            return new Segment(kind, inches, travelDegrees, turnDegrees, pauseSeconds,
                    false, false, false, false, false, false,
                    false, false, false);
        }

        static Segment intake(boolean intakeIn, boolean intakeOut) {
            return new Segment(Kind.INTAKE, 0.0, 0.0, 0.0, 0.0,
                    intakeIn, intakeOut, false, false, false, false,
                    false, false, false);
        }

        static Segment shoot(boolean shoot4, boolean shoot3, boolean shoot2, boolean shoot1) {
            return new Segment(Kind.SHOOT, 0.0, 0.0, 0.0, 0.0,
                    false, false, shoot4, shoot3, shoot2, shoot1,
                    false, false, false);
        }

        static Segment flower(boolean up, boolean down, boolean mid) {
            return new Segment(Kind.FLOWER, 0.0, 0.0, 0.0, 0.0,
                    false, false, false, false, false, false,
                    up, down, mid);
        }

        private Segment(Kind kind, double distanceInches, double travelDegrees, double turnDegrees,
                        double pauseSeconds, boolean intakeIn, boolean intakeOut,
                        boolean shoot4, boolean shoot3, boolean shoot2, boolean shoot1,
                        boolean flowerUp, boolean flowerDown, boolean flowerMid) {
            this.kind = kind;
            this.distanceInches = distanceInches;
            this.travelDegrees = travelDegrees;
            this.turnDegrees = turnDegrees;
            this.pauseSeconds = pauseSeconds;
            this.intakeIn = intakeIn;
            this.intakeOut = intakeOut;
            this.shoot4 = shoot4;
            this.shoot3 = shoot3;
            this.shoot2 = shoot2;
            this.shoot1 = shoot1;
            this.flowerUp = flowerUp;
            this.flowerDown = flowerDown;
            this.flowerMid = flowerMid;
        }

        String description() {
            if (kind == Kind.FLOWER) {
                boolean down = flowerDown && !(flowerUp && flowerMid);
                if (down) {
                    return "flower down";
                }
                if (flowerUp) {
                    return "flower up";
                }
                if (flowerMid) {
                    return "flower mid";
                }
                return "flower hold";
            }
            if (kind == Kind.INTAKE) {
                return intakeOut ? "intake out" : intakeIn ? "intake in" : "intake off";
            }
            if (kind == Kind.SHOOT) {
                if (shoot4) {
                    return "shoot 4";
                }
                if (shoot3) {
                    return "shoot 3";
                }
                if (shoot2) {
                    return "shoot 2";
                }
                if (shoot1) {
                    return "shoot 1";
                }
                return "shoot";
            }
            if (kind == Kind.PAUSE) {
                return String.format("pause %.1f s", pauseSeconds);
            }
            if (kind == Kind.YAW) {
                String direction = turnDegrees >= 0.0 ? "CW" : "CCW";
                return String.format("turn %.1f deg %s", Math.abs(turnDegrees), direction);
            }
            String direction = travelDegrees >= 0.0 ? "CW" : "CCW";
            if (kind == Kind.MOVE) {
                String turn = turnDegrees >= 0.0 ? "CW" : "CCW";
                return String.format("travel %.1f in at %.1f deg %s, turn %.1f deg %s",
                        distanceInches, Math.abs(travelDegrees), direction,
                        Math.abs(turnDegrees), turn);
            }
            return String.format("travel %.1f in at %.1f deg %s",
                    distanceInches, Math.abs(travelDegrees), direction);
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
        final boolean commandIntake;
        final boolean intakeIn;
        final boolean intakeOut;
        final boolean commandShoot;
        final boolean shoot4;
        final boolean shoot3;
        final boolean shoot2;
        final boolean shoot1;
        final boolean commandFlower;
        final boolean flowerUp;
        final boolean flowerDown;
        final boolean flowerMid;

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
               boolean commandIntake,
               boolean intakeIn,
               boolean intakeOut,
               boolean commandShoot,
               boolean shoot4,
               boolean shoot3,
               boolean shoot2,
               boolean shoot1,
               boolean commandFlower,
               boolean flowerUp,
               boolean flowerDown,
               boolean flowerMid) {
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
            this.commandIntake = commandIntake;
            this.intakeIn = intakeIn;
            this.intakeOut = intakeOut;
            this.commandShoot = commandShoot;
            this.shoot4 = shoot4;
            this.shoot3 = shoot3;
            this.shoot2 = shoot2;
            this.shoot1 = shoot1;
            this.commandFlower = commandFlower;
            this.flowerUp = flowerUp;
            this.flowerDown = flowerDown;
            this.flowerMid = flowerMid;
        }
    }
}
