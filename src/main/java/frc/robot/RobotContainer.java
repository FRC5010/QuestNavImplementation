// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RadiansPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.generated.TunerConstants;
import frc.robot.lib.BLine.FlippingUtil;
import frc.robot.lib.BLine.FollowPath;
import frc.robot.lib.BLine.Path;
import frc.robot.pathfinding.NavGrid;
import frc.robot.pathfinding.Pathfinder;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.QuestNavSubsystem;
import frc.robot.subsystems.Utility;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity
    
    private final SendableChooser<Command> autoChooser =
            new SendableChooser<>();

    /* Setting up bindings for necessary control of the swerve drive platform */
    /*
     * Which way is "forward" when driving by hand.
     *  - Real robot: away from the driver's own alliance wall (CTRE's operator perspective,
     *    flipped for red), because that is where the driver stands.
     *  - Simulation: you look at the field view on a screen, so drive relative to the SCREEN on
     *    either alliance: stick forward = up on the field view (+Y), stick right = right (+X).
     *    The sim keyboard arrows in simgui-ds.json are mapped the same way.
     */
    private static final boolean SCREEN_RELATIVE_DRIVING = RobotBase.isSimulation();

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage) // Use open-loop control for drive motors
            // Screen-relative: X/Y are plain field coordinates (blue origin), whatever the alliance.
            .withForwardPerspective(SCREEN_RELATIVE_DRIVING
                ? ForwardPerspectiveValue.BlueAlliance : ForwardPerspectiveValue.OperatorPerspective);
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    /*
     * Logitech Extreme 3D Pro flight stick, on joystick port 1 (the Xbox pad or sim keyboard stays
     * on port 0; both can drive). Axes: 0 = X (left/right), 1 = Y (forward is negative),
     * 2 = twist, 3 = throttle slider. Buttons are numbered on the stick: 1 trigger, 2 thumb,
     * 3-6 on top, 7-12 on the base. The hat switch is POV 0.
     */
    public static final int FLIGHT_STICK_PORT = 1;
    private static final int STICK_THUMB = 2;          // hold to brake (wheels in an X)
    private static final int STICK_RESET_HEADING = 7;  // base button 7: robot's current heading = "forward"
    private final CommandJoystick flightStick = new CommandJoystick(FLIGHT_STICK_PORT);

    /**
     * True when something is plugged into the flight stick port. Reading a joystick that is not
     * there makes WPILib print "not available" warnings every loop, so the stick is only read
     * when connected.
     */
    private static boolean flightStickConnected() {
        return DriverStation.isJoystickConnected(FLIGHT_STICK_PORT);
    }

    /** {@code button}, but false (and not read) while the flight stick is unplugged. */
    private static Trigger stickTrigger(Trigger button) {
        return new Trigger(RobotContainer::flightStickConnected).and(button);
    }

    /**
     * Flight stick top speed from the throttle slider: full "+" (slider forward, reads -1) is
     * 100%, full "-" is 25%, so the slider can never stop the robot outright.
     */
    private double flightStickSpeedScale() {
        double sliderForward = (1.0 - flightStick.getThrottle()) / 2.0; // 0 at "-", 1 at "+"
        return 0.25 + 0.75 * sliderForward;
    }

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    public final QuestNavSubsystem questNavSubsystem = new QuestNavSubsystem(drivetrain);

    /** Auto chooser with one entry per BLine path file, plus the original drive-forward auto. */
    public final BLineAutos autos;

    private void configureAutos() {
        autoChooser.setDefaultOption(
            "Do Nothing",
            Commands.none()
        );

        autoChooser.addOption(
            "driveForwardAuto",
            driveForwardAuto()
        );

        SmartDashboard.putData("Auto Chooser", autoChooser);
    }

    public RobotContainer() {
        configureBindings();
        configureAutos();
        publishDashboardDriveTarget();

        // Two builders, because BLine resets the robot's pose at the start of EVERY path built
        // with withPoseReset (see the "Multi-step autos" notes above twoStepExampleAuto).
        //   firstPathBuilder: for the first path of an auto. Resets the pose to the path's start,
        //                     which is where we placed the robot on the field.
        //   laterPathBuilder: for every path after that. Never resets the pose.
        FollowPath.Builder firstPathBuilder = newPathBuilder().withPoseReset(drivetrain::resetPose);
        FollowPath.Builder laterPathBuilder = newPathBuilder();

        // One chooser entry per path file (each built with firstPathBuilder) ...
        autos = new BLineAutos(firstPathBuilder, driveForwardAuto(), drivetrain::getPose);
        // ... plus the hand-built multi-step autos.
        autos.add(TWO_STEP_EXAMPLE_AUTO, twoStepExampleAuto(firstPathBuilder, laterPathBuilder));
        autos.add(AUTO_A, autoA(firstPathBuilder, laterPathBuilder));
    }

    /**
     * A path-following builder with our controller gains, but no pose reset. Each call makes a new
     * builder so adding withPoseReset to one does not change the other.
     */
    private FollowPath.Builder newPathBuilder() {
        return newPathBuilder(true);
    }

    /**
     * @param flipForRed true for paths drawn for blue (BLine flips them for red). False for paths
     *                   already in real field coordinates, like pathfinding routes.
     */
    private FollowPath.Builder newPathBuilder(boolean flipForRed) {
        FollowPath.Builder builder = new FollowPath.Builder(
            drivetrain,
            drivetrain::getPose,
            drivetrain::getRobotRelativeSpeeds,
            drivetrain::driveRobotRelative,
            new PIDController(2.0, 0.0, 0.0), // translation
            // Rotation: P-only stops where its output drops below drive friction. 1.0 stalled ~7 deg short
            // in sim and 3.0 ~2.01 deg short (2025-l-shape), outside the 2 deg end tolerance, so autos never ended.
            new PIDController(5.0, 0.0, 0.0),
            new PIDController(0.2, 0.0, 0.0)  // cross-track
        ).withTRatioBasedTranslationHandoffs(true);
        return flipForRed ? builder.withDefaultShouldFlip() : builder.withShouldFlip(() -> false);
    }

    /** Chooser name of {@link #twoStepExampleAuto}. */
    public static final String TWO_STEP_EXAMPLE_AUTO = "2025 Two-Step Example";

    /*
     * Multi-step autos: how to make the robot wait for an action
     * -----------------------------------------------------------
     * 1. A BLine path never stops partway. Waypoints in the middle of a path are pass-through:
     *    the robot rounds the corner and keeps going. It only stops at the LAST point of a path.
     *
     * 2. So if the robot must stop and do something (score, pick up), END the path there.
     *    Then put the action and the next path after it in a Commands.sequence, as below.
     *    The sequence runs one step at a time: a step starts only when the one before it ends.
     *
     * 3. The action decides how long the robot waits. Make it END when the job is really done
     *    (a sensor sees the piece is gone, the elevator is at height), not after a guessed time.
     *    A fixed wait is too long on a fresh battery and too short on a tired one.
     *    Always add .withTimeout(seconds): if a sensor never reports, the auto skips one step
     *    instead of sitting at the reef until the end of the match.
     *
     * 4. Things that should run DURING the drive (intake, spinning up a shooter): run them
     *    alongside the path, for example
     *        laterPathBuilder.build(path).deadlineFor(intake.run())
     *    The path is the "deadline": the intake runs while the robot drives and is stopped when
     *    the path ends.
     *    BLine event triggers (FollowPath.registerEventTrigger) can also start a command at a
     *    point along a path, but BLine only schedules it and keeps driving. That command is not
     *    part of the auto: nothing waits for it, it is NOT stopped when the path or the auto ends,
     *    and it can fight the auto for a subsystem. Never use a trigger for something the next
     *    step depends on.
     *
     * 5. The pose-reset trap. Only the FIRST path may use firstPathBuilder. If a later path reset
     *    the pose, the robot would "teleport" its estimate to that path's start (position only;
     *    BLine keeps the current heading), wherever it really is, and every error from earlier
     *    paths would be hidden. In simulation it is worse: a pose
     *    reset also moves the simulated robot, so a wrong auto would still look perfect.
     *
     * 6. Each path should start where the previous one ended. The next path starts from wherever
     *    the robot really is, so a gap shows up as a sharp correction at the start of the path.
     *    Build the paths in the BLine GUI by continuing from the end point.
     */

    /**
     * Example multi-step auto: drive to the reef, "score", then back out. Copy this pattern for
     * real autos. Blue side; BLine flips both paths for red.
     */
    private Command twoStepExampleAuto(FollowPath.Builder firstPathBuilder, FollowPath.Builder laterPathBuilder) {
        return Commands.sequence(
            // Step 1: first path of the auto, so it resets the pose to its start.
            // Ends stopped in front of reef face tag 21 at (5.9, 4.021).
            firstPathBuilder.build(new Path("2025-start-to-reef-face")),

            // Step 2: the action. The robot is stopped at the reef while this runs.
            // On a real robot this is the scoring command, ending on a sensor, with a timeout:
            //     scorer.score().until(() -> !scorer.hasCoral()).withTimeout(1.5)
            // This sandbox has no mechanisms, so a fixed 1 s wait stands in for scoring.
            Commands.waitSeconds(1.0).withName("Score (stand-in)"),

            // Step 3: a later path, so it does NOT reset the pose. It starts at (5.9, 4.021),
            // exactly where step 1 ended.
            laterPathBuilder.build(new Path("2025-reef-face-back-out"))
        ).withName(TWO_STEP_EXAMPLE_AUTO);
    }

    /** Chooser name of {@link #autoA}; matches the "Auto A" path group in the BLine GUI. */
    public static final String AUTO_A = "Auto A";

    /** Paths of {@link #autoA}, in the order they are driven. */
    public static final List<String> AUTO_A_PATHS =
        List.of("Start to F", "F to Right Station", "Station To C", "C to Station");

    /**
     * Auto A: score on reef branch F, get a coral at the right coral station, score on branch C,
     * then go back to the right coral station for the next coral. Blue side; BLine flips for red.
     *
     * <p>This sandbox has no mechanisms, so short fixed waits stand in for scoring and intaking.
     * On a real robot, replace each with the mechanism command that ends on a sensor, plus a
     * timeout (see note 3 above).
     */
    private Command autoA(FollowPath.Builder firstPathBuilder, FollowPath.Builder laterPathBuilder) {
        return Commands.sequence(
            // First path of the auto: resets the pose to its start (7.32, 2.71).
            firstPathBuilder.build(new Path("Start to F")),
            Commands.waitSeconds(0.5).withName("Score F (stand-in)"),

            laterPathBuilder.build(new Path("F to Right Station")),
            Commands.waitSeconds(0.5).withName("Intake at station (stand-in)"),

            laterPathBuilder.build(new Path("Station To C")),
            Commands.waitSeconds(0.5).withName("Score C (stand-in)"),

            // Ends at the station, ready to pick up the next coral when teleop starts.
            laterPathBuilder.build(new Path("C to Station"))
        ).withName(AUTO_A);
    }

    /*
     * Drive to a point (teleop)
     * -------------------------
     * Hold a D-pad button and the robot drives itself to a pose; let go and the joystick drives
     * again (the drive-to command is cancelled and the default drive command comes back).
     *
     * It is a one-waypoint BLine path, made new every time the button is pressed. FollowPath
     * always drives from wherever the robot is now, so the one waypoint is all it needs.
     * It is built with newPathBuilder(), which has NO pose reset: a reset here would teleport the
     * pose estimate to the target. Poses are blue-side; BLine flips them for red like any path.
     */

    /** Scoring pose at reef branch F: the end of "Start to F". */
    public static final Pose2d REEF_F_POSE = new Pose2d(5.28299, 3.03049, new Rotation2d(2.14305));
    /** Pickup pose at the right coral station: the end of "F to Right Station". */
    public static final Pose2d RIGHT_STATION_POSE = new Pose2d(1.75276, 1.13061, new Rotation2d(-2.39131));

    /**
     * Line-up point 1 m straight out from reef F (back along the robot's heading at F). Driving
     * through it first makes the robot come in square to the reef face instead of from the side.
     */
    public static final Translation2d REEF_F_LINEUP = REEF_F_POSE
        .transformBy(new Transform2d(-1.0, 0.0, Rotation2d.kZero)).getTranslation();

    private static final String DRIVE_TARGET_KEY = "DriveTo/";

    /** Pose typed on the dashboard under DriveTo/ (X and Y in meters, heading in degrees). */
    static Pose2d dashboardDriveTarget() {
        return new Pose2d(
            SmartDashboard.getNumber(DRIVE_TARGET_KEY + "X", 3.0),
            SmartDashboard.getNumber(DRIVE_TARGET_KEY + "Y", 4.0),
            Rotation2d.fromDegrees(SmartDashboard.getNumber(DRIVE_TARGET_KEY + "Deg", 0.0)));
    }

    private static void publishDashboardDriveTarget() {
        Pose2d target = dashboardDriveTarget();
        SmartDashboard.putNumber(DRIVE_TARGET_KEY + "X", target.getX());
        SmartDashboard.putNumber(DRIVE_TARGET_KEY + "Y", target.getY());
        SmartDashboard.putNumber(DRIVE_TARGET_KEY + "Deg", target.getRotation().getDegrees());
    }

    /**
     * Drives to {@code target} (read when the command starts) and ends there, within the path end
     * tolerances in config.json. Public so tests and autos can use it.
     */
    public Command driveToPose(Supplier<Pose2d> target, String name) {
        return Commands.defer(
            () -> newPathBuilder().build(new Path(new Path.Waypoint(target.get()))),
            Set.of(drivetrain)
        ).withName(name);
    }

    /**
     * Drives through each point in {@code via} (pass-through: the robot rounds it and keeps going,
     * see note 1 above twoStepExampleAuto) and stops at {@code target}. The heading turns smoothly
     * from the current one to the target's over the whole drive.
     *
     * <p>To STOP at a point first (for example to wait for something), chain two commands
     * instead: {@code driveToPose(a).andThen(driveToPose(b))}.
     */
    public Command driveToPoseVia(List<Translation2d> via, Supplier<Pose2d> target, String name) {
        return Commands.defer(() -> {
            List<Path.PathElement> elements = new ArrayList<>();
            for (Translation2d point : via) {
                elements.add(new Path.TranslationTarget(point));
            }
            elements.add(new Path.Waypoint(target.get()));
            return newPathBuilder().build(new Path(elements));
        }, Set.of(drivetrain)).withName(name);
    }

    /*
     * Pathfinding drive-to
     * --------------------
     * Like driveToPose, but goes AROUND the reef, barge and walls instead of straight through.
     * The obstacles come from deploy/pathplanner/navgrid.json (PathPlanner's file format, read by
     * our own planner in frc.robot.pathfinding; the PathPlanner library is not used). Edit it in
     * the PathPlanner app, or regenerate it with tools/make_navgrid_2025.py.
     *
     * On a button press: plan a route from the robot to the line-up point (A*, a few ms), turn
     * its corners into pass-through points, then drive line-up -> target straight in, as one
     * BLine path. Planning happens once per press; during the drive BLine just follows the path.
     */

    /** Obstacle map and planner, loaded once at startup. */
    public final Pathfinder pathfinder = new Pathfinder(NavGrid.loadDefault());

    /**
     * Drives to {@code blueTarget} around obstacles. Poses are blue-side; for red they are flipped
     * here, before planning, because the route must be planned on the real field.
     *
     * @param blueLineup optional point to come in through (straight in from there to the target),
     *                   for example {@link #REEF_F_LINEUP}. Without it the route goes to the
     *                   target directly, still around obstacles.
     */
    public Command pathfindToPose(Supplier<Pose2d> blueTarget, Optional<Translation2d> blueLineup, String name) {
        return Commands.defer(() -> {
            boolean red = DriverStation.getAlliance().map(a -> a == Alliance.Red).orElse(false);
            Pose2d target = red ? FlippingUtil.flipFieldPose(blueTarget.get()) : blueTarget.get();
            Optional<Translation2d> lineup = blueLineup.map(p -> red ? FlippingUtil.flipFieldPosition(p) : p);

            Translation2d start = drivetrain.getPose().getTranslation();
            Translation2d approach = lineup.orElse(target.getTranslation());
            Optional<List<Translation2d>> route = pathfinder.plan(start, approach);
            SmartDashboard.putNumber("Pathfind/PlanMs", pathfinder.lastPlanMillis());
            if (route.isEmpty()) {
                SmartDashboard.putString("Pathfind/Status", "no route to " + approach);
                DriverStation.reportWarning(name + ": no route from " + start + " to " + approach, false);
                return Commands.none();
            }
            SmartDashboard.putString("Pathfind/Status", "route with " + route.get().size() + " points");

            // Every route point but the last is pass-through. The route ends at the approach point:
            // with a line-up, that is pass-through too and the target is the final stop.
            List<Path.PathElement> elements = new ArrayList<>();
            List<Translation2d> points = route.get();
            for (int i = 0; i < points.size() - 1; i++) {
                elements.add(new Path.TranslationTarget(points.get(i)));
            }
            if (lineup.isPresent()) {
                elements.add(new Path.TranslationTarget(lineup.get()));
            }
            elements.add(new Path.Waypoint(target));

            Path path = new Path(elements);
            autos.drawPlannedPath(path);
            // Already in real field coordinates: no red flip. No pose reset either.
            return newPathBuilder(false).build(path);
        }, Set.of(drivetrain)).withName(name);
    }

    /** Call every robot loop to keep the sim/AdvantageScope field view up to date. */
    public void periodic() {
        autos.periodic();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        // Both controllers drive at once: their inputs are added (each is zero when not touched or
        // not plugged in), so either one works on its own.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() -> {
                double vx = Utility.controllerDeadband(-joystick.getLeftY(), 0.07); // Drive forward with negative Y (forward)
                double vy = Utility.controllerDeadband(-joystick.getLeftX(), 0.2); // Drive left with negative X (left)
                double omega = Utility.controllerDeadband(-joystick.getRightX(), 0.07); // Counterclockwise with negative X (left)
                if (flightStickConnected()) {
                    double speedScale = flightStickSpeedScale();
                    double stickForward = Utility.controllerDeadband(-flightStick.getY(), 0.07) * speedScale;
                    double stickRight = Utility.controllerDeadband(flightStick.getX(), 0.1) * speedScale;
                    if (SCREEN_RELATIVE_DRIVING) {
                        vx += stickRight;    // right on screen = +X
                        vy += stickForward;  // up on screen = +Y
                    } else {
                        vx += stickForward;  // away from the driver
                        vy -= stickRight;    // +Y is the driver's left
                    }
                    // Twist left (counterclockwise) reads negative. Twist rests a bit off center, so a bigger deadband.
                    omega += Utility.controllerDeadband(-flightStick.getTwist(), 0.2) * speedScale;
                }
                return drive.withVelocityX(MathUtil.clamp(vx, -1, 1) * MaxSpeed)
                    .withVelocityY(MathUtil.clamp(vy, -1, 1) * MaxSpeed)
                    .withRotationalRate(MathUtil.clamp(omega, -1, 1) * MaxAngularRate);
            })
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().or(stickTrigger(flightStick.button(STICK_THUMB))).whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-joystick.getLeftY(), -joystick.getLeftX()))
        ));
        joystick.rightBumper().whileTrue(questNavSubsystem.determineOffsetToRobotCenter(drivetrain));

        // Drive to a point on the field while the D-pad is held. Let go to get manual control back.
        // Up/down/right go around obstacles (pathfinding); left is the old straight line, for comparison.
        // The flight stick's hat switch does the same as the D-pad.
        joystick.povUp().or(stickTrigger(flightStick.povUp())).whileTrue(
            pathfindToPose(() -> REEF_F_POSE, Optional.of(REEF_F_LINEUP), "Pathfind to reef F"));
        joystick.povDown().or(stickTrigger(flightStick.povDown())).whileTrue(
            pathfindToPose(() -> RIGHT_STATION_POSE, Optional.empty(), "Pathfind to right station"));
        joystick.povRight().or(stickTrigger(flightStick.povRight())).whileTrue(
            pathfindToPose(RobotContainer::dashboardDriveTarget, Optional.empty(), "Pathfind to dashboard target"));
        joystick.povLeft().or(stickTrigger(flightStick.povLeft())).whileTrue(
            driveToPose(() -> REEF_F_POSE, "Straight line to reef F (no pathfinding)"));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press (flight stick: base button 7).
        joystick.leftBumper().or(stickTrigger(flightStick.button(STICK_RESET_HEADING)))
            .onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        return autos.getSelected();
    }

    private Command driveForwardAuto() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }

}
