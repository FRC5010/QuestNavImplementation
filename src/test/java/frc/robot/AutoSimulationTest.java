package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.MethodSource;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.lib.BLine.Path;
import frc.robot.subsystems.QuestNavSim;

/**
 * Runs each BLine path through the real RobotContainer in HAL + CTRE simulation, the same
 * code path as `./gradlew simulateJava`, and checks the simulated robot ends up at the
 * path's final waypoint. Runs in real time because the CTRE sim loop uses wall-clock time.
 */
class AutoSimulationTest {
    private static final double TIMEOUT_SECONDS = 15.0;
    private static final double LOOP_SECONDS = 0.02;

    private RobotContainer container;

    static List<String> pathNames() {
        return BLineAutos.discoverPathNames();
    }

    @BeforeEach
    void setUp() {
        assertTrue(HAL.initialize(500, 0));
        DriverStationSim.resetData();
        // Blue alliance so the path is not flipped; the flip itself is covered in BLineAutosTest.
        DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
        container = new RobotContainer();
    }

    @AfterEach
    void tearDown() {
        CommandScheduler.getInstance().cancelAll();
        CommandScheduler.getInstance().unregisterAllSubsystems();
        CommandScheduler.getInstance().clearComposedCommands();
        // Release the sim headset's NetworkTables instance: ntcore allows only a few per process,
        // and leaking one per test made later QuestNav tests fail to connect.
        container.questNavSubsystem.getSim().ifPresent(QuestNavSim::close);
        // Release the CTRE devices and sim thread so the next test's drivetrain starts clean.
        container.drivetrain.close();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    /** Mimics picking an auto on the dashboard; TimedRobot calls updateValues() every loop. */
    private static void select(String auto) {
        SmartDashboard.putString("Auto Chooser/selected", auto);
        SmartDashboard.updateValues();
    }

    @Test
    void selectedPathIsDrawnOnTheField() {
        select("1-meter-right");
        container.periodic();
        assertEquals(new Path("1-meter-right").getTranslations().size(), container.autos.overlayPoses().size());

        select("Drive Forward (default)");
        container.periodic();
        assertTrue(container.autos.overlayPoses().isEmpty(), "overlay should clear for a non-path auto");
    }

    @ParameterizedTest(name = "robot finishes {0} at its last waypoint")
    @MethodSource("pathNames")
    void robotReachesEndOfPath(String name) throws InterruptedException {
        Path path = new Path(name);
        List<Translation2d> points = path.getTranslations();
        Translation2d end = points.get(points.size() - 1);
        double tolerance = path.getEndTranslationToleranceMeters();

        Command auto = container.autos.get(name);

        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(auto);

        long deadline = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
        while (CommandScheduler.getInstance().isScheduled(auto) && System.nanoTime() < deadline) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }

        assertTrue(!CommandScheduler.getInstance().isScheduled(auto),
                name + " did not finish within " + TIMEOUT_SECONDS + " s");
        Pose2d finalPose = container.drivetrain.getPose();
        assertEquals(0.0, finalPose.getTranslation().getDistance(end), tolerance + 0.05,
                name + " finished at " + finalPose + " but should end near " + end);
    }

    /**
     * The multi-step example: path, 1 s "score", path. Checks the pose is reset only once (by the
     * first path), so the second path really drives from where the first one stopped, and that
     * the simulated robot (truth, not the estimate) ends where the second path ends.
     */
    @Test
    void twoStepExampleResetsPoseOnceAndEndsAtTheSecondPath() throws InterruptedException {
        List<Pose2d> poseResets = new ArrayList<>();
        container.drivetrain.addPoseResetListener(poseResets::add);
        Command auto = container.autos.get(RobotContainer.TWO_STEP_EXAMPLE_AUTO);

        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(auto);

        long start = System.nanoTime();
        long deadline = start + (long) (TIMEOUT_SECONDS * 1e9);
        while (CommandScheduler.getInstance().isScheduled(auto) && System.nanoTime() < deadline) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }
        double elapsedSeconds = (System.nanoTime() - start) / 1e9;

        assertFalse(CommandScheduler.getInstance().isScheduled(auto),
                "two-step auto did not finish within " + TIMEOUT_SECONDS + " s");
        assertEquals(1, poseResets.size(), "only the first path may reset the pose, resets: " + poseResets);
        assertEquals(new Path("2025-start-to-reef-face").getStartPose().getTranslation(),
                poseResets.get(0).getTranslation(), "the reset should be to the first path's start");
        assertTrue(elapsedSeconds > 1.0, "the 1 s score wait should be part of the auto, took " + elapsedSeconds);

        Path second = new Path("2025-reef-face-back-out");
        List<Translation2d> points = second.getTranslations();
        Translation2d end = points.get(points.size() - 1);
        Pose2d truePose = container.questNavSubsystem.getSim().orElseThrow().getTrueRobotPose();
        assertEquals(0.0, truePose.getTranslation().getDistance(end), second.getEndTranslationToleranceMeters() + 0.05,
                "simulated robot finished at " + truePose + " but should end near " + end);
    }

    /**
     * Teleop drive-to-pose: from an arbitrary spot, the robot drives itself to reef F and stops
     * there, without ever resetting the pose (a reset would hide where the robot really is).
     */
    @Test
    void driveToPoseReachesReefFWithoutResettingPose() throws InterruptedException {
        container.drivetrain.resetPose(new Pose2d(3.0, 6.0, edu.wpi.first.math.geometry.Rotation2d.kZero));
        List<Pose2d> poseResets = new ArrayList<>();
        container.drivetrain.addPoseResetListener(poseResets::add);
        Command driveTo = container.driveToPose(() -> RobotContainer.REEF_F_POSE, "test drive to F");

        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(driveTo);

        long deadline = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
        while (CommandScheduler.getInstance().isScheduled(driveTo) && System.nanoTime() < deadline) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }

        assertFalse(CommandScheduler.getInstance().isScheduled(driveTo),
                "drive-to-pose did not finish within " + TIMEOUT_SECONDS + " s");
        assertTrue(poseResets.isEmpty(), "drive-to-pose must not reset the pose, resets: " + poseResets);
        Pose2d truePose = container.questNavSubsystem.getSim().orElseThrow().getTrueRobotPose();
        assertEquals(0.0, truePose.getTranslation().getDistance(RobotContainer.REEF_F_POSE.getTranslation()), 0.08,
                "simulated robot finished at " + truePose);
        assertEquals(0.0, truePose.getRotation().minus(RobotContainer.REEF_F_POSE.getRotation()).getDegrees(), 3.0,
                "simulated robot heading " + truePose.getRotation());
    }

    /**
     * Drive-to with a line-up point: the robot must pass close to the line-up point (within the
     * handoff radius, where BLine switches to the next target) on its way, then stop at reef F.
     */
    @Test
    void driveToPoseViaPassesLineupThenReachesReefF() throws InterruptedException {
        container.drivetrain.resetPose(new Pose2d(7.5, 1.0, edu.wpi.first.math.geometry.Rotation2d.kZero));
        List<Pose2d> poseResets = new ArrayList<>();
        container.drivetrain.addPoseResetListener(poseResets::add);
        Command driveTo = container.driveToPoseVia(
                List.of(RobotContainer.REEF_F_LINEUP), () -> RobotContainer.REEF_F_POSE, "test via to F");
        var sim = container.questNavSubsystem.getSim().orElseThrow();

        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(driveTo);

        double closestToLineup = Double.MAX_VALUE;
        long deadline = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
        while (CommandScheduler.getInstance().isScheduled(driveTo) && System.nanoTime() < deadline) {
            CommandScheduler.getInstance().run();
            closestToLineup = Math.min(closestToLineup,
                    sim.getTrueRobotPose().getTranslation().getDistance(RobotContainer.REEF_F_LINEUP));
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }

        assertFalse(CommandScheduler.getInstance().isScheduled(driveTo),
                "drive-to-pose via did not finish within " + TIMEOUT_SECONDS + " s");
        assertTrue(poseResets.isEmpty(), "drive-to-pose must not reset the pose, resets: " + poseResets);
        assertTrue(closestToLineup < 0.5, "robot never came near the line-up point, closest " + closestToLineup + " m");
        Pose2d truePose = sim.getTrueRobotPose();
        assertEquals(0.0, truePose.getTranslation().getDistance(RobotContainer.REEF_F_POSE.getTranslation()), 0.08,
                "simulated robot finished at " + truePose);
        assertEquals(0.0, truePose.getRotation().minus(RobotContainer.REEF_F_POSE.getRotation()).getDegrees(), 3.0,
                "simulated robot heading " + truePose.getRotation());
    }

    /**
     * Pathfinding drive-to from the far side of the reef, where a straight line would go through
     * it. On both alliances (red flips the start and target). The simulated robot's center must
     * stay in free navgrid cells until it reaches the line-up point (after that it drives straight
     * in to the reef on purpose), and it must stop at reef F.
     */
    @ParameterizedTest(name = "pathfind to F from behind the reef, red = {0}")
    @org.junit.jupiter.params.provider.ValueSource(booleans = {false, true})
    void pathfindGoesAroundTheReefToF(boolean red) throws InterruptedException {
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        DriverStationSim.notifyNewData();
        Pose2d blueStart = new Pose2d(3.0, 5.6, edu.wpi.first.math.geometry.Rotation2d.kZero);
        Pose2d start = red ? frc.robot.lib.BLine.FlippingUtil.flipFieldPose(blueStart) : blueStart;
        Pose2d target = red ? frc.robot.lib.BLine.FlippingUtil.flipFieldPose(RobotContainer.REEF_F_POSE) : RobotContainer.REEF_F_POSE;
        Translation2d lineup = red
                ? frc.robot.lib.BLine.FlippingUtil.flipFieldPosition(RobotContainer.REEF_F_LINEUP)
                : RobotContainer.REEF_F_LINEUP;
        var grid = container.pathfinder.grid();
        assertFalse(grid.lineOfSight(start.getTranslation(), lineup), "the straight line should hit the reef");

        container.drivetrain.resetPose(start);
        // Teleporting is a test-only move. Let it settle before planning: CTRE applies the reset on
        // its next odometry update, and sim headset frames published before the teleport still
        // arrive for a few loops and pull the estimate back toward the old spot. A jumped estimate
        // at the start makes BLine hand off past the route's corners and cut through the reef.
        for (int i = 0; i < 25; i++) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }
        assertEquals(0.0, container.drivetrain.getPose().getTranslation().getDistance(start.getTranslation()), 0.02,
                "estimate should have settled at the start pose, is " + container.drivetrain.getPose());
        List<Pose2d> poseResets = new ArrayList<>();
        container.drivetrain.addPoseResetListener(poseResets::add);
        Command driveTo = container.pathfindToPose(
                () -> RobotContainer.REEF_F_POSE, java.util.Optional.of(RobotContainer.REEF_F_LINEUP), "test pathfind");
        var sim = container.questNavSubsystem.getSim().orElseThrow();

        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(driveTo);

        boolean reachedLineup = false;
        List<Pose2d> collisions = new ArrayList<>();
        long deadline = System.nanoTime() + (long) (TIMEOUT_SECONDS * 1e9);
        while (CommandScheduler.getInstance().isScheduled(driveTo) && System.nanoTime() < deadline) {
            CommandScheduler.getInstance().run();
            Pose2d truePose = sim.getTrueRobotPose();
            reachedLineup |= truePose.getTranslation().getDistance(lineup) < 0.3;
            if (!reachedLineup && !grid.isFree(truePose.getTranslation())) {
                collisions.add(truePose);
            }
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }
        System.out.printf("Pathfind (red=%b): plan %.2f ms%n", red, container.pathfinder.lastPlanMillis());

        assertFalse(CommandScheduler.getInstance().isScheduled(driveTo),
                "pathfind did not finish within " + TIMEOUT_SECONDS + " s");
        assertTrue(poseResets.isEmpty(), "pathfinding must not reset the pose, resets: " + poseResets);
        assertTrue(collisions.isEmpty(), "robot center entered obstacle cells " + collisions.size()
                + " times before the line-up point, first at " + (collisions.isEmpty() ? null : collisions.get(0)));
        Pose2d truePose = sim.getTrueRobotPose();
        assertEquals(0.0, truePose.getTranslation().getDistance(target.getTranslation()), 0.08,
                "simulated robot finished at " + truePose + " but should end at " + target);
        assertEquals(0.0, truePose.getRotation().minus(target.getRotation()).getDegrees(), 3.0,
                "simulated robot heading " + truePose.getRotation());
    }

    /**
     * Logitech Extreme 3D Pro on port 1 (simulated). In simulation driving is screen-relative, so
     * on either alliance stick forward moves the robot up the field view (+Y) and stick right
     * moves it right (+X). Holding the hat up starts pathfinding to reef F.
     */
    @ParameterizedTest(name = "flight stick drives screen-relative and hat pathfinds, red = {0}")
    @org.junit.jupiter.params.provider.ValueSource(booleans = {false, true})
    void flightStickDrivesAndHatStartsPathfinding(boolean red) throws InterruptedException {
        DriverStationSim.setAllianceStationId(red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
        var stick = new edu.wpi.first.wpilibj.simulation.JoystickSim(RobotContainer.FLIGHT_STICK_PORT);
        stick.setAxisCount(4);
        stick.setButtonCount(12);
        stick.setPOVCount(1);
        stick.setPOV(-1);
        stick.setThrottle(-1.0); // slider at "+": full speed
        stick.setY(-0.5);        // stick half forward
        container.drivetrain.resetPose(new Pose2d(3.0, 2.0, edu.wpi.first.math.geometry.Rotation2d.kZero));

        DriverStationSim.setAutonomous(false);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        for (int i = 0; i < 50; i++) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }
        var sim = container.questNavSubsystem.getSim().orElseThrow();
        Pose2d afterForward = sim.getTrueRobotPose();
        assertTrue(afterForward.getY() > 2.5, "stick forward should drive up the screen (+Y), robot at " + afterForward);
        assertEquals(3.0, afterForward.getX(), 0.1, "stick forward should not drift sideways, robot at " + afterForward);

        stick.setY(0.0);
        stick.setX(0.5); // stick half right
        DriverStationSim.notifyNewData();
        for (int i = 0; i < 50; i++) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }
        Pose2d afterRight = sim.getTrueRobotPose();
        assertTrue(afterRight.getX() > afterForward.getX() + 0.4, "stick right should drive right (+X), robot at " + afterRight);

        stick.setX(0.0);
        stick.setPOV(0); // hat up
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().run();
        Command running = container.drivetrain.getCurrentCommand();
        assertEquals("Pathfind to reef F", running == null ? null : running.getName());

        stick.setPOV(-1); // let go: back to manual driving
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().run();
        assertFalse(CommandScheduler.getInstance().isScheduled(running), "releasing the hat should cancel pathfinding");
    }

    /**
     * Auto A, the four-path auto from the "Auto A" path group: must reset the pose only once,
     * finish inside the 15 s autonomous period, and leave the simulated robot at the end of the
     * last path.
     */
    @Test
    void autoAFinishesInAutoPeriodAtTheStation() throws InterruptedException {
        List<Pose2d> poseResets = new ArrayList<>();
        container.drivetrain.addPoseResetListener(poseResets::add);
        Command auto = container.autos.get(RobotContainer.AUTO_A);

        DriverStationSim.setAutonomous(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().schedule(auto);

        long start = System.nanoTime();
        long deadline = start + (long) (2 * TIMEOUT_SECONDS * 1e9);
        while (CommandScheduler.getInstance().isScheduled(auto) && System.nanoTime() < deadline) {
            CommandScheduler.getInstance().run();
            Thread.sleep((long) (LOOP_SECONDS * 1000));
        }
        double elapsedSeconds = (System.nanoTime() - start) / 1e9;
        System.out.printf("Auto A took %.2f s%n", elapsedSeconds);

        assertFalse(CommandScheduler.getInstance().isScheduled(auto),
                "Auto A did not finish within " + 2 * TIMEOUT_SECONDS + " s");
        assertTrue(elapsedSeconds < 15.0, "Auto A must fit in the 15 s autonomous period, took " + elapsedSeconds);
        assertEquals(1, poseResets.size(), "only the first path may reset the pose, resets: " + poseResets);

        Path last = new Path(RobotContainer.AUTO_A_PATHS.get(RobotContainer.AUTO_A_PATHS.size() - 1));
        List<Translation2d> points = last.getTranslations();
        Translation2d end = points.get(points.size() - 1);
        Pose2d truePose = container.questNavSubsystem.getSim().orElseThrow().getTrueRobotPose();
        assertEquals(0.0, truePose.getTranslation().getDistance(end), last.getEndTranslationToleranceMeters() + 0.05,
                "simulated robot finished at " + truePose + " but should end near " + end);
    }
}
