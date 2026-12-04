package frc.robot.pathfinding;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.RobotContainer;

/**
 * Planner checks on the real deploy navgrid (2025 field). No robot simulation: these are fast.
 * "Clear" below means every straight leg of the route stays in free cells.
 */
class PathfinderTest {
    private static final Translation2d REEF_CENTER = new Translation2d(4.4895, 4.021);

    private static NavGrid grid;
    private static Pathfinder pathfinder;

    @BeforeAll
    static void load() {
        grid = NavGrid.loadDefault();
        pathfinder = new Pathfinder(grid);
    }

    /** Asserts each leg from {@code from} through the route is clear, skipping the first {@code skipFirst} legs. */
    private static void assertClear(Translation2d from, List<Translation2d> route, int skipFirst, int skipLast) {
        List<Translation2d> all = new ArrayList<>();
        all.add(from);
        all.addAll(route);
        for (int i = skipFirst; i < all.size() - 1 - skipLast; i++) {
            assertTrue(grid.lineOfSight(all.get(i), all.get(i + 1)),
                    "leg " + all.get(i) + " -> " + all.get(i + 1) + " crosses an obstacle; route " + route);
        }
    }

    @Test
    void gridMatchesThe2025Field() {
        assertEquals(17.548, grid.cols() * grid.nodeSize(), grid.nodeSize());
        assertEquals(8.042, grid.rows() * grid.nodeSize(), grid.nodeSize());
        assertFalse(grid.isFree(REEF_CENTER), "reef must be blocked");
        assertFalse(grid.isFree(new Translation2d(8.774, 4.0)), "barge must be blocked");
        assertTrue(grid.isFree(RobotContainer.REEF_F_LINEUP), "F line-up point must be free");
        assertTrue(grid.isFree(RobotContainer.RIGHT_STATION_POSE.getTranslation()), "station pickup must be free");
    }

    @Test
    void clearLineIsJustTheGoal() {
        Translation2d start = new Translation2d(2.0, 6.5);
        Translation2d goal = new Translation2d(3.0, 7.0);
        assertEquals(List.of(goal), pathfinder.plan(start, goal).orElseThrow());
    }

    @Test
    void goesAroundTheReefFromTheOppositeSide() {
        Translation2d start = new Translation2d(3.0, 5.6);
        Translation2d goal = RobotContainer.REEF_F_LINEUP;
        assertFalse(grid.lineOfSight(start, goal), "test needs the straight line to hit the reef");

        List<Translation2d> route = pathfinder.plan(start, goal).orElseThrow();

        assertEquals(goal, route.get(route.size() - 1));
        assertTrue(route.size() >= 2, "should need at least one corner: " + route);
        assertTrue(route.size() <= 5, "string pulling should leave only a few corners: " + route);
        assertClear(start, route, 0, 0);
    }

    @Test
    void backsOutWhenStartingAgainstTheReef() {
        Translation2d start = RobotContainer.REEF_F_POSE.getTranslation();
        Translation2d goal = RobotContainer.RIGHT_STATION_POSE.getTranslation();
        assertFalse(grid.isFree(start), "scoring pose touches the reef, so it is inside the grown obstacle");

        List<Translation2d> route = pathfinder.plan(start, goal).orElseThrow();

        assertTrue(grid.isFree(route.get(0)), "first point must be out of the obstacle");
        assertTrue(route.get(0).getDistance(start) < 0.6, "should back out a short way, went to " + route.get(0));
        assertEquals(goal, route.get(route.size() - 1));
        assertClear(start, route, 1, 0);
    }

    @Test
    void endsWithStraightInWhenGoalTouchesAnObstacle() {
        Translation2d start = new Translation2d(2.0, 6.5);
        Translation2d goal = RobotContainer.REEF_F_POSE.getTranslation();

        List<Translation2d> route = pathfinder.plan(start, goal).orElseThrow();

        assertEquals(goal, route.get(route.size() - 1));
        assertTrue(grid.isFree(route.get(route.size() - 2)), "the straight-in leg must start from a free cell");
        assertClear(start, route, 0, 1);
    }

    @Test
    void randomRoutesAreClearAndFast() {
        Random random = new Random(5010);
        List<Translation2d> free = new ArrayList<>();
        for (int cell = 0; cell < grid.cellCount(); cell++) {
            if (!grid.isBlocked(cell)) {
                free.add(grid.centerOf(cell));
            }
        }
        // Warm up the JIT so timing reflects a running robot, not class loading.
        for (int i = 0; i < 50; i++) {
            pathfinder.plan(free.get(random.nextInt(free.size())), free.get(random.nextInt(free.size())));
        }

        double worstMs = 0;
        for (int i = 0; i < 300; i++) {
            Translation2d start = free.get(random.nextInt(free.size()));
            Translation2d goal = free.get(random.nextInt(free.size()));
            List<Translation2d> route = pathfinder.plan(start, goal).orElseThrow(
                    () -> new AssertionError("no route " + start + " -> " + goal));
            worstMs = Math.max(worstMs, pathfinder.lastPlanMillis());
            assertEquals(goal, route.get(route.size() - 1));
            assertClear(start, route, 0, 0);
        }
        System.out.printf("Pathfinder worst plan time on this computer: %.2f ms%n", worstMs);
        // Generous: a roboRIO is several times slower than a desktop. This catches a planner that
        // got accidentally slow, not a precise roboRIO budget (measure that on the robot).
        assertTrue(worstMs < 10.0, "planning took " + worstMs + " ms");
    }
}
