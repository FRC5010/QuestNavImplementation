package frc.robot.pathfinding;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Optional;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * Finds a route around the obstacles in a {@link NavGrid}, as a short list of corner points for
 * BLine to drive through.
 *
 * <p>How it works:
 * <ol>
 *   <li>If the straight line is clear, the answer is just the goal (no search at all).</li>
 *   <li>Otherwise A* searches the grid (8 directions, never squeezing diagonally between two
 *       blocked cells), from the robot's cell to the goal's cell.</li>
 *   <li>The cell-by-cell route is simplified ("string pulling"): from each corner, jump to the
 *       furthest later point still in straight-line view. A few corners remain.</li>
 * </ol>
 *
 * <p>If the robot starts inside a blocked cell (for example pressed against the reef after
 * scoring), the route first backs out to the nearest free cell. If the goal is inside a blocked
 * cell (a scoring pose touching the reef), the route ends with a straight drive in from the
 * nearest free cell. Those two short legs are the only ones not checked against the grid.
 *
 * <p>Speed: planning runs once per button press. All working arrays are allocated here, once,
 * and reused, so planning creates almost no garbage (garbage collection pauses are what make a
 * roboRIO stutter). Not thread-safe: use from the robot thread only.
 */
public final class Pathfinder {
    private static final double SQRT2 = Math.sqrt(2);
    // 8 neighbours: dx, dy.
    private static final int[] DX = {1, -1, 0, 0, 1, 1, -1, -1};
    private static final int[] DY = {0, 0, 1, -1, 1, -1, 1, -1};

    private final NavGrid grid;
    private final int cols;
    private final int rows;

    // A* state, indexed by cell. "visit" stamps avoid clearing the arrays before each search.
    private final double[] gScore;
    private final int[] parent;
    private final int[] seenStamp;
    private final int[] closedStamp;
    private int stamp = 0;

    // Binary min-heap of cells with their f-score. A cell may be in it more than once (an old,
    // worse entry is skipped when popped), so it is sized for every edge.
    private final int[] heapCell;
    private final double[] heapKey;
    private int heapSize;

    // BFS queue for nearestFree.
    private final int[] queue;

    private double lastPlanMillis = 0;

    public Pathfinder(NavGrid grid) {
        this.grid = grid;
        this.cols = grid.cols();
        this.rows = grid.rows();
        int n = grid.cellCount();
        gScore = new double[n];
        parent = new int[n];
        seenStamp = new int[n];
        closedStamp = new int[n];
        heapCell = new int[n * 8 + 1];
        heapKey = new double[n * 8 + 1];
        queue = new int[n];
    }

    public NavGrid grid() {
        return grid;
    }

    /** How long the last {@link #plan} call took, in milliseconds. */
    public double lastPlanMillis() {
        return lastPlanMillis;
    }

    /**
     * Route from {@code start} to {@code goal}: the points to drive through, in order, NOT
     * including {@code start}, ending with {@code goal}. Empty if there is no route (for example
     * the goal is walled off, or the start is boxed in).
     */
    public Optional<List<Translation2d>> plan(Translation2d start, Translation2d goal) {
        long t0 = System.nanoTime();
        try {
            return planInternal(start, goal);
        } finally {
            lastPlanMillis = (System.nanoTime() - t0) / 1e6;
        }
    }

    private Optional<List<Translation2d>> planInternal(Translation2d start, Translation2d goal) {
        List<Translation2d> result = new ArrayList<>();

        // Robot inside a blocked cell: back out to the nearest free one first.
        Translation2d from = start;
        if (!grid.isFree(start)) {
            int free = nearestFree(grid.cellOf(start));
            if (free < 0) {
                return Optional.empty();
            }
            from = grid.centerOf(free);
            result.add(from);
        }

        // Goal inside a blocked cell: plan to the nearest free cell, then drive straight in.
        Translation2d to = goal;
        boolean goalBlocked = !grid.isFree(goal);
        if (goalBlocked) {
            int free = nearestFree(grid.cellOf(goal));
            if (free < 0) {
                return Optional.empty();
            }
            to = grid.centerOf(free);
        }

        if (!grid.lineOfSight(from, to)) {
            List<Translation2d> route = aStar(grid.cellOf(from), grid.cellOf(to));
            if (route == null) {
                return Optional.empty();
            }
            // Use the exact points at both ends instead of their cell centers.
            route.set(0, from);
            route.set(route.size() - 1, to);
            List<Translation2d> corners = simplify(route);
            result.addAll(corners.subList(1, corners.size()));
        } else if (from.getDistance(to) > 1e-6) {
            result.add(to);
        }

        if (goalBlocked) {
            result.add(goal);
        }
        if (result.isEmpty()) {
            result.add(goal);
        }
        return Optional.of(result);
    }

    /** String pulling: keep only the points needed to go around corners. */
    private List<Translation2d> simplify(List<Translation2d> route) {
        List<Translation2d> out = new ArrayList<>();
        int anchor = 0;
        out.add(route.get(0));
        while (anchor < route.size() - 1) {
            int next = anchor + 1;
            for (int j = route.size() - 1; j > anchor + 1; j--) {
                if (grid.lineOfSight(route.get(anchor), route.get(j))) {
                    next = j;
                    break;
                }
            }
            out.add(route.get(next));
            anchor = next;
        }
        return out;
    }

    /** Cell-center route from {@code startCell} to {@code goalCell}, or null if unreachable. */
    private List<Translation2d> aStar(int startCell, int goalCell) {
        stamp++;
        heapSize = 0;
        int gx = goalCell % cols;
        int gy = goalCell / cols;

        gScore[startCell] = 0;
        parent[startCell] = -1;
        seenStamp[startCell] = stamp;
        push(startCell, heuristic(startCell % cols, startCell / cols, gx, gy));

        while (heapSize > 0) {
            int cell = pop();
            if (closedStamp[cell] == stamp) {
                continue; // stale duplicate entry
            }
            closedStamp[cell] = stamp;
            if (cell == goalCell) {
                return reconstruct(goalCell);
            }
            int cx = cell % cols;
            int cy = cell / cols;
            for (int k = 0; k < 8; k++) {
                int nx = cx + DX[k];
                int ny = cy + DY[k];
                if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) {
                    continue;
                }
                int n = ny * cols + nx;
                if (grid.isBlocked(n) || closedStamp[n] == stamp) {
                    continue;
                }
                boolean diagonal = DX[k] != 0 && DY[k] != 0;
                // No diagonal squeeze between two blocked cells (the robot would clip both).
                if (diagonal && (grid.isBlocked(cy * cols + nx) || grid.isBlocked(ny * cols + cx))) {
                    continue;
                }
                double tentative = gScore[cell] + (diagonal ? SQRT2 : 1.0);
                if (seenStamp[n] != stamp || tentative < gScore[n]) {
                    seenStamp[n] = stamp;
                    gScore[n] = tentative;
                    parent[n] = cell;
                    push(n, tentative + heuristic(nx, ny, gx, gy));
                }
            }
        }
        return null;
    }

    /** Octile distance: exact cost on an empty 8-direction grid, so A* stays optimal. */
    private static double heuristic(int x, int y, int gx, int gy) {
        int dx = Math.abs(x - gx);
        int dy = Math.abs(y - gy);
        return Math.max(dx, dy) + (SQRT2 - 1) * Math.min(dx, dy);
    }

    private List<Translation2d> reconstruct(int goalCell) {
        List<Translation2d> route = new ArrayList<>();
        for (int c = goalCell; c != -1; c = parent[c]) {
            route.add(grid.centerOf(c));
        }
        Collections.reverse(route);
        if (route.size() == 1) {
            route.add(route.get(0)); // start and goal in the same cell: keep both ends
        }
        return route;
    }

    /** Breadth-first search for the closest free cell (by steps), or -1 if none. */
    private int nearestFree(int startCell) {
        if (!grid.isBlocked(startCell)) {
            return startCell;
        }
        stamp++;
        int head = 0;
        int tail = 0;
        queue[tail++] = startCell;
        seenStamp[startCell] = stamp;
        while (head < tail) {
            int cell = queue[head++];
            int cx = cell % cols;
            int cy = cell / cols;
            for (int k = 0; k < 8; k++) {
                int nx = cx + DX[k];
                int ny = cy + DY[k];
                if (nx < 0 || ny < 0 || nx >= cols || ny >= rows) {
                    continue;
                }
                int n = ny * cols + nx;
                if (seenStamp[n] == stamp) {
                    continue;
                }
                if (!grid.isBlocked(n)) {
                    return n;
                }
                seenStamp[n] = stamp;
                queue[tail++] = n;
            }
        }
        return -1;
    }

    private void push(int cell, double key) {
        int i = heapSize++;
        heapCell[i] = cell;
        heapKey[i] = key;
        while (i > 0) {
            int p = (i - 1) / 2;
            if (heapKey[p] <= heapKey[i]) {
                break;
            }
            swap(i, p);
            i = p;
        }
    }

    private int pop() {
        int top = heapCell[0];
        heapSize--;
        heapCell[0] = heapCell[heapSize];
        heapKey[0] = heapKey[heapSize];
        int i = 0;
        while (true) {
            int l = 2 * i + 1;
            int r = l + 1;
            int smallest = i;
            if (l < heapSize && heapKey[l] < heapKey[smallest]) smallest = l;
            if (r < heapSize && heapKey[r] < heapKey[smallest]) smallest = r;
            if (smallest == i) {
                return top;
            }
            swap(i, smallest);
            i = smallest;
        }
    }

    private void swap(int a, int b) {
        int c = heapCell[a];
        heapCell[a] = heapCell[b];
        heapCell[b] = c;
        double k = heapKey[a];
        heapKey[a] = heapKey[b];
        heapKey[b] = k;
    }

    @Override
    public String toString() {
        return "Pathfinder[" + cols + "x" + rows + " cells of " + grid.nodeSize() + " m]";
    }
}
