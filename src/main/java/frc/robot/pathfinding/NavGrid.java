package frc.robot.pathfinding;

import java.io.File;
import java.io.IOException;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;

/**
 * Obstacle map of the field, read from a PathPlanner-format {@code navgrid.json}. Only the file
 * format is PathPlanner's; nothing here uses the PathPlanner library.
 *
 * <p>The field is split into square cells. A blocked cell is one where the robot's CENTER may not
 * go: obstacles in the file are already grown by the robot's clearance (half its bumper width
 * plus a margin), so the planner can treat the robot as a point.
 *
 * <p>Edit the obstacles in the PathPlanner app (Navigation Mesh editor), or regenerate the file
 * with {@code tools/make_navgrid_2025.py}.
 */
public final class NavGrid {
    /** Where the PathPlanner app keeps the file, relative to the deploy directory. */
    public static final String DEFAULT_FILE = "pathplanner/navgrid.json";

    private final double nodeSize;
    private final int cols;
    private final int rows;
    /** blocked[row * cols + col]. Row is the y index, col the x index (PathPlanner's layout). */
    private final boolean[] blocked;

    NavGrid(double nodeSize, int cols, int rows, boolean[] blocked) {
        this.nodeSize = nodeSize;
        this.cols = cols;
        this.rows = rows;
        this.blocked = blocked;
    }

    /** Loads {@link #DEFAULT_FILE} from the deploy directory. */
    public static NavGrid loadDefault() {
        return load(new File(Filesystem.getDeployDirectory(), DEFAULT_FILE));
    }

    public static NavGrid load(File file) {
        try {
            JsonNode root = new ObjectMapper().readTree(file);
            double nodeSize = root.get("nodeSizeMeters").asDouble();
            JsonNode grid = root.get("grid");
            int rows = grid.size();
            int cols = grid.get(0).size();
            boolean[] blocked = new boolean[rows * cols];
            for (int r = 0; r < rows; r++) {
                JsonNode row = grid.get(r);
                if (row.size() != cols) {
                    throw new IllegalArgumentException("navgrid row " + r + " has " + row.size() + " cells, expected " + cols);
                }
                for (int c = 0; c < cols; c++) {
                    blocked[r * cols + c] = row.get(c).asBoolean();
                }
            }
            return new NavGrid(nodeSize, cols, rows, blocked);
        } catch (IOException e) {
            throw new IllegalStateException("Could not read navgrid " + file, e);
        }
    }

    public double nodeSize() { return nodeSize; }
    public int cols() { return cols; }
    public int rows() { return rows; }
    public int cellCount() { return cols * rows; }

    /** Cell index containing {@code p}, clamped to the field. */
    public int cellOf(Translation2d p) {
        int c = Math.min(cols - 1, Math.max(0, (int) Math.floor(p.getX() / nodeSize)));
        int r = Math.min(rows - 1, Math.max(0, (int) Math.floor(p.getY() / nodeSize)));
        return r * cols + c;
    }

    public Translation2d centerOf(int cell) {
        return new Translation2d((cell % cols + 0.5) * nodeSize, (cell / cols + 0.5) * nodeSize);
    }

    public boolean isBlocked(int cell) {
        return blocked[cell];
    }

    /** True if the robot's center may be at {@code p}. Off the field counts as blocked. */
    public boolean isFree(Translation2d p) {
        if (p.getX() < 0 || p.getY() < 0 || p.getX() >= cols * nodeSize || p.getY() >= rows * nodeSize) {
            return false;
        }
        return !blocked[cellOf(p)];
    }

    /**
     * True if the robot's center can drive straight from {@code a} to {@code b} through free cells
     * only. Checks points every quarter cell along the line.
     */
    public boolean lineOfSight(Translation2d a, Translation2d b) {
        double length = a.getDistance(b);
        int steps = Math.max(1, (int) Math.ceil(length / (nodeSize * 0.25)));
        for (int i = 0; i <= steps; i++) {
            if (!isFree(a.interpolate(b, (double) i / steps))) {
                return false;
            }
        }
        return true;
    }
}
