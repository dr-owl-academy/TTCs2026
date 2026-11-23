package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathBuilder;
import com.pedropathing.paths.PathChain;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.PriorityQueue;
import java.util.Set;

/**
 * Dijkstra Path Planner with Obstacle Avoidance for FTC Season
 * 
 * Prevents the robot from passing specific X coordinates / keepout zones
 * where the Hive legs and central structure are located.
 * Uses Dijkstra's algorithm to calculate the shortest collision-free path
 * across safe field waypoints and converts them into Pedro Pathing PathChains.
 */
public class DijkstraPathPlanner {

    // =========================================================================
    // HIVE LEGS & KEEP-OUT ZONE GEOMETRY (INCHES)
    // Field size: 144" x 144", Center: (72, 72)
    // =========================================================================

    // The Hive legs and structure occupy the central X corridor.
    // Driving through this X range while inside the central Y region hits the Hive legs.
    public static double HIVE_LEG_MIN_X = 48.0;
    public static double HIVE_LEG_MAX_X = 96.0;
    public static double HIVE_LEG_MIN_Y = 42.0;
    public static double HIVE_LEG_MAX_Y = 102.0;

    // Safety margin around obstacles (robot half-width + safety buffer)
    public static double ROBOT_SAFETY_MARGIN = 9.0;

    // Axis-Aligned Obstacle Box
    public static class ObstacleBox {
        public final double minX;
        public final double maxX;
        public final double minY;
        public final double maxY;

        public ObstacleBox(double minX, double maxX, double minY, double maxY) {
            this.minX = minX;
            this.maxX = maxX;
            this.minY = minY;
            this.maxY = maxY;
        }

        public boolean contains(double x, double y) {
            return x >= minX && x <= maxX && y >= minY && y <= maxY;
        }

        public boolean intersectsSegment(double x1, double y1, double x2, double y2) {
            if (contains(x1, y1) || contains(x2, y2)) {
                return true;
            }

            // Check intersection with each of the 4 borders
            if (lineSegmentsIntersect(x1, y1, x2, y2, minX, minY, maxX, minY)) return true;
            if (lineSegmentsIntersect(x1, y1, x2, y2, maxX, minY, maxX, maxY)) return true;
            if (lineSegmentsIntersect(x1, y1, x2, y2, maxX, maxY, minX, maxY)) return true;
            if (lineSegmentsIntersect(x1, y1, x2, y2, minX, maxY, minX, minY)) return true;

            return false;
        }
    }

    private final List<ObstacleBox> obstacles = new ArrayList<ObstacleBox>();

    // =========================================================================
    // GRAPH STRUCTURE
    // =========================================================================

    public static class Node {
        public final int id;
        public final String name;
        public final double x;
        public final double y;
        public final double heading; // Target heading (radians)

        public Node(int id, String name, double x, double y, double heading) {
            this.id = id;
            this.name = name;
            this.x = x;
            this.y = y;
            this.heading = heading;
        }

        public Pose toPose() {
            return new Pose(x, y, heading);
        }

        public double distanceTo(Node other) {
            return Math.hypot(this.x - other.x, this.y - other.y);
        }

        public double distanceTo(double ox, double oy) {
            return Math.hypot(this.x - ox, this.y - oy);
        }
    }

    public static class Edge {
        public final Node target;
        public final double cost;

        public Edge(Node target, double cost) {
            this.target = target;
            this.cost = cost;
        }
    }

    private final List<Node> nodes = new ArrayList<Node>();
    private final Map<Integer, List<Edge>> adjacencyList = new HashMap<Integer, List<Edge>>();

    // Standard preset strategic waypoints
    public static final Pose BLUE_UPPER_TRANSIT = new Pose(113.0, 110.0, Math.toRadians(270));
    public static final Pose BLUE_MID_TRANSIT   = new Pose(119.0, 70.0,  Math.toRadians(270));
    public static final Pose BLUE_LOWER_TRANSIT = new Pose(113.0, 28.0,  Math.toRadians(90));
    public static final Pose BLUE_UPPER_SHOOT   = new Pose(84.0, 118.0,  Math.toRadians(270));
    public static final Pose BLUE_LOWER_SHOOT   = new Pose(86.0, 30.0,   Math.toRadians(90));

    public static final Pose RED_UPPER_TRANSIT  = new Pose(31.0, 110.0,  Math.toRadians(270));
    public static final Pose RED_MID_TRANSIT    = new Pose(25.0, 70.0,   Math.toRadians(270));
    public static final Pose RED_LOWER_TRANSIT  = new Pose(31.0, 28.0,   Math.toRadians(90));
    public static final Pose RED_UPPER_SHOOT    = new Pose(60.0, 118.0,  Math.toRadians(270));
    public static final Pose RED_LOWER_SHOOT    = new Pose(58.0, 30.0,   Math.toRadians(90));

    public DijkstraPathPlanner() {
        initObstacles();
        initDefaultGraph();
    }

    /**
     * Initializes the Hive obstacle keep-out zones including safety margins.
     */
    public void initObstacles() {
        obstacles.clear();

        // Main Hive Zone (center legs and barrier corridor)
        double expandedMinX = HIVE_LEG_MIN_X - ROBOT_SAFETY_MARGIN;
        double expandedMaxX = HIVE_LEG_MAX_X + ROBOT_SAFETY_MARGIN;
        double expandedMinY = HIVE_LEG_MIN_Y - ROBOT_SAFETY_MARGIN;
        double expandedMaxY = HIVE_LEG_MAX_Y + ROBOT_SAFETY_MARGIN;

        obstacles.add(new ObstacleBox(expandedMinX, expandedMaxX, expandedMinY, expandedMaxY));
    }

    /**
     * Set custom Hive Leg boundary coordinates if field tuning is required.
     */
    public void configureHiveBoundaries(double minX, double maxX, double minY, double maxY, double safetyMargin) {
        HIVE_LEG_MIN_X = minX;
        HIVE_LEG_MAX_X = maxX;
        HIVE_LEG_MIN_Y = minY;
        HIVE_LEG_MAX_Y = maxY;
        ROBOT_SAFETY_MARGIN = safetyMargin;
        initObstacles();
        initDefaultGraph();
    }

    /**
     * Populates the roadmap graph with safe transit corridors and grid waypoints.
     */
    public void initDefaultGraph() {
        nodes.clear();
        adjacencyList.clear();

        int id = 0;

        // 1. Blue side waypoints (East corridor, X >= 110)
        addNode(id++, "BLUE_UPPER_TRANSIT", 113.0, 110.0, Math.toRadians(270));
        addNode(id++, "BLUE_MID_TRANSIT", 119.0, 70.0, Math.toRadians(270));
        addNode(id++, "BLUE_LOWER_TRANSIT", 113.0, 28.0, Math.toRadians(90));
        addNode(id++, "BLUE_UPPER_SHOOT", 84.0, 118.0, Math.toRadians(270));
        addNode(id++, "BLUE_LOWER_SHOOT", 86.0, 30.0, Math.toRadians(90));

        // Outer perimeter nodes (Blue)
        addNode(id++, "BLUE_OUTER_TOP", 128.0, 120.0, Math.toRadians(270));
        addNode(id++, "BLUE_OUTER_MID", 130.0, 70.0, Math.toRadians(270));
        addNode(id++, "BLUE_OUTER_BOT", 128.0, 24.0, Math.toRadians(90));

        // 2. Red side waypoints (West corridor, X <= 35)
        addNode(id++, "RED_UPPER_TRANSIT", 31.0, 110.0, Math.toRadians(270));
        addNode(id++, "RED_MID_TRANSIT", 25.0, 70.0, Math.toRadians(270));
        addNode(id++, "RED_LOWER_TRANSIT", 31.0, 28.0, Math.toRadians(90));
        addNode(id++, "RED_UPPER_SHOOT", 60.0, 118.0, Math.toRadians(270));
        addNode(id++, "RED_LOWER_SHOOT", 58.0, 30.0, Math.toRadians(90));

        // Outer perimeter nodes (Red)
        addNode(id++, "RED_OUTER_TOP", 16.0, 120.0, Math.toRadians(270));
        addNode(id++, "RED_OUTER_MID", 14.0, 70.0, Math.toRadians(270));
        addNode(id++, "RED_OUTER_BOT", 16.0, 24.0, Math.toRadians(90));

        // 3. North safe cross-field corridors (Y >= 122, above the Hive)
        addNode(id++, "NORTH_MID", 72.0, 128.0, Math.toRadians(180));
        addNode(id++, "NORTH_WEST", 45.0, 126.0, Math.toRadians(180));
        addNode(id++, "NORTH_EAST", 99.0, 126.0, Math.toRadians(180));

        // 4. South safe cross-field corridors (Y <= 24, below the Hive)
        addNode(id++, "SOUTH_MID", 72.0, 16.0, 0);
        addNode(id++, "SOUTH_WEST", 45.0, 18.0, 0);
        addNode(id++, "SOUTH_EAST", 99.0, 18.0, 0);

        // Build edges between all mutually visible, collision-free node pairs
        rebuildEdges();
    }

    private void addNode(int id, String name, double x, double y, double heading) {
        if (!isPointSafe(x, y)) {
            return; // Never place a node inside an obstacle
        }
        Node node = new Node(id, name, x, y, heading);
        nodes.add(node);
        adjacencyList.put(node.id, new ArrayList<Edge>());
    }

    /**
     * Connects all nodes that have collision-free line-of-sight.
     */
    public void rebuildEdges() {
        for (Node n : nodes) {
            List<Edge> edges = adjacencyList.get(n.id);
            if (edges != null) edges.clear();
        }

        for (int i = 0; i < nodes.size(); i++) {
            Node n1 = nodes.get(i);
            for (int j = i + 1; j < nodes.size(); j++) {
                Node n2 = nodes.get(j);
                if (isSegmentSafe(n1.x, n1.y, n2.x, n2.y)) {
                    double dist = n1.distanceTo(n2);
                    adjacencyList.get(n1.id).add(new Edge(n2, dist));
                    adjacencyList.get(n2.id).add(new Edge(n1, dist));
                }
            }
        }
    }

    // =========================================================================
    // SAFETY & COLLISION CHECKING
    // =========================================================================

    /**
     * Checks if a point (x, y) violates the Hive legs keep-out zone.
     */
    public boolean isPointSafe(double x, double y) {
        // Must stay inside field boundaries
        if (x < 6.0 || x > 138.0 || y < 6.0 || y > 138.0) {
            return false;
        }

        for (ObstacleBox box : obstacles) {
            if (box.contains(x, y)) {
                return false;
            }
        }
        return true;
    }

    /**
     * Checks if moving along the straight segment between (x1, y1) and (x2, y2)
     * would cross into forbidden Hive leg coordinates.
     */
    public boolean isSegmentSafe(double x1, double y1, double x2, double y2) {
        if (!isPointSafe(x1, y1) || !isPointSafe(x2, y2)) {
            return false;
        }

        for (ObstacleBox box : obstacles) {
            if (box.intersectsSegment(x1, y1, x2, y2)) {
                return false;
            }
        }

        // Additional dense point sampling along the segment
        double dist = Math.hypot(x2 - x1, y2 - y1);
        int steps = Math.max(1, (int) Math.ceil(dist / 2.0)); // sample every 2 inches
        for (int i = 1; i < steps; i++) {
            double t = (double) i / steps;
            double sampleX = x1 + t * (x2 - x1);
            double sampleY = y1 + t * (y2 - y1);
            if (!isPointSafe(sampleX, sampleY)) {
                return false;
            }
        }

        return true;
    }

    public boolean isSegmentSafe(Pose p1, Pose p2) {
        return isSegmentSafe(p1.getX(), p1.getY(), p2.getX(), p2.getY());
    }

    // =========================================================================
    // DIJKSTRA SHORTEST PATH ALGORITHM
    // =========================================================================

    private static class NodeRecord {
        public final int nodeId;
        public final double distance;

        public NodeRecord(int nodeId, double distance) {
            this.nodeId = nodeId;
            this.distance = distance;
        }
    }

    /**
     * Finds the shortest safe path of Poses from startPose to goalPose.
     * If a direct line is safe, returns [startPose, goalPose].
     * Otherwise, uses Dijkstra to navigate around the Hive legs.
     */
    public List<Pose> findShortestPath(Pose startPose, Pose goalPose) {
        List<Pose> path = new ArrayList<Pose>();

        if (startPose == null || goalPose == null) {
            return path;
        }

        // 1. Direct path check
        if (isSegmentSafe(startPose, goalPose)) {
            path.add(startPose);
            path.add(goalPose);
            return path;
        }

        // 2. Insert temporary START and GOAL nodes into the graph
        int startId = 99998;
        int goalId = 99999;

        Node startNode = new Node(startId, "START", startPose.getX(), startPose.getY(), startPose.getHeading());
        Node goalNode = new Node(goalId, "GOAL", goalPose.getX(), goalPose.getY(), goalPose.getHeading());

        Map<Integer, List<Edge>> dynamicAdj = new HashMap<Integer, List<Edge>>();
        // Deep copy static adjacency list
        for (Map.Entry<Integer, List<Edge>> entry : adjacencyList.entrySet()) {
            dynamicAdj.put(entry.getKey(), new ArrayList<Edge>(entry.getValue()));
        }

        dynamicAdj.put(startId, new ArrayList<Edge>());
        dynamicAdj.put(goalId, new ArrayList<Edge>());

        // Connect START to all mutually visible nodes
        for (Node n : nodes) {
            if (isSegmentSafe(startNode.x, startNode.y, n.x, n.y)) {
                double dist = startNode.distanceTo(n);
                dynamicAdj.get(startId).add(new Edge(n, dist));
                dynamicAdj.get(n.id).add(new Edge(startNode, dist));
            }
        }

        // Connect all mutually visible nodes to GOAL
        for (Node n : nodes) {
            if (isSegmentSafe(n.x, n.y, goalNode.x, goalNode.y)) {
                double dist = n.distanceTo(goalNode);
                dynamicAdj.get(n.id).add(new Edge(goalNode, dist));
                dynamicAdj.get(goalId).add(new Edge(n, dist));
            }
        }

        // 3. Dijkstra's Algorithm
        Map<Integer, Double> dist = new HashMap<Integer, Double>();
        Map<Integer, Integer> prev = new HashMap<Integer, Integer>();
        PriorityQueue<NodeRecord> pq = new PriorityQueue<NodeRecord>(11, new Comparator<NodeRecord>() {
            @Override
            public int compare(NodeRecord o1, NodeRecord o2) {
                return Double.compare(o1.distance, o2.distance);
            }
        });

        dist.put(startId, 0.0);
        pq.add(new NodeRecord(startId, 0.0));

        Set<Integer> visited = new HashSet<Integer>();

        while (!pq.isEmpty()) {
            NodeRecord curr = pq.poll();
            int u = curr.nodeId;

            if (u == goalId) {
                break; // Shortest path to goal found!
            }

            if (visited.contains(u)) continue;
            visited.add(u);

            List<Edge> neighbors = dynamicAdj.get(u);
            if (neighbors == null) continue;

            for (Edge edge : neighbors) {
                int v = edge.target.id;
                if (visited.contains(v)) continue;

                double newDist = dist.get(u) + edge.cost;
                if (!dist.containsKey(v) || newDist < dist.get(v)) {
                    dist.put(v, newDist);
                    prev.put(v, u);
                    pq.add(new NodeRecord(v, newDist));
                }
            }
        }

        // 4. Path Reconstruction
        if (!prev.containsKey(goalId)) {
            // No direct graph path found, fallback to outer safe transit route
            return getFallbackSafePath(startPose, goalPose);
        }

        List<Integer> pathNodeIds = new ArrayList<Integer>();
        Integer currId = goalId;
        while (currId != null) {
            pathNodeIds.add(currId);
            currId = prev.get(currId);
        }
        Collections.reverse(pathNodeIds);

        // Convert Node IDs to Poses
        Map<Integer, Node> allNodesMap = new HashMap<Integer, Node>();
        for (Node n : nodes) {
            allNodesMap.put(n.id, n);
        }
        allNodesMap.put(startId, startNode);
        allNodesMap.put(goalId, goalNode);

        for (int i = 0; i < pathNodeIds.size(); i++) {
            int nid = pathNodeIds.get(i);
            Node nd = allNodesMap.get(nid);
            if (nd != null) {
                // Determine smooth heading along path
                double heading = nd.heading;
                if (i < pathNodeIds.size() - 1) {
                    Node nextNd = allNodesMap.get(pathNodeIds.get(i + 1));
                    if (nextNd != null) {
                        heading = Math.atan2(nextNd.y - nd.y, nextNd.x - nd.x);
                    }
                } else {
                    heading = goalPose.getHeading();
                }
                path.add(new Pose(nd.x, nd.y, heading));
            }
        }

        return path;
    }

    /**
     * Fallback safe route around the Hive if graph connectivity fails.
     */
    private List<Pose> getFallbackSafePath(Pose startPose, Pose goalPose) {
        List<Pose> fallback = new ArrayList<Pose>();
        fallback.add(startPose);

        boolean useEastCorridor = (startPose.getX() >= 72.0 || goalPose.getX() >= 72.0);

        if (useEastCorridor) {
            if (startPose.getY() > 72.0) {
                fallback.add(BLUE_UPPER_TRANSIT);
                fallback.add(BLUE_MID_TRANSIT);
                fallback.add(BLUE_LOWER_TRANSIT);
            } else {
                fallback.add(BLUE_LOWER_TRANSIT);
                fallback.add(BLUE_MID_TRANSIT);
                fallback.add(BLUE_UPPER_TRANSIT);
            }
        } else {
            if (startPose.getY() > 72.0) {
                fallback.add(RED_UPPER_TRANSIT);
                fallback.add(RED_MID_TRANSIT);
                fallback.add(RED_LOWER_TRANSIT);
            } else {
                fallback.add(RED_LOWER_TRANSIT);
                fallback.add(RED_MID_TRANSIT);
                fallback.add(RED_UPPER_TRANSIT);
            }
        }

        fallback.add(goalPose);
        return fallback;
    }

    // =========================================================================
    // PEDRO PATHING PATHCHAIN GENERATION
    // =========================================================================

    /**
     * Builds a Pedro Pathing PathChain connecting the list of safe waypoints.
     */
    public PathChain buildPathChain(Follower follower, List<Pose> waypoints, double finalHeading) {
        if (follower == null || waypoints == null || waypoints.size() < 2) {
            return null;
        }

        PathBuilder builder = follower.pathBuilder();

        for (int i = 0; i < waypoints.size() - 1; i++) {
            Pose p1 = waypoints.get(i);
            Pose p2 = waypoints.get(i + 1);

            double h1 = p1.getHeading();
            double h2 = (i == waypoints.size() - 2) ? finalHeading : p2.getHeading();

            builder.addPath(new BezierLine(p1, p2))
                   .setLinearHeadingInterpolation(h1, h2);
        }

        return builder.build();
    }

    // =========================================================================
    // GEOMETRIC HELPER: 2D LINE SEGMENT INTERSECTION
    // =========================================================================

    private static boolean lineSegmentsIntersect(
            double x1, double y1, double x2, double y2,
            double x3, double y3, double x4, double y4) {

        double d = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4);
        if (Math.abs(d) < 1e-9) return false;

        double t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / d;
        double u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / d;

        return (t >= 0.0 && t <= 1.0 && u >= 0.0 && u <= 1.0);
    }
}
