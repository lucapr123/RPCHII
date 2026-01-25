package robot;

import com.kuka.roboticsAPI.conditionModel.ForceCondition;
import com.kuka.roboticsAPI.conditionModel.ICondition;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.geometricModel.AbstractFrame;
import com.kuka.roboticsAPI.geometricModel.Frame;
import com.kuka.roboticsAPI.geometricModel.math.CoordinateAxis;
import com.kuka.roboticsAPI.geometricModel.math.Transformation;
import com.kuka.roboticsAPI.motionModel.IMotion;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.IMotionWithDestinationFrame;
import com.kuka.roboticsAPI.motionModel.LIN;
import com.kuka.roboticsAPI.motionModel.RelativeLIN;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import com.kuka.roboticsAPI.geometricModel.math.Vector;

import javax.swing.*;
import java.awt.*;
import java.awt.geom.Line2D;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.CopyOnWriteArrayList;

public class WireloopSimulator {
    private static WireloopSimulator instance;
    private Frame currentFrame = new Frame(631.838, -120.71, -127.115, Math.PI, 0, Math.PI);
    private SimulatedLBR simulatedRobot;
    private final List<Line2D.Double> wireLines = new ArrayList<>();
    private final List<Point> history = new CopyOnWriteArrayList<>();
    private VisualizerFrame gui;
    private double currentJ7 = 0;

    private final double START_Y = -132.0;

    private final List<Frame> safeFrames = new CopyOnWriteArrayList<>();
    private long lastRecordTime = 0;

    private WireloopSimulator() {
        createLoopParcours();
        Runtime.getRuntime().addShutdownHook(new Thread(this::saveRecordedFrames));
    }

    public void saveRecordedFrames() {
        if (safeFrames.isEmpty()) return;
        System.out.println("[SIM] Saving " + safeFrames.size() + " safe frames...");
        try {
            java.io.File dir = new java.io.File("data");
            if (!dir.exists()) dir.mkdirs();
            java.io.PrintWriter out = new java.io.PrintWriter(new java.io.FileWriter("data/safe_frames.frm"));
            for (Frame f : safeFrames) {
                // Save in a simple format: X Y Z A B C (radians)
                out.printf("%.3f %.3f %.3f %.3f %.3f %.3f\n",
                        f.getX(), f.getY(), f.getZ(),
                        f.getAlphaRad(), f.getBetaRad(), f.getGammaRad());
            }
            out.close();
            System.out.println("[SIM] Safe frames saved to data/safe_frames.frm");
        } catch (Exception e) {
            System.err.println("[SIM] Error saving safe frames: " + e.getMessage());
        }
    }

    private void createLoopParcours() {
        double x = 622.0;
        double y = -132.0;
        double heading = 0.0; // start facing +X
        wireLines.clear();

        final double R_BIG = 80.0;
        final double R_SMALL = 50.0;
        final int ARC_STEPS = 40;

        // 1) Straight
        double[] p = addLineHeading(x, y, heading, 100);
        x = p[0]; y = p[1];

        // 2) Left 180° arc
        p = addArc(x, y, R_BIG, heading - Math.PI / 2, Math.PI, ARC_STEPS);
        x = p[0]; y = p[1];
        heading += Math.PI;

        // 3) Straight (tangent to arc!)
        p = addLineHeading(x, y, heading, 400);
        x = p[0]; y = p[1];

        // 4) Left 90° arc downward
        p = addArc(x, y, R_BIG, heading - Math.PI / 2, Math.PI / 2, ARC_STEPS / 2);
        x = p[0]; y = p[1];
        heading += Math.PI / 2;

        // 5) S-bend
        p = addArc(x, y, R_SMALL, heading - Math.PI / 2, Math.PI / 2, ARC_STEPS / 2);
        x = p[0]; y = p[1];
        heading += Math.PI / 2;

        p = addLineHeading(x, y, heading, 40);
        x = p[0]; y = p[1];

        p = addArc(x, y, R_SMALL, heading + Math.PI / 2, -Math.PI / 2, ARC_STEPS / 2);
        x = p[0]; y = p[1];
        heading -= Math.PI / 2;

        // 6)  straight
        p = addLineHeading(x, y, heading, 100);
        x = p[0]; y = p[1];

        // 7) Left 180° arc
        p = addArc(x, y, R_BIG, heading - Math.PI / 2, Math.PI, ARC_STEPS);
        x = p[0]; y = p[1];
        heading += Math.PI;

        // 8) Final straight
        p = addLineHeading(x, y, heading, 39);
        x = p[0]; y = p[1];

        // 9) Right 90° arc downward
        p = addArc(x, y, R_BIG, heading + Math.PI / 2, -Math.PI / 2, ARC_STEPS / 2);
        x = p[0]; y = p[1];
        heading -= Math.PI / 2;
    }

    private double[] addLineHeading(double x, double y, double heading, double length) {
        double nx = x + length * Math.cos(heading);
        double ny = y + length * Math.sin(heading);
        wireLines.add(new Line2D.Double(x, y, nx, ny));
        return new double[]{nx, ny};
    }
    /**
     * Replaces the last straight segment endpoint so the corner can be rounded,
     * inserts an arc, and returns updated (x,y,angle) at the end of the arc.
     *
     * @return double[]{newX, newY, newAngle}
     */
    private double[] addRoundedCornerAndAdvance(
            double cornerX, double cornerY,
            double incomingAngle,
            double deltaAngle,
            double radius,
            int arcBaseSteps
    ) {
        // If no wireLines yet, nothing to shorten/round
        if (wireLines.isEmpty()) {
            double newAngle = incomingAngle + deltaAngle;
            return new double[]{cornerX, cornerY, newAngle};
        }

        // Avoid tan(|delta|/2) issues for very small/large angles
        double absDelta = Math.abs(deltaAngle);
        if (absDelta < 1e-6) {
            double newAngle = incomingAngle + deltaAngle;
            return new double[]{cornerX, cornerY, newAngle};
        }

        // Distance from the corner along each straight to the tangency point
        // d = R * tan(theta/2)
        double d = radius * Math.tan(absDelta / 2.0);

        // Unit vectors
        double ux1 = Math.cos(incomingAngle);
        double uy1 = Math.sin(incomingAngle);

        double outgoingAngle = incomingAngle + deltaAngle;
        double ux2 = Math.cos(outgoingAngle);
        double uy2 = Math.sin(outgoingAngle);

        // Shorten the PREVIOUS line: move its endpoint back by d along incoming direction
        Line2D.Double last = wireLines.get(wireLines.size() - 1);
        double lastX1 = last.x1, lastY1 = last.y1;

        double tanInX = cornerX - d * ux1;
        double tanInY = cornerY - d * uy1;

        // Replace last segment with shortened one (same start, new end)
        wireLines.set(wireLines.size() - 1, new Line2D.Double(lastX1, lastY1, tanInX, tanInY));

        // Tangency point on outgoing segment
        double tanOutX = cornerX + d * ux2;
        double tanOutY = cornerY + d * uy2;

        // Normal direction (left for CCW, right for CW)
        double nx, ny;
        if (deltaAngle > 0) {
            // left normal of incoming direction
            nx = -uy1;
            ny = ux1;
        } else {
            // right normal
            nx = uy1;
            ny = -ux1;
        }

        // Center of the rounding arc
        double cx = tanInX + radius * nx;
        double cy = tanInY + radius * ny;

        // Arc start/end angles around the center
        double a0 = Math.atan2(tanInY - cy, tanInX - cx);
        double a1 = Math.atan2(tanOutY - cy, tanOutX - cx);

        // Ensure we sweep in the correct direction
        double sweep = normalizeSweep(a0, a1, deltaAngle);

        // Steps proportional to sweep
        int steps = Math.max(6, (int) Math.ceil(arcBaseSteps * (Math.abs(sweep) / (Math.PI / 2.0))));

        double prevX = tanInX;
        double prevY = tanInY;

        for (int i = 1; i <= steps; i++) {
            double t = (double) i / steps;
            double ai = a0 + t * sweep;
            double px = cx + radius * Math.cos(ai);
            double py = cy + radius * Math.sin(ai);
            wireLines.add(new Line2D.Double(prevX, prevY, px, py));
            prevX = px;
            prevY = py;
        }

        // Return end of arc and updated heading
        return new double[]{tanOutX, tanOutY, outgoingAngle};
    }

    private double addLine(double x, double y, double dx, double dy) {
        double nx = x + dx;
        double ny = y + dy;
        wireLines.add(new Line2D.Double(x, y, nx, ny));
        return nx;
    }

    private double[] addArc(
            double x, double y,
            double radius,
            double startAngle,
            double sweepAngle,
            int steps
    ) {
        double cx = x - radius * Math.cos(startAngle);
        double cy = y - radius * Math.sin(startAngle);

        double px = x;
        double py = y;

        for (int i = 1; i <= steps; i++) {
            double t = (double) i / steps;
            double a = startAngle + t * sweepAngle;

            double nx = cx + radius * Math.cos(a);
            double ny = cy + radius * Math.sin(a);

            wireLines.add(new Line2D.Double(px, py, nx, ny));
            px = nx;
            py = ny;
        }
        return new double[]{px, py};
    }


    /**
     * Returns a sweep from a0 -> a1 that matches the sign of deltaAngle (CCW positive).
     */
    private double normalizeSweep(double a0, double a1, double deltaAngle) {
        double sweep = a1 - a0;

        // Wrap to [-pi, pi]
        while (sweep > Math.PI) sweep -= 2.0 * Math.PI;
        while (sweep < -Math.PI) sweep += 2.0 * Math.PI;

        // Force direction to match deltaAngle sign
        if (deltaAngle > 0 && sweep < 0) sweep += 2.0 * Math.PI;
        if (deltaAngle < 0 && sweep > 0) sweep -= 2.0 * Math.PI;

        return sweep;
    }

    public static synchronized WireloopSimulator getInstance() {
        if (instance == null) {
            instance = new WireloopSimulator();
        }
        return instance;
    }

    public void startVisualization() {
        if (GraphicsEnvironment.isHeadless()) {
            System.out.println("[SIM] Headless mode detected, skipping visualization.");
            return;
        }
        if (gui == null) {
            gui = new VisualizerFrame();
        }
    }

    public void setSimulatedRobot(SimulatedLBR robot) {
        this.simulatedRobot = robot;
    }

    public Frame getCurrentFrame() {
        return currentFrame;
    }

    public void setCurrentFrame(Frame frame) {
        double prevAlpha = currentFrame.getAlphaRad();
        this.currentFrame = frame;

        if (simulatedRobot != null) {
            // Update flange transformation
            simulatedRobot.setFlangeTransformation(frame.transformationFromWorld());

            // Update Joint 7 proxy
            double deltaAlpha = normalizeAngle(frame.getAlphaRad() - prevAlpha);
            currentJ7 -= deltaAlpha;
            simulatedRobot.setJointPosition(new JointPosition(0, 0, 0, 0, 0, 0, currentJ7));
        }

        // --- RECORDING LOGIC ---
        if (!checkCollision(frame, null)) {
            // Record every 10mm of distance
            if (safeFrames.isEmpty() || getDistance(safeFrames.get(safeFrames.size()-1), frame) > 10.0) {
                safeFrames.add(frame.copy());
                System.out.printf("[RECORD] Safe Frame #%d recorded at (%.1f, %.1f, %.1f)\n", safeFrames.size(), frame.getX(), frame.getY(), frame.getZ());
            }
        }

        // Optimization: only add history if position changed significantly
        if (history.isEmpty() || Math.abs(history.get(history.size()-1).getX() - frame.getX()) > 0.5
                || Math.abs(history.get(history.size()-1).getY() - frame.getY()) > 0.5) {
            history.add(new Point((int) frame.getX(), (int) frame.getY()));
        }
        if (gui != null) gui.repaint();
    }

    private double getDistance(Frame f1, Frame f2) {
        double dx = f1.getX() - f2.getX();
        double dy = f1.getY() - f2.getY();
        double dz = f1.getZ() - f2.getZ();
        return Math.sqrt(dx*dx + dy*dy + dz*dz);
    }

    public IMotionContainer executeMotion(IMotion motion, ICondition breakCondition) {
        System.out.println("[SIM] Executing " + motion);
        Frame targetFrame = currentFrame.copy();

        if (motion instanceof RelativeLIN) {
            RelativeLIN relLin = (RelativeLIN) motion;
            Transformation offset = relLin.getOffset();
            AbstractFrame refFrame = relLin.getReferenceFrame();

            if (refFrame == null) {
                // Default to tool frame if no reference provided
                targetFrame = currentFrame.transform(offset);
            } else {
                // Apply transformation in the requested reference frame
                targetFrame = currentFrame.transform(refFrame, offset);
            }
        } else if (motion instanceof IMotionWithDestinationFrame) {
            AbstractFrame dest = ((IMotionWithDestinationFrame) motion).getDestination();
            // Use absolute coordinates from destination frame transformation
            Transformation t = dest.transformationFromWorld();
            targetFrame = new Frame(com.kuka.roboticsAPI.geometricModel.World.Current.getRootFrame(),
                    t.getX(), t.getY(), t.getZ(),
                    t.getAlphaRad(), t.getBetaRad(), t.getGammaRad());
        }

        // Simulate movement step by step to check for collisions
        int steps = 20;
        Frame startFrame = currentFrame.copy();
        boolean fired = false;

        for (int i = 1; i <= steps; i++) {
            double t = (double) i / steps;
            double x = startFrame.getX() + t * (targetFrame.getX() - startFrame.getX());
            double y = startFrame.getY() + t * (targetFrame.getY() - startFrame.getY());
            double z = startFrame.getZ() + t * (targetFrame.getZ() - startFrame.getZ());

            double alpha = startFrame.getAlphaRad() + t * normalizeAngle(targetFrame.getAlphaRad() - startFrame.getAlphaRad());
            double beta = startFrame.getBetaRad() + t * normalizeAngle(targetFrame.getBetaRad() - startFrame.getBetaRad());
            double gamma = startFrame.getGammaRad() + t * normalizeAngle(targetFrame.getGammaRad() - startFrame.getGammaRad());

            Frame intermediate = new Frame(currentFrame.getParent(), x, y, z, alpha, beta, gamma);
            setCurrentFrame(intermediate);

            if (breakCondition != null && checkCollision(intermediate, breakCondition)) {
                fired = true;
                break;
            }

            try { Thread.sleep(10); } catch (InterruptedException e) {}
        }

        return new SimulatedMotionContainer(fired, breakCondition);
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private boolean checkCollision(Frame frame, ICondition cond) {
        // Fork points in Tool Frame.
        // We check a range around the TCP (0,0,0).
        // Tines extend from +10 down to -20 in Tool X.
        double[][] forkPoints = {
                {10, 5}, {0, 5}, {-10, 5}, {-20, 5}, // Left Tine
                {10, -5}, {0, -5}, {-10, -5}, {-20, -5} // Right Tine
        };

        for (double[] pt : forkPoints) {
            Frame worldPt = frame.copy().transform(Transformation.ofTranslation(pt[0], pt[1], 0));
            if (isNearWire(worldPt)) {
                return true;
            }
        }
        return false;
    }

    private boolean isNearWire(Frame worldPt) {
        // Precision collision detection
        for (Line2D.Double wire : wireLines) {
            if (wire.ptSegDist(worldPt.getX(), worldPt.getY()) < 1.5) {
                return true;
            }
        }
        return false;
    }

    public ForceSensorData getExternalForce() {
        Frame f = currentFrame;
        double fx = 0, fy = 0, fz = 0;
        boolean hit = false;

        // Check for collisions along the tines (pointing in -X)
        // Left tine (Y=5 in Tool frame) from 10 to -20
        for (double x = 10; x >= -20; x -= 5) {
            Frame worldPt = f.copy().transform(Transformation.ofTranslation(x, 5, 0));
            if (isNearWire(worldPt)) {
                fx = 8; // Force in X to trigger break condition on X axis
                fy = 10; // Inverted mapping to compensate for inverted rotation logic in Task_08
                hit = true;
                break;
            }
        }

        if (!hit) {
            // Right tine (Y=-5 in Tool frame)
            for (double x = 10; x >= -20; x -= 5) {
                Frame worldPt = f.copy().transform(Transformation.ofTranslation(x, -5, 0));
                if (isNearWire(worldPt)) {
                    fx = 8; // Force in X to trigger break condition on X axis
                    fy = -10; // Inverted mapping
                    hit = true;
                    break;
                }
            }
        }

        System.out.printf("[SIM-PROGRESS] Pos: (%.1f, %.1f), Hit: %s, Force: [%.1f; %.1f]\n",
                f.getX(), f.getY(), hit ? "YES" : "NO", fx, fy);

        Vector force = Vector.of(fx, fy, fz);
        Vector zero = Vector.of(0, 0, 0);
        return new ForceSensorData(force, zero, zero, zero);
    }

    private class VisualizerFrame extends JFrame {
        VisualizerFrame() {
            setTitle("Wireloop Simulation");
            setSize(800, 800);
            setDefaultCloseOperation(JFrame.DISPOSE_ON_CLOSE);
            add(new JPanel() {
                @Override
                protected void paintComponent(Graphics g) {
                    super.paintComponent(g);
                    Graphics2D g2 = (Graphics2D) g;
                    g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

//                  // View: following TCP
//                     g2.translate(getWidth() / 2.0, getHeight() / 2.0);
//                    g2.scale(1.4, -1.4);
//                    g2.translate(-currentFrame.getX(), -currentFrame.getY());

                    // View: static parcours
                    g2.translate(getWidth() / 2.0, getHeight() / 2.0);
                    g2.scale(1.15, -1.15);
                    g2.translate(-520, 150);

                    // Draw wire (Dark gray curve)
                    g2.setColor(Color.DARK_GRAY);
                    g2.setStroke(new BasicStroke(3, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
                    for (Line2D.Double line : wireLines) {
                        g2.draw(line);
                    }

                    // Draw history (Light gray dotted path)
                    g2.setColor(new Color(150, 150, 150));
                    float[] dash = {2f, 2f};
                    g2.setStroke(new BasicStroke(1, BasicStroke.CAP_BUTT, BasicStroke.JOIN_MITER, 10.0f, dash, 0.0f));
                    Point prev = null;
                    for (Point p : history) {
                        if (prev != null) g2.drawLine(prev.x, prev.y, p.x, p.y);
                        prev = p;
                    }

                    // Reset stroke for fork
                    g2.setStroke(new BasicStroke(1.5f));

                    // Draw Fork
                    g2.setColor(Color.RED);
                    g2.setStroke(new BasicStroke(1.5f));
                    drawFork(g2, currentFrame);
                }

                private void drawFork(Graphics2D g2, Frame f) {
                    double[][] segments = {
                            {10, -5, 10, 5}, // Connect back fully
                            {10, 5, -20, 5}, // Short Left Tine (20mm sensing)
                            {10, -5, -20, -5}, // Short Right Tine
                            {-20, 5, -15, 3}, // Tip accent 1
                            {-20, -5, -15, -3} // Tip accent 2
                    };
                    for (double[] s : segments) {
                        Frame p1 = f.copy().transform(Transformation.ofTranslation(s[0], s[1], 0));
                        Frame p2 = f.copy().transform(Transformation.ofTranslation(s[2], s[3], 0));
                        g2.draw(new Line2D.Double(p1.getX(), p1.getY(), p2.getX(), p2.getY()));
                    }
                    // Small dot at TCP
                    g2.fillOval(-1, -1, 2, 2);
                }
            });
            setVisible(true);
        }
    }
}
