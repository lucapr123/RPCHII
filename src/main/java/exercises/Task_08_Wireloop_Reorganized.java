package exercises;

import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.conditionModel.ForceCondition;
import com.kuka.roboticsAPI.conditionModel.ICondition;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.*;
import com.kuka.roboticsAPI.geometricModel.math.CoordinateAxis;
import com.kuka.roboticsAPI.geometricModel.math.Transformation;
import com.kuka.roboticsAPI.geometricModel.math.Vector;
import com.kuka.roboticsAPI.motionModel.*;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import robot.ExecutionController;
import robot.SunriseConnector;
import utility.DataHandler;
import utility.SingleInstanceChecker;

import java.util.ArrayList;
import java.util.List;

public class Task_08_Wireloop_Reorganized extends RoboticsAPIApplication {

    // --- ROBOT & TOOL ---
    private LBR robot;
    private Tool tool;
    private ObjectFrame toolFrame;
    private CartesianImpedanceControlMode cicm;

    // --- MOVEMENT PARAMETERS (Your Names) ---
    private final double lowCartVel = 150;
    private final double highCartVel = 300;

    // Distances
    private final double moveUpDownDistance = 50.0;
    private final double forwardStep = 17.0;
    private final double backOff = 0.5;
    private final double yawStep = Math.toRadians(14);
    private final double unwindingThreshold = 155.0; // degrees

    // Recording
    private final double RECORD_DIST_THRESHOLD = 1.0;

    // State Variables
    private List<Frame> recordedPath = new ArrayList<>();
    private Direction xDirection = Direction.NEGATIVE();
    private Direction yDirection = Direction.POSITIVE();
    public double centerStep = -8.0;
    private int i = 0; // Step counter

    // --- INNER CLASS ---
    public static class Direction {
        public static final int POSITIVE = 1;
        public static final int NEGATIVE = -1;
        private int value;
        private Direction(int value) { this.value = value; }
        public static Direction POSITIVE() { return new Direction(POSITIVE); }
        public static Direction NEGATIVE() { return new Direction(NEGATIVE); }
        public void invert() { this.value *= -1; }
        public void setPositive() { this.value = 1; }
        public void setNegative() { this.value = -1; }
        public int value() { return value; }
    }

    public Task_08_Wireloop_Reorganized(RoboticsAPIContext context) {
        super(context);
    }

    public static void main(String[] args) {
        RoboticsAPIContext.useGracefulInitialization(true);
        new SingleInstanceChecker().start();
        Task_08_Wireloop_Reorganized app = new Task_08_Wireloop_Reorganized(
                RoboticsAPIContext.createFromResource(Task_08_Wireloop_Reorganized.class, "RoboticsAPI.config.xml"));
        SunriseConnector.initialize(app);
        SunriseConnector.createInfoGui();
        if (SunriseConnector.getControlGui() != null) {
            SunriseConnector.getControlGui().setNextFrameName("wireloop_start");
        }
        app.run();
        ExecutionController.waitForAllMotionsFinished();
        SunriseConnector.stopInfoGui();
        System.exit(0);
    }

    @Override
    public void run() {
        initialize();
        moveToStart();

        ForceCondition cond = ForceCondition.createNormalForceCondition(toolFrame, CoordinateAxis.Y, 5);
        ForceCondition condX = ForceCondition.createNormalForceCondition(toolFrame, CoordinateAxis.X, 15);

        ICondition stopCond = cond.or(condX);

        boolean loopClosed = false;

        System.out.println("--- Starting Exploration Loop ---");

        while (!loopClosed) {
            Frame currentPos = robot.getCurrentCartesianPosition(toolFrame);

            // 1. Record Path
            loopClosed = checkLoopClosureAndRecord(currentPos);
            if (loopClosed) break;

            // 2. Unwinding Check
            checkUnwinding();

            // 3. Move Forward (Tactile)
            System.out.println("MOVER");
            IMotionContainer mc = tool.move(
                    BasicMotions.linRel(xDirection.value() * forwardStep, 0, 0, toolFrame)
                            .setCartVelocity(lowCartVel)
                            .setMode(cicm)
                            .breakWhen(cond)
            );

            i++; // increment step counter

            // 4. Back Off Routine if there is straight collision
            if (mc.hasFired(condX)) {
                System.out.println("Now Back Off Rotine");
                tool.move(BasicMotions.linRel(  (-1)*xDirection.value() * 20, 0, 0, toolFrame)
                        .setCartVelocity(lowCartVel)
                        .setMode(cicm)
                        .breakWhen(cond)
                );
                performCenteringRoutine();
            }

            // 5. Centering Routine (Every 5 steps, if no collision)
            if (i > 20 && !mc.hasFired(cond)) {
                performCenteringRoutine();
            }

            // 6. Collision Reaction
            if (mc.hasFired(cond)) {
                System.out.println("Handler");
                handleCollision();
                //TODO if there was collision maybe remove last recording?
            }
        }

        saveAndReplayPath();
    }

    public void initialize() {
        robot = SunriseConnector.getRobot();
        tool = SunriseConnector.getTool();
        toolFrame = tool.getDefaultMotionFrame();

        cicm = new CartesianImpedanceControlMode();
        cicm.parametrize(CartDOF.TRANSL).setStiffness(2000);
        cicm.parametrize(CartDOF.ROT).setStiffness(300);

        System.out.println("Initialized " + this.getClass().getSimpleName());
    }

    private void moveToStart() {
        moveUp();

        Frame startFrame = DataHandler.loadFrame("F1");
        if (startFrame == null) {
            System.err.println("'F1' not found, using current position.");
            startFrame = robot.getCurrentCartesianPosition(toolFrame);
        }

        Frame approachFrame = new Frame(Transformation.ofTranslation(0, 0, 150)
                .compose(startFrame.getTransformationProvider().getTransformation()));

        tool.moveAsync(BasicMotions.ptp(approachFrame).setJointVelocityRel(0.6).setBlendingCart(10));
        tool.move(BasicMotions.lin(startFrame).setCartVelocity(150));
    }

    private boolean checkLoopClosureAndRecord(Frame currentPos) {
        if (recordedPath.isEmpty()) {
            recordedPath.add(currentPos);
            System.out.println("Start point recorded.");
            return false;
        }

        Frame startFrame = recordedPath.get(0);
        Frame lastFrame = recordedPath.get(recordedPath.size() - 1);
        double distToLast = getDistance(currentPos, lastFrame);

        if (distToLast > RECORD_DIST_THRESHOLD) {
            // Check loop closure after 65 recordings
            if (recordedPath.size() > 50) {
                double distToStart = getDistance(currentPos, startFrame);
                // Assuming loop closure if closer than 25mm to start
                if (distToStart < 25.0) {
                    System.out.println("Loop Closed! Frames: " + recordedPath.size() + ", Dist: " + distToStart);
                    return true;
                }
            }
            recordedPath.add(currentPos);
        }
        return false;
    }

    private void checkUnwinding() {
        JointPosition currentJoints = robot.getCurrentJointPosition();
        double alphaRad = currentJoints.get(6);
        double alphaDeg = Math.toDegrees(alphaRad);

        if (Math.abs(alphaDeg) >= unwindingThreshold) {
            System.out.println("Unwinding at " + String.format("%.1f", alphaDeg) + " deg...");

            tool.move(BasicMotions.linRel(0, 0, 50, robot.getRootFrame()).setCartVelocity(highCartVel));
            recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));

            double unwindRot = alphaRad > 0 ? -Math.PI / 2 : Math.PI / 2;
            tool.move(BasicMotions.linRel(0, 0, 0, unwindRot, 0, 0, toolFrame).setCartVelocity(highCartVel));
            tool.move(BasicMotions.linRel(0, 0, 0, unwindRot, 0, 0, toolFrame).setCartVelocity(highCartVel));

            recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));

            tool.move(BasicMotions.linRel(0, 0, -50, robot.getRootFrame()).setCartVelocity(highCartVel));
            recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));

            xDirection.invert();
            centerStep = centerStep * -1;
        }
    }

    private void performCenteringRoutine() {

        ForceCondition condY = ForceCondition.createNormalForceCondition(toolFrame, CoordinateAxis.Y, 5.0);

        tool.move(BasicMotions.linRel(0, 100, 0, toolFrame)
                .setCartVelocity(40).setMode(cicm).breakWhen(condY));
        Frame rightWall = robot.getCurrentCartesianPosition(toolFrame, World.Current.getRootFrame());
        tool.move(BasicMotions.linRel(0, -5, 0, toolFrame).setCartVelocity(50).setMode(cicm));

        tool.move(BasicMotions.linRel(0, -200, 0, toolFrame)
                .setCartVelocity(40).setMode(cicm).breakWhen(condY));
        Frame leftWall = robot.getCurrentCartesianPosition(toolFrame, World.Current.getRootFrame());
        tool.move(BasicMotions.linRel(0, 5, 0, toolFrame).setCartVelocity(50).setMode(cicm));

        Frame centerFrame = rightWall.copy();
        centerFrame.setX((rightWall.getX() + leftWall.getX()) / 2.0);
        centerFrame.setY((rightWall.getY() + leftWall.getY()) / 2.0);
        centerFrame.setZ((rightWall.getZ() + leftWall.getZ()) / 2.0);

        tool.move(BasicMotions.lin(centerFrame).setCartVelocity(100).setMode(cicm));

        i = 0;

        // TODO delete last 4 recordings
    }

    private void handleCollision() {
        Vector force = robot.getExternalForceTorque(toolFrame).getForce();

        if (force.getY() * xDirection.value() < 0) {
            yDirection.setNegative();
        } else if (force.getY() * xDirection.value() > 0) {
            yDirection.setPositive();
        }

        tool.move(BasicMotions.linRel(-xDirection.value() * backOff, 0, 0, toolFrame)
                .setCartVelocity(lowCartVel).setMode(cicm));

        tool.move(BasicMotions.linRel(0, 0, 0, yDirection.value() * yawStep, 0, 0, toolFrame)
                .setCartVelocity(lowCartVel).setMode(cicm));

        tool.move(BasicMotions.linRel(0, yDirection.value() * centerStep, 0, toolFrame)
                .setCartVelocity(lowCartVel).setMode(cicm));

        i = 0;
    }

    private void saveAndReplayPath() {
        System.out.println("Exploration finished. Frames: " + recordedPath.size());
        if (recordedPath.size() < 2) return;

        System.out.println("Moving to start...");
        moveUp();

        Frame startFrame = recordedPath.get(0).copy();
        Frame approachFrame = new Frame(Transformation.ofTranslation(0, 0, 50)
                .compose(startFrame.getTransformationProvider().getTransformation()));

        tool.moveAsync(BasicMotions.ptp(approachFrame).setJointVelocityRel(0.6).setBlendingCart(30));
        tool.move(BasicMotions.lin(approachFrame).setCartVelocity(150));
        tool.move(BasicMotions.lin(startFrame).setCartVelocity(100));

        System.out.println("Replaying path...");

        List<RobotMotion<?>> motionList = new ArrayList<>();
        for (int k = 1; k < recordedPath.size(); k++) {
            motionList.add(BasicMotions.spl(recordedPath.get(k)));
        }

        MotionBatch batch = new MotionBatch(motionList.toArray(new RobotMotion<?>[0]));
        batch.setJointVelocityRel(0.3);

        // EXECUTE
        tool.move(batch);

        System.out.println("Replay finished!");
    }

    private void moveUp() {
        tool.move(BasicMotions.linRel(0, 0, moveUpDownDistance, robot.getRootFrame()).setCartVelocity(highCartVel));
    }

    private double getDistance(Frame f1, Frame f2) {
        double dx = f1.getX() - f2.getX();
        double dy = f1.getY() - f2.getY();
        double dz = f1.getZ() - f2.getZ();
        return Math.sqrt(dx*dx + dy*dy + dz*dz);
    }
}