// TODO
// If there is recentering then delete last 4 recordings so that just this one is there


package exercises;

import com.kuka.roboticsAPI.conditionModel.ForceCondition;
import com.kuka.roboticsAPI.geometricModel.*;
import com.kuka.roboticsAPI.geometricModel.math.CoordinateAxis;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.MotionBatch; // Wichtig für die Batch-Bewegung
import com.kuka.roboticsAPI.motionModel.RobotMotion; // Wichtig für die Typisierung
import com.kuka.roboticsAPI.motionModel.SPL;
import robot.ExecutionController;
import robot.SunriseConnector;
import utility.DataHandler;
import utility.SingleInstanceChecker;

import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.math.Transformation;
import com.kuka.roboticsAPI.motionModel.BasicMotions;
import com.kuka.roboticsAPI.motionModel.RelativeLIN;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.roboticsAPI.geometricModel.math.Vector;

import java.util.ArrayList;
import java.util.List;

public class Wireloop extends RoboticsAPIApplication {

	// Liste zum Speichern des Pfades
	private List<Frame> recordedPath = new ArrayList<>();
	// Schwellwert, ab wann ein Punkt als "neu" gespeichert wird (in mm)
	private final double RECORD_DIST_THRESHOLD = 1.0;
	// Schwellwert, wann der Loop als "geschlossen" gilt (in mm)
	private final double LOOP_CLOSE_THRESHOLD = 20.0;

	public Wireloop(RoboticsAPIContext context) {
		super(context);
	}

	public static void main(String[] args) {
		RoboticsAPIContext.useGracefulInitialization(true);

		// check if another robot application is already running
		new SingleInstanceChecker().start();

		// initialization
		Wireloop app = new Wireloop(
				RoboticsAPIContext.createFromResource(Wireloop.class, "RoboticsAPI.config.xml"));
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

	public static class Direction {

		public static final int POSITIVE = 1;
		public static final int NEGATIVE = -1;

		private int value;

		private Direction(int value) {
			this.value = value;
		}

		public static Direction POSITIVE() {
			return new Direction(POSITIVE);
		}

		public static Direction NEGATIVE() {
			return new Direction(NEGATIVE);
		}

		public void invert() {
			this.value *= -1;
		}

		public void setPositive() {
			this.value = 1;
		}

		public void setNegative() {
			this.value = -1;
		}

		public final int value() {
			return value;
		}

		public String toString() {
			return "" + value;
		}
	}

	private Direction xDirection = Direction.POSITIVE();
	private Direction yDirection = Direction.POSITIVE();

	private final double lowCartVel = 150;
	private final double highCartVel = 300;

	private final double moveUpDownDistance = 50;

	private Frame wireloopStart = null;

	private CartesianImpedanceControlMode cicm;

	LBR robot;
	Tool tool;
	ObjectFrame toolFrame;

	// MOVEMENT PARAMETERS
	final double backOff = 0.5;                 // mm
	final double yawStep = Math.toRadians(15); // rad
	final double unwindingThreshold = 155;      // degrees
	public double centerStep = -8;          //mm (Shift distance to center tool)
	IMotionContainer mc = null;
	Vector force = null;
	int i = 0;

	private void moveUp() {
		RelativeLIN motion = BasicMotions.linRel(0, 0, moveUpDownDistance, robot.getRootFrame());
		tool.move(motion.setCartVelocity(highCartVel));
	}

	@Override
	public void run() {
		robot = SunriseConnector.getRobot();
		tool = SunriseConnector.getTool();
		toolFrame = tool.getDefaultMotionFrame();
		ObjectFrame refFrame = toolFrame;

		System.out.println("Starting " + this.getClass().getSimpleName());

		/** load start position */
		wireloopStart = DataHandler.loadFrame("F1");
		if (wireloopStart == null) {
			System.err.println("Start frame 'F1' not found using current position.");
			wireloopStart = robot.getCurrentCartesianPosition(toolFrame);
		}

		xDirection = Direction.NEGATIVE();

		/** configure impedance control mode */
		cicm = new CartesianImpedanceControlMode();
		cicm.parametrize(CartDOF.TRANSL).setStiffness(2000);
		cicm.parametrize(CartDOF.ROT).setStiffness(300);

		// Anfahren der Startposition
		moveUp();
		Frame aboveWireloopStart = new Frame(Transformation.ofTranslation(0, 0, 150)
				.compose(wireloopStart.getTransformationProvider().getTransformation()));
		tool.moveAsync((BasicMotions.ptp(aboveWireloopStart).setJointVelocityRel(0.6).setBlendingCart(10)));
		tool.move(BasicMotions.lin(wireloopStart).setCartVelocity(150));

		ForceCondition cond = ForceCondition.createNormalForceCondition(toolFrame, CoordinateAxis.Y, 5);
		ForceCondition condX = ForceCondition.createNormalForceCondition(toolFrame, CoordinateAxis.X, 15);


		boolean loopClosed = false;

		// --- EXPLORATION LOOP ---
		while (!loopClosed) {
			Frame currentPos = robot.getCurrentCartesianPosition(toolFrame);

			// --- RECORDING & LOOP DETECTION ---
			if (recordedPath.isEmpty()) {
				recordedPath.add(currentPos);
				System.out.println("Start point recorded.");
			} else {
				Frame startFrame = recordedPath.get(0);
				Frame lastFrame = recordedPath.get(recordedPath.size() - 1);

				double distToStart = getDistance(currentPos, startFrame);
				double distToLast = getDistance(currentPos, lastFrame);

				// Nur speichern, wenn wir uns bewegt haben
				if (distToLast > RECORD_DIST_THRESHOLD) {
					// Prüfen ob wir wieder am Anfang sind (nach min. 50 Punkten)
					if (recordedPath.size() > 65) {
						System.out.println("50 points recorded! Distance to start: " + distToStart + "mm");
						loopClosed = true;
						break;
					}
					recordedPath.add(currentPos);
					System.out.println("Actual frames: " + currentPos + "Recorded frames: " + recordedPath.size());
				}
			}
			// ----------------------------------
			Frame currentPos2 =
					robot.getCurrentCartesianPosition(
							toolFrame,
							World.Current.getRootFrame()
					);

			double alphaRad;
			JointPosition currentJoints = robot.getCurrentJointPosition();
			alphaRad = currentJoints.get(6); // Joint 7
			double alphaDeg = Math.toDegrees(alphaRad);

			// T7 axis limit check (unwinding)
			if (Math.abs(alphaDeg) >= unwindingThreshold) {
				System.out.println("Unwinding needed at " + String.format("%.1f", alphaDeg) + " deg...");

				tool.move(BasicMotions.linRel(0, 0, 50, robot.getRootFrame()).setCartVelocity(highCartVel));
				recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));

				double unwindRot = alphaRad > 0 ? -Math.PI/2 : Math.PI/2;
				tool.move(BasicMotions.linRel(0, 0, 0, unwindRot, 0, 0, toolFrame).setCartVelocity(highCartVel));
				tool.move(BasicMotions.linRel(0, 0, 0, unwindRot, 0, 0, toolFrame).setCartVelocity(highCartVel));

				recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));

				tool.move(BasicMotions.linRel(0, 0, -50, robot.getRootFrame()).setCartVelocity(highCartVel));
				recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));
				xDirection.invert();
				centerStep = centerStep * (-1);
				continue;
			}

			// Tastbewegung
			mc = tool.move(
					BasicMotions.linRel(xDirection.value() * 17, 0, 0, refFrame)
							.setCartVelocity(lowCartVel)
							.setMode(cicm)
							.breakWhen(cond)
			);

			i += 1;

			if(mc.hasFired(condX)) {
				// back off a bit more then the movement to the edge
				tool.move(BasicMotions.linRel((-1)*xDirection.value() * 20, 0, 0, refFrame)
						.setCartVelocity(lowCartVel)
						.setMode(cicm)
						.breakWhen(cond)
				);
				// now we can do centering like the other one
				System.out.println("--- Starting Centering Routine before edge fails---");

				// 2. Probe RIGHT (+Y in Tool Frame)
				// We move up to 100mm. If we hit the wall, we stop.
				tool.move(BasicMotions.linRel(0, 50, 0, toolFrame)
						.setCartVelocity(40) // Move slow!
						.setMode(cicm)
						.breakWhen(cond));

				// Save Right Wall Position (Use World Frame for calculation)
				Frame rightWall = robot.getCurrentCartesianPosition(toolFrame, World.Current.getRootFrame());

				// Back off slightly (detach from right wall)
				tool.move(BasicMotions.linRel(0, -5, 0, toolFrame).setCartVelocity(50).setMode(cicm));

				// 3. Probe LEFT (-Y in Tool Frame)
				// Move back past center to the left side (distance needs to be large enough to cross the gap)
				tool.move(BasicMotions.linRel(0, -100, 0, toolFrame)
						.setCartVelocity(40)
						.setMode(cicm)
						.breakWhen(cond));

				// Save Left Wall Position
				Frame leftWall = robot.getCurrentCartesianPosition(toolFrame, World.Current.getRootFrame());

				// Back off slightly (detach from left wall)
				tool.move(BasicMotions.linRel(0, 5, 0, toolFrame).setCartVelocity(50).setMode(cicm));

				// 4. Calculate Midpoint
				// We take the rotation from one of the frames (doesn't matter which, they are similar)
				Frame centerFrame = rightWall.copy();

				// Calculate geometric center
				centerFrame.setX((rightWall.getX() + leftWall.getX()) / 2.0);
				centerFrame.setY((rightWall.getY() + leftWall.getY()) / 2.0);
				centerFrame.setZ((rightWall.getZ() + leftWall.getZ()) / 2.0);

				System.out.println("Gap Width: " + getDistance(rightWall, leftWall) + "mm");

				// 5. Move to Center
				// We use LIN to stay straight
				tool.move(BasicMotions.lin(centerFrame).setCartVelocity(100).setMode(cicm));

				// Reset counter
				i = 0;
				System.out.println("--- Centering Finished ---");
				recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));
			}


			if (i > 20 && !mc.hasFired(cond)) {
				System.out.println("--- Starting Centering Routine ---");

				// 2. Probe RIGHT (+Y in Tool Frame)
				// We move up to 100mm. If we hit the wall, we stop.
				IMotionContainer probeRight = tool.move(BasicMotions.linRel(0, 50, 0, toolFrame)
						.setCartVelocity(40) // Move slow!
						.setMode(cicm)
						.breakWhen(cond));

				// Save Right Wall Position (Use World Frame for calculation)
				Frame rightWall = robot.getCurrentCartesianPosition(toolFrame, World.Current.getRootFrame());

				// Back off slightly (detach from right wall)
				tool.move(BasicMotions.linRel(0, -5, 0, toolFrame).setCartVelocity(50).setMode(cicm));

				// 3. Probe LEFT (-Y in Tool Frame)
				// Move back past center to the left side (distance needs to be large enough to cross the gap)
				IMotionContainer probeLeft = tool.move(BasicMotions.linRel(0, -100, 0, toolFrame)
						.setCartVelocity(40)
						.setMode(cicm)
						.breakWhen(cond));

				// Save Left Wall Position
				Frame leftWall = robot.getCurrentCartesianPosition(toolFrame, World.Current.getRootFrame());

				// Back off slightly (detach from left wall)
				tool.move(BasicMotions.linRel(0, 5, 0, toolFrame).setCartVelocity(50).setMode(cicm));

				// 4. Calculate Midpoint
				// We take the rotation from one of the frames (doesn't matter which, they are similar)
				Frame centerFrame = rightWall.copy();

				// Calculate geometric center
				centerFrame.setX((rightWall.getX() + leftWall.getX()) / 2.0);
				centerFrame.setY((rightWall.getY() + leftWall.getY()) / 2.0);
				centerFrame.setZ((rightWall.getZ() + leftWall.getZ()) / 2.0);

				System.out.println("Gap Width: " + getDistance(rightWall, leftWall) + "mm");

				// 5. Move to Center
				// We use LIN to stay straight
				tool.move(BasicMotions.lin(centerFrame).setCartVelocity(100).setMode(cicm));

				// Reset counter
				i = 0;
				System.out.println("--- Centering Finished ---");
				recordedPath.add(robot.getCurrentCartesianPosition(toolFrame));
			}

			if (mc.hasFired(cond)) {
				// automatic direction
				force = robot.getExternalForceTorque(toolFrame).getForce();

				// Einfache Logik basierend auf Y-Kraft
				if (force.getY() * xDirection.value() < 0) {
					yDirection.setNegative();
				} else if (force.getY() * xDirection.value() > 0) {
					yDirection.setPositive();
				}

				// back off
				tool.move(BasicMotions.linRel(-xDirection.value() * backOff, 0, 0, refFrame)
						.setCartVelocity(lowCartVel).setMode(cicm));

				// rotate TCP
				tool.move(BasicMotions.linRel(0, 0, 0, yDirection.value() * yawStep, 0, 0, toolFrame)
						.setCartVelocity(lowCartVel).setMode(cicm));
				i=0;

				// re-centering
				tool.move(BasicMotions.linRel(0, yDirection.value() * centerStep, 0, toolFrame)
						.setCartVelocity(lowCartVel).setMode(cicm));

			}
		}

		// --- REPLAY PHASE ---
		saveAndReplayPath();
	}

	private void saveAndReplayPath() {
		System.out.println("Exploration finished. Recorded " + recordedPath.size() + " frames.");

		if (recordedPath.size() < 2) {
			System.out.println("Not enough frames to replay.");
			return;
		}

		// Optional: Pfad auf Festplatte speichern (wenn DataHandler erweitert wurde)
		// DataHandler.savePath("RecordedLoop", recordedPath);

		System.out.println("Moving to start of recorded path...");

		moveUp();
		// Zum ersten Punkt bewegen (sicher ist sicher: etwas anheben beim Anflug)
		Frame startFrame = recordedPath.get(0).copy();
		Frame approachFrame = new Frame(Transformation.ofTranslation(0, 0, 50)
				.compose(startFrame.getTransformationProvider().getTransformation()));
		tool.moveAsync((BasicMotions.ptp(approachFrame).setJointVelocityRel(0.6).setBlendingCart(30)));
		tool.move(BasicMotions.lin(approachFrame).setCartVelocity(150));

		tool.move(BasicMotions.lin(startFrame).setCartVelocity(100));

		System.out.println("Replaying path using MotionBatch (SPL)...");

		// Create list for motion batch
		List<RobotMotion<?>> motionList = new ArrayList<>();

		// Put SPL movement to the motion batch
		for (int i = 1; i < recordedPath.size(); i++) {
			// BasicMotions.spl is a SPL "segment"
			SPL splSegment = BasicMotions.spl(recordedPath.get(i));
			motionList.add(splSegment);
		}

		// we make array from list
		RobotMotion<?>[] motionArray = motionList.toArray(new RobotMotion<?>[0]);

		// Create motion batch form aray
		MotionBatch batch = new MotionBatch(motionArray);

		// 25% maximum vel
		batch.setJointVelocityRel(0.3); // Schneller als beim Tasten

		// MOVE IT BABY
		tool.move(batch);

		System.out.println("Replay finished!");
	}

	private double getDistance(Frame f1, Frame f2) {
		double dx = f1.getX() - f2.getX();
		double dy = f1.getY() - f2.getY();
		double dz = f1.getZ() - f2.getZ();
		return Math.sqrt(dx*dx + dy*dy + dz*dz);
	}
}