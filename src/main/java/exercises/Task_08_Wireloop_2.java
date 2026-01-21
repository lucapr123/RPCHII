package exercises;

import com.kuka.common.ThreadUtil;
import com.kuka.roboticsAPI.conditionModel.ForceCondition;
import com.kuka.roboticsAPI.geometricModel.*;
import com.kuka.roboticsAPI.geometricModel.math.CoordinateAxis;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import robot.ExecutionController;
import robot.SunriseConnector;
import utility.DataHandler;
import utility.SingleInstanceChecker;

import com.kuka.roboticsAPI.RoboticsAPIContext;
import com.kuka.roboticsAPI.applicationModel.RoboticsAPIApplication;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.sensorModel.TorqueSensorData;
import com.kuka.roboticsAPI.geometricModel.math.Transformation;
import com.kuka.roboticsAPI.motionModel.BasicMotions;
import com.kuka.roboticsAPI.motionModel.RelativeLIN;
import com.kuka.roboticsAPI.motionModel.controlModeModel.CartesianImpedanceControlMode;
import com.kuka.roboticsAPI.geometricModel.math.Vector;

public class Task_08_Wireloop_2 extends RoboticsAPIApplication {

	public Task_08_Wireloop_2(RoboticsAPIContext context) {
		super(context);
	}

	public static void main(String[] args) {
		RoboticsAPIContext.useGracefulInitialization(true);

		// check if another robot application is already running
		new SingleInstanceChecker().start();

		// initialization
		Task_08_Wireloop_2 app = new Task_08_Wireloop_2(
				RoboticsAPIContext.createFromResource(Task_08_Wireloop_2.class, "RoboticsAPI.config.xml"));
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

	/**
	 * This class can be used to track the movement direction during the exploration. It can be set to POSITIVE and
	 * NEGATIVE and be toggled between both. Using value() returns the 1 or -1, respectively.
	 *
	 * @author seid_da
	 *
	 */
	public static class Direction {

		public static final int POSITIVE = 1;
		public static final int NEGATIVE = -1;

		private int value;

		private Direction(int value) {
			this.value = value;
		}

		/**
		 * Create a new Direction instace with POSITIVE value.
		 *
		 * @return Direction instance with value() returning 1.
		 */
		public static Direction POSITIVE() {
			return new Direction(POSITIVE);
		}

		/**
		 * Create a new Direction instace with NEGATIVE value.
		 *
		 * @return Direction instance with value() returning -1.
		 */
		public static Direction NEGATIVE() {
			return new Direction(NEGATIVE);
		}

		/**
		 * Toggle the value of this Direction instance between 1 and -1.
		 */
		public void invert() {
			this.value *= -1;
		}

		/**
		 * Set the value of this Direction instance to 1.
		 */
		public void setPositive() {
			this.value = 1;
		}

		/**
		 * Set the value of this Direction instance to -1.
		 */
		public void setNegative() {
			this.value = -1;
		}

		/**
		 * Returns the current direction as an integer factor (1 or -1).
		 *
		 * @return Signed int representing the direction.
		 */
		public final int value() {
			return value;
		}

		/**
		 * Returns the String representation of the current direction.
		 */
		public String toString() {
			return "" + value;
		}
	}

	private Direction xDirection = Direction.POSITIVE();
	private Direction yDirection = Direction.POSITIVE();

	private final double lowCartVel = 300;
	private final double highCartVel = 300;

	private final double moveUpDownDistance = 30;

	private Frame wireloopStart = null;

	private CartesianImpedanceControlMode cicm;

	LBR robot;
	Tool tool;
	ObjectFrame toolFrame;

	private void moveUp() {
		RelativeLIN motion = BasicMotions.linRel(0, 0, moveUpDownDistance, robot.getRootFrame());
		tool.move(motion.setCartVelocity(highCartVel));
	}

	private void moveDown() {
		RelativeLIN motion = BasicMotions.linRel(0, 0, -moveUpDownDistance, robot.getRootFrame());
		tool.move(motion.setCartVelocity(highCartVel));
	}

	final double backOff = 0.5;                 // mm
	final double forwardStep = 20.0;             // mm
	final double yawStep = Math.toRadians(6.0); // rad
	final int maxYawTries = 200;
	final double unwindingThreshold = 140;    // degrees
	IMotionContainer mc = null;
	Vector force = null;


	@Override
	public void run() {
		robot = SunriseConnector.getRobot();
		tool = SunriseConnector.getTool();
		toolFrame = tool.getDefaultMotionFrame();
		ObjectFrame refFrame = toolFrame;

		System.out.println("Starting " + this.getClass().getSimpleName());

		/** load start position [perviously teached] and define starting direction */
		wireloopStart = DataHandler.loadFrame("F1");

		xDirection = Direction.NEGATIVE();

		/** configure impedance control mode */
		cicm = new CartesianImpedanceControlMode();
		cicm.parametrize(CartDOF.TRANSL).setStiffness(2000);
		cicm.parametrize(CartDOF.ROT).setStiffness(300);

		// SunriseConnector.goFront();

		/** move to start position in two steps: first to the position 5 cm above the start and then vertical */
		Frame aboveWireloopStart = new Frame(Transformation.ofTranslation(0, 0, 50)
				.compose(wireloopStart.getTransformationProvider().getTransformation()));
		tool.moveAsync((BasicMotions.ptp(aboveWireloopStart).setJointVelocityRel(0.6).setBlendingCart(10)));
		tool.move(BasicMotions.lin(wireloopStart).setCartVelocity(150));


		ForceCondition cond = ForceCondition.createNormalForceCondition(toolFrame, CoordinateAxis.X, 5);

		while (true) {
			Frame currentPos = robot.getCurrentCartesianPosition(toolFrame, com.kuka.roboticsAPI.geometricModel.World.Current.getRootFrame());
			JointPosition currentJoints = robot.getCurrentJointPosition();
			double alphaRad = currentJoints.get(6); // Joint 7
			double alphaDeg = Math.toDegrees(alphaRad);

			TorqueSensorData torqueData = robot.getMeasuredTorque();
			double j7Torque = torqueData.getTorqueValues()[6];

			System.out.printf("[LOG] Pos: X=%.1f Y=%.1f Z=%.1f A=%.3f J7_pos=%.1f J7_torque=%.1f\n",
					currentPos.getX(), currentPos.getY(), currentPos.getZ(), currentPos.getAlphaRad(), alphaDeg, j7Torque);

			// T7 axis limit check (unwinding)
			if (Math.abs(alphaDeg) >= unwindingThreshold) {
				System.out.println("T7 axis limit reached (" + String.format("%.1f", alphaDeg) + " deg). Unwinding...");

				// go up 50 at the same position
				tool.move(BasicMotions.linRel(0, 0, 50, robot.getRootFrame()).setCartVelocity(highCartVel));

				// rotate 180 degrees in the direction of 0 degrees
				double unwindRot = alphaRad > 0 ? -Math.PI : Math.PI;
				tool.move(BasicMotions.linRel(0, 0, 0, 0, 0, unwindRot, toolFrame).setCartVelocity(highCartVel));

				// go down again
				tool.move(BasicMotions.linRel(0, 0, -50, robot.getRootFrame()).setCartVelocity(highCartVel));

				// account for 180 flip: invert movement and sensing logic
				xDirection.invert();
				System.out.println("Unwinding complete. Continuing with xDirection=" + xDirection);
				continue;
			}

			mc = tool.move(
					BasicMotions.linRel(xDirection.value() * 6.0, 0, 0, refFrame)
							.setCartVelocity(lowCartVel)
							.setMode(cicm)
							.breakWhen(cond)
			);

			if (mc.hasFired(cond)) {

				// automatic direction
				force = robot.getExternalForceTorque(toolFrame).getForce();
				System.out.printf("Collision detected! Force: [%.1f; %.1f; %.1f]\n", force.getX(), force.getY(), force.getZ());

				// Use xDirection to correctly interpret force signs after a 180 flip
				if (force.getY() * xDirection.value() < 0) {
					System.out.println("Hit on RIGHT side -> Turning RIGHT (Negative yDirection)");
					yDirection.setNegative();
				} else if (force.getY() * xDirection.value() > 0) {
					System.out.println("Hit on LEFT side -> Turning LEFT (Positive yDirection)");
					yDirection.setPositive();
				} else {
					// Direct hit on back, try to turn in last used direction or default
					System.out.println("Hit on BACK side -> Continuing turn in current direction: " + yDirection);
				}

				// back off dude!
				tool.move(
						BasicMotions.linRel(-xDirection.value() * backOff, 0, 0, refFrame)
								.setCartVelocity(lowCartVel)
								.setMode(cicm)
				);

				if (yDirection.value() < 0) {
					// rotate TCP around Z
					tool.move(
							BasicMotions.linRel(0, 0, 0, yDirection.value() * yawStep, 0, 0, toolFrame)
									.setCartVelocity(lowCartVel)
									.setMode(cicm)

					);
				}

				if (yDirection.value() > 0) {
					// rotate TCP around Z
					tool.move(
							BasicMotions.linRel(0, 0, 0, yDirection.value() * yawStep, 0, 0, toolFrame)
									.setCartVelocity(lowCartVel)
									.setMode(cicm)

					);
				}
//
//					// try forward again
//					IMotionContainer tryMove = tool.move(
//							BasicMotions.linRel(xDirection.value() * forwardStep, 0, 0, refFrame)
//									.setCartVelocity(lowCartVel)
//									.setMode(cicm)
//									.breakWhen(cond)
//					);
//
//					// if no collision
//					if (!tryMove.hasFired(cond)) {
//						break;
//					}
//
//					// if still collision: back off and remain in rotation loop
//					tool.move(
//							BasicMotions.linRel(-xDirection.value() * backOff, 0, 0, refFrame)
//									.setCartVelocity(lowCartVel)
//									.setMode(cicm)
			}
		}
	}
}
