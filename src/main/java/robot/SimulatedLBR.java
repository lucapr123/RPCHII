package robot;

import com.kuka.roboticsAPI.deviceModel.LBR;
import com.kuka.roboticsAPI.geometricModel.AbstractFrame;
import com.kuka.roboticsAPI.geometricModel.ITransformationProvider;
import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import com.kuka.roboticsAPI.geometricModel.ObjectFrame;

public class SimulatedLBR extends LBR {
    private SimulatedTransformationProvider provider;

    public SimulatedLBR(com.kuka.roboticsAPI.RoboticsAPIContext context) {
        super(new SimulatedController(context), "SimulatedLBR");
        getController().initialize();
        
        // Ensure robot base is attached to world
        try {
            java.lang.reflect.Method setParent = com.kuka.roboticsAPI.geometricModel.ObjectFrame.class.getDeclaredMethod("setParent", com.kuka.roboticsAPI.geometricModel.AbstractFrame.class);
            setParent.setAccessible(true);
            setParent.invoke(getRootFrame(), com.kuka.roboticsAPI.geometricModel.World.Current.getRootFrame());
        } catch (Exception e) {
            e.printStackTrace();
        }
    }

    public void setJointPosition(JointPosition joints) {
        getSimProvider().setJoints(joints);
    }

    public void setFlangeTransformation(com.kuka.roboticsAPI.geometricModel.math.ITransformation t) {
        getSimProvider().setTransformation(t);
    }

    private SimulatedTransformationProvider getSimProvider() {
        if (provider == null) {
            provider = new SimulatedTransformationProvider();
        }
        return provider;
    }

    @Override
    protected void initGmsSensorLimits() {}

    @Override
    public void setESMState(String state) {}

    @Override
    public void setSafetyWorkpiece(com.kuka.roboticsAPI.geometricModel.PhysicalObject workpiece) {}

    @Override
    protected ITransformationProvider createBaseFlangeTransformationProvider() {
        return getSimProvider();
    }

    @Override
    protected JointPosition getInitialHomePosition() {
        return new JointPosition(0,0,0,0,0,0,0);
    }

    @Override
    public JointPosition getInverseKinematicFromFrameAndRedundancy(AbstractFrame frame) {
        return new JointPosition(0,0,0,0,0,0,0);
    }

    @Override
    public ForceSensorData getExternalForceTorque(AbstractFrame frame) {
        return WireloopSimulator.getInstance().getExternalForce();
    }
}
