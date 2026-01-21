package robot;

import com.kuka.roboticsAPI.deviceModel.JointPosition;
import com.kuka.roboticsAPI.deviceModel.PoseInformation;
import com.kuka.roboticsAPI.geometricModel.ITransformationProvider;
import com.kuka.roboticsAPI.geometricModel.math.ITransformation;
import com.kuka.roboticsAPI.geometricModel.math.Transformation;

public class SimulatedTransformationProvider implements ITransformationProvider {
    private static volatile ITransformation transformation = Transformation.IDENTITY;
    private static volatile JointPosition joints = new JointPosition(0, 0, 0, 0, 0, 0, 0);

    public void setTransformation(ITransformation t) {
        transformation = t;
    }

    public void setJoints(JointPosition j) {
        joints = j;
    }

    @Override
    public boolean isStatic() {
        return false;
    }

    @Override
    public PoseInformation getPoseInformation() {
        return new PoseInformation(transformation, null, joints, transformation, null, joints);
    }

    @Override
    public ITransformation getTransformation() {
        return transformation;
    }

    @Override
    public String getUniqueName() {
        return "SimulatedProvider";
    }
}
