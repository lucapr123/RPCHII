package robot;

import com.kuka.roboticsAPI.geometricModel.Tool;
import com.kuka.roboticsAPI.motionModel.IMotion;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import com.kuka.roboticsAPI.motionModel.KROSMotion;
import com.kuka.roboticsAPI.conditionModel.ICondition;
import java.util.Collection;

public class SimulatedTool extends Tool {
    public SimulatedTool() {
        super("SimulatedTool");
    }

    @Override
    public IMotionContainer move(IMotion motion) {
        ICondition cond = null;
        if (motion instanceof KROSMotion) {
            Collection<ICondition> conditions = ((KROSMotion<?>) motion).getConditions();
            if (conditions != null && !conditions.isEmpty()) {
                cond = conditions.iterator().next();
            }
        }
        return WireloopSimulator.getInstance().executeMotion(motion, cond);
    }

    @Override
    public IMotionContainer moveAsync(IMotion motion) {
        return move(motion);
    }
}
