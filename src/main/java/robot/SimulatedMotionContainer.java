package robot;

import com.kuka.roboticsAPI.commandModel.ICommandRuntimeData;
import com.kuka.roboticsAPI.conditionModel.ICondition;
import com.kuka.roboticsAPI.executionModel.ExecutionState;
import com.kuka.roboticsAPI.executionModel.IFiredConditionInfo;
import com.kuka.roboticsAPI.motionModel.IMotion;
import com.kuka.roboticsAPI.motionModel.IMotionContainer;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.TimeoutException;
import com.kuka.roboticsAPI.commandModel.IControllerCommand;

public class SimulatedMotionContainer implements IMotionContainer {
    private final boolean fired;
    private final ICondition condition;

    public SimulatedMotionContainer(boolean fired, ICondition condition) {
        this.fired = fired;
        this.condition = condition;
    }

    @Override public boolean hasFired(ICondition condition) { 
        return fired && this.condition == condition; 
    }
    
    @Override public void cancel() {}
    @Override public void await() {}
    @Override public void await(long timeout, TimeUnit unit) throws TimeoutException {}
    @Override public void validate() {}
    @Override public boolean isFinished() { return true; }
    @Override public boolean hasError() { return false; }
    @Override public String getErrorMessage() { return null; }
    @Override public IFiredConditionInfo getFiredBreakConditionInfo() { return null; }
    @Override public ICommandRuntimeData getRuntimeData() { return null; }
    @Override public IMotion getCurrentMotion() { return null; }
    @Override public IMotion getLastExecutedMotion() { return null; }
    @Override public void append(IMotion motion) {}
    @Override public ExecutionState getState() { return ExecutionState.Finished; }
    @Override public IControllerCommand getCommand() { return null; }
}
