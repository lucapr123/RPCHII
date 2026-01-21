package robot;

import com.kuka.roboticsAPI.controllerModel.Controller;
import com.kuka.roboticsAPI.controllerModel.ExecutionService;
import com.kuka.roboticsAPI.controllerModel.RequestService;
import com.kuka.roboticsAPI.commandModel.IControllerCommand;
import com.kuka.roboticsAPI.executionModel.ICommandContainer;
import com.kuka.roboticsAPI.executionModel.IContainerStateListener;
import com.kuka.common.ParameterSet;
import com.kuka.roboticsAPI.requestModel.IRequest;
import com.kuka.roboticsAPI.requestModel.GetDeviceListRequest;
import com.kuka.roboticsAPI.deviceModel.Device;
import com.kuka.roboticsAPI.sensorModel.GetSensorDataRequest;
import com.kuka.roboticsAPI.sensorModel.TorqueSensorData;
import com.kuka.roboticsAPI.sensorModel.ForceSensorData;
import com.kuka.roboticsAPI.geometricModel.math.Vector;
import java.util.ArrayList;

public class SimulatedController extends Controller {
    public SimulatedController(com.kuka.roboticsAPI.RoboticsAPIContext context) {
        super(context, "SimulatedController");
        setParameters(new ParameterSet());
    }

    @Override
    protected RequestService createRequestServiceInstance() {
        return new RequestService() {
            @Override
            public Object performRequest(IRequest request) {
                if (request instanceof GetDeviceListRequest) {
                    GetDeviceListRequest gdlr = (GetDeviceListRequest) request;
                    gdlr.setResult(new ArrayList<Device>(), new ArrayList<ParameterSet>());
                    return gdlr.getResult();
                } else if (request instanceof GetSensorDataRequest) {
                    GetSensorDataRequest gsd = (GetSensorDataRequest) request;
                    String deviceName = gsd.getDevice().getName();
                    if (deviceName.contains("Torque")) {
                        gsd.setResult(new TorqueSensorData(new double[7]));
                    } else if (deviceName.contains("Force")) {
                        gsd.setResult(WireloopSimulator.getInstance().getExternalForce());
                    } else {
                        // Default empty data
                        try {
                            if (gsd.getDevice().getClass().getName().contains("Torque")) {
                                gsd.setResult(new TorqueSensorData(new double[7]));
                            } else {
                                Vector zero = Vector.of(0, 0, 0);
                                gsd.setResult(new ForceSensorData(zero, zero, zero, zero));
                            }
                        } catch (Exception e) {}
                    }
                    return gsd.getResult();
                }
                return null;
            }
        };
    }

    @Override
    protected ExecutionService createExecutionServiceInstance() {
        return new ExecutionService() {
            @Override
            public ICommandContainer beginExecution(IControllerCommand command, IContainerStateListener listener) {
                return null;
            }

            @Override
            public void cancel(ICommandContainer container) {
            }

            @Override
            public void cancelAll() {
            }
        };
    }
}
