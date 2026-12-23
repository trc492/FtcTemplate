/*
 * Copyright (c) 2025 Titan Robotics Club (http://www.titanrobotics.com)
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package teamcode.subsystems;

import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator.MotorType;
import ftclib.subsystem.FtcRollerIntake;
import teamcode.Dashboard;
import teamcode.Robot;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcTriggerThresholdRange;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcRollerIntake.TriggerAction;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements an Intake Subsystem: one or two motors spin rollers that pull the game element in (intake) or
 * push it out (eject). Sensors at the entry (front) and the exit (back) of the intake let it run by itself: sensor
 * intake (ToggleSensorIntake) runs until the exit sensor sees the element. Manual intake (ToggleManualIntake) runs it
 * until turned off. Auto pickup (ToggleAutoPickup) runs TaskAutoPickup (drive to the element, optionally by vision,
 * and pick it up).
 * <p>
 * Options (switches in Params): a second motor (follower), and each sensor (FRONT_SENSOR, BACK_SENSOR: none, a
 * digital input such as a beam break or a limit switch, or an analog input such as a distance sensor with a trigger
 * range). Set the ones the robot has and delete the code of the ones it never will; a switch that stays can turn a
 * feature off while its hardware isn't built yet or while debugging, and the intake still works without it (no sensor
 * intake without the exit sensor).
 * </p>
 */
public class Intake extends TrcSubsystem<Intake.Action>
{
    public static final String SUBSYSTEM_NAME = "Intake";
    private static final boolean NEED_ZERO_CAL = false;

    /**
     * This enum specifies an intake sensor.
     */
    public enum IntakeSensor
    {
        // No sensor.
        None,
        // Digital input (e.g. a beam break or a limit switch): active while the element is there.
        DigitalInput,
        // Analog input (e.g. an analog distance sensor): the element is there while the value stays in the trigger
        // range for the settling time.
        AnalogInput
    }   //enum IntakeSensor

    public static final class Params
    {
        // Second motor driving the rollers together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Sensor at the entry of the intake: here it only reports (NoAction), e.g. to see an element arriving.
        private static final IntakeSensor FRONT_SENSOR          = IntakeSensor.None;
        // Sensor at the exit of the intake: sensor intake finishes when it sees the element (FinishOnTrigger).
        private static final IntakeSensor BACK_SENSOR           = IntakeSensor.DigitalInput;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String PRIMARY_MOTOR_NAME           = SUBSYSTEM_NAME + ".primary";
        public static final boolean PRIMARY_MOTOR_INVERTED      = true;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final boolean FOLLOWER_MOTOR_INVERTED     = !PRIMARY_MOTOR_INVERTED;

        // FRONT_SENSOR other than None. DigitalInput: inverted if it reads false with the element there. AnalogInput:
        // the element is there while the value stays between the thresholds for the settling time (seconds).
        public static final String FRONT_SENSOR_NAME            = SUBSYSTEM_NAME + ".frontSensor";
        public static final boolean FRONT_SENSOR_INVERTED       = false;
        public static final double FRONT_LOWER_THRESHOLD        = 0.0;
        public static final double FRONT_UPPER_THRESHOLD        = 2.0;
        public static final double FRONT_SETTLING_TIME          = 0.05;

        // BACK_SENSOR other than None (same as the front sensor).
        public static final String BACK_SENSOR_NAME             = SUBSYSTEM_NAME + ".backSensor";
        public static final boolean BACK_SENSOR_INVERTED        = false;
        public static final double BACK_LOWER_THRESHOLD         = 0.0;
        public static final double BACK_UPPER_THRESHOLD         = 2.0;
        public static final double BACK_SETTLING_TIME           = 0.05;

        public static final double INTAKE_POWER                 = 1.0;  // Intake forward
        public static final double EJECT_POWER                  = 1.0;  // Eject forward
        public static final double RETAIN_POWER                 = 0.0;
        public static final double INTAKE_FINISH_DELAY          = 0.0;
        public static final double EJECT_FINISH_DELAY           = 0.5;
    }   //class Params

    public enum Action
    {
        ToggleAutoPickup,
        ToggleManualIntake,
        ToggleSensorIntake
    }   //enum Action

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final TrcRollerIntake intake;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.BooleanEntry hasObjectEntry = new TrcDataLog.BooleanEntry(SUBSYSTEM_NAME + "/hasObject");

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public Intake(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;
        dashboard = FtcDashboard.getInstance();
        FtcRollerIntake.Params intakeParams = new FtcRollerIntake.Params()
            .setPrimaryMotor(
                Params.PRIMARY_MOTOR_NAME, Params.MOTOR_TYPE, Params.PRIMARY_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED)
            .setPowerLevels(Params.INTAKE_POWER, Params.EJECT_POWER, Params.RETAIN_POWER)
            .setFinishDelays(Params.INTAKE_FINISH_DELAY, Params.EJECT_FINISH_DELAY);

        if (Params.HAS_TWO_MOTORS)
        {
            intakeParams.addFollowerMotor(
                Params.FOLLOWER_MOTOR_NAME, Params.MOTOR_TYPE, Params.FOLLOWER_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED);
        }

        switch (Params.FRONT_SENSOR)
        {
            case DigitalInput:
                intakeParams.setFrontDigitalInputTrigger(
                    Params.FRONT_SENSOR_NAME, Params.FRONT_SENSOR_INVERTED, TriggerAction.NoAction, null, null, null);
                break;

            case AnalogInput:
                intakeParams.setFrontAnalogInputTrigger(
                    Params.FRONT_SENSOR_NAME,
                    createTriggerParams(
                        Params.FRONT_LOWER_THRESHOLD, Params.FRONT_UPPER_THRESHOLD, Params.FRONT_SETTLING_TIME),
                    TriggerAction.NoAction, null, null, null);
                break;

            case None:
            default:
                break;
        }

        switch (Params.BACK_SENSOR)
        {
            case DigitalInput:
                intakeParams.setBackDigitalInputTrigger(
                    Params.BACK_SENSOR_NAME, Params.BACK_SENSOR_INVERTED, TriggerAction.FinishOnTrigger, null, null,
                    null);
                break;

            case AnalogInput:
                intakeParams.setBackAnalogInputTrigger(
                    Params.BACK_SENSOR_NAME,
                    createTriggerParams(
                        Params.BACK_LOWER_THRESHOLD, Params.BACK_UPPER_THRESHOLD, Params.BACK_SETTLING_TIME),
                    TriggerAction.FinishOnTrigger, null, null, null);
                break;

            case None:
            default:
                break;
        }

        intake = new FtcRollerIntake(SUBSYSTEM_NAME, intakeParams).getIntake();
    }   //Intake

    /**
     * This method creates the trigger range of an analog sensor (AnalogInput): the element is there while the value
     * stays between the thresholds for the settling time.
     *
     * @param lowerThreshold specifies the lower threshold.
     * @param upperThreshold specifies the upper threshold.
     * @param settlingTime specifies the settling time in seconds.
     * @return trigger parameters.
     */
    private static TrcTriggerThresholdRange.TriggerParams createTriggerParams(
        double lowerThreshold, double upperThreshold, double settlingTime)
    {
        return new TrcTriggerThresholdRange.TriggerParams(lowerThreshold, upperThreshold, settlingTime);
    }   //createTriggerParams

    /**
     * This method returns the created intake.
     *
     * @return created intake.
     */
    public TrcRollerIntake getIntake()
    {
        return intake;
    }   //getIntake

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        intake.cancel();
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        // Intake does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // The intake has nothing to retract.
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies an array of analog values.
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        // The intake has no analog control.
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action (ToggleAutoPickup: Boolean, true to use vision).
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        switch (action)
        {
            case ToggleAutoPickup:
                if (robot.autoPickupTask == null)
                {
                    intake.tracer.traceWarn(instanceName, "Auto Pickup needs TaskAutoPickup (useAutoPickup).");
                }
                else if (robot.autoPickupTask.isActive())
                {
                    robot.autoPickupTask.cancel();
                    intake.tracer.traceInfo(instanceName, ">>>>> Cancel Auto Pickup.");
                }
                else
                {
                    boolean useVision = context != null && (Boolean) context;
                    robot.autoPickupTask.autoPickup(instanceName, null, Dashboard.DashboardParams.alliance, useVision);
                    intake.tracer.traceInfo(instanceName, ">>>>> Auto Pickup (useVision=" + useVision + ").");
                }
                break;

            case ToggleSensorIntake:
                if (Params.BACK_SENSOR == IntakeSensor.None)
                {
                    intake.tracer.traceWarn(instanceName, "Sensor Intake needs the exit (back) sensor.");
                }
                else if (intake.isAutoActive())
                {
                    intake.cancel();
                    intake.tracer.traceInfo(instanceName, ">>>>> Cancel Sensor Intake.");
                }
                else
                {
                    intake.autoIntake(instanceName);
                    intake.tracer.traceInfo(instanceName, ">>>>> Sensor Intake.");
                }
                break;

            case ToggleManualIntake:
                if (intake.getPower() == 0.0)
                {
                    intake.setPower(Params.INTAKE_POWER);
                    intake.tracer.traceInfo(instanceName, ">>>>> Manual Intake.");
                }
                else
                {
                    intake.cancel();
                    intake.tracer.traceInfo(instanceName, ">>>>> Cancel Manual Intake.");
                }
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item. The intake has no tune items.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
    }   //tuneSubsystem

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // Not applicable for FTC.
    }   //publishToDashboard

    /**
     * This method appends the intake state to its data log entries. The current costs a hardware read (not in the
     * bulk cache), so it is logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(intake.getPower());
        hasObjectEntry.append(intake.hasObject());
        if (slowLoop)
        {
            currentEntry.append(intake.getCurrent());
        }
    }   //updateDataLog

    /**
     * This method update the dashboard with the subsystem status, from the data log entries (updateDataLog).
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (slowLoop)
        {
            dashboard.displayPrintf(
                lineNum++, "%s: power=%.3f, current=%.3f, hasObject=%s, sensorState=%s/%s, autoActive=%s",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), currentEntry.getLastValue(), hasObjectEntry.getLastValue(),
                intake.getFrontSensorState(), intake.getBackSensorState(), intake.isAutoActive());
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard. The intake has no
     * tune items.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. The intake has no tune items.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
    }   //updateParamsFromDashboard

}   //class Intake
