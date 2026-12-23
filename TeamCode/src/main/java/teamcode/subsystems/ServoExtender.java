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
import ftclib.motor.FtcServoActuator;
import teamcode.Dashboard;
import trclib.motor.TrcServo;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements a Servo Extender Subsystem: one or two servos (e.g. one on each side of a linkage) move a
 * mechanism between two positions, retracted and extended (extend, retract, TogglePos; PresetPosUp/PresetPosDown also
 * extend/retract). Analog control speed controls it, e.g. to find the two positions.
 * <p>
 * Positions are the fraction of the servo travel between the two ends: 0 = retracted (servo at LOGICAL_MIN_POS), 1 =
 * extended (servo at LOGICAL_MAX_POS). A linkage's extension is usually not proportional to the servo position, so
 * there are no positions in between: only the two ends are meaningful.
 * </p>
 * <p>
 * Options (switches in Params): a second servo (follower, e.g. one on each side, mirrored). Turn it on if the robot
 * has it and delete its code if it never will; a switch that stays can turn it off while its hardware isn't built yet
 * or while debugging, and the subsystem still works without it.
 * </p>
 * <p>
 * Tuning (FtcTest Tune Subsystem): the tune item SERVO_NAME finds the two ends. Start button moves the servo to the
 * Dashboard target as a logical position (0 to 1), DpadUp/DpadDown move it to LOGICAL_MAX_POS/LOGICAL_MIN_POS, Back
 * button stops it. Find the servo positions of the retracted and extended ends and copy them into LOGICAL_MIN_POS and
 * LOGICAL_MAX_POS.
 * </p>
 */
public class ServoExtender extends TrcSubsystem<ServoExtender.Action>
{
    public static final String SUBSYSTEM_NAME = "ServoExtender";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        // Second servo moving together with the first (it follows the first).
        private static final boolean HAS_FOLLOWER_SERVO         = true;

        public static final String SERVO_NAME                   = SUBSYSTEM_NAME + ".servo";
        public static final boolean SERVO_INVERTED              = false;

        // HAS_FOLLOWER_SERVO only.
        public static final String FOLLOWER_SERVO_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final boolean FOLLOWER_SERVO_INVERTED     = !SERVO_INVERTED;

        // Servo positions (0 to 1) at the retracted and extended ends.
        public static final double LOGICAL_MIN_POS              = 0.1;
        public static final double LOGICAL_MAX_POS              = 0.8;
        // Positions: the fraction of the travel between the ends.
        public static final double RETRACT_POS                  = 0.0;
        public static final double EXTEND_POS                   = 1.0;
        public static final double TURTLE_POS                   = RETRACT_POS;
        // Fastest the servo moves under analog (stick) control, in travels per second (1.0: end to end in a second):
        // setPower speed controls the servo by stepping its position at power times this rate.
        public static final double MAX_STEP_RATE                = 1.0;
        public static final double POS_PRESET_TOLERANCE         = 0.05;
        public static final double[] posPresets                 = {RETRACT_POS, EXTEND_POS};
    }   //class Params

    public enum Action
    {
        TogglePos,
        PresetPosUp,
        PresetPosDown
    }   //enum Action

    private final FtcDashboard dashboard;
    private final TrcServo servo;
    private double prevPower = 0.0;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    // A servo reports its last commanded position.
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", null);
    private final TrcDataLog.DoubleEntry logicalPosEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/logicalPos", null);

    /**
     * Constructor: Creates an instance of the object.
     */
    public ServoExtender()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        dashboard = FtcDashboard.getInstance();
        FtcServoActuator.Params servoParams = new FtcServoActuator.Params()
            .setPrimaryServo(Params.SERVO_NAME, Params.SERVO_INVERTED)
            .setPhysicalPosRange(Params.RETRACT_POS, Params.EXTEND_POS)
            .setLogicalPosRange(Params.LOGICAL_MIN_POS, Params.LOGICAL_MAX_POS)
            .setMaxStepRate(Params.MAX_STEP_RATE)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_FOLLOWER_SERVO)
        {
            servoParams.setFollowerServo(Params.FOLLOWER_SERVO_NAME, Params.FOLLOWER_SERVO_INVERTED);
        }

        servo = new FtcServoActuator(servoParams).getServo();

    }   //ServoExtender

    /**
     * This method returns the created servo.
     *
     * @return created servo.
     */
    public TrcServo getServo()
    {
        return servo;
    }   //getServo

    /**
     * This method checks if the extender is extended (its last commanded position).
     *
     * @return true if extended, false otherwise.
     */
    public boolean isExtended()
    {
        return servo.getPosition() == Params.EXTEND_POS;
    }   //isExtended

    /**
     * This method extends the extender.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the servo, null if none.
     * @param delay specifies the delay in seconds before extending.
     * @param completionEvent specifies the event to signal when done, null if none.
     * @param timeout specifies the time in seconds the move is assumed to take (the servo has no feedback).
     */
    public void extend(String owner, double delay, TrcEvent completionEvent, double timeout)
    {
        servo.setPosition(owner, delay, Params.EXTEND_POS, completionEvent, timeout);
    }   //extend

    /**
     * This method extends the extender now.
     */
    public void extend()
    {
        extend(null, 0.0, null, 0.0);
    }   //extend

    /**
     * This method retracts the extender.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the servo, null if none.
     * @param delay specifies the delay in seconds before retracting.
     * @param completionEvent specifies the event to signal when done, null if none.
     * @param timeout specifies the time in seconds the move is assumed to take (the servo has no feedback).
     */
    public void retract(String owner, double delay, TrcEvent completionEvent, double timeout)
    {
        servo.setPosition(owner, delay, Params.RETRACT_POS, completionEvent, timeout);
    }   //retract

    /**
     * This method retracts the extender now.
     */
    public void retract()
    {
        retract(null, 0.0, null, 0.0);
    }   //retract

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        servo.cancel();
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
        // Servos don't need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        servo.setPosition(Params.TURTLE_POS);
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem: the stick speed controls the
     * servo (see MAX_STEP_RATE).
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies an array of analog values.
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        double power = inputs[0];

        if (power != prevPower)
        {
            servo.setPower(power);
            prevPower = power;
        }
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action.
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        switch (action)
        {
            case TogglePos:
                if (isExtended())
                {
                    retract();
                }
                else
                {
                    extend();
                }
                servo.tracer.traceInfo(instanceName, ">>>>> Toggle Extender: extended=" + isExtended());
                break;

            case PresetPosUp:
                servo.presetPositionUp(null);
                servo.tracer.traceInfo(instanceName, ">>>>> ServoExtender preset position up.");
                break;

            case PresetPosDown:
                servo.presetPositionDown(null);
                servo.tracer.traceInfo(instanceName, ">>>>> ServoExtender preset position down.");
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item: GoToTarget moves the servo to the Dashboard target as a logical
     * position, NextTargetUp/NextTargetDown to LOGICAL_MAX_POS/LOGICAL_MIN_POS, Stop stops it.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.SERVO_NAME))
        {
            switch (action)
            {
                case GoToTarget:
                    servo.setLogicalPosition(Dashboard.TuneSubsystem.target);
                    break;

                case NextTargetUp:
                case NextTargetDown:
                    double target = action == TuneAction.NextTargetUp? Params.LOGICAL_MAX_POS: Params.LOGICAL_MIN_POS;
                    servo.setLogicalPosition(target);
                    TuneHelper.showTarget(target);
                    break;

                case Stop:
                    servo.cancel();
                    break;
            }
            servo.tracer.traceInfo(
                instanceName, "Tune %s: action=%s, target=%.3f", tuneItemName, action, Dashboard.TuneSubsystem.target);
        }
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
     * This method appends the servo state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        posEntry.append(servo.getPosition());
        logicalPosEntry.append(servo.getLogicalPosition());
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
                lineNum++, "%s: pos=%.3f, logicalPos=%.3f, extended=%s",
                SUBSYSTEM_NAME, posEntry.getLastValue(), logicalPosEntry.getLastValue(), isExtended());
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard: the logical
     * position the servo is at, as the starting target.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.SERVO_NAME))
        {
            TuneHelper.showTarget(servo.getLogicalPosition());
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. A servo has none: the target is
     * applied by tuneSubsystem.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
    }   //updateParamsFromDashboard

}   //class ServoExtender
