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
import ftclib.subsystem.FtcDifferentialServoWrist;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcDifferentialServoWrist;
import trclib.subsystem.TrcSubsystem;

/**
 * This class creates the Differential Servo Wrist subsystem. This implementation is a 2-DOF system that consists of
 * two servos. When the two servos rotate in the same direction, the wrist will tilt up and down. When the two servos
 * rotate in opposite direction, the wrist will rotate. Regular servos have a limited range of movement. Because of
 * this, the tilt and rotation of the wrist will limit each other's range of motion. For example, if the wrist is
 * tilted to one extreme end, the wrist cannot rotate. If the wrist is in the middle tilt position, it will have
 * maximum rotation range and vice versa.
 * <p>
 * Tuning is physical: the wrist must be assembled with both servos at their mid point while it is at mid tilt and mid
 * rotation. The tune item TUNE_ASSEMBLY_NAME (FtcTest Tune Subsystem) helps: Start button moves both servos to their
 * mid point (the middle of LOGICAL_MIN_POS to LOGICAL_MAX_POS) and holds them there, Back button stops it. With the
 * servos held, disassemble the wrist, set it at mid tilt and mid rotation, and reassemble it. TILT_POS_OFFSET and
 * ROTATE_POS_OFFSET then give the tilt and rotate angles at that position (e.g. -20 if mid tilt is 20 degrees below
 * the tilt zero), and correct a small error left after assembly.
 * </p>
 */
public class DiffyServoWrist extends TrcSubsystem<DiffyServoWrist.Action>
{
    public static final String SUBSYSTEM_NAME = "DiffyServoWrist";
    public static final String TUNE_ASSEMBLY_NAME = SUBSYSTEM_NAME + ".assembly";
    private static final boolean NEED_ZERO_CAL = false;

    public static class Params
    {
        public static final String SERVO1_NAME                  = SUBSYSTEM_NAME + ".servo1";
        public static final boolean SERVO1_INVERTED             = false;

        public static final String SERVO2_NAME                  = SUBSYSTEM_NAME + ".servo2";
        public static final boolean SERVO2_INVERTED             = !SERVO1_INVERTED;

        public static final double MAX_STEP_RATE                = 300.0;    // deg/sec (max 520)
        public static final double LOGICAL_MIN_POS              = 0.15;
        public static final double LOGICAL_MAX_POS              = 0.85;
        public static final double PHYSICAL_POS_RANGE           = 230.0;
        public static final double TILT_POS_OFFSET              = -20.0;
        public static final double ROTATE_POS_OFFSET            = -1.0;

        public static final double TILT_MIN_POS                 = -90.0;
        public static final double TILT_MAX_POS                 = 90.0;
        public static final double ROTATE_MIN_POS               = -90.0;
        public static final double ROTATE_MAX_POS               = 90.0;
        // Position at init, and for turtle mode (resetState).
        public static final double INIT_TILT_POS                = 90.0;
        public static final double INIT_ROTATE_POS              = 0.0;
        public static final double TURTLE_TILT_POS              = -90.0;
        public static final double TURTLE_ROTATE_POS            = 0.0;

        public static final double POS_PRESET_TOLERANCE         = 1.0;
        public static final double[] tiltPosPresets             = {-110.0, -90.0, -45.0, 0.0, 45.0, 90.0, 110.0};
        public static final double[] rotatePosPresets           = {-90.0, -45.0, 0.0, 45.0, 90.0};
    }   //class Params

    public enum Action
    {
        TiltPresetPosUp,
        TiltPresetPosDown,
        RotatePresetPosUp,
        RotatePresetPosDown
    }   //enum Action

    private final FtcDashboard dashboard;
    public final TrcDifferentialServoWrist wrist;
    private double prevTiltPower = 0.0;
    private double prevRotatePower = 0.0;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    // The positions are the last commanded ones.
    private final TrcDataLog.DoubleEntry tiltPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltPower", null);
    private final TrcDataLog.DoubleEntry tiltPosEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tiltPos", "deg");
    private final TrcDataLog.DoubleEntry rotatePowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rotatePower", null);
    private final TrcDataLog.DoubleEntry rotatePosEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/rotatePos", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public DiffyServoWrist()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        dashboard = FtcDashboard.getInstance();
        FtcDifferentialServoWrist.Params wristParams = new FtcDifferentialServoWrist.Params()
            .setServos(Params.SERVO1_NAME, Params.SERVO1_INVERTED, Params.SERVO2_NAME, Params.SERVO2_INVERTED)
            .setPosRange(
                Params.LOGICAL_MIN_POS, Params.LOGICAL_MAX_POS, Params.PHYSICAL_POS_RANGE, Params.TILT_POS_OFFSET,
                Params.ROTATE_POS_OFFSET)
            .setMaxStepRate(Params.MAX_STEP_RATE)
            .setPositionLimits(Params.TILT_MIN_POS, Params.TILT_MAX_POS, Params.ROTATE_MIN_POS, Params.ROTATE_MAX_POS)
            .setPosPresets(Params.POS_PRESET_TOLERANCE, Params.tiltPosPresets, Params.rotatePosPresets);

        wrist = new FtcDifferentialServoWrist(SUBSYSTEM_NAME, wristParams).getWrist();
        wrist.setPosition(Params.INIT_TILT_POS, Params.INIT_ROTATE_POS);
    }   //DiffyServoWrist

    /**
     * This method returns the wrist tilt position in degrees.
     *
     * @return wrist tilt position.
     */
    public double getTiltPosition()
    {
        return wrist.getTiltPosition();
    }   //getTiltPosition

    /**
     * This method returns the wrist rotate position in degrees.
     *
     * @return wrist rotate position.
     */
    public double getRotatePosition()
    {
        return wrist.getRotatePosition();
    }   //getRotatePosition

    /**
     * This method sets the wrist position.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the subsystem.
     * @param delay specifies the delay in seconds before setting the tilt position of the wrist, can be zero if no
     *        delay.
     * @param tiltPos specifies the physical tilt position of the wrist in degrees.
     * @param rotatePos specifies the physical rotate position of the wrist in degrees, null if not provided for no
     *        change.
     * @param completionEvent specifies an event object to signal when the timeout event has expired.
     * @param timeout specifies a maximum time value the operation should be completed in seconds.
     */
    public void setPosition(
        String owner, double delay, double tiltPos, Double rotatePos, TrcEvent completionEvent, double timeout)
    {
        if (rotatePos != null)
        {
            rotatePos %= 180.0;
            if (rotatePos > 90.0)
            {
                rotatePos -= 180.0;
            }
            else if (rotatePos < -90.0)
            {
                rotatePos += 180.0;
            }
        }
        else
        {
            rotatePos = getRotatePosition();
        }
        wrist.setPosition(owner, delay, tiltPos, rotatePos, completionEvent, timeout);
    }   //setPosition

    /**
     * This method sets the wrist position.
     *
     * @param delay specifies the delay in seconds before setting the tilt position of the wrist, can be zero if no
     *        delay.
     * @param tiltPos specifies the physical tilt position of the wrist in degrees.
     * @param rotatePos specifies the physical rotate position of the wrist in degrees, null if not provided for no
     *        change.
     * @param completionEvent specifies an event object to signal when the timeout event has expired.
     * @param timeout specifies a maximum time value the operation should be completed in seconds.
     */
    public void setPosition(double delay, double tiltPos, Double rotatePos, TrcEvent completionEvent, double timeout)
    {
        setPosition(null, delay, tiltPos, rotatePos, completionEvent, timeout);
    }   //setPosition

    /**
     * This method sets the wrist position.
     *
     * @param tiltPos specifies the physical tilt position of the wrist in degrees.
     * @param rotatePos specifies the physical rotate position of the wrist in degrees, null if not provided for no
     *        change.
     * @param completionEvent specifies an event object to signal when the timeout event has expired.
     * @param timeout specifies a maximum time value the operation should be completed in seconds.
     */
    public void setPosition(double tiltPos, Double rotatePos, TrcEvent completionEvent, double timeout)
    {
        setPosition(null, 0.0, tiltPos, rotatePos, completionEvent, timeout);
    }   //setPosition

    /**
     * This method sets the wrist position.
     *
     * @param tiltPos specifies the physical tilt position of the wrist in degrees.
     * @param rotatePos specifies the physical rotate position of the wrist in degrees, null if not provided for no
     *        change.
     */
    public void setPosition(double tiltPos, Double rotatePos)
    {
        setPosition(null, 0.0, tiltPos, rotatePos, null, 0.0);
    }   //setPosition

    /**
     * This method sets the wrist to the next tilt preset position up from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     */
    public void tiltPresetPositionUp(String owner)
    {
        wrist.tiltPresetPositionUp(owner);
    }   //tiltPresetPositionUp

    /**
     * This method sets the wrist to the next tilt preset position down from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     */
    public void tiltPresetPositionDown(String owner)
    {
        wrist.tiltPresetPositionDown(owner);
    }   //tiltPresetPositionDown

    /**
     * This method sets the wrist to the next rotate preset position up from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     */
    public void rotatePresetPositionUp(String owner)
    {
        wrist.rotatePresetPositionUp(owner);
    }   //rotatePresetPositionUp

    /**
     * This method sets the wrist to the next rotate preset position down from the current position.
     *
     * @param owner specifies the owner ID that will acquire ownership before setting the preset position and will
     *        automatically release ownership when the motor movement is completed, can be null if no ownership
     *        is required.
     */
    public void rotatePresetPositionDown(String owner)
    {
        wrist.rotatePresetPositionDown(owner);
    }   //rotatePresetPositionDown

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        wrist.cancel();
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
        // No zero calibration needed.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        setPosition(Params.TURTLE_TILT_POS, Params.TURTLE_ROTATE_POS);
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
        double rotatePower = inputs[0];
        double tiltPower = inputs[1];

        if (rotatePower != prevRotatePower || tiltPower != prevTiltPower)
        {
            wrist.setPower(tiltPower, rotatePower);
            prevRotatePower = rotatePower;
            prevTiltPower = tiltPower;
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
        if (action == Action.TiltPresetPosUp)
        {
            tiltPresetPositionUp(null);
            wrist.tracer.traceInfo(instanceName, ">>>>> DiffyWristTilt position up.");
        }
        else if (action == Action.TiltPresetPosDown)
        {
            tiltPresetPositionDown(null);
            wrist.tracer.traceInfo(instanceName, ">>>>> DiffyWristTilt position down.");
        }
        else if (action == Action.RotatePresetPosUp)
        {
            rotatePresetPositionUp(null);
            wrist.tracer.traceInfo(instanceName, ">>>>> DiffyWristRotate position up.");
        }
        else if (action == Action.RotatePresetPosDown)
        {
            rotatePresetPositionDown(null);
            wrist.tracer.traceInfo(instanceName, ">>>>> DiffyWristRotate position down.");
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item: for the assembly item, GoToTarget moves both servos to their
     * mid-point and holds them there, Stop stops the wrist.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(TUNE_ASSEMBLY_NAME))
        {
            if (action == TuneAction.GoToTarget)
            {
                // Each servo's position is its offset from its mid-point, and tilt/rotate are the servo positions'
                // average/half difference plus the offsets: at tilt = TILT_POS_OFFSET and rotate = ROTATE_POS_OFFSET
                // both servos are at their mid-point.
                wrist.setPosition(Params.TILT_POS_OFFSET, Params.ROTATE_POS_OFFSET);
            }
            else if (action == TuneAction.Stop)
            {
                wrist.cancel();
            }
            wrist.tracer.traceInfo(instanceName, "Tune %s: action=%s", tuneItemName, action);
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
     * This method appends the wrist state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        tiltPowerEntry.append(wrist.getTiltPower());
        tiltPosEntry.append(wrist.getTiltPosition());
        rotatePowerEntry.append(wrist.getRotatePower());
        rotatePosEntry.append(wrist.getRotatePosition());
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
                lineNum++, "%s: tilt(pwr/pos)=%.1f/%.1f, rotate(pwr/pos)=%.1f/%.1f",
                SUBSYSTEM_NAME, tiltPowerEntry.getLastValue(), tiltPosEntry.getLastValue(),
                rotatePowerEntry.getLastValue(), rotatePosEntry.getLastValue());
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard. The assembly item
     * has none.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. The assembly item has none.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
    }   //updateParamsFromDashboard

}   //class DiffyServoWrist
