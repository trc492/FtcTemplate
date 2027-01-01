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
import ftclib.motor.FtcMotorActuator;
import ftclib.motor.FtcMotorActuator.MotorType;
import ftclib.sensor.FtcAnalogEncoder;
import teamcode.Dashboard;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcTrapezoidProfile;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements a Turret Subsystem: a motor turns the turret, and its built-in encoder (zero calibrated
 * against the lower limit switch, or by stalling against the lower hard stop) or an absolute encoder measures the
 * turret angle. A turret should have hard stops so it can't be spun round and round, twisting the wiring harness
 * (even with the robot off); the soft limits keep it off them.
 * <p>
 * Turret angle: degrees in the robot frame, 0 = facing the robot's front, counter-clockwise positive (seen from
 * above): left is 90, right is -90. Set MOTOR_INVERTED (and ABS_ENCODER_INVERTED) so positive power turns it
 * counter-clockwise and the angle increases.
 * </p>
 * <p>
 * Life cycle with an absolute encoder: Robot.initSubsystems must call initAbsoluteEncoder once (an Axon encoder reads
 * 0 V until its servo is powered). Until that succeeds, the turret refuses position control; manual override power
 * still works. Without one, the turret is zero calibrated at init.
 * </p>
 * <p>
 * Options (switches in Params): a second motor (follower), lower and upper limit switches, an absolute encoder (e.g.
 * for a CR servo, which has no encoder of its own). Turn on the ones the robot has and delete the code of the ones it
 * never will; a switch that stays can turn a feature off while its hardware isn't built yet or while debugging, and
 * the turret still works without it.
 * </p>
 * <p>
 * Tuning (FtcTest Tune Subsystem): the tune item MOTOR_NAME tunes the turret's position PID and feedforward.
 * AltFunc+Start loads the configured values to the Dashboard, Start button turns the turret to the Dashboard target
 * with the Dashboard values, DpadUp/DpadDown step through the presets, Back button stops it. The tune item
 * TUNE_CHARACTERIZE_NAME characterizes the turret (CmdMechanismCharacterization, Position; power model for a CR
 * servo): Start button runs it over the turret's travel, Back button (or any driver button) stops it. A usable result
 * is loaded into the MOTOR_NAME tune item (kS, kV, kA, kP, kD on the Dashboard), so Start button on that item tries
 * it; copy the values into Params once they work.
 * </p>
 */
public class Turret extends TrcSubsystem<Turret.Action>
{
    public static final String SUBSYSTEM_NAME = "Turret";
    public static final String TUNE_CHARACTERIZE_NAME = SUBSYSTEM_NAME + ".Characterize";
    // An absolute encoder knows the turret angle at power up: no zero calibration needed.
    private static final boolean NEED_ZERO_CAL = !Params.HAS_ABSOLUTE_ENCODER;

    public static final class Params
    {
        // Second motor driving the turret together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Limit switch at the lower end of the travel: zero calibration stops on it instead of on a motor stall.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = true;
        // Limit switch at the upper end of the travel: the turret stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;
        // Absolute encoder on the turret (analog, e.g. an Axon's or a REV Through Bore in absolute mode): it measures
        // the angle instead of the motor encoder, and knows it at power up (no zero calibration). Required with a
        // CR servo (MOTOR_TYPE CRServo), which has no encoder of its own.
        private static final boolean HAS_ABSOLUTE_ENCODER       = false;

        // DcMotor, or CRServo with HAS_ABSOLUTE_ENCODER (then no voltage compensation or brake mode: a servo runs
        // from its own regulated supply).
        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".motor";
        public static final boolean MOTOR_INVERTED              = true;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final boolean FOLLOWER_MOTOR_INVERTED     = true;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".upperLimit";
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // HAS_ABSOLUTE_ENCODER only: the encoder reads one turn as 0 to 1, scaled by ABS_ENC_DEG_PER_UNIT (360 if it
        // turns with the turret, otherwise times the gearing). ABS_ENC_ZERO_OFFSET is the reading with the turret at
        // its lower end (POS_OFFSET degrees). The travel must be less than one encoder turn. An Axon encoder reads
        // 0 V until its servo is powered: initAbsoluteEncoder waits up to ABS_ENC_WAIT_TIMEOUT for a reading above
        // ABS_ENC_MIN_VALID_READING (raw, 0 to 1) that stays within ABS_ENC_SETTLE_TOLERANCE degrees for
        // ABS_ENC_SETTLE_TIME.
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".absEncoder";
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_DEG_PER_UNIT         = 360.0;
        public static final double ABS_ENC_ZERO_OFFSET          = 0.0;
        public static final double ABS_ENC_MIN_VALID_READING    = 0.002;
        public static final double ABS_ENC_SETTLE_TOLERANCE     = 1.0;
        public static final double ABS_ENC_SETTLE_TIME          = 0.1;
        public static final double ABS_ENC_WAIT_TIMEOUT         = 1.0;

        // Motor encoder (no absolute encoder): degrees per count through the gearing.
        public static final double ENCODER_PPR                  = 288.0;
        public static final double GEAR_RATIO                   = 100.0/60.0;
        public static final double DEG_PER_COUNT                = 360.0/(ENCODER_PPR*GEAR_RATIO);
        // Travel: from the lower end (lower limit switch or hard stop, behind on the right) counter-clockwise to the
        // upper end (behind on the left); the hard stops sit in the gap behind the robot.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = -162.5;
        public static final double MIN_POS                      = POS_OFFSET;
        public static final double MAX_POS                      = 162.5;
        // The turret can't be in the gap between the hard stops, so put the absolute encoder's wrap point (where the
        // reading jumps from 1 to 0) in the middle of it: every reading then maps to one angle, from the first reading.
        public static final double ABS_UNWRAP_MIN               =
            MIN_POS - (ABS_ENC_DEG_PER_UNIT - (MAX_POS - MIN_POS))/2.0;
        public static final double RIGHT_POS                    = -90.0;
        public static final double FRONT_POS                    = 0.0;
        public static final double LEFT_POS                     = 90.0;
        public static final double TURTLE_POS                   = FRONT_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 1.0;
        public static final double[] posPresets                 = {MIN_POS, RIGHT_POS, FRONT_POS, LEFT_POS, MAX_POS};

        public static final double POS_PID_TOLERANCE            = 1.0;
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID; feedforward kS/kV/kA (in volts with voltage gain on; in power for a CR servo, without voltage
        // gain) from tuning or characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(0.04, 0.0, 0.0, 0.0, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 180.0;
        public static final double PROFILE_MAX_ACCEL            = 360.0;
        public static final double PROFILE_MAX_DECEL            = 360.0;
        public static final double PROFILE_NEG_MAX_VEL          = 180.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 360.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 360.0;

        public static final double POWER_LIMIT                  = 1.0;
        public static final double ZERO_CAL_POWER               = -0.3;
        public static final double ZERO_CAL_TIMEOUT             = 0.0;

        // Zero calibration by stalling (no lower limit switch, no absolute encoder) needs stall protection.
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.1;
        public static final double STALL_TIMEOUT                = 0.1;
        public static final double STALL_RESET_TIMEOUT          = 0.0;
    }   //class Params

    public enum Action
    {
        PresetPosUp,
        PresetPosDown
    }   //enum Action

    // The turret's characterization parameters (power model for a CR servo, whose power is not a voltage).
    private static final CmdMechanismCharacterization.Params charParams =
        CmdMechanismCharacterization.Params.forPosition(Params.MIN_POS, Params.MAX_POS)
            .setPowerModel(Params.MOTOR_TYPE == MotorType.CRServo)
            .setMaxPower(Params.POWER_LIMIT);

    private final FtcDashboard dashboard;
    private final TrcMotor motor;
    private final TuneHelper.CharacterizationItem charItem;
    // Position control is allowed: always without an absolute encoder, after initAbsoluteEncoder succeeds with one.
    private boolean positionValid = !Params.HAS_ABSOLUTE_ENCODER;
    private double prevTurretPower = 0.0;
    private boolean prevAltFunc = false;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "deg");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public Turret()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        dashboard = FtcDashboard.getInstance();
        FtcMotorActuator.Params motorParams = new FtcMotorActuator.Params()
            .setMotor(
                Params.MOTOR_NAME, Params.MOTOR_TYPE, Params.MOTOR_INVERTED, Params.MOTOR_VOLTCOMP_ENABLED,
                Params.MOTOR_BRAKE_ENABLED)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_ABSOLUTE_ENCODER)
        {
            // The absolute encoder measures the angle: its reading (0 to 1) is scaled to degrees, with the zero offset
            // (the reading at the lower end) making the lower end POS_OFFSET.
            motorParams
                .setExternalEncoder(Params.ABS_ENCODER_NAME, Params.ABS_ENCODER_INVERTED, false)
                .setPositionScaleAndOffset(
                    Params.ABS_ENC_DEG_PER_UNIT, Params.POS_OFFSET, Params.ABS_ENC_ZERO_OFFSET);
        }
        else
        {
            // The motor encoder measures the angle, from the lower end found by zero calibration (POS_OFFSET).
            motorParams.setPositionScaleAndOffset(Params.DEG_PER_COUNT, Params.POS_OFFSET);
        }

        if (Params.HAS_TWO_MOTORS)
        {
            motorParams.addFollowerMotor(
                Params.FOLLOWER_MOTOR_NAME, Params.MOTOR_TYPE, Params.FOLLOWER_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED);
        }

        if (Params.HAS_LOWER_LIMIT_SWITCH)
        {
            motorParams.setLowerLimitSwitch(Params.LOWER_LIMIT_SWITCH_NAME, Params.LOWER_LIMIT_SWITCH_INVERTED);
        }

        if (Params.HAS_UPPER_LIMIT_SWITCH)
        {
            motorParams.setUpperLimitSwitch(Params.UPPER_LIMIT_SWITCH_NAME, Params.UPPER_LIMIT_SWITCH_INVERTED);
        }

        motor = new FtcMotorActuator(motorParams).getMotor();
        motor.setPositionPidParameters(Params.posPidParams, null);
        if (Params.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    Params.PROFILE_MAX_VEL, Params.PROFILE_MAX_ACCEL, Params.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        Params.PROFILE_NEG_MAX_VEL, Params.PROFILE_NEG_MAX_ACCEL, Params.PROFILE_NEG_MAX_DECEL));
        }
        if (Params.HAS_ABSOLUTE_ENCODER)
        {
            // A fixed unwrap window instead of counting turns: the angle is right from the first reading, and a
            // reading glitch can't throw it off by a turn.
            ((FtcAnalogEncoder) motor.getEncoder()).setUnwrapWindow(Params.ABS_UNWRAP_MIN);
        }
        else if (!Params.HAS_LOWER_LIMIT_SWITCH)
        {
            // Zero calibration stalls the turret against its lower hard stop: stall protection detects that (and
            // protects the motor).
            motor.setStallProtection(
                Params.STALL_MIN_POWER, Params.STALL_TOLERANCE, Params.STALL_TIMEOUT, Params.STALL_RESET_TIMEOUT);
        }
        // Soft limits keep the turret off its hard stops, with or without limit switches.
        motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, false);
        charItem = new TuneHelper.CharacterizationItem(TUNE_CHARACTERIZE_NAME, Params.MOTOR_NAME, motor, charParams);
    }   //Turret

    /**
     * This method returns the created motor.
     *
     * @return created motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    /**
     * This method initializes the turret angle from the absolute encoder (HAS_ABSOLUTE_ENCODER only, otherwise it does
     * nothing). An Axon encoder reads 0 V until its servo is powered, so it wakes the motor with zero power (no
     * motion) and waits for a settled reading. Call it once during init (Robot.initSubsystems). It blocks for up to
     * ABS_ENC_WAIT_TIMEOUT.
     *
     * @return true if the turret angle is valid (position control allowed), false otherwise.
     */
    public boolean initAbsoluteEncoder()
    {
        if (Params.HAS_ABSOLUTE_ENCODER)
        {
            motor.setPower(0.0);
            positionValid = motor.waitForValidPosition(
                new TrcMotor.SyncParams()
                    .setSettling(
                        Params.ABS_ENC_SETTLE_TOLERANCE, Params.ABS_ENC_SETTLE_TIME, Params.ABS_ENC_WAIT_TIMEOUT)
                    .setMinValidRawReading(Params.ABS_ENC_MIN_VALID_READING));

            if (positionValid)
            {
                motor.tracer.traceInfo(instanceName, "Turret angle valid: pos=%.2f", motor.getPosition());
            }
            else
            {
                motor.tracer.traceErr(
                    instanceName,
                    "Turret encoder not settled (servo unpowered or unplugged?), position control disabled.");
            }
        }

        return positionValid;
    }   //initAbsoluteEncoder

    /**
     * This method checks if position control is allowed (always without an absolute encoder; with one, once
     * initAbsoluteEncoder succeeded), and logs a warning if not.
     *
     * @param operation specifies the refused operation, for the warning.
     * @return true if position control is allowed, false otherwise.
     */
    private boolean checkPositionValid(String operation)
    {
        if (!positionValid)
        {
            motor.tracer.traceWarn(
                instanceName, "%s refused: turret angle not valid (see initAbsoluteEncoder).", operation);
        }

        return positionValid;
    }   //checkPositionValid

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        charItem.stop();
        motor.cancel();
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem (not with an absolute encoder: NEED_ZERO_CAL is off then).
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        if (!Params.HAS_ABSOLUTE_ENCODER)
        {
            motor.zeroCalibrate(owner, Params.ZERO_CAL_POWER, completionEvent, Params.ZERO_CAL_TIMEOUT);
        }
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        if (checkPositionValid("resetState"))
        {
            motor.setPosition(Params.TURTLE_DELAY, Params.TURTLE_POS, true, Params.POWER_LIMIT);
        }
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
        // The power limit protects the mechanism from a strong motor, with and without PID control.
        double power = inputs[0]*Params.POWER_LIMIT;

        // Also when AltFunc changes while the stick is held, or the motor keeps running without PID control.
        if (power != prevTurretPower || power != 0.0 && altFunc != prevAltFunc)
        {
            if (altFunc)
            {
                // Manual override: no PID control. It works without a valid turret angle.
                motor.setPower(power);
            }
            else if (checkPositionValid("subsystemControl"))
            {
                // The stick sets the speed, within the position limits.
                motor.setPidPower(power, Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
            }
            else if (prevAltFunc)
            {
                // AltFunc released without a valid position: PID control is not possible, so stop.
                motor.setPower(0.0);
            }
            prevTurretPower = power;
        }
        prevAltFunc = altFunc;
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
        if (checkPositionValid("subsystemAction " + action))
        {
            switch (action)
            {
                case PresetPosUp:
                    motor.presetPositionUp(null, Params.POWER_LIMIT);
                    motor.tracer.traceInfo(instanceName, ">>>>> Turret preset position up.");
                    break;

                case PresetPosDown:
                    motor.presetPositionDown(null, Params.POWER_LIMIT);
                    motor.tracer.traceInfo(instanceName, ">>>>> Turret preset position down.");
                    break;

                default:
                    break;
            }
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop): GoToTarget turns the turret to the Dashboard target, NextTargetUp/NextTargetDown to the next preset,
     * Stop stops it. For the characterization item, GoToTarget starts it and Stop stops it. Only Stop works without a
     * valid turret angle.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (action == TuneAction.Stop || checkPositionValid("tuneSubsystem " + action))
        {
            if (tuneItemName.equalsIgnoreCase(TUNE_CHARACTERIZE_NAME))
            {
                // Start button runs the characterization, Back button stops it; it has no targets.
                if (action == TuneAction.GoToTarget)
                {
                    charItem.start();
                }
                else if (action == TuneAction.Stop)
                {
                    charItem.stop();
                }
            }
            else if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
            {
                switch (action)
                {
                    case GoToTarget:
                        motor.setPosition(Dashboard.TuneSubsystem.target);
                        break;

                    case NextTargetUp:
                    case NextTargetDown:
                        // Move to the next preset and show it on the Dashboard.
                        TuneHelper.showTarget(
                            action == TuneAction.NextTargetUp?
                                motor.presetPositionUp(null, null): motor.presetPositionDown(null, null));
                        break;

                    case Stop:
                        motor.cancel();
                        break;
                }
                motor.tracer.traceInfo(
                    instanceName, "Tune %s: action=%s, target=%.3f",
                    tuneItemName, action, Dashboard.TuneSubsystem.target);
            }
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
     * This method appends the turret state to its data log entries. The current costs a hardware read (not in the
     * bulk cache), so it is logged only on the slow loop, and not for a CR servo, which has no current reading.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(motor.getPower());
        posEntry.append(motor.getPosition());
        targetEntry.append(motor.getPidTarget());
        if (slowLoop && Params.MOTOR_TYPE != MotorType.CRServo)
        {
            currentEntry.append(motor.getCurrent());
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
                lineNum++, "%s: power=%.3f, current=%.3f, pos=%.3f/%.3f, valid=%s",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), currentEntry.getLastValue(), posEntry.getLastValue(),
                targetEntry.getLastValue(), positionValid);
        }
        // Load the characterization result into the manual tune item once it ends.
        charItem.checkFinished();
        String tuneItemName = getTuneItemName();
        if (tuneItemName != null)
        {
            if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
            {
                // The tune graph needs the fast loop.
                TuneHelper.updateGraph(Params.MIN_POS, targetEntry.getLastValue(), posEntry.getLastValue());
            }
            else if (slowLoop && tuneItemName.equalsIgnoreCase(TUNE_CHARACTERIZE_NAME))
            {
                lineNum = charItem.displayStatus(lineNum);
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            TuneHelper.setDashboardParams(Params.posPidParams, 0.0, Params.FRONT_POS);
            if (Params.USE_MOTION_PROFILE)
            {
                TuneHelper.setDashboardProfile(
                    Params.PROFILE_MAX_VEL, Params.PROFILE_MAX_ACCEL, Params.PROFILE_MAX_DECEL,
                    Params.PROFILE_NEG_MAX_VEL, Params.PROFILE_NEG_MAX_ACCEL, Params.PROFILE_NEG_MAX_DECEL);
            }
            TuneHelper.startGraph(Params.MIN_POS);
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. It doesn't move the item (see
     * tuneSubsystem).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(Params.MOTOR_NAME))
        {
            TrcMotor.PidParams pidParams = TuneHelper.getDashboardPidParams();

            motor.setPositionPidParameters(pidParams, null);
            TuneHelper.applyDashboardProfile(motor);
            motor.tracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
    }   //updateParamsFromDashboard

}   //class Turret
