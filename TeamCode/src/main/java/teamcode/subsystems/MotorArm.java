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
import teamcode.Dashboard;
import teamcode.RobotParams;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcTrapezoidProfile;
import trclib.controller.TrcPidController;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements an Arm Subsystem: a motor turns the arm, with its built-in encoder measuring the arm angle.
 * Without a lower limit switch or an absolute encoder, it zero calibrates the built-in relative encoder by stalling
 * the arm against its lower end. It holds the arm against gravity by adding a gravity compensation that depends on the
 * arm angle: kG times cos(angle from horizontal).
 * <p>
 * Options (switches in Params): a second motor (follower), lower and upper limit switches, an absolute encoder on the
 * arm. Turn on the ones the robot has and delete the code of the ones it never will; a switch that stays can turn a
 * feature off while its hardware isn't built yet or while debugging, and the arm still works without it.
 * </p>
 * <p>
 * Tuning (FtcTest Tune Subsystem): the tune item PRIMARY_MOTOR_NAME tunes the arm's position PID, feedforward and
 * gravity compensation. AltFunc+Start loads the configured values to the Dashboard, Start button moves the arm to the
 * Dashboard target with the Dashboard values, DpadUp/DpadDown step through the presets, Back button stops it. The
 * tune item TUNE_CHARACTERIZE_NAME characterizes the arm (CmdMechanismCharacterization, Arm): Start button runs it
 * over the arm's travel, Back button (or any driver button) stops it. A usable result is loaded into the
 * PRIMARY_MOTOR_NAME tune item (kS, kV, kA, kG, kP, kD on the Dashboard), so Start button on that item tries it;
 * copy the values into Params once they work.
 * </p>
 */
public class MotorArm extends TrcSubsystem<MotorArm.Action>
{
    public static final String SUBSYSTEM_NAME = "MotorArm";
    public static final String TUNE_CHARACTERIZE_NAME = SUBSYSTEM_NAME + ".Characterize";
    // An absolute encoder knows the arm angle at power up: no zero calibration needed.
    private static final boolean NEED_ZERO_CAL = !Params.HAS_ABSOLUTE_ENCODER;

    public static final class Params
    {
        // Second motor driving the arm together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Limit switch at the lower end of the arm: zero calibration stops on it instead of on a motor stall.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = false;
        // Limit switch at the upper end of the arm: the arm stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;
        // Absolute encoder on the arm axle (analog, e.g. a REV Through Bore in absolute mode): it measures the arm
        // angle instead of the motor encoder, and knows it at power up (no zero calibration).
        private static final boolean HAS_ABSOLUTE_ENCODER       = false;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String PRIMARY_MOTOR_NAME           = SUBSYSTEM_NAME + ".primary";
        public static final boolean PRIMARY_MOTOR_INVERTED      = true;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final boolean FOLLOWER_MOTOR_INVERTED     = true;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".upperLimit";
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // HAS_ABSOLUTE_ENCODER only: the encoder reads one turn as 0 to 1. ABS_ENC_ZERO_OFFSET is the reading with
        // the arm resting at its lower end (POS_OFFSET degrees). Keep the arm's travel away from the encoder's wrap
        // point (where the reading jumps from 1 to 0).
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".absEncoder";
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_DEG_PER_UNIT         = 360.0;
        public static final double ABS_ENC_ZERO_OFFSET          = 0.0;

        // Arm angle in degrees, 0 = straight down, 90 = horizontal (the arm may not reach either: the lower end is at
        // POS_OFFSET).
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double DEG_PER_COUNT                = 360.0 / RobotParams.MotorSpec.GOBILDA_312_ENC_PPR;
        public static final double POS_OFFSET                   = 39.0;
        public static final double MIN_POS                      = POS_OFFSET;
        public static final double MAX_POS                      = 270.0;
        public static final double TURTLE_POS                   = MIN_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 10.0;
        public static final double[] posPresets                 =
            {MIN_POS, 60.0, 90.0, 120.0, 150.0, 180.0, 210.0, 240.0, MAX_POS};

        public static final double POS_PID_TOLERANCE            = 1.0;
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID; feedforward kS/kV/kA (in volts with voltage gain on) from tuning or characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(0.018, 0.0, 0.001, 0.0, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Down (negative) can be faster: gravity helps. Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 90.0;
        public static final double PROFILE_MAX_ACCEL            = 180.0;
        public static final double PROFILE_MAX_DECEL            = 180.0;
        public static final double PROFILE_NEG_MAX_VEL          = 120.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 180.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 240.0;

        public static final double POWER_LIMIT                  = 0.25;
        // Gravity compensation: GRAVITY_KG holds the arm horizontal (HORIZONTAL_POS); at another angle it is
        // GRAVITY_KG*cos(angle - HORIZONTAL_POS). Same units as the feedforward: volts with voltage gain enabled in
        // posPidParams, power otherwise. Characterization measures it.
        public static final double HORIZONTAL_POS               = 90.0;
        public static final double GRAVITY_KG                   = 0.161;
        public static final double ZERO_CAL_POWER               = -0.2;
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

    // The arm's characterization parameters; getGravity also gives the gravity compensation's cos term.
    private static final CmdMechanismCharacterization.Params charParams =
        CmdMechanismCharacterization.Params.forArm(Params.MIN_POS, Params.MAX_POS, Params.HORIZONTAL_POS)
            .setMaxPower(Params.POWER_LIMIT);

    private final FtcDashboard dashboard;
    private final TrcMotor motor;
    private final TuneHelper.CharacterizationItem charItem;
    // Gravity compensation kG from the Dashboard while tuning, null to use the configured one.
    private Double tuneGravityKg = null;
    private double prevArmPower = 0.0;
    private boolean prevAltFunc = false;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry currentEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/current", "A");
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "deg");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public MotorArm()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        dashboard = FtcDashboard.getInstance();
        FtcMotorActuator.Params motorParams = new FtcMotorActuator.Params()
            .setMotor(
                Params.PRIMARY_MOTOR_NAME, Params.MOTOR_TYPE, Params.PRIMARY_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

        if (Params.HAS_ABSOLUTE_ENCODER)
        {
            // The absolute encoder measures the arm angle: its reading (0 to 1) is scaled to degrees, with the zero
            // offset (the reading at the lower end) making the lower end POS_OFFSET.
            motorParams
                .setExternalEncoder(Params.ABS_ENCODER_NAME, Params.ABS_ENCODER_INVERTED, false)
                .setPositionScaleAndOffset(
                    Params.ABS_ENC_DEG_PER_UNIT, Params.POS_OFFSET, Params.ABS_ENC_ZERO_OFFSET);
        }
        else
        {
            // The motor encoder measures the arm angle, from the lower end found by zero calibration (POS_OFFSET).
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
        motor.setPositionPidPowerComp(this::getGravityComp);

        if (!Params.HAS_LOWER_LIMIT_SWITCH && !Params.HAS_ABSOLUTE_ENCODER)
        {
            // Zero calibration stalls the arm against its lower end: stall protection detects that (and protects the
            // motor), soft limits protect the arm.
            motor.setStallProtection(
                Params.STALL_MIN_POWER, Params.STALL_TOLERANCE, Params.STALL_TIMEOUT, Params.STALL_RESET_TIMEOUT);
        }
        motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, false);
        charItem = new TuneHelper.CharacterizationItem(
            TUNE_CHARACTERIZE_NAME, Params.PRIMARY_MOTOR_NAME, motor, charParams);
    }   //MotorArm

    /**
     * This method returns the created arm motor.
     *
     * @return created arm motor.
     */
    public TrcMotor getMotor()
    {
        return motor;
    }   //getMotor

    /**
     * This method calculates the power required to make the arm gravity neutral at its current angle: kG times
     * cos(angle - HORIZONTAL_POS), converted from volts to power when the position PID uses voltage gain.
     *
     * @param motor specifies the motor for determining its gravity comp power.
     * @param currPower specifies the current applied PID power (not used).
     * @return calculated compensation power.
     */
    private double getGravityComp(TrcMotor motor, double currPower)
    {
        double kG = tuneGravityKg != null? tuneGravityKg: Params.GRAVITY_KG;
        double gravityComp = kG*charParams.getGravity(motor.getPosition());
        TrcMotor.PidParams pidParams = motor.getPositionPidParameters();

        if (pidParams != null && pidParams.voltageGainEnabled)
        {
            // kG is in volts: divide by the battery voltage (nominal if the platform doesn't provide it).
            Double batteryVoltage = TrcRobot.getBatteryVoltage();
            gravityComp /= batteryVoltage != null && batteryVoltage > 1.0?
                batteryVoltage: TrcPidController.DEF_NOMINAL_VOLTAGE;
        }

        return gravityComp;
    }   //getGravityComp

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
     * This method starts zero calibrate of the subsystem.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        motor.zeroCalibrate(owner, Params.ZERO_CAL_POWER, completionEvent, Params.ZERO_CAL_TIMEOUT);
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        motor.setPosition(Params.TURTLE_DELAY, Params.TURTLE_POS, true, Params.POWER_LIMIT);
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
        if (power != prevArmPower || power != 0.0 && altFunc != prevAltFunc)
        {
            if (altFunc)
            {
                // Manual override: no PID control and no gravity compensation.
                motor.setPower(power);
            }
            else
            {
                // The stick sets the speed, within the position limits and with gravity compensation.
                motor.setPidPower(power, Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
            }
            prevArmPower = power;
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
        switch (action)
        {
            case PresetPosUp:
                motor.presetPositionUp(null, Params.POWER_LIMIT);
                motor.tracer.traceInfo(instanceName, ">>>>> MotorArm preset position up.");
                break;

            case PresetPosDown:
                motor.presetPositionDown(null, Params.POWER_LIMIT);
                motor.tracer.traceInfo(instanceName, ">>>>> MotorArm preset position down.");
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop): GoToTarget moves the arm to the Dashboard target, NextTargetUp/NextTargetDown to the next preset,
     * Stop stops it. For the characterization item, GoToTarget starts it and Stop stops it.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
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
        else if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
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
     * This method appends the arm state to its data log entries. The current costs a hardware read (not in the bulk
     * cache), so it is logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(motor.getPower());
        posEntry.append(motor.getPosition());
        targetEntry.append(motor.getPidTarget());
        if (slowLoop)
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
                lineNum++, "%s: power=%.3f, current=%.3f, pos=%.3f/%.3f",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), currentEntry.getLastValue(), posEntry.getLastValue(),
                targetEntry.getLastValue());
        }
        // Load the characterization result into the manual tune item once it ends.
        charItem.checkFinished();
        String tuneItemName = getTuneItemName();
        if (tuneItemName != null)
        {
            if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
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
        if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
        {
            TuneHelper.setDashboardParams(Params.posPidParams, Params.GRAVITY_KG, Params.MIN_POS);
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
        if (tuneItemName.equalsIgnoreCase(Params.PRIMARY_MOTOR_NAME))
        {
            TrcMotor.PidParams pidParams = TuneHelper.getDashboardPidParams();

            motor.setPositionPidParameters(pidParams, null);
            TuneHelper.applyDashboardProfile(motor);
            tuneGravityKg = Dashboard.TuneSubsystem.gravityPower;
            motor.tracer.traceInfo(
                instanceName, "Tune %s: pidParams=%s, gravityKg=%.3f", tuneItemName, pidParams, tuneGravityKg);
        }
    }   //updateParamsFromDashboard

}   //class MotorArm
