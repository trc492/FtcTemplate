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
import trclib.controller.TrcPidController;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcRobot;
import trclib.subsystem.TrcSubsystem;

/**
 * This class implements a CrServoArm Subsystem: one or two servos running in Continuous Rotation mode (e.g. Axon)
 * turn the arm, and an analog absolute encoder (e.g. the Axon's built-in one, or one on the arm axle) measures the arm
 * angle. The absolute encoder knows the angle at power up, so there is no zero calibration and the limit switches are
 * only for range protection. It holds the arm against gravity by adding a gravity compensation that depends on the
 * arm angle: kG times cos(angle from horizontal).
 * <p>
 * Life cycle: the constructor creates the servos and the encoder. Robot.initSubsystems must call initAbsoluteEncoder
 * once: an Axon encoder reads 0 V until its servo is powered, so it wakes the servos and waits for a settled reading.
 * Until that succeeds, the arm refuses position control (a wrong angle would drive it into its ends); manual override
 * power still works.
 * </p>
 * <p>
 * Options (switches in Params): a second servo (follower), lower and upper limit switches. Turn on the ones the robot
 * has and delete the code of the ones it never will; a switch that stays can turn a feature off while its hardware
 * isn't built yet or while debugging, and the arm still works without it.
 * </p>
 * <p>
 * Tuning (FtcTest Tune Subsystem): the tune item PRIMARY_MOTOR_NAME tunes the arm's position PID, feedforward and
 * gravity compensation. AltFunc+Start loads the configured values to the Dashboard, Start button moves the arm to the
 * Dashboard target with the Dashboard values, DpadUp/DpadDown step through the presets, Back button stops it. The
 * tune item TUNE_CHARACTERIZE_NAME characterizes the arm (CmdMechanismCharacterization, Arm, power model since a CR
 * servo's power is not a voltage): Start button runs it over the arm's travel, Back button (or any driver button)
 * stops it. A usable result is loaded into the PRIMARY_MOTOR_NAME tune item (kS, kV, kA, kG, kP, kD on the Dashboard,
 * in power units), so Start button on that item tries it; copy the values into Params once they work.
 * </p>
 */
public class CrServoArm extends TrcSubsystem<CrServoArm.Action>
{
    public static final String SUBSYSTEM_NAME = "CrServoArm";
    public static final String TUNE_CHARACTERIZE_NAME = SUBSYSTEM_NAME + ".Characterize";
    private static final boolean NEED_ZERO_CAL = false;

    public static final class Params
    {
        // Second servo driving the arm together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = true;
        // Limit switch at the lower end of the arm: the arm stops there (range protection only).
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = false;
        // Limit switch at the upper end of the arm: the arm stops there (range protection only).
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;

        public static final MotorType MOTOR_TYPE                = MotorType.CRServo;
        // A servo runs from its own regulated supply: no voltage compensation; brake mode doesn't apply.
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;
        public static final boolean MOTOR_BRAKE_ENABLED         = false;

        public static final String PRIMARY_MOTOR_NAME           = SUBSYSTEM_NAME + ".primary";
        public static final boolean PRIMARY_MOTOR_INVERTED      = false;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".follower";
        public static final boolean FOLLOWER_MOTOR_INVERTED     = true;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".lowerLimit";
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".upperLimit";
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // Absolute encoder: it reads one turn as 0 to 1, scaled by ABS_ENC_DEG_PER_UNIT (360 if it turns with the arm
        // axle, otherwise times the gearing). ABS_ENC_ZERO_OFFSET is the reading with the arm resting at its lower
        // end (POS_OFFSET degrees). The arm's travel must be less than one encoder turn.
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".absEncoder";
        public static final boolean ABS_ENCODER_INVERTED        = true;
        public static final double ABS_ENC_DEG_PER_UNIT         = 360.0;
        public static final double ABS_ENC_ZERO_OFFSET          = 0.949697;
        // An Axon encoder reads 0 V until its servo is powered: initAbsoluteEncoder waits up to ABS_ENC_WAIT_TIMEOUT
        // for a reading above ABS_ENC_MIN_VALID_READING (raw, 0 to 1) that stays within ABS_ENC_SETTLE_TOLERANCE
        // degrees for ABS_ENC_SETTLE_TIME.
        public static final double ABS_ENC_MIN_VALID_READING    = 0.002;
        public static final double ABS_ENC_SETTLE_TOLERANCE     = 1.0;
        public static final double ABS_ENC_SETTLE_TIME          = 0.1;
        public static final double ABS_ENC_WAIT_TIMEOUT         = 1.0;

        // Arm angle in degrees, 0 = straight down, 90 = horizontal (the arm may not reach either: the lower end is at
        // POS_OFFSET).
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = 27.0;
        public static final double MIN_POS                      = 27.3;
        public static final double MAX_POS                      = 300.0;
        // The arm can't be outside its travel, so put the encoder's wrap point (where the reading jumps from 1 to 0)
        // in the middle of the angles it can't reach: every reading then maps to one angle, from the first reading.
        public static final double ABS_UNWRAP_MIN               =
            MIN_POS - (ABS_ENC_DEG_PER_UNIT - (MAX_POS - MIN_POS))/2.0;
        public static final double TURTLE_POS                   = MIN_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 5.0;
        public static final double[] posPresets                 =
            {30.0, 60.0, 90.0, 120.0, 150.0, 180.0, 210.0, 240.0, 270.0};

        public static final double POS_PID_TOLERANCE            = 1.0;
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID; feedforward kS/kV/kA in power units (no voltage gain: a CR servo's power is not a voltage)
        // from tuning or characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(0.0162, 0.0, 0.0, 0.0, 2.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Down (negative) can be faster: gravity helps. Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 60.0;
        public static final double PROFILE_MAX_ACCEL            = 120.0;
        public static final double PROFILE_MAX_DECEL            = 120.0;
        public static final double PROFILE_NEG_MAX_VEL          = 90.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 120.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 180.0;

        public static final double POWER_LIMIT                  = 0.25;
        // Gravity compensation: GRAVITY_KG holds the arm horizontal (HORIZONTAL_POS); at another angle it is
        // GRAVITY_KG*cos(angle - HORIZONTAL_POS). Same units as the feedforward (power). Characterization measures
        // it.
        public static final double HORIZONTAL_POS               = 90.0;
        public static final double GRAVITY_KG                   = 0.1675;
    }   //class Params

    public enum Action
    {
        PresetPosUp,
        PresetPosDown
    }   //enum Action

    // The arm's characterization parameters; getGravity also gives the gravity compensation's cos term.
    private static final CmdMechanismCharacterization.Params charParams =
        CmdMechanismCharacterization.Params.forArm(Params.MIN_POS, Params.MAX_POS, Params.HORIZONTAL_POS)
            .setPowerModel(true)
            .setMaxPower(Params.POWER_LIMIT);

    private final FtcDashboard dashboard;
    private final TrcMotor motor;
    private final TuneHelper.CharacterizationItem charItem;
    // Set by initAbsoluteEncoder once the encoder gives a settled reading: position control is allowed from then on.
    private boolean positionValid = false;
    // Gravity compensation kG from the Dashboard while tuning, null to use the configured one.
    private Double tuneGravityKg = null;
    private double prevArmPower = 0.0;
    private boolean prevAltFunc = false;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again. A
    // CR servo has no current reading.
    private final TrcDataLog.DoubleEntry powerEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/power", null);
    private final TrcDataLog.DoubleEntry posEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pos", "deg");
    private final TrcDataLog.DoubleEntry targetEntry = new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/target", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public CrServoArm()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        dashboard = FtcDashboard.getInstance();
        // The absolute encoder measures the arm angle: its reading (0 to 1) is scaled to degrees, with the zero offset
        // (the reading at the lower end) making the lower end POS_OFFSET.
        FtcMotorActuator.Params motorParams = new FtcMotorActuator.Params()
            .setMotor(
                Params.PRIMARY_MOTOR_NAME, Params.MOTOR_TYPE, Params.PRIMARY_MOTOR_INVERTED,
                Params.MOTOR_VOLTCOMP_ENABLED, Params.MOTOR_BRAKE_ENABLED)
            .setExternalEncoder(Params.ABS_ENCODER_NAME, Params.ABS_ENCODER_INVERTED, false)
            .setPositionScaleAndOffset(Params.ABS_ENC_DEG_PER_UNIT, Params.POS_OFFSET, Params.ABS_ENC_ZERO_OFFSET)
            .setPositionPresets(Params.POS_PRESET_TOLERANCE, Params.posPresets);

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
        // A fixed unwrap window instead of counting turns: the angle is right from the first reading, and a reading
        // glitch (e.g. the Axon losing power for a moment) can't throw it off by a turn.
        ((FtcAnalogEncoder) motor.getEncoder()).setUnwrapWindow(Params.ABS_UNWRAP_MIN);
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
        // There is no zero calibration: soft limits protect the arm, with or without limit switches.
        motor.setSoftPositionLimits(Params.MIN_POS, Params.MAX_POS, false);
        charItem = new TuneHelper.CharacterizationItem(
            TUNE_CHARACTERIZE_NAME, Params.PRIMARY_MOTOR_NAME, motor, charParams);
    }   //CrServoArm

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
     * This method initializes the arm angle from the absolute encoder. An Axon encoder reads 0 V until its servo is
     * powered, so it wakes the servos with zero power (no motion) and waits for a settled reading. Call it once during
     * init (Robot.initSubsystems). It blocks for up to ABS_ENC_WAIT_TIMEOUT.
     *
     * @return true if the arm angle is valid (position control allowed), false otherwise.
     */
    public boolean initAbsoluteEncoder()
    {
        motor.setPower(0.0);
        positionValid = motor.waitForValidPosition(
            new TrcMotor.SyncParams()
                .setSettling(Params.ABS_ENC_SETTLE_TOLERANCE, Params.ABS_ENC_SETTLE_TIME, Params.ABS_ENC_WAIT_TIMEOUT)
                .setMinValidRawReading(Params.ABS_ENC_MIN_VALID_READING));

        if (positionValid)
        {
            motor.tracer.traceInfo(instanceName, "Arm angle valid: pos=%.2f", motor.getPosition());
        }
        else
        {
            motor.tracer.traceErr(
                instanceName, "Arm encoder not settled (servo unpowered or unplugged?), position control disabled.");
        }

        return positionValid;
    }   //initAbsoluteEncoder

    /**
     * This method checks if position control is allowed (initAbsoluteEncoder succeeded), and logs a warning if not.
     *
     * @param operation specifies the refused operation, for the warning.
     * @return true if position control is allowed, false otherwise.
     */
    private boolean checkPositionValid(String operation)
    {
        if (!positionValid)
        {
            motor.tracer.traceWarn(
                instanceName, "%s refused: arm angle not valid (see initAbsoluteEncoder).", operation);
        }

        return positionValid;
    }   //checkPositionValid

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
        // No zero calibration needed for absolute encoder.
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
        if (power != prevArmPower || power != 0.0 && altFunc != prevAltFunc)
        {
            if (altFunc)
            {
                // Manual override: no PID control and no gravity compensation. It works without a valid arm angle.
                motor.setPower(power);
            }
            else if (checkPositionValid("subsystemControl"))
            {
                // The stick sets the speed, within the position limits and with gravity compensation.
                motor.setPidPower(power, Params.POWER_LIMIT, Params.MIN_POS, Params.MAX_POS, true);
            }
            else if (prevAltFunc)
            {
                // AltFunc released without a valid position: PID control is not possible, so stop.
                motor.setPower(0.0);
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
        if (checkPositionValid("subsystemAction " + action))
        {
            switch (action)
            {
                case PresetPosUp:
                    motor.presetPositionUp(null, Params.POWER_LIMIT);
                    motor.tracer.traceInfo(instanceName, ">>>>> CrServoArm preset position up.");
                    break;

                case PresetPosDown:
                    motor.presetPositionDown(null, Params.POWER_LIMIT);
                    motor.tracer.traceInfo(instanceName, ">>>>> CrServoArm preset position down.");
                    break;

                default:
                    break;
            }
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop): GoToTarget moves the arm to the Dashboard target, NextTargetUp/NextTargetDown to the next preset,
     * Stop stops it. For the characterization item, GoToTarget starts it and Stop stops it. Only Stop works without a
     * valid arm angle.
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
     * This method appends the arm state to its data log entries.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        powerEntry.append(motor.getPower());
        posEntry.append(motor.getPosition());
        targetEntry.append(motor.getPidTarget());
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
                lineNum++, "%s: power=%.3f, pos=%.3f/%.3f, valid=%s",
                SUBSYSTEM_NAME, powerEntry.getLastValue(), posEntry.getLastValue(), targetEntry.getLastValue(),
                positionValid);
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

}   //class CrServoArm
