/*
 * Copyright (c) 2026 Titan Robotics Club (http://www.titanrobotics.com)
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
import trclib.timer.TrcTimer;

/**
 * This class implements a Telescope Arm Subsystem: a telescope (extension, like an elevator) mounted on an elbow (an
 * arm that tilts the telescope). Each joint has a motor with a built-in encoder, zero calibrated by stalling it
 * against its lower end unless it has a lower limit switch (or, for the elbow, an absolute encoder). Without the
 * elbow (HAS_ELBOW off), it is a telescope at a fixed angle, like an elevator.
 * <p>
 * Gravity compensation couples the two joints:
 * <ul>
 *   <li>Telescope: gravity pulls along the telescope with the part of its weight along it: kG times
 *       sin(elbow angle above horizontal) (1 without an elbow, as if vertical).</li>
 *   <li>Elbow: the load's torque is largest with the arm horizontal, kG times cos(elbow angle above horizontal), and
 *       kG grows with the extension (the load's center moves out): linear between GRAVITY_KG_RETRACTED and
 *       GRAVITY_KG_EXTENDED.</li>
 * </ul>
 * </p>
 * <p>
 * Options (switches): the elbow (HAS_ELBOW), and in each joint's Params a second motor (follower) and lower and upper
 * limit switches; the elbow can have an absolute encoder. Turn on the ones the robot has and delete the code of the
 * ones it never will; a switch that stays can turn a feature off while its hardware isn't built yet or while
 * debugging, and the arm still works without it.
 * </p>
 * <p>
 * Tuning (FtcTest Tune Subsystem): the tune items TelescopeParams.MOTOR_NAME and ElbowParams.MOTOR_NAME tune each
 * joint's position PID, feedforward and gravity compensation (AltFunc+Start loads the configured values, Start button
 * moves the joint to the Dashboard target, DpadUp/DpadDown step through its presets, Back button stops it). Each joint
 * also has a characterization item (CmdMechanismCharacterization; Start button runs it, Back button or any driver
 * button stops it; a usable result is loaded into the joint's tune item):
 * <ul>
 *   <li>TUNE_TELESCOPE_CHAR_NAME (Elevator): with an elbow, move the elbow vertical first (ElbowParams.VERTICAL_POS),
 *       so the measured kG is the telescope's full kG.</li>
 *   <li>TUNE_ELBOW_CHAR_NAME (Arm): run it twice, with the telescope retracted and fully extended. The elbow's
 *       Dashboard gravityPower is the kG of the telescope end it is at (see updateParamsFromDashboard).</li>
 * </ul>
 * Copy the values into Params once they work.
 * </p>
 */
public class TelescopeArm extends TrcSubsystem<TelescopeArm.Action>
{
    public static final String SUBSYSTEM_NAME = "TelescopeArm";
    public static final String TUNE_TELESCOPE_CHAR_NAME = TelescopeParams.MOTOR_NAME + ".Characterize";
    public static final String TUNE_ELBOW_CHAR_NAME = ElbowParams.MOTOR_NAME + ".Characterize";
    private static final boolean NEED_ZERO_CAL = true;

    // Elbow that tilts the telescope.
    private static final boolean HAS_ELBOW = false;

    public static final class TelescopeParams
    {
        // Second motor driving the telescope together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Limit switch at the retracted end: zero calibration stops on it instead of on a motor stall.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = false;
        // Limit switch at the extended end: the telescope stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".telescopeMotor";
        public static final boolean MOTOR_INVERTED              = false;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".telescopeFollower";
        public static final boolean FOLLOWER_MOTOR_INVERTED     = false;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".telescopeLowerLimit";
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".telescopeUpperLimit";
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // Telescope length in inches; the retracted end is at POS_OFFSET (e.g. from the elbow pivot).
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = 17.5;
        public static final double INCHES_PER_COUNT             = (37.75 - POS_OFFSET)/2323.0;
        public static final double MIN_POS                      = POS_OFFSET;
        public static final double MAX_POS                      = 37.0;
        public static final double TURTLE_POS                   = MIN_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 1.0;
        public static final double[] posPresets                 = {MIN_POS, 20.0, 25.0, 30.0, 35.0, MAX_POS};

        public static final double POS_PID_TOLERANCE            = 0.5;
        public static final boolean USE_SOFTWARE_PID            = true;
        // Position PID; feedforward kS/kV/kA (in volts with voltage gain on) from tuning or characterization.
        public static final TrcMotor.PidParams posPidParams = new TrcMotor.PidParams()
            .setPidCoefficients(0.5, 0.0, 0.0, 0.0, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(POS_PID_TOLERANCE, USE_SOFTWARE_PID);

        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (in/s), acceleration and deceleration (in/s^2), in the positive direction, then in the negative one (NEG_).
        // Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 20.0;
        public static final double PROFILE_MAX_ACCEL            = 40.0;
        public static final double PROFILE_MAX_DECEL            = 40.0;
        public static final double PROFILE_NEG_MAX_VEL          = 20.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 40.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 40.0;

        public static final double POWER_LIMIT                  = 1.0;
        // Gravity compensation: GRAVITY_KG holds the telescope vertical; at another elbow angle it is
        // GRAVITY_KG*sin(elbow angle above horizontal). Same units as the feedforward: volts with voltage gain
        // enabled in posPidParams, power otherwise. Characterization measures it (elbow vertical).
        public static final double GRAVITY_KG                   = 0.0;
        public static final double ZERO_CAL_POWER               = -0.25;
        public static final double ZERO_CAL_TIMEOUT             = 0.0;

        // Zero calibration by stalling (no lower limit switch) needs stall protection.
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.1;
        public static final double STALL_TIMEOUT                = 0.1;
        public static final double STALL_RESET_TIMEOUT          = 0.0;
    }   //class TelescopeParams

    public static final class ElbowParams
    {
        // Second motor driving the elbow together with the first (it follows the first).
        private static final boolean HAS_TWO_MOTORS             = false;
        // Limit switch at the lower end of the elbow: zero calibration stops on it instead of on a motor stall.
        private static final boolean HAS_LOWER_LIMIT_SWITCH     = false;
        // Limit switch at the upper end of the elbow: the elbow stops there.
        private static final boolean HAS_UPPER_LIMIT_SWITCH     = false;
        // Absolute encoder on the elbow axle (analog): it measures the elbow angle instead of the motor encoder, and
        // knows it at power up (no zero calibration for the elbow).
        private static final boolean HAS_ABSOLUTE_ENCODER       = false;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;

        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".elbowMotor";
        public static final boolean MOTOR_INVERTED              = true;

        // HAS_TWO_MOTORS only.
        public static final String FOLLOWER_MOTOR_NAME          = SUBSYSTEM_NAME + ".elbowFollower";
        public static final boolean FOLLOWER_MOTOR_INVERTED     = true;

        // HAS_LOWER_LIMIT_SWITCH only.
        public static final String LOWER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".elbowLowerLimit";
        public static final boolean LOWER_LIMIT_SWITCH_INVERTED = false;

        // HAS_UPPER_LIMIT_SWITCH only.
        public static final String UPPER_LIMIT_SWITCH_NAME      = SUBSYSTEM_NAME + ".elbowUpperLimit";
        public static final boolean UPPER_LIMIT_SWITCH_INVERTED = false;

        // HAS_ABSOLUTE_ENCODER only: the encoder reads one turn as 0 to 1. ABS_ENC_ZERO_OFFSET is the reading with
        // the elbow resting at its lower end (POS_OFFSET degrees). Keep the elbow's travel away from the encoder's wrap
        // point (where the reading jumps from 1 to 0).
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".elbowAbsEncoder";
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_DEG_PER_UNIT         = 360.0;
        public static final double ABS_ENC_ZERO_OFFSET          = 0.0;

        // Elbow angle in degrees, 0 = telescope pointing straight down, 90 = horizontal, 180 = vertical (up). Here
        // the elbow rests horizontal (POS_OFFSET) and raises the telescope up to vertical.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double DEG_PER_COUNT                = 360.0 / RobotParams.MotorSpec.GOBILDA_312_ENC_PPR;
        public static final double POS_OFFSET                   = 90.0;
        public static final double HORIZONTAL_POS               = 90.0;
        public static final double VERTICAL_POS                 = 180.0;
        public static final double MIN_POS                      = POS_OFFSET;
        public static final double MAX_POS                      = 180.0;
        public static final double TURTLE_POS                   = MIN_POS;
        public static final double TURTLE_DELAY                 = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 5.0;
        public static final double[] posPresets                 =
            {MIN_POS, 105.0, 120.0, 135.0, 150.0, 165.0, MAX_POS};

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
        public static final double PROFILE_MAX_VEL              = 60.0;
        public static final double PROFILE_MAX_ACCEL            = 120.0;
        public static final double PROFILE_MAX_DECEL            = 120.0;
        public static final double PROFILE_NEG_MAX_VEL          = 90.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 120.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 180.0;

        public static final double POWER_LIMIT                  = 0.25;
        // Gravity compensation: kG holds the arm horizontal; at another angle it is kG*cos(angle - HORIZONTAL_POS).
        // kG is GRAVITY_KG_RETRACTED with the telescope retracted, GRAVITY_KG_EXTENDED fully extended, and in
        // between in proportion to the extension. Same units as the feedforward: volts with voltage gain enabled in
        // posPidParams, power otherwise. Characterization measures each (telescope retracted, then extended).
        public static final double GRAVITY_KG_RETRACTED         = 0.161;
        public static final double GRAVITY_KG_EXTENDED          = 0.161;
        // The elbow must be within this of VERTICAL_POS to characterize the telescope.
        public static final double TELESCOPE_CHAR_TOLERANCE     = 5.0;
        public static final double ZERO_CAL_POWER               = -0.2;
        public static final double ZERO_CAL_TIMEOUT             = 0.0;

        // Zero calibration by stalling (no lower limit switch, no absolute encoder) needs stall protection.
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.1;
        public static final double STALL_TIMEOUT                = 0.1;
        public static final double STALL_RESET_TIMEOUT          = 0.0;
    }   //class ElbowParams

    public enum Action
    {
        PresetPosUp,
        PresetPosDown
    }   //enum Action

    // The joints' characterization parameters; the elbow's getGravity also gives its gravity compensation's cos term.
    private static final CmdMechanismCharacterization.Params telescopeCharParams =
        CmdMechanismCharacterization.Params.forElevator(TelescopeParams.MIN_POS, TelescopeParams.MAX_POS)
            .setMaxPower(TelescopeParams.POWER_LIMIT);
    private static final CmdMechanismCharacterization.Params elbowCharParams =
        CmdMechanismCharacterization.Params.forArm(ElbowParams.MIN_POS, ElbowParams.MAX_POS, ElbowParams.HORIZONTAL_POS)
            .setMaxPower(ElbowParams.POWER_LIMIT);

    private final FtcDashboard dashboard;
    public final TrcMotor telescope;
    public final TrcMotor elbow;
    private final TrcTimer timer;
    private final TuneHelper.CharacterizationItem telescopeCharItem;
    private final TuneHelper.CharacterizationItem elbowCharItem;
    // Gravity compensation kG from the Dashboard while tuning, null to use the configured one.
    private Double tuneTelescopeKg = null;
    private Double tuneElbowKgRetracted = null;
    private Double tuneElbowKgExtended = null;
    private double prevTelescopePower = 0.0;
    private double prevElbowPower = 0.0;
    private boolean prevAltFunc = false;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry telescopePowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/telescope/power", null);
    private final TrcDataLog.DoubleEntry telescopeCurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/telescope/current", "A");
    private final TrcDataLog.DoubleEntry telescopePosEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/telescope/pos", "in");
    private final TrcDataLog.DoubleEntry telescopeTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/telescope/target", "in");
    private final TrcDataLog.DoubleEntry elbowPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/elbow/power", null);
    private final TrcDataLog.DoubleEntry elbowCurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/elbow/current", "A");
    private final TrcDataLog.DoubleEntry elbowPosEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/elbow/pos", "deg");
    private final TrcDataLog.DoubleEntry elbowTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/elbow/target", "deg");

    /**
     * Constructor: Creates an instance of the object.
     */
    public TelescopeArm()
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);
        dashboard = FtcDashboard.getInstance();
        telescope = createTelescope();
        elbow = HAS_ELBOW? createElbow(): null;
        timer = new TrcTimer(SUBSYSTEM_NAME + ".timer");
        telescopeCharItem = new TuneHelper.CharacterizationItem(
            TUNE_TELESCOPE_CHAR_NAME, TelescopeParams.MOTOR_NAME, telescope, telescopeCharParams);
        elbowCharItem = elbow == null? null: new TuneHelper.CharacterizationItem(
            TUNE_ELBOW_CHAR_NAME, ElbowParams.MOTOR_NAME, elbow, elbowCharParams);
    }   //TelescopeArm

    /**
     * This method creates the telescope motor: the motor encoder measures the length, from the retracted end found by
     * zero calibration (POS_OFFSET).
     *
     * @return telescope motor.
     */
    private TrcMotor createTelescope()
    {
        FtcMotorActuator.Params motorParams = new FtcMotorActuator.Params()
            .setMotor(
                TelescopeParams.MOTOR_NAME, TelescopeParams.MOTOR_TYPE, TelescopeParams.MOTOR_INVERTED,
                TelescopeParams.MOTOR_VOLTCOMP_ENABLED, TelescopeParams.MOTOR_BRAKE_ENABLED)
            .setPositionScaleAndOffset(TelescopeParams.INCHES_PER_COUNT, TelescopeParams.POS_OFFSET)
            .setPositionPresets(TelescopeParams.POS_PRESET_TOLERANCE, TelescopeParams.posPresets);

        if (TelescopeParams.HAS_TWO_MOTORS)
        {
            motorParams.addFollowerMotor(
                TelescopeParams.FOLLOWER_MOTOR_NAME, TelescopeParams.MOTOR_TYPE,
                TelescopeParams.FOLLOWER_MOTOR_INVERTED, TelescopeParams.MOTOR_VOLTCOMP_ENABLED,
                TelescopeParams.MOTOR_BRAKE_ENABLED);
        }

        if (TelescopeParams.HAS_LOWER_LIMIT_SWITCH)
        {
            motorParams.setLowerLimitSwitch(
                TelescopeParams.LOWER_LIMIT_SWITCH_NAME, TelescopeParams.LOWER_LIMIT_SWITCH_INVERTED);
        }

        if (TelescopeParams.HAS_UPPER_LIMIT_SWITCH)
        {
            motorParams.setUpperLimitSwitch(
                TelescopeParams.UPPER_LIMIT_SWITCH_NAME, TelescopeParams.UPPER_LIMIT_SWITCH_INVERTED);
        }

        TrcMotor motor = new FtcMotorActuator(motorParams).getMotor();
        motor.setPositionPidParameters(TelescopeParams.posPidParams, null);
        if (TelescopeParams.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    TelescopeParams.PROFILE_MAX_VEL, TelescopeParams.PROFILE_MAX_ACCEL,
                    TelescopeParams.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        TelescopeParams.PROFILE_NEG_MAX_VEL, TelescopeParams.PROFILE_NEG_MAX_ACCEL,
                        TelescopeParams.PROFILE_NEG_MAX_DECEL));
        }
        motor.setPositionPidPowerComp(this::getTelescopeGravityComp);
        if (!TelescopeParams.HAS_LOWER_LIMIT_SWITCH)
        {
            // Zero calibration stalls the telescope against its retracted end: stall protection detects that (and
            // protects the motor).
            motor.setStallProtection(
                TelescopeParams.STALL_MIN_POWER, TelescopeParams.STALL_TOLERANCE, TelescopeParams.STALL_TIMEOUT,
                TelescopeParams.STALL_RESET_TIMEOUT);
        }
        // Soft limits protect the telescope, with or without limit switches.
        motor.setSoftPositionLimits(TelescopeParams.MIN_POS, TelescopeParams.MAX_POS, false);

        return motor;
    }   //createTelescope

    /**
     * This method creates the elbow motor: the absolute encoder or the motor encoder measures the angle.
     *
     * @return elbow motor.
     */
    private TrcMotor createElbow()
    {
        FtcMotorActuator.Params motorParams = new FtcMotorActuator.Params()
            .setMotor(
                ElbowParams.MOTOR_NAME, ElbowParams.MOTOR_TYPE, ElbowParams.MOTOR_INVERTED,
                ElbowParams.MOTOR_VOLTCOMP_ENABLED, ElbowParams.MOTOR_BRAKE_ENABLED)
            .setPositionPresets(ElbowParams.POS_PRESET_TOLERANCE, ElbowParams.posPresets);

        if (ElbowParams.HAS_ABSOLUTE_ENCODER)
        {
            // The absolute encoder's reading (0 to 1) is scaled to degrees, with the zero offset (the reading at the
            // lower end) making the lower end POS_OFFSET.
            motorParams
                .setExternalEncoder(ElbowParams.ABS_ENCODER_NAME, ElbowParams.ABS_ENCODER_INVERTED, false)
                .setPositionScaleAndOffset(
                    ElbowParams.ABS_ENC_DEG_PER_UNIT, ElbowParams.POS_OFFSET, ElbowParams.ABS_ENC_ZERO_OFFSET);
        }
        else
        {
            // The motor encoder measures the angle, from the lower end found by zero calibration (POS_OFFSET).
            motorParams.setPositionScaleAndOffset(ElbowParams.DEG_PER_COUNT, ElbowParams.POS_OFFSET);
        }

        if (ElbowParams.HAS_TWO_MOTORS)
        {
            motorParams.addFollowerMotor(
                ElbowParams.FOLLOWER_MOTOR_NAME, ElbowParams.MOTOR_TYPE, ElbowParams.FOLLOWER_MOTOR_INVERTED,
                ElbowParams.MOTOR_VOLTCOMP_ENABLED, ElbowParams.MOTOR_BRAKE_ENABLED);
        }

        if (ElbowParams.HAS_LOWER_LIMIT_SWITCH)
        {
            motorParams.setLowerLimitSwitch(
                ElbowParams.LOWER_LIMIT_SWITCH_NAME, ElbowParams.LOWER_LIMIT_SWITCH_INVERTED);
        }

        if (ElbowParams.HAS_UPPER_LIMIT_SWITCH)
        {
            motorParams.setUpperLimitSwitch(
                ElbowParams.UPPER_LIMIT_SWITCH_NAME, ElbowParams.UPPER_LIMIT_SWITCH_INVERTED);
        }

        TrcMotor motor = new FtcMotorActuator(motorParams).getMotor();
        motor.setPositionPidParameters(ElbowParams.posPidParams, null);
        if (ElbowParams.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    ElbowParams.PROFILE_MAX_VEL, ElbowParams.PROFILE_MAX_ACCEL, ElbowParams.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        ElbowParams.PROFILE_NEG_MAX_VEL, ElbowParams.PROFILE_NEG_MAX_ACCEL,
                        ElbowParams.PROFILE_NEG_MAX_DECEL));
        }
        motor.setPositionPidPowerComp(this::getElbowGravityComp);
        if (!ElbowParams.HAS_LOWER_LIMIT_SWITCH && !ElbowParams.HAS_ABSOLUTE_ENCODER)
        {
            // Zero calibration stalls the elbow against its lower end: stall protection detects that (and protects
            // the motor).
            motor.setStallProtection(
                ElbowParams.STALL_MIN_POWER, ElbowParams.STALL_TOLERANCE, ElbowParams.STALL_TIMEOUT,
                ElbowParams.STALL_RESET_TIMEOUT);
        }
        // Soft limits protect the elbow, with or without limit switches.
        motor.setSoftPositionLimits(ElbowParams.MIN_POS, ElbowParams.MAX_POS, false);

        return motor;
    }   //createElbow

    /**
     * This method converts a gravity compensation from the feedforward units to power: kG in volts (the PID uses
     * voltage gain) is divided by the battery voltage.
     *
     * @param motor specifies the motor whose position PID parameters decide the units.
     * @param gravityComp specifies the gravity compensation in the feedforward units.
     * @return gravity compensation power.
     */
    private static double toGravityPower(TrcMotor motor, double gravityComp)
    {
        TrcMotor.PidParams pidParams = motor.getPositionPidParameters();

        if (pidParams != null && pidParams.voltageGainEnabled)
        {
            // Nominal voltage if the platform doesn't provide the battery voltage.
            Double batteryVoltage = TrcRobot.getBatteryVoltage();
            gravityComp /= batteryVoltage != null && batteryVoltage > 1.0?
                batteryVoltage: TrcPidController.DEF_NOMINAL_VOLTAGE;
        }

        return gravityComp;
    }   //toGravityPower

    /**
     * This method calculates the power required to make the telescope gravity neutral: kG times sin(elbow angle above
     * horizontal), or kG without an elbow.
     *
     * @param motor specifies the motor for determining its gravity comp power.
     * @param currPower specifies the current applied PID power (not used).
     * @return calculated compensation power.
     */
    private double getTelescopeGravityComp(TrcMotor motor, double currPower)
    {
        double gravityComp = tuneTelescopeKg != null? tuneTelescopeKg: TelescopeParams.GRAVITY_KG;

        if (elbow != null)
        {
            gravityComp *= Math.sin(Math.toRadians(elbow.getPosition() - ElbowParams.HORIZONTAL_POS));
        }

        return toGravityPower(motor, gravityComp);
    }   //getTelescopeGravityComp

    /**
     * This method calculates the power required to make the elbow gravity neutral: kG for the current extension
     * (between GRAVITY_KG_RETRACTED and GRAVITY_KG_EXTENDED) times cos(angle - HORIZONTAL_POS).
     *
     * @param motor specifies the motor for determining its gravity comp power.
     * @param currPower specifies the current applied PID power (not used).
     * @return calculated compensation power.
     */
    private double getElbowGravityComp(TrcMotor motor, double currPower)
    {
        double kgRetracted = tuneElbowKgRetracted != null? tuneElbowKgRetracted: ElbowParams.GRAVITY_KG_RETRACTED;
        double kgExtended = tuneElbowKgExtended != null? tuneElbowKgExtended: ElbowParams.GRAVITY_KG_EXTENDED;
        // Extension fraction 0 (retracted) to 1 (extended), clipped in case the telescope is past its soft limits.
        double extension = Math.min(Math.max(
            (telescope.getPosition() - TelescopeParams.MIN_POS)/(TelescopeParams.MAX_POS - TelescopeParams.MIN_POS),
            0.0), 1.0);
        double kG = kgRetracted + (kgExtended - kgRetracted)*extension;

        return toGravityPower(motor, kG*elbowCharParams.getGravity(motor.getPosition()));
    }   //getElbowGravityComp

    /**
     * This method checks which end the telescope is at, for the elbow's gravity tuning: its kG is tuned at each end.
     *
     * @return true for retracted, false for extended, null if it is at neither end (within POS_PRESET_TOLERANCE).
     */
    private Boolean isTelescopeRetracted()
    {
        double pos = telescope.getPosition();

        return pos <= TelescopeParams.MIN_POS + TelescopeParams.POS_PRESET_TOLERANCE? Boolean.TRUE:
               pos >= TelescopeParams.MAX_POS - TelescopeParams.POS_PRESET_TOLERANCE? Boolean.FALSE: null;
    }   //isTelescopeRetracted

    /**
     * This method sets the telescope arm position including extending the telescope and tilting the arm.
     *
     * @param owner specifies the ID string of the caller for checking ownership, can be null if caller is not
     *        ownership aware.
     * @param telescopePos specifies the telescope extend position, can be null if not changing telescope position.
     * @param elbowPos specifies the elbow angle, can be null if not changing elbow position.
     * @param completionEvent specifies an event to signal when completion, can be null if not provided.
     * @param timeout specifies timeout in seconds, can be zero if no timeout.
     */
    public void setPosition(
        String owner, Double telescopePos, Double elbowPos, TrcEvent completionEvent, double timeout)
    {
        TrcEvent telescopeEvent = null;
        TrcEvent elbowEvent = null;
        TrcEvent timeoutEvent = null;

        if (telescopePos != null)
        {
            telescopeEvent = new TrcEvent(SUBSYSTEM_NAME + ".telescopeEvent");
            telescope.setPosition(owner, 0.0, telescopePos, true, TelescopeParams.POWER_LIMIT, telescopeEvent, 0.0);
        }

        if (elbow != null && elbowPos != null)
        {
            elbowEvent = new TrcEvent(SUBSYSTEM_NAME + ".elbowEvent");
            elbow.setPosition(owner, 0.0, elbowPos, true, ElbowParams.POWER_LIMIT, elbowEvent, 0.0);
        }

        if (timeout > 0.0 && (telescopeEvent != null || elbowEvent != null))
        {
            timeoutEvent = new TrcEvent(SUBSYSTEM_NAME + ".timeoutEvent");
            timeoutEvent.setCallback(this::setPositionTimeout, null);
            timer.set(timeout, timeoutEvent);
        }

        if (completionEvent != null && (telescopeEvent != null || elbowEvent != null))
        {
            completionEvent.signalOnEvents(true, false, telescopeEvent, elbowEvent);
        }
    }   //setPosition

    /**
     * This method is called when the setPosition operation is timed out.
     *
     * @param context not used.
     * @param canceled not used.
     */
    private void setPositionTimeout(Object context, boolean canceled)
    {
        // By canceling both the telescope and the elbow, it will cause telescopeEvent and elbowEvent to be canceled
        // as well. That in turn will cause completionEvent to be canceled.
        telescope.cancel();
        if (elbow != null)
        {
            elbow.cancel();
        }
    }   //setPositionTimeout

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        timer.cancel();
        telescopeCharItem.stop();
        telescope.cancel();
        if (elbow != null)
        {
            elbowCharItem.stop();
            elbow.cancel();
        }
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem: the telescope, and the elbow unless it has an absolute
     * encoder.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        TrcEvent telescopeEvent = new TrcEvent(SUBSYSTEM_NAME + ".telescopeEvent");
        TrcEvent elbowEvent = null;

        telescope.zeroCalibrate(
            owner, TelescopeParams.ZERO_CAL_POWER, telescopeEvent, TelescopeParams.ZERO_CAL_TIMEOUT);
        if (elbow != null && !ElbowParams.HAS_ABSOLUTE_ENCODER)
        {
            elbowEvent = new TrcEvent(SUBSYSTEM_NAME + ".elbowEvent");
            elbow.zeroCalibrate(owner, ElbowParams.ZERO_CAL_POWER, elbowEvent, ElbowParams.ZERO_CAL_TIMEOUT);
        }

        if (completionEvent != null)
        {
            completionEvent.signalOnEvents(true, false, telescopeEvent, elbowEvent);
        }
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        telescope.setPosition(
            TelescopeParams.TURTLE_DELAY, TelescopeParams.TURTLE_POS, true, TelescopeParams.POWER_LIMIT);
        if (elbow != null)
        {
            elbow.setPosition(ElbowParams.TURTLE_DELAY, ElbowParams.TURTLE_POS, true, ElbowParams.POWER_LIMIT);
        }
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies an array of analog values: the telescope power, then the elbow power.
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        // The power limit protects the mechanism from a strong motor, with and without PID control.
        double power = inputs[0]*TelescopeParams.POWER_LIMIT;

        // Also when AltFunc changes while the stick is held, or the motor keeps running without PID control.
        if (power != prevTelescopePower || power != 0.0 && altFunc != prevAltFunc)
        {
            if (altFunc)
            {
                // Manual override: no PID control and no gravity compensation.
                telescope.setPower(power);
            }
            else
            {
                // The stick sets the speed, within the position limits and with gravity compensation.
                telescope.setPidPower(
                    power, TelescopeParams.POWER_LIMIT, TelescopeParams.MIN_POS, TelescopeParams.MAX_POS, true);
            }
            prevTelescopePower = power;
        }

        power = inputs[1]*ElbowParams.POWER_LIMIT;
        if (elbow != null && (power != prevElbowPower || power != 0.0 && altFunc != prevAltFunc))
        {
            if (altFunc)
            {
                // Manual override: no PID control and no gravity compensation.
                elbow.setPower(power);
            }
            else
            {
                // The stick sets the speed, within the position limits and with gravity compensation.
                elbow.setPidPower(power, ElbowParams.POWER_LIMIT, ElbowParams.MIN_POS, ElbowParams.MAX_POS, true);
            }
            prevElbowPower = power;
        }
        prevAltFunc = altFunc;
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the name of the joint's motor (TelescopeParams.MOTOR_NAME or ElbowParams.MOTOR_NAME).
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        if (context != null)
        {
            String jointName = (String) context;
            Double target = null;

            if (jointName.equalsIgnoreCase(TelescopeParams.MOTOR_NAME))
            {
                target = action == Action.PresetPosUp?
                    telescope.presetPositionUp(null, TelescopeParams.POWER_LIMIT):
                    telescope.presetPositionDown(null, TelescopeParams.POWER_LIMIT);
            }
            else if (elbow != null && jointName.equalsIgnoreCase(ElbowParams.MOTOR_NAME))
            {
                target = action == Action.PresetPosUp?
                    elbow.presetPositionUp(null, ElbowParams.POWER_LIMIT):
                    elbow.presetPositionDown(null, ElbowParams.POWER_LIMIT);
            }

            if (target != null)
            {
                telescope.tracer.traceInfo(
                    instanceName, ">>>>> %s preset position %s: target=%.3f",
                    jointName, action == Action.PresetPosUp? "up": "down", target);
            }
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop): GoToTarget moves the joint to the Dashboard target, NextTargetUp/NextTargetDown to the next preset,
     * Stop stops it. For a characterization item, GoToTarget starts it and Stop stops it.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(TUNE_TELESCOPE_CHAR_NAME))
        {
            if (action == TuneAction.GoToTarget)
            {
                // With an elbow, the telescope's load depends on its angle: characterize it vertical (full load).
                if (elbow != null &&
                    Math.abs(elbow.getPosition() - ElbowParams.VERTICAL_POS) > ElbowParams.TELESCOPE_CHAR_TOLERANCE)
                {
                    telescope.tracer.traceWarn(
                        instanceName,
                        "Move the elbow vertical (%.1f) before characterizing the telescope (elbow=%.1f).",
                        ElbowParams.VERTICAL_POS, elbow.getPosition());
                }
                else
                {
                    telescopeCharItem.start();
                }
            }
            else if (action == TuneAction.Stop)
            {
                telescopeCharItem.stop();
            }
        }
        else if (elbow != null && tuneItemName.equalsIgnoreCase(TUNE_ELBOW_CHAR_NAME))
        {
            if (action == TuneAction.GoToTarget)
            {
                elbowCharItem.start();
            }
            else if (action == TuneAction.Stop)
            {
                elbowCharItem.stop();
            }
        }
        else if (tuneItemName.equalsIgnoreCase(TelescopeParams.MOTOR_NAME))
        {
            tuneJoint(action, tuneItemName, telescope);
        }
        else if (elbow != null && tuneItemName.equalsIgnoreCase(ElbowParams.MOTOR_NAME))
        {
            tuneJoint(action, tuneItemName, elbow);
        }
    }   //tuneSubsystem

    /**
     * This method performs a tune action on a joint's manual tune item.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     * @param motor specifies the joint's motor.
     */
    private void tuneJoint(TuneAction action, String tuneItemName, TrcMotor motor)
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
    }   //tuneJoint

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // Not applicable for FTC.
    }   //publishToDashboard

    /**
     * This method appends the joints' state to their data log entries. The currents cost a hardware read (not in
     * the bulk cache), so they are logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        telescopePowerEntry.append(telescope.getPower());
        telescopePosEntry.append(telescope.getPosition());
        telescopeTargetEntry.append(telescope.getPidTarget());
        if (slowLoop)
        {
            telescopeCurrentEntry.append(telescope.getCurrent());
        }

        if (elbow != null)
        {
            elbowPowerEntry.append(elbow.getPower());
            elbowPosEntry.append(elbow.getPosition());
            elbowTargetEntry.append(elbow.getPidTarget());
            if (slowLoop)
            {
                elbowCurrentEntry.append(elbow.getCurrent());
            }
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
                TelescopeParams.MOTOR_NAME, telescopePowerEntry.getLastValue(), telescopeCurrentEntry.getLastValue(),
                telescopePosEntry.getLastValue(), telescopeTargetEntry.getLastValue());
            if (elbow != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%s: power=%.3f, current=%.3f, pos=%.3f/%.3f",
                    ElbowParams.MOTOR_NAME, elbowPowerEntry.getLastValue(), elbowCurrentEntry.getLastValue(),
                    elbowPosEntry.getLastValue(), elbowTargetEntry.getLastValue());
            }
        }
        // Load a characterization result into its joint's tune item once it ends.
        telescopeCharItem.checkFinished();
        if (elbowCharItem != null)
        {
            elbowCharItem.checkFinished();
        }

        String tuneItemName = getTuneItemName();
        if (tuneItemName != null)
        {
            // The tune graph needs the fast loop.
            if (tuneItemName.equalsIgnoreCase(TelescopeParams.MOTOR_NAME))
            {
                TuneHelper.updateGraph(
                    TelescopeParams.MIN_POS, telescopeTargetEntry.getLastValue(), telescopePosEntry.getLastValue());
            }
            else if (elbow != null && tuneItemName.equalsIgnoreCase(ElbowParams.MOTOR_NAME))
            {
                TuneHelper.updateGraph(
                    ElbowParams.MIN_POS, elbowTargetEntry.getLastValue(), elbowPosEntry.getLastValue());
            }
            else if (slowLoop && tuneItemName.equalsIgnoreCase(TUNE_TELESCOPE_CHAR_NAME))
            {
                lineNum = telescopeCharItem.displayStatus(lineNum);
            }
            else if (slowLoop && elbow != null && tuneItemName.equalsIgnoreCase(TUNE_ELBOW_CHAR_NAME))
            {
                lineNum = elbowCharItem.displayStatus(lineNum);
            }
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard. For the elbow,
     * gravityPower is the kG of the telescope end it is at (retracted when it is at neither end).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        if (tuneItemName.equalsIgnoreCase(TelescopeParams.MOTOR_NAME))
        {
            TuneHelper.setDashboardParams(
                TelescopeParams.posPidParams, TelescopeParams.GRAVITY_KG, TelescopeParams.MIN_POS);
            if (TelescopeParams.USE_MOTION_PROFILE)
            {
                TuneHelper.setDashboardProfile(
                    TelescopeParams.PROFILE_MAX_VEL, TelescopeParams.PROFILE_MAX_ACCEL,
                    TelescopeParams.PROFILE_MAX_DECEL, TelescopeParams.PROFILE_NEG_MAX_VEL,
                    TelescopeParams.PROFILE_NEG_MAX_ACCEL, TelescopeParams.PROFILE_NEG_MAX_DECEL);
            }
            TuneHelper.startGraph(TelescopeParams.MIN_POS);
        }
        else if (elbow != null && tuneItemName.equalsIgnoreCase(ElbowParams.MOTOR_NAME))
        {
            TuneHelper.setDashboardParams(
                ElbowParams.posPidParams,
                isTelescopeRetracted() == Boolean.FALSE?
                    ElbowParams.GRAVITY_KG_EXTENDED: ElbowParams.GRAVITY_KG_RETRACTED,
                ElbowParams.MIN_POS);
            if (ElbowParams.USE_MOTION_PROFILE)
            {
                TuneHelper.setDashboardProfile(
                    ElbowParams.PROFILE_MAX_VEL, ElbowParams.PROFILE_MAX_ACCEL, ElbowParams.PROFILE_MAX_DECEL,
                    ElbowParams.PROFILE_NEG_MAX_VEL, ElbowParams.PROFILE_NEG_MAX_ACCEL,
                    ElbowParams.PROFILE_NEG_MAX_DECEL);
            }
            TuneHelper.startGraph(ElbowParams.MIN_POS);
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. It doesn't move the item (see
     * tuneSubsystem). For the elbow, gravityPower is applied as the kG of the telescope end it is at; at neither end,
     * the kG stays unchanged (with a warning).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        TrcMotor.PidParams pidParams = TuneHelper.getDashboardPidParams();

        if (tuneItemName.equalsIgnoreCase(TelescopeParams.MOTOR_NAME))
        {
            telescope.setPositionPidParameters(pidParams, null);
            TuneHelper.applyDashboardProfile(telescope);
            tuneTelescopeKg = Dashboard.TuneSubsystem.gravityPower;
            telescope.tracer.traceInfo(
                instanceName, "Tune %s: pidParams=%s, gravityKg=%.3f", tuneItemName, pidParams, tuneTelescopeKg);
        }
        else if (elbow != null && tuneItemName.equalsIgnoreCase(ElbowParams.MOTOR_NAME))
        {
            Boolean retracted = isTelescopeRetracted();

            elbow.setPositionPidParameters(pidParams, null);
            TuneHelper.applyDashboardProfile(elbow);
            if (retracted == null)
            {
                elbow.tracer.traceWarn(
                    instanceName, "Telescope at neither end (pos=%.1f): elbow gravity kG unchanged.",
                    telescope.getPosition());
            }
            else if (retracted)
            {
                tuneElbowKgRetracted = Dashboard.TuneSubsystem.gravityPower;
            }
            else
            {
                tuneElbowKgExtended = Dashboard.TuneSubsystem.gravityPower;
            }
            elbow.tracer.traceInfo(
                instanceName, "Tune %s: pidParams=%s, gravityKg retracted=%s, extended=%s",
                tuneItemName, pidParams, tuneElbowKgRetracted, tuneElbowKgExtended);
        }
    }   //updateParamsFromDashboard

}   //class TelescopeArm
