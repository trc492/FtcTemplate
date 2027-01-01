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

import androidx.annotation.NonNull;

import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.motor.FtcMotorActuator.MotorType;
import ftclib.motor.FtcServoActuator;
import ftclib.motor.FtcServoMotor;
import ftclib.sensor.FtcAnalogEncoder;
import ftclib.sensor.FtcMotorEncoder;
import ftclib.subsystem.FtcShooter;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.vision.Vision;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcTrapezoidProfile;
import trclib.dataprocessor.TrcDiscreteValue;
import trclib.dataprocessor.TrcLookupTable;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.motor.TrcServoMotor;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.sensor.TrcEncoder;
import trclib.subsystem.TrcShootSequencer;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcShooterAimer;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVision;

/**
 * This class implements a Shooter Subsystem: a flywheel (one or two motors) shoots the game element, optionally from a
 * turret (pan) and with an adjustable hood (tilt). A feeder (a transfer motor or a servo gate) pushes the elements
 * into the flywheel, optionally with a loader (the intake) bringing the next one up. It is built from the library's
 * TrcShooter (flywheel, pan, tilt), TrcShooterAimer (where to aim: odometry or vision, the shoot table, shooting on
 * the move) and TrcShootSequencer (feeding the elements one by one, detecting each shot from the flywheel dip).
 * <p>
 * Life cycle: the constructor creates the hardware, the aimer and the sequencer. Robot.initSubsystems calls
 * initAbsoluteEncoders (pan or tilt with an absolute encoder: wait for a valid reading, sync a quadrature encoder),
 * and FtcRobot zero calibrates a DC motor pan or tilt (stall against its hard stop). Until the pan angle is valid, the
 * turret refuses position control (manual override power still works). Target tracking (ToggleTargetTracking, or
 * TaskAutoShoot) keeps the turret, hood and flywheel aimed; shoot runs the feed sequence.
 * </p>
 * <p>
 * Options (switches): a second flywheel motor (following the first, or independent for spin); the pan
 * (HAS_PAN, PAN_DRIVE: DC motor, CR servo with an absolute encoder, CR servo with a quadrature encoder synced from an
 * absolute encoder, or position servo) and a pan follower; the tilt (HAS_TILT, TILT_DRIVE: DC motor or CR servo with
 * an absolute encoder) and a tilt follower; the feeder (FEEDER: none, a transfer motor, or a servo gate) and the
 * loader (HAS_LOADER); a camera on the turret (CAMERA_ON_TURRET). Set the ones the robot has and delete the code of
 * the ones it never will; a switch that stays can turn a feature off while its hardware isn't built yet or while
 * debugging, and the shooter still works without it.
 * </p>
 * <p>
 * Angles: pan in degrees in the robot frame, counter-clockwise positive (seen from above), 0 = facing the robot's
 * front; tilt in degrees, larger = steeper. Flywheel velocity in RPM.
 * </p>
 * <p>
 * Tuning (FtcTest Tune Subsystem): tune items ShootMotorParams.MOTOR1_NAME (flywheel velocity PID; with an
 * independent second motor also MOTOR2_NAME), PanMotorParams.MOTOR_NAME and TiltMotorParams.MOTOR_NAME (position
 * PID), each with a characterization item ("<name>.Characterize": Start button runs it, Back button or any driver
 * button stops it, a usable result is loaded into the manual item). The shoot table is tuned with FtcTest "Tune Shoot
 * Table": set the flywheel RPM and tilt on the Dashboard, aim the turret by hand, shoot, and record the distance, RPM
 * and tilt of the shots that go in.
 * </p>
 */
public class Shooter extends TrcSubsystem<Shooter.Action>
{
    public static final String SUBSYSTEM_NAME = "Shooter";
    public static final String TUNE_FLYWHEEL_CHAR_NAME = ShootMotorParams.MOTOR1_NAME + ".Characterize";
    public static final String TUNE_PAN_CHAR_NAME = PanMotorParams.MOTOR_NAME + ".Characterize";
    public static final String TUNE_TILT_CHAR_NAME = TiltMotorParams.MOTOR_NAME + ".Characterize";

    /**
     * This enum specifies what drives the pan and measures its angle.
     */
    public enum PanDrive
    {
        // DC motor with its built-in encoder, zero calibrated by stalling against a hard stop.
        DcMotor,
        // CR servo (e.g. Axon) with an analog absolute encoder measuring the angle (no zero calibration). The travel
        // must be less than one encoder turn.
        CrServoAbsEncoder,
        // CR servo with a quadrature encoder measuring the angle (finer than an analog one), synced at init from an
        // analog absolute encoder.
        CrServoQuadEncoder,
        // Position servo (runs its own position loop, so no PID here), with an analog absolute encoder for the
        // angle reading.
        PositionServo
    }   //enum PanDrive

    /**
     * This enum specifies what drives the tilt and measures its angle.
     */
    public enum TiltDrive
    {
        // DC motor with its built-in encoder, zero calibrated by stalling against its lower hard stop.
        DcMotor,
        // CR servo (e.g. Axon) with an analog absolute encoder measuring the angle (no zero calibration).
        CrServoAbsEncoder
    }   //enum TiltDrive

    /**
     * This enum specifies the feeder that pushes the game element into the flywheel.
     */
    public enum Feeder
    {
        // No feeder: shoot only aims (e.g. a single preloaded element fed by hand).
        None,
        // Transfer motor (wheel or belt): feeds at the sequencer's speeds and can reverse to unjam.
        Motor,
        // Servo gate: opens to let the elements through (no speed control, can't reverse).
        ServoGate
    }   //enum Feeder

    // Pan (turret).
    private static final boolean HAS_PAN = true;
    private static final PanDrive PAN_DRIVE = PanDrive.CrServoAbsEncoder;
    // Tilt (hood).
    private static final boolean HAS_TILT = true;
    private static final TiltDrive TILT_DRIVE = TiltDrive.CrServoAbsEncoder;
    // Feeder, and the loader (the intake brings the next element up to the feeder, Robot.intake).
    private static final Feeder FEEDER = Feeder.Motor;
    private static final boolean HAS_LOADER = true;
    // Camera on the turret (it turns with the pan): vision targets are relative to the turret, and vision
    // localization must convert the camera pose by the pan angle.
    private static final boolean CAMERA_ON_TURRET = true;
    // A DC motor pan or tilt needs zero calibration.
    private static final boolean NEED_ZERO_CAL =
        HAS_PAN && PAN_DRIVE == PanDrive.DcMotor || HAS_TILT && TILT_DRIVE == TiltDrive.DcMotor;

    // An unpowered Axon servo encoder reads 0 V, and its output ramps up for ~50-100 msec after power is applied:
    // initAbsoluteEncoders waits up to ABS_ENC_WAIT_TIMEOUT for a raw reading above ABS_ENC_MIN_VALID_READING that
    // stays within ABS_ENC_SETTLE_TOLERANCE degrees for ABS_ENC_SETTLE_TIME.
    private static final double ABS_ENC_MIN_VALID_READING = 0.002;
    private static final double ABS_ENC_SETTLE_TOLERANCE = 1.0;     // in degrees
    private static final double ABS_ENC_SETTLE_TIME = 0.1;          // in seconds
    private static final double ABS_ENC_WAIT_TIMEOUT = 1.0;         // in seconds

    public static final class ShootMotorParams
    {
        // Second flywheel motor.
        private static final boolean HAS_TWO_SHOOT_MOTORS       = false;
        // HAS_TWO_SHOOT_MOTORS only: true if motor 2 follows motor 1 (same flywheel, or two wheels at one speed),
        // false if it runs at its own RPM (e.g. top and bottom wheels at different speeds for spin), with its own PID.
        private static final boolean SHOOT_MOTOR2_IS_FOLLOWER   = true;

        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = false;
        public static final boolean MOTOR_BRAKE_ENABLED         = false;
        public static final String MOTOR1_NAME                  = SUBSYSTEM_NAME + ".ShootMotor1";
        public static final boolean MOTOR1_INVERTED             = false;
        // HAS_TWO_SHOOT_MOTORS only.
        public static final String MOTOR2_NAME                  = SUBSYSTEM_NAME + ".ShootMotor2";
        public static final boolean MOTOR2_INVERTED             = true;
        // Independent motor 2: the ratio of its RPM to motor 1's when aiming (the shoot table gives motor 1's).
        public static final double MOTOR2_RPM_RATIO             = 0.8;

        // Velocity PID in revolutions per second (REV_PER_COUNT scales the encoder to revolutions).
        public static final double PID_TOLERANCE                = 1.0;      // in RPS (60 RPM)
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   = new TrcMotor.PidParams()
            .setPidCoefficients(0.15, 0.0, 0.0, 0.0125, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);
        // Independent motor 2 only: it may not be identical to motor 1, so it has its own PID.
        public static final TrcMotor.PidParams motor2PidParams  = new TrcMotor.PidParams()
            .setPidCoefficients(0.15, 0.0, 0.0, 0.0125, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        public static final double GEAR_RATIO                   = 1.0;      // flywheel turns per motor turn
        public static final double ENCODER_CPR                  = 28.0;     // goBILDA 6000 RPM (5203 1:1)
        public static final double REV_PER_COUNT                = 1.0/(ENCODER_CPR*GEAR_RATIO);
        // Delay in seconds to turn the flywheel off after a manual shoot.
        public static final double OFF_DELAY                    = 0.5;
        // Flywheel velocity for manual shoot and tuning, adjustable with the gamepad (TrcDiscreteValue).
        public static final double MIN_VEL                      = 10.0;     // in RPM
        public static final double MAX_VEL                      = 6000.0;   // in RPM
        public static final double MIN_VEL_INC                  = 1.0;      // in RPM
        public static final double MAX_VEL_INC                  = 1000.0;   // in RPM
        public static final double DEF_VEL                      = 2200.0;   // in RPM
        public static final double DEF_VEL_INC                  = 100.0;    // in RPM
        // Delay in seconds from aiming to the element leaving the shooter (shooting on the move).
        public static final double EXIT_DELAY                   = 0.0;

        // Shot detection (TrcShootSequencer): a shot is a flywheel dip of more than VEL_TRIGGER_THRESHOLD RPM (above
        // the steady-state noise) for VEL_TRIGGER_SETTLING seconds; back up to speed within VEL_RECOVER_TOLERANCE.
        public static final double VEL_TRIGGER_THRESHOLD        = 150.0;    // in RPM
        public static final double VEL_RECOVER_TOLERANCE        = 50.0;     // in RPM
        public static final double VEL_TRIGGER_SETTLING         = 0.01;     // in seconds
        // Bang-bang recovery after a shot (Dashboard.SubsystemShooter.useBangBang): low/high power until the RPM
        // error is below BANGBANG_EXIT_ERROR, then the PID takes over.
        public static final double BANGBANG_LOW_POWER           = 0.0;
        public static final double BANGBANG_HIGH_POWER          = 1.0;
        public static final double BANGBANG_EXIT_ERROR          = 0.0;      // in RPM
        // Metered feed (one element at a time, Dashboard.SubsystemShooter.useMeteredFeed):
        // - feed speeds (fraction of full speed): gentler for the first element and the later ones, so two touching
        //   elements don't leave together;
        public static final double METERED_FIRST_FEED_POWER     = 0.7;
        public static final double METERED_FEED_POWER           = 0.7;
        // - loader (HAS_LOADER): pulse before the first element, time to bring the next element up after a shot
        //   (about the flywheel recovery time), and how long it keeps running after a feed starts (hand-off);
        public static final double METERED_FIRST_LOAD_TIME      = 0.0;      // in seconds, 0 to feed right away
        public static final double METERED_LOAD_TIME            = 0.2;      // in seconds
        public static final double METERED_FEED_LOADER_OVERLAP  = 0.05;     // in seconds, 0 to disable
        // - feed gate: start a feed only when the RPM is within the tolerance (every element starts from the same
        //   speed), or after the maximum wait; a tolerance of 0 disables it;
        public static final double METERED_FEED_RPM_TOLERANCE   = 50.0;     // in RPM
        public static final double METERED_FEED_GATE_MAX_WAIT   = 0.3;      // in seconds
        // - jam handling (times from the feed start): assist (loader on, feeder full speed), unjam (reverse briefly;
        //   a servo gate can't reverse, so it is off with a gate), and end the shoot if no shot (no elements left);
        public static final double METERED_FEED_ASSIST_DELAY    = 0.4;      // in seconds, 0 to disable
        public static final double METERED_FEED_UNJAM_DELAY     = 1.0;      // in seconds, 0 to disable
        public static final double METERED_UNJAM_TIME           = 0.15;     // in seconds
        public static final double METERED_FIRST_FEED_TIMEOUT   = 3.0;      // in seconds
        public static final double METERED_FEED_TIMEOUT         = 3.0;      // in seconds
        // - double shot: if the RPM rises DOUBLE_DIP_RISE after a dip and falls DOUBLE_DIP_DROP before it recovers,
        //   count an extra element (DOUBLE_DIP_DROP of 0 disables it).
        public static final double DOUBLE_DIP_RISE              = 80.0;     // in RPM
        public static final double DOUBLE_DIP_DROP              = 130.0;    // in RPM
    }   //class ShootMotorParams

    public static final class PanMotorParams
    {
        // Second pan motor driving the turret together with the first (it follows the first).
        private static final boolean HAS_PAN_FOLLOWER           = false;

        // DcMotor: a DC motor type; the servo drives: the servo types (no voltage compensation or brake mode: a servo
        // runs from its own regulated supply).
        public static final MotorType MOTOR_TYPE                =
            PAN_DRIVE == PanDrive.DcMotor? MotorType.DcMotor:
            PAN_DRIVE == PanDrive.PositionServo? MotorType.ServoMotor: MotorType.CRServo;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = PAN_DRIVE == PanDrive.DcMotor;
        public static final boolean MOTOR_BRAKE_ENABLED         = PAN_DRIVE == PanDrive.DcMotor;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".PanMotor";
        // Set so positive power turns the turret counter-clockwise (the angle increases).
        public static final boolean MOTOR_INVERTED              = true;
        // HAS_PAN_FOLLOWER only.
        public static final String FOLLOWER_NAME                = SUBSYSTEM_NAME + ".PanFollower";
        public static final boolean FOLLOWER_INVERTED           = true;

        // Travel: hard stops behind the robot; POS_OFFSET is the angle at the zero calibration hard stop (DcMotor),
        // or where the absolute encoder reads ABS_ENC_ZERO_OFFSET (the other drives). Soft limits are inside the hard
        // stops.
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = -170.0;
        public static final double MIN_POS                      = -165.0;
        public static final double MAX_POS                      = 165.0;
        public static final double FRONT_POS                    = 0.0;
        public static final double POS_PRESET_TOLERANCE         = 10.0;
        public static final double[] posPresets                 = {MIN_POS, -90.0, FRONT_POS, 90.0, MAX_POS};
        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Not for PositionServo (the servo runs its own position loop). Suspended while tracking a target (see
        // TrcShooter.setMotionProfileWhileTracking). Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 180.0;
        public static final double PROFILE_MAX_ACCEL            = 360.0;
        public static final double PROFILE_MAX_DECEL            = 360.0;
        public static final double PROFILE_NEG_MAX_VEL          = 180.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 360.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 360.0;

        public static final double POWER_LIMIT                  = 0.5;

        // Position PID (DcMotor and CR servo drives): feedforward kS (static friction) in volts with voltage gain
        // (DcMotor) or in power (CR servo), phased in over the static friction ramp past the hold deadband.
        public static final double PID_TOLERANCE                = 2.0;      // in degrees
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   = new TrcMotor.PidParams()
            .setPidCoefficients(0.015, 0.0, 0.0005, 0.0, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID)
            .setHoldDeadband(3.0)
            .setStaticFrictionRamp(3.0);
        // PositionServo: the servo runs its own position loop, only the tolerance applies.
        public static final TrcMotor.PidParams servoPidParams   =
            new TrcMotor.PidParams().setPidControlParams(PID_TOLERANCE, false);

        // DcMotor: motor encoder degrees per count (negative if the encoder counts clockwise), zero calibration
        // into the hard stop at POS_OFFSET (its direction decides which hard stop), and stall detection.
        public static final double DEG_PER_COUNT                = 360.0/(537.7*2.0);
        public static final double ZERO_CAL_POWER               = -0.3;
        public static final double ZERO_CAL_TIMEOUT             = 10.0;     // in seconds
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.5;      // in degrees
        public static final double STALL_TIMEOUT                = 0.25;     // in seconds
        public static final double STALL_RESET_TIMEOUT          = 0.0;

        // CrServoAbsEncoder, CrServoQuadEncoder, PositionServo: the analog absolute encoder reads one turn as 0 to 1,
        // scaled by ABS_ENC_DEG_PER_UNIT (+/-360 through any gearing; negative if it counts clockwise, so the angle
        // is counter-clockwise positive). ABS_ENC_ZERO_OFFSET is its reading at POS_OFFSET.
        public static final String ABS_ENCODER_NAME             = SUBSYSTEM_NAME + ".PanAbsEncoder";
        public static final boolean ABS_ENCODER_INVERTED        = false;
        public static final double ABS_ENC_DEG_PER_UNIT         = -360.0;
        public static final double ABS_ENC_ZERO_OFFSET          = 0.0;
        // The turret can't be between the hard stops, so put the encoder wrap point (where the reading jumps from 1
        // to 0) in the middle of that gap: every reading then maps to one angle, from the first reading.
        public static final double ABS_UNWRAP_MIN               =
            MIN_POS - (Math.abs(ABS_ENC_DEG_PER_UNIT) - (MAX_POS - MIN_POS))/2.0;

        // CrServoQuadEncoder: the quadrature encoder is read through a motor port's encoder input
        // (QUAD_ENCODER_PORT). If that port's motor is also used by another subsystem, share its TrcMotor with
        // FtcMotorEncoder(name, motor) instead of creating a second one on the same port.
        public static final String QUAD_ENCODER_NAME            = SUBSYSTEM_NAME + ".PanQuadEncoder";
        public static final String QUAD_ENCODER_PORT            = SUBSYSTEM_NAME + ".PanQuadPort";
        public static final boolean QUAD_ENCODER_INVERTED       = false;
        // Negative if the encoder counts clockwise.
        public static final double QUAD_DEG_PER_COUNT           = -360.0/(4096.0*2.0);

        // PositionServo: logical position (0 to 1) to turret angle; set the PWM range first (it sets the logical
        // scale). SERVO_MAX_SPEED is the servo's speed (at or below the real one): the power limit is simulated by
        // stepping the commanded position at power limit times this speed.
        public static final double SERVO_MIN_PULSE_WIDTH        = 500.0;    // in microseconds
        public static final double SERVO_MAX_PULSE_WIDTH        = 2500.0;   // in microseconds
        public static final double SERVO_DEG_PER_LOGICAL        = 350.0;
        public static final double SERVO_FRONT_LOGICAL          = 0.5;
        public static final double SERVO_MAX_SPEED              = 400.0;    // in deg/sec

        // Turret geometry, in inches (x forward, y left): the turret center on the robot, and the camera on the
        // turret (CAMERA_ON_TURRET only) along the aim line, positive forward.
        public static final TrcPose2D shooterPoseOnRobot        = new TrcPose2D(-3.0, 0.0, 0.0);
        public static final TrcPose2D camPoseOnTurret           = new TrcPose2D(-2.75, 0.0, 0.0);
    }   //class PanMotorParams

    public static final class TiltMotorParams
    {
        // Second tilt motor driving the hood together with the first (it follows the first).
        private static final boolean HAS_TILT_FOLLOWER          = false;

        public static final MotorType MOTOR_TYPE                =
            TILT_DRIVE == TiltDrive.DcMotor? MotorType.DcMotor: MotorType.CRServo;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = TILT_DRIVE == TiltDrive.DcMotor;
        public static final boolean MOTOR_BRAKE_ENABLED         = TILT_DRIVE == TiltDrive.DcMotor;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".TiltMotor";
        // Set so positive power raises the hood (the angle increases).
        public static final boolean MOTOR_INVERTED              = false;
        // HAS_TILT_FOLLOWER only.
        public static final String FOLLOWER_NAME                = SUBSYSTEM_NAME + ".TiltFollower";
        public static final boolean FOLLOWER_INVERTED           = true;

        // Travel: POS_OFFSET is the angle at the lower hard stop (DcMotor zero calibration), or where the absolute
        // encoder reads ENC_ZERO_OFFSET (CrServoAbsEncoder).
        // All the position values need to be determined for the subsystem and update posPresets accordingly.
        public static final double POS_OFFSET                   = 5.0;
        public static final double MIN_POS                      = 5.0;
        public static final double MAX_POS                      = 15.0;
        public static final double POS_PRESET_TOLERANCE         = 0.5;
        public static final double[] posPresets                 = {MIN_POS, 7.0, 9.0, 11.0, 13.0, MAX_POS};
        // Motion profile for position moves (USE_MOTION_PROFILE; off: plain PID with the power limit): maximum velocity
        // (deg/s), acceleration and deceleration (deg/s^2), in the positive direction, then in the negative one (NEG_).
        // Suspended while tracking a target. Characterization measures them (with headroom for the PID).
        private static final boolean USE_MOTION_PROFILE         = false;
        public static final double PROFILE_MAX_VEL              = 90.0;
        public static final double PROFILE_MAX_ACCEL            = 180.0;
        public static final double PROFILE_MAX_DECEL            = 180.0;
        public static final double PROFILE_NEG_MAX_VEL          = 90.0;
        public static final double PROFILE_NEG_MAX_ACCEL        = 180.0;
        public static final double PROFILE_NEG_MAX_DECEL        = 180.0;

        public static final double POWER_LIMIT                  = 0.5;

        public static final double PID_TOLERANCE                = 0.5;      // in degrees
        public static final boolean USE_SOFTWARE_PID            = true;
        public static final TrcMotor.PidParams motorPidParams   = new TrcMotor.PidParams()
            .setPidCoefficients(0.145, 0.0, 0.003, 0.0, 0.0)
            .setFFCoefficients(0.0, 0.0, 0.0)
            .setPidControlParams(PID_TOLERANCE, USE_SOFTWARE_PID);

        // DcMotor: motor encoder degrees per count through the gearing, zero calibration into the lower hard stop.
        public static final double DEG_PER_COUNT                = 360.0/(537.7*14.0);
        public static final double ZERO_CAL_POWER               = -0.2;
        public static final double ZERO_CAL_TIMEOUT             = 5.0;      // in seconds
        public static final double STALL_MIN_POWER              = Math.abs(ZERO_CAL_POWER);
        public static final double STALL_TOLERANCE              = 0.2;      // in degrees
        public static final double STALL_TIMEOUT                = 0.25;     // in seconds
        public static final double STALL_RESET_TIMEOUT          = 0.0;

        // CrServoAbsEncoder: the analog absolute encoder (e.g. the Axon's) reads one servo turn as 0 to 1; one turn
        // is ENC_DEG_PER_UNIT degrees of tilt through the gearing.
        public static final String ENCODER_NAME                 = SUBSYSTEM_NAME + ".TiltEncoder";
        public static final boolean ENCODER_INVERTED            = MOTOR_INVERTED;
        public static final double GEAR_RATIO                   = 11.2;     // servo turns per hood turn
        public static final double ENC_DEG_PER_UNIT             = 360.0/GEAR_RATIO;
        public static final double ENC_ZERO_OFFSET              = 0.0;
        // Put the encoder wrap point half a servo turn from the middle of the travel, i.e. in the middle of the
        // angles the hood can't reach.
        public static final double UNWRAP_MIN_POS               = (MIN_POS + MAX_POS)/2.0 - ENC_DEG_PER_UNIT/2.0;
    }   //class TiltMotorParams

    public static final class FeederParams
    {
        // Feeder Motor.
        public static final MotorType MOTOR_TYPE                = MotorType.DcMotor;
        public static final boolean MOTOR_VOLTCOMP_ENABLED      = true;
        public static final boolean MOTOR_BRAKE_ENABLED         = true;
        public static final String MOTOR_NAME                   = SUBSYSTEM_NAME + ".TransferMotor";
        public static final boolean MOTOR_INVERTED              = true;
        public static final double TRANSFER_POWER               = 1.0;

        // Feeder ServoGate: servo positions (0 to 1).
        public static final String SERVO_NAME                   = SUBSYSTEM_NAME + ".GateServo";
        public static final boolean SERVO_INVERTED              = false;
        public static final double GATE_OPEN_POS                = 0.6;
        public static final double GATE_CLOSED_POS              = 0.2;
    }   //class FeederParams

    public static final class TargetParams
    {
        // Odometry aiming: the target's field position for each alliance, in inches (field frame).
        public static final TrcPose2D BLUE_TARGET_POSE          = new TrcPose2D(-58.0, -58.0, 0.0);
        public static final TrcPose2D RED_TARGET_POSE           = new TrcPose2D(-58.0, 58.0, 0.0);
        // Vision aiming: the AprilTag on the target for each alliance.
        public static final int BLUE_TARGET_APRILTAG_ID         = 20;
        public static final int RED_TARGET_APRILTAG_ID          = 24;
        // Default target tracking: track the flywheel too (spin it up while aiming), not only pan and tilt.
        public static final boolean TRACK_FLYWHEEL_DEFAULT      = true;
    }   //class TargetParams

    public enum Action
    {
        ToggleAutoShoot,
        ToggleManualShoot,
        ToggleManualTransfer,
        ToggleTargetTracking,
        IncShooterVelocity,
        DecShooterVelocity,
        IncShooterVelIncrement,
        DecShooterVelIncrement
    }   //enum Action

    /**
     * This class contains the parameters of a manual shot: it doesn't use target tracking, the shooter is aimed at
     * fixed values (e.g. a known spot on the field).
     */
    public static final class ManualShootParams
    {
        public final Double flywheelRpm;
        public final Double tiltAngle;
        public final Double panAngle;
        public final TrcShootSequencer.ShootRequest shootRequest;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param flywheelRpm specifies the flywheel RPM, null for the gamepad-adjusted velocity (shootMotorVelocity).
         * @param tiltAngle specifies the tilt angle, null to leave the hood where it is.
         * @param panAngle specifies the pan angle, null to leave the turret where it is.
         * @param elementsToShoot specifies the number of elements to shoot.
         * @param timeout specifies the shoot timeout in seconds.
         */
        public ManualShootParams(
            Double flywheelRpm, Double tiltAngle, Double panAngle, int elementsToShoot, double timeout)
        {
            this.flywheelRpm = flywheelRpm;
            this.tiltAngle = tiltAngle;
            this.panAngle = panAngle;
            this.shootRequest = createShootRequest(elementsToShoot, timeout);
        }   //ManualShootParams

        /**
         * This method returns the parameters in string form.
         *
         * @return parameters in string form.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "flywheelRpm=" + flywheelRpm + ", tilt=" + tiltAngle + ", pan=" + panAngle +
                   ", shootRequest=" + shootRequest;
        }   //toString

    }   //class ManualShootParams

    // Manual shot with the gamepad-adjusted flywheel velocity, the hood and turret where they are.
    public static final ManualShootParams defaultManualShootParams = new ManualShootParams(null, null, null, 3, 5.0);

    private static final TrcLookupTable.Region region =
        new TrcLookupTable.Region(0.0, new double[][] {null, null, null});
    // Shoot table: by target distance (inches from the turret center), the flywheel RPM, tilt angle and time of
    // flight. Tune it with FtcTest "Tune Shoot Table". The values below are samples.
    public static final TrcLookupTable shootParamsTable = new TrcLookupTable()
        //        name,     distance,   region,     flywheelRpm, tiltAngle, tof
        .addEntry(null,     24.0,       region,     2150.0,      5.0,       1.0)
        .addEntry(null,     36.0,       region,     2250.0,      8.0,       1.0)
        .addEntry(null,     48.0,       region,     2350.0,      12.0,      1.0)
        .addEntry(null,     60.0,       region,     2450.0,      14.0,      1.0)
        .addEntry(null,     72.0,       region,     2550.0,      15.0,      1.0);

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final TrcShooter shooter;
    private final TrcShooterAimer aimer;
    // CrServoQuadEncoder only: the absolute encoder the quadrature encoder is synced from.
    private final FtcAnalogEncoder panAbsEncoder;
    // Feeder: the transfer motor (Motor) or the gate servo (ServoGate), null if none.
    private final TrcMotor transfer;
    private final TrcServo gate;
    private final TrcShootSequencer shootSequencer;
    // Flywheel velocity for manual shoot and tuning, adjustable with the gamepad.
    public final TrcDiscreteValue shootMotorVelocity;
    // The pan angle can be trusted (DcMotor: after zero calibration; the others: after initAbsoluteEncoders). Without
    // a pan there is no turret angle to distrust.
    private volatile boolean panZeroValid = !HAS_PAN;
    private final TuneHelper.CharacterizationItem flywheelCharItem;
    private final TuneHelper.CharacterizationItem panCharItem;
    private final TuneHelper.CharacterizationItem tiltCharItem;
    private double prevTiltPower = 0.0;
    private double prevPanPower = 0.0;
    private boolean prevAltFunc = false;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    private final TrcDataLog.DoubleEntry flywheelRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/rpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheelTargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/targetRpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheelPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/power", null);
    private final TrcDataLog.DoubleEntry flywheelCurrentEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel/current", "A");
    private final TrcDataLog.DoubleEntry flywheel2RpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel2/rpm", "rpm");
    private final TrcDataLog.DoubleEntry flywheel2TargetRpmEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/flywheel2/targetRpm", "rpm");
    private final TrcDataLog.DoubleEntry panAngleEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pan/angle", "deg");
    private final TrcDataLog.DoubleEntry panTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pan/target", "deg");
    private final TrcDataLog.DoubleEntry panPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/pan/power", null);
    private final TrcDataLog.DoubleEntry tiltAngleEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tilt/angle", "deg");
    private final TrcDataLog.DoubleEntry tiltTargetEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tilt/target", "deg");
    private final TrcDataLog.DoubleEntry tiltPowerEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/tilt/power", null);
    private final TrcDataLog.DoubleEntry feederEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/feeder", null);
    private final TrcDataLog.DoubleEntry elementsEntry =
        new TrcDataLog.DoubleEntry(SUBSYSTEM_NAME + "/elementsLeft", null);

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public Shooter(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;
        dashboard = FtcDashboard.getInstance();
        // The pan and tilt need their parameters before the shooter is created, the rest is configured after.
        FtcShooter.Params shooterParams = new FtcShooter.Params();
        addShootMotors(shooterParams);
        panAbsEncoder = HAS_PAN? addPanMotor(shooterParams): null;
        if (HAS_TILT)
        {
            addTiltMotor(shooterParams);
        }
        shooter = new FtcShooter(SUBSYSTEM_NAME, shooterParams).getShooter();

        configShootMotors();
        if (HAS_PAN)
        {
            configPanMotor();
        }
        if (HAS_TILT)
        {
            configTiltMotor();
        }
        shootMotorVelocity = new TrcDiscreteValue(
            SUBSYSTEM_NAME + ".motorTargetVel",
            ShootMotorParams.MIN_VEL, ShootMotorParams.MAX_VEL, ShootMotorParams.MIN_VEL_INC,
            ShootMotorParams.MAX_VEL_INC, ShootMotorParams.DEF_VEL, ShootMotorParams.DEF_VEL_INC);
        aimer = createAimer();

        transfer = FEEDER == Feeder.Motor? createTransfer(): null;
        gate = FEEDER == Feeder.ServoGate? createGate(): null;
        shootSequencer = FEEDER == Feeder.None? null: createShootSequencer();

        // Characterization (TuneHelper): the flywheel (velocity), and the pan and tilt (position) except a position
        // servo pan (it runs its own position loop). A CR servo's power is a speed command, not a voltage: power
        // model.
        flywheelCharItem = new TuneHelper.CharacterizationItem(
            TUNE_FLYWHEEL_CHAR_NAME, ShootMotorParams.MOTOR1_NAME, shooter.getShootMotor1(),
            CmdMechanismCharacterization.Params.forVelocity());
        panCharItem = HAS_PAN && PAN_DRIVE != PanDrive.PositionServo?
            new TuneHelper.CharacterizationItem(
                TUNE_PAN_CHAR_NAME, PanMotorParams.MOTOR_NAME, shooter.getPanMotor(),
                CmdMechanismCharacterization.Params.forPosition(PanMotorParams.MIN_POS, PanMotorParams.MAX_POS)
                    .setPowerModel(PanMotorParams.MOTOR_TYPE == MotorType.CRServo)
                    .setMaxPower(PanMotorParams.POWER_LIMIT)):
            null;
        tiltCharItem = HAS_TILT?
            new TuneHelper.CharacterizationItem(
                TUNE_TILT_CHAR_NAME, TiltMotorParams.MOTOR_NAME, shooter.getTiltMotor(),
                CmdMechanismCharacterization.Params.forPosition(TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS)
                    .setPowerModel(TiltMotorParams.MOTOR_TYPE == MotorType.CRServo)
                    .setMaxPower(TiltMotorParams.POWER_LIMIT)):
            null;
    }   //Shooter

    /**
     * This method adds the flywheel motors to the shooter parameters.
     *
     * @param shooterParams specifies the shooter parameters.
     */
    private void addShootMotors(FtcShooter.Params shooterParams)
    {
        shooterParams.setShootMotor1(
            ShootMotorParams.MOTOR1_NAME, ShootMotorParams.MOTOR_TYPE, ShootMotorParams.MOTOR1_INVERTED,
            ShootMotorParams.MOTOR_VOLTCOMP_ENABLED, ShootMotorParams.MOTOR_BRAKE_ENABLED);
        if (ShootMotorParams.HAS_TWO_SHOOT_MOTORS)
        {
            shooterParams.setShootMotor2(
                ShootMotorParams.MOTOR2_NAME, ShootMotorParams.MOTOR_TYPE, ShootMotorParams.MOTOR2_INVERTED,
                ShootMotorParams.MOTOR_VOLTCOMP_ENABLED, ShootMotorParams.MOTOR_BRAKE_ENABLED,
                ShootMotorParams.SHOOT_MOTOR2_IS_FOLLOWER);
        }
    }   //addShootMotors

    /**
     * This method adds the pan motor to the shooter parameters, with the position sensor of PAN_DRIVE.
     *
     * @param shooterParams specifies the shooter parameters.
     * @return the absolute encoder the quadrature encoder is synced from (CrServoQuadEncoder), null otherwise.
     */
    private FtcAnalogEncoder addPanMotor(FtcShooter.Params shooterParams)
    {
        TrcShooter.PanTiltParams panParams =
            new TrcShooter.PanTiltParams(PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS);
        FtcAnalogEncoder absEncoder = null;

        switch (PAN_DRIVE)
        {
            case DcMotor:
                // The motor's built-in encoder.
                shooterParams.setPanMotor(
                    PanMotorParams.MOTOR_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.MOTOR_INVERTED,
                    PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED, panParams);
                break;

            case CrServoQuadEncoder:
                // The quadrature encoder measures the angle, the absolute encoder only gives it its start value.
                absEncoder = new FtcAnalogEncoder(PanMotorParams.ABS_ENCODER_NAME, false);
                absEncoder.setInverted(PanMotorParams.ABS_ENCODER_INVERTED);
                absEncoder.setScaleAndOffset(
                    PanMotorParams.ABS_ENC_DEG_PER_UNIT, PanMotorParams.POS_OFFSET, PanMotorParams.ABS_ENC_ZERO_OFFSET);
                absEncoder.setUnwrapWindow(PanMotorParams.ABS_UNWRAP_MIN);
                TrcEncoder quadEncoder =
                    new FtcMotorEncoder(PanMotorParams.QUAD_ENCODER_NAME, PanMotorParams.QUAD_ENCODER_PORT);
                quadEncoder.setScaleAndOffset(PanMotorParams.QUAD_DEG_PER_COUNT, PanMotorParams.POS_OFFSET, 0.0);
                shooterParams.setPanMotor(
                    PanMotorParams.MOTOR_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.MOTOR_INVERTED,
                    PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED, quadEncoder,
                    PanMotorParams.QUAD_ENCODER_INVERTED, panParams);
                break;

            case CrServoAbsEncoder:
            case PositionServo:
            default:
                // The absolute encoder measures the angle (configured in configPanMotor).
                shooterParams.setPanMotor(
                    PanMotorParams.MOTOR_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.MOTOR_INVERTED,
                    PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED,
                    PanMotorParams.ABS_ENCODER_NAME, PanMotorParams.ABS_ENCODER_INVERTED, false, panParams);
                break;
        }

        if (PanMotorParams.HAS_PAN_FOLLOWER)
        {
            shooterParams.addPanFollower(
                PanMotorParams.FOLLOWER_NAME, PanMotorParams.MOTOR_TYPE, PanMotorParams.FOLLOWER_INVERTED,
                PanMotorParams.MOTOR_VOLTCOMP_ENABLED, PanMotorParams.MOTOR_BRAKE_ENABLED);
        }
        shooterParams.setPanMotorPosPresets(PanMotorParams.POS_PRESET_TOLERANCE, PanMotorParams.posPresets);

        return absEncoder;
    }   //addPanMotor

    /**
     * This method adds the tilt motor to the shooter parameters, with the position sensor of TILT_DRIVE.
     *
     * @param shooterParams specifies the shooter parameters.
     */
    private void addTiltMotor(FtcShooter.Params shooterParams)
    {
        TrcShooter.PanTiltParams tiltParams = new TrcShooter.PanTiltParams(
            TiltMotorParams.POWER_LIMIT, TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS);

        if (TILT_DRIVE == TiltDrive.DcMotor)
        {
            // The motor's built-in encoder.
            shooterParams.setTiltMotor(
                TiltMotorParams.MOTOR_NAME, TiltMotorParams.MOTOR_TYPE, TiltMotorParams.MOTOR_INVERTED,
                TiltMotorParams.MOTOR_VOLTCOMP_ENABLED, TiltMotorParams.MOTOR_BRAKE_ENABLED, tiltParams);
        }
        else
        {
            // The absolute encoder measures the angle (configured in configTiltMotor).
            shooterParams.setTiltMotor(
                TiltMotorParams.MOTOR_NAME, TiltMotorParams.MOTOR_TYPE, TiltMotorParams.MOTOR_INVERTED,
                TiltMotorParams.MOTOR_VOLTCOMP_ENABLED, TiltMotorParams.MOTOR_BRAKE_ENABLED,
                TiltMotorParams.ENCODER_NAME, TiltMotorParams.ENCODER_INVERTED, false, tiltParams);
        }

        if (TiltMotorParams.HAS_TILT_FOLLOWER)
        {
            shooterParams.addTiltFollower(
                TiltMotorParams.FOLLOWER_NAME, TiltMotorParams.MOTOR_TYPE, TiltMotorParams.FOLLOWER_INVERTED,
                TiltMotorParams.MOTOR_VOLTCOMP_ENABLED, TiltMotorParams.MOTOR_BRAKE_ENABLED);
        }
        shooterParams.setTiltMotorPosPresets(TiltMotorParams.POS_PRESET_TOLERANCE, TiltMotorParams.posPresets);
    }   //addTiltMotor

    /**
     * This method configures the flywheel motors: velocity in revolutions, and the velocity PID.
     */
    private void configShootMotors()
    {
        TrcMotor motor = shooter.getShootMotor1();

        motor.setPositionSensorScaleAndOffset(ShootMotorParams.REV_PER_COUNT, 0.0);
        motor.setVelocityPidParameters(ShootMotorParams.motorPidParams, null);
        motor = shooter.getShootMotor2();
        if (motor != null)
        {
            // Independent motor 2 (a follower takes motor 1's power).
            motor.setPositionSensorScaleAndOffset(ShootMotorParams.REV_PER_COUNT, 0.0);
            motor.setVelocityPidParameters(ShootMotorParams.motor2PidParams, null);
        }
    }   //configShootMotors

    /**
     * This method configures the pan motor: the angle scale, the PID, the servo map of a position servo and the soft
     * limits.
     */
    private void configPanMotor()
    {
        TrcMotor motor = shooter.getPanMotor();

        if (PAN_DRIVE == PanDrive.DcMotor)
        {
            // The angle is relative to the zero calibration hard stop (POS_OFFSET).
            motor.setPositionSensorScaleAndOffset(PanMotorParams.DEG_PER_COUNT, PanMotorParams.POS_OFFSET);
            // Zero calibration stalls the pan against the hard stop: stall protection detects that.
            motor.setStallProtection(
                PanMotorParams.STALL_MIN_POWER, PanMotorParams.STALL_TOLERANCE, PanMotorParams.STALL_TIMEOUT,
                PanMotorParams.STALL_RESET_TIMEOUT);
        }
        else if (PAN_DRIVE != PanDrive.CrServoQuadEncoder)
        {
            // The absolute encoder: scaled to degrees, with a fixed unwrap window (right from the first reading, and
            // a reading glitch can't throw it off by a turn).
            motor.setPositionSensorScaleAndOffset(
                PanMotorParams.ABS_ENC_DEG_PER_UNIT, PanMotorParams.POS_OFFSET, PanMotorParams.ABS_ENC_ZERO_OFFSET);
            ((FtcAnalogEncoder) motor.getEncoder()).setUnwrapWindow(PanMotorParams.ABS_UNWRAP_MIN);
        }

        if (PAN_DRIVE == PanDrive.PositionServo)
        {
            // The servo map converts degrees to the servo's logical position (separate from the angle reading). The
            // PWM range sets the logical scale, so it goes first; the map must precede the soft limits, which are
            // converted with it.
            ((FtcServoMotor) motor).setPwmRange(
                PanMotorParams.SERVO_MIN_PULSE_WIDTH, PanMotorParams.SERVO_MAX_PULSE_WIDTH);
            motor.setMotorSensorScaleAndOffset(
                PanMotorParams.SERVO_DEG_PER_LOGICAL, 0.0, PanMotorParams.SERVO_FRONT_LOGICAL);
            ((TrcServoMotor) motor).setMaxSpeed(PanMotorParams.SERVO_MAX_SPEED);
            motor.setPositionPidParameters(PanMotorParams.servoPidParams, null);
        }
        else
        {
            motor.setPositionPidParameters(PanMotorParams.motorPidParams, null);
            if (PanMotorParams.USE_MOTION_PROFILE)
            {
                motor.enableMotionProfile(
                    new TrcTrapezoidProfile(
                        PanMotorParams.PROFILE_MAX_VEL, PanMotorParams.PROFILE_MAX_ACCEL,
                        PanMotorParams.PROFILE_MAX_DECEL)
                        .setNegativeDirectionLimits(
                            PanMotorParams.PROFILE_NEG_MAX_VEL, PanMotorParams.PROFILE_NEG_MAX_ACCEL,
                            PanMotorParams.PROFILE_NEG_MAX_DECEL));
            }
        }
        motor.setSoftPositionLimits(PanMotorParams.MIN_POS, PanMotorParams.MAX_POS, false);
    }   //configPanMotor

    /**
     * This method configures the tilt motor: the angle scale, the PID and the soft limits.
     */
    private void configTiltMotor()
    {
        TrcMotor motor = shooter.getTiltMotor();

        if (TILT_DRIVE == TiltDrive.DcMotor)
        {
            // The angle is relative to the lower hard stop found by zero calibration (POS_OFFSET).
            motor.setPositionSensorScaleAndOffset(TiltMotorParams.DEG_PER_COUNT, TiltMotorParams.POS_OFFSET);
            motor.setStallProtection(
                TiltMotorParams.STALL_MIN_POWER, TiltMotorParams.STALL_TOLERANCE, TiltMotorParams.STALL_TIMEOUT,
                TiltMotorParams.STALL_RESET_TIMEOUT);
        }
        else
        {
            // The absolute encoder: one servo turn is ENC_DEG_PER_UNIT degrees of tilt, with a fixed unwrap window.
            motor.setPositionSensorScaleAndOffset(
                TiltMotorParams.ENC_DEG_PER_UNIT, TiltMotorParams.POS_OFFSET, TiltMotorParams.ENC_ZERO_OFFSET);
            ((FtcAnalogEncoder) motor.getEncoder()).setUnwrapWindow(TiltMotorParams.UNWRAP_MIN_POS);
        }
        motor.setPositionPidParameters(TiltMotorParams.motorPidParams, null);
        if (TiltMotorParams.USE_MOTION_PROFILE)
        {
            motor.enableMotionProfile(
                new TrcTrapezoidProfile(
                    TiltMotorParams.PROFILE_MAX_VEL, TiltMotorParams.PROFILE_MAX_ACCEL,
                    TiltMotorParams.PROFILE_MAX_DECEL)
                    .setNegativeDirectionLimits(
                        TiltMotorParams.PROFILE_NEG_MAX_VEL, TiltMotorParams.PROFILE_NEG_MAX_ACCEL,
                        TiltMotorParams.PROFILE_NEG_MAX_DECEL));
        }
        motor.setSoftPositionLimits(TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS, false);
    }   //configTiltMotor

    /**
     * This method creates the aimer: where the target is (odometry and/or vision), the shoot table, shooting on the
     * move, and the turret geometry.
     *
     * @return created aimer.
     */
    private TrcShooterAimer createAimer()
    {
        TrcShooterAimer.Params aimerParams = new TrcShooterAimer.Params()
            .setShooterPoseOnRobot(PanMotorParams.shooterPoseOnRobot)
            .setShootTable(shootParamsTable, () -> Dashboard.SubsystemShooter.interpolation)
            .setPanAngleValid(() -> panZeroValid);

        if (CAMERA_ON_TURRET)
        {
            aimerParams.setCameraPoseOnTurret(PanMotorParams.camPoseOnTurret);
        }

        if (robot.vision != null)
        {
            // Aim by vision when selected on the Dashboard and the target AprilTag is seen.
            aimerParams.setVisionTarget(this::getTargetVisionSample, () -> Dashboard.SubsystemShooter.aimByVision);
        }

        if (robot.robotBase != null)
        {
            // Odometry aiming and shooting on the move need the drive base.
            aimerParams
                .setOdometryTarget(() -> robot.robotBase.driveBase.getFieldPosition(), this::getTargetFieldPose)
                .setSotm(
                    () -> Dashboard.SubsystemShooter.useSOTM, robot.robotBase.driveBase, ShootMotorParams.EXIT_DELAY);
        }

        TrcShooterAimer aimer = new TrcShooterAimer(SUBSYSTEM_NAME + ".aimer", shooter, aimerParams);
        // With the camera on the turret, vision localization needs the aimer to convert the camera pose to the robot
        // pose, and must only use vision poses while the turret (so the camera) is still.
        if (robot.visionLocalizer != null && aimer.isCameraOnTurret())
        {
            robot.visionLocalizer.setRobotPoseConverter(aimer::adjustRobotFieldPosition);
            robot.visionLocalizer.setCameraStillCheck(aimer::isTurretStill);
        }

        return aimer;
    }   //createAimer

    /**
     * This method creates the transfer motor (FEEDER Motor).
     *
     * @return transfer motor.
     */
    private TrcMotor createTransfer()
    {
        return new FtcMotorActuator(
            new FtcMotorActuator.Params().setMotor(
                FeederParams.MOTOR_NAME, FeederParams.MOTOR_TYPE, FeederParams.MOTOR_INVERTED,
                FeederParams.MOTOR_VOLTCOMP_ENABLED, FeederParams.MOTOR_BRAKE_ENABLED)).getMotor();
    }   //createTransfer

    /**
     * This method creates the gate servo (FEEDER ServoGate), closed.
     *
     * @return gate servo.
     */
    private TrcServo createGate()
    {
        TrcServo servo = new FtcServoActuator(
            new FtcServoActuator.Params().setPrimaryServo(FeederParams.SERVO_NAME, FeederParams.SERVO_INVERTED))
            .getServo();
        servo.setPosition(FeederParams.GATE_CLOSED_POS);

        return servo;
    }   //createGate

    /**
     * This method creates the shoot sequencer: the feeder pushes the elements into the flywheel, the loader (the
     * intake) brings the next one up, and each shot is detected from the flywheel dip.
     *
     * @return shoot sequencer.
     */
    private TrcShootSequencer createShootSequencer()
    {
        TrcShootSequencer.Stage feederStage =
            transfer != null?
                TrcShootSequencer.motorStage(transfer):
                TrcShootSequencer.servoGateStage(gate, FeederParams.GATE_OPEN_POS, FeederParams.GATE_CLOSED_POS);
        TrcShootSequencer.Stage loaderStage =
            HAS_LOADER && robot.intake != null?
                TrcShootSequencer.powerStage(robot.intake::setPower, robot.intake::cancel, robot.intake::getPower):
                null;
        // A gate can't reverse, so it doesn't unjam.
        double unjamDelay = transfer != null? ShootMotorParams.METERED_FEED_UNJAM_DELAY: 0.0;
        TrcShootSequencer.Params seqParams = new TrcShootSequencer.Params()
            .setShotDetection(
                ShootMotorParams.VEL_TRIGGER_THRESHOLD, ShootMotorParams.VEL_RECOVER_TOLERANCE,
                ShootMotorParams.VEL_TRIGGER_SETTLING)
            .setFeedSpeeds(
                FeederParams.TRANSFER_POWER, ShootMotorParams.METERED_FIRST_FEED_POWER,
                ShootMotorParams.METERED_FEED_POWER)
            .setFeedGate(ShootMotorParams.METERED_FEED_RPM_TOLERANCE, ShootMotorParams.METERED_FEED_GATE_MAX_WAIT)
            .setJamHandling(
                ShootMotorParams.METERED_FEED_ASSIST_DELAY, unjamDelay, ShootMotorParams.METERED_UNJAM_TIME,
                ShootMotorParams.METERED_FIRST_FEED_TIMEOUT, ShootMotorParams.METERED_FEED_TIMEOUT)
            .setDoubleShotDetection(ShootMotorParams.DOUBLE_DIP_RISE, ShootMotorParams.DOUBLE_DIP_DROP)
            .setBangBangRecovery(
                () -> Dashboard.SubsystemShooter.useBangBang, ShootMotorParams.BANGBANG_LOW_POWER,
                ShootMotorParams.BANGBANG_HIGH_POWER, ShootMotorParams.BANGBANG_EXIT_ERROR);

        if (loaderStage != null)
        {
            seqParams.setLoader(
                Intake.Params.INTAKE_POWER, -Intake.Params.EJECT_POWER, ShootMotorParams.METERED_FIRST_LOAD_TIME,
                ShootMotorParams.METERED_LOAD_TIME, ShootMotorParams.METERED_FEED_LOADER_OVERLAP);
        }

        return new TrcShootSequencer(
            SUBSYSTEM_NAME + ".shootSequencer", shooter, feederStage, loaderStage, seqParams);
    }   //createShootSequencer

    /**
     * This method returns the created shooter.
     *
     * @return created shooter.
     */
    public TrcShooter getShooter()
    {
        return shooter;
    }   //getShooter

    /**
     * This method returns the shooter aimer, which also provides the turret camera geometry.
     *
     * @return shooter aimer.
     */
    public TrcShooterAimer getAimer()
    {
        return aimer;
    }   //getAimer

    /**
     * This method initializes the pan and tilt angles from their absolute encoders (CR servo and position servo
     * drives; it does nothing for DC motors). An Axon encoder reads 0 V until its servo is powered, so it wakes the
     * servos and waits for settled readings, then syncs the pan quadrature encoder (CrServoQuadEncoder). Call it once
     * during init (Robot.initSubsystems), before target tracking is enabled. It blocks for up to a second per encoder.
     */
    public void initAbsoluteEncoders()
    {
        TrcMotor panMotor = shooter.getPanMotor();
        TrcMotor tiltMotor = shooter.getTiltMotor();
        TrcMotor.SyncParams syncParams = new TrcMotor.SyncParams()
            .setSettling(ABS_ENC_SETTLE_TOLERANCE, ABS_ENC_SETTLE_TIME, ABS_ENC_WAIT_TIMEOUT)
            .setMinValidRawReading(ABS_ENC_MIN_VALID_READING);

        // Wake the servos: a CR servo with zero power (no motion). A position servo has no command that doesn't move
        // it, so it isn't woken here (servos sharing a power injector are powered by the other servo's command).
        if (panMotor != null && PAN_DRIVE != PanDrive.DcMotor && PAN_DRIVE != PanDrive.PositionServo)
        {
            panMotor.setPower(0.0);
        }

        if (tiltMotor != null && TILT_DRIVE == TiltDrive.CrServoAbsEncoder)
        {
            tiltMotor.setPower(0.0);
        }

        if (panMotor != null && PAN_DRIVE != PanDrive.DcMotor)
        {
            // CrServoQuadEncoder: set the quadrature encoder from the absolute angle. The others: the absolute encoder
            // is the angle sensor, it must be valid.
            panZeroValid = PAN_DRIVE == PanDrive.CrServoQuadEncoder?
                panMotor.syncPosition(panAbsEncoder, syncParams): panMotor.waitForValidPosition(syncParams);
            if (panZeroValid)
            {
                shooter.tracer.traceInfo(instanceName, "Pan angle valid: pos=%.2f", panMotor.getPosition());
            }
            else
            {
                shooter.tracer.traceErr(
                    instanceName, "Pan absolute encoder not settled (servo unpowered or unplugged?), pan is disabled.");
            }
        }

        if (tiltMotor != null && TILT_DRIVE == TiltDrive.CrServoAbsEncoder &&
            !tiltMotor.waitForValidPosition(syncParams))
        {
            shooter.tracer.traceErr(instanceName, "Tilt absolute encoder not settled (servo unpowered or unplugged?).");
        }
    }   //initAbsoluteEncoders

    /**
     * This method checks if the pan angle can be trusted, e.g. for vision localization or position control: it has a
     * valid zero and is not zero calibrating. Without a pan, there is no turret angle to distrust.
     *
     * @return true if the pan angle is valid, false otherwise.
     */
    public boolean isPanAngleValid()
    {
        TrcMotor panMotor = shooter.getPanMotor();
        return panMotor == null || panZeroValid && !panMotor.isCalibrating();
    }   //isPanAngleValid

    /**
     * This method returns the target's field position for the alliance (odometry aiming).
     *
     * @return target field position.
     */
    private TrcPose2D getTargetFieldPose()
    {
        return Dashboard.DashboardParams.alliance == Robot.Alliance.Red?
            TargetParams.RED_TARGET_POSE: TargetParams.BLUE_TARGET_POSE;
    }   //getTargetFieldPose

    /**
     * This method is called by the aimer to get the vision detection of the target (its AprilTag for the alliance).
     *
     * @return vision detection of the target, null if not detected or the AprilTag job is off.
     */
    private TrcShooterAimer.VisionSample getTargetVisionSample()
    {
        TrcShooterAimer.VisionSample visionSample = null;

        if (robot.vision != null && robot.vision.isVisionJobEnabled(null, Vision.VisionJob.AprilTag))
        {
            TrcVision.TargetInfo targetInfo = robot.vision.detectAprilTag(
                null, null,
                Dashboard.DashboardParams.alliance == Robot.Alliance.Red?
                    TargetParams.RED_TARGET_APRILTAG_ID: TargetParams.BLUE_TARGET_APRILTAG_ID);
            if (targetInfo != null)
            {
                visionSample = new TrcShooterAimer.VisionSample(targetInfo.getTargetPose(), targetInfo.getFrameAge());
            }
        }

        return visionSample;
    }   //getTargetVisionSample

    //
    // Target Tracking.
    //

    /**
     * This method enables Target Tracking: the turret, hood and optionally the flywheel follow the aimer.
     *
     * @param trackFlywheel specifies true to track flywheel velocity, false if not.
     * @param trackTilt specifies true to track tilt position, false if not.
     * @param trackPan specifies true to track pan position, false if not.
     */
    public void enableTargetTracking(boolean trackFlywheel, boolean trackTilt, boolean trackPan)
    {
        shooter.enableTargetTracking(new TrcShooter.TargetTrackingParams(trackFlywheel, trackTilt, trackPan), aimer);
    }   //enableTargetTracking

    /**
     * This method disables Target Tracking.
     */
    public void disableTargetTracking()
    {
        shooter.disableTargetTracking();
    }   //disableTargetTracking

    /**
     * This method checks if Target Tracking is enabled.
     *
     * @return true if Target Tracking is enabled, false if disabled.
     */
    public boolean isTargetTrackingEnabled()
    {
        return shooter.isTargetTrackingEnabled();
    }   //isTargetTrackingEnabled

    //
    // Shooting.
    //

    /**
     * This method creates a shoot request with the feed mode chosen on the Dashboard (metered or continuous).
     *
     * @param elementsToShoot specifies the number of elements to shoot.
     * @param timeout specifies the timeout of the whole shoot in seconds, 0 for no timeout.
     * @return shoot request.
     */
    public static TrcShootSequencer.ShootRequest createShootRequest(int elementsToShoot, double timeout)
    {
        return new TrcShootSequencer.ShootRequest(
            elementsToShoot, timeout,
            Dashboard.SubsystemShooter.useMeteredFeed?
                TrcShootSequencer.FeedMode.Metered: TrcShootSequencer.FeedMode.Continuous);
    }   //createShootRequest

    /**
     * This method feeds the elements into the shooter, typically called by TrcShooter.aimShooter when the flywheel is
     * up to speed and the turret and hood are on target (TrcShooter.ShootOperation).
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param completionEvent specifies the event to signal when shooting is done, can be null.
     * @param context specifies the ShootRequest, null for the default (3 elements, 5 seconds).
     */
    public void shoot(String owner, TrcEvent completionEvent, Object context)
    {
        TrcShootSequencer.ShootRequest request =
            context != null? (TrcShootSequencer.ShootRequest) context: createShootRequest(3, 5.0);

        if (shootSequencer != null)
        {
            shootSequencer.shoot(owner, completionEvent, request);
        }
        else if (completionEvent != null)
        {
            shooter.tracer.traceInfo(instanceName, "There is no feeder, signal completion anyway.");
            completionEvent.signal();
        }
    }   //shoot

    /**
     * This method cancels the shoot sequence in progress if any. It does not change Target Tracking.
     */
    public void cancelShootAction()
    {
        if (shootSequencer != null)
        {
            shootSequencer.cancel();
        }
    }   //cancelShootAction

    /**
     * This method stops the feeder: the transfer motor stops, the gate closes.
     */
    public void stopFeeder()
    {
        if (transfer != null)
        {
            transfer.cancel();
        }
        else if (gate != null)
        {
            gate.setPosition(FeederParams.GATE_CLOSED_POS);
        }
    }   //stopFeeder

    /**
     * This method starts a manual shot: target tracking is off for the shot (and restored after it), the shooter aims
     * at the fixed values, then shoots, and turns the flywheel off OFF_DELAY after it (unless the restored tracking
     * tracks the flywheel). The turret, when given an angle, is locked by its PID and not waited on, so a misbehaving
     * turret can't block the shot.
     *
     * @param manualShootParams specifies the manual shoot parameters.
     */
    private void startManualShoot(ManualShootParams manualShootParams)
    {
        final TrcShooter.TargetTrackingParams savedTrackingParams = shooter.getTargetTrackingParams();
        double flywheelRpm =
            manualShootParams.flywheelRpm != null? manualShootParams.flywheelRpm: shootMotorVelocity.getValue();
        TrcEvent shootDoneEvent = new TrcEvent(instanceName + ".shootDone");
        Double shootOffDelay =
            savedTrackingParams != null && savedTrackingParams.trackFlywheelVel? null: ShootMotorParams.OFF_DELAY;

        // Make sure target tracking isn't fighting us for the shooter; restore it when the shot is done.
        if (isTargetTrackingEnabled())
        {
            disableTargetTracking();
        }
        shootDoneEvent.setCallback(
            (ctxt, canceled) ->
            {
                if (savedTrackingParams != null)
                {
                    shooter.enableTargetTracking(savedTrackingParams, aimer);
                }
            },
            null);
        shooter.aimShooter(
            instanceName, flywheelRpm, getFlywheel2Rpm(flywheelRpm), null, manualShootParams.tiltAngle,
            shootDoneEvent, 0.0, this::shoot, manualShootParams.shootRequest, shootOffDelay);
        if (manualShootParams.panAngle != null)
        {
            if (isPanAngleValid())
            {
                shooter.setPanAngle(instanceName, manualShootParams.panAngle);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, "Pan angle not valid, turret not locked.");
            }
        }
        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Shoot (" + manualShootParams + ")");
    }   //startManualShoot

    /**
     * This method cancels a manual shot: it cancels the shooter and the feed sequence and stops the feeder.
     */
    private void cancelManualShoot()
    {
        shooter.cancel(instanceName);
        cancelShootAction();
        stopFeeder();
    }   //cancelManualShoot

    /**
     * This method checks if the shooter has a second flywheel motor that runs at its own RPM (not a follower).
     *
     * @return true if motor 2 is independent, false if it is a follower or there is none.
     */
    public static boolean hasIndependentShootMotor2()
    {
        return ShootMotorParams.HAS_TWO_SHOOT_MOTORS && !ShootMotorParams.SHOOT_MOTOR2_IS_FOLLOWER;
    }   //hasIndependentShootMotor2

    /**
     * This method returns the flywheel 2 RPM for a flywheel 1 RPM: an independent motor 2 runs at MOTOR2_RPM_RATIO of
     * it, a follower (or none) gets null.
     *
     * @param flywheel1Rpm specifies the flywheel 1 RPM.
     * @return flywheel 2 RPM, null if motor 2 is not independent.
     */
    private static Double getFlywheel2Rpm(double flywheel1Rpm)
    {
        return hasIndependentShootMotor2()? flywheel1Rpm*ShootMotorParams.MOTOR2_RPM_RATIO: null;
    }   //getFlywheel2Rpm

    /**
     * This method checks if a characterization is running (the gamepad must not drive the motor then).
     *
     * @return true if a characterization is running, false otherwise.
     */
    public boolean isCharacterizationActive()
    {
        return flywheelCharItem.isActive() ||
               panCharItem != null && panCharItem.isActive() ||
               tiltCharItem != null && tiltCharItem.isActive();
    }   //isCharacterizationActive

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        flywheelCharItem.stop();
        if (panCharItem != null)
        {
            panCharItem.stop();
        }
        if (tiltCharItem != null)
        {
            tiltCharItem.stop();
        }
        shooter.cancel();
        cancelShootAction();
        stopFeeder();
    }   //cancel

    /**
     * This method starts zero calibrate of the subsystem: a DC motor pan or tilt stalls against its hard stop (the
     * servo drives have absolute encoders, see initAbsoluteEncoders). The pan angle is valid once its zero
     * calibration is done.
     *
     * @param owner specifies the owner ID to check if the caller has ownership of the motor.
     * @param completionEvent specifies the event to signal when the zero calibration is done,
     *        can be null if not provided.
     */
    @Override
    public void zeroCalibrate(String owner, TrcEvent completionEvent)
    {
        TrcEvent panEvent = null;
        TrcEvent tiltEvent = null;

        if (shooter.getPanMotor() != null && PAN_DRIVE == PanDrive.DcMotor)
        {
            panEvent = new TrcEvent(instanceName + ".panZeroCal");
            panEvent.setCallback(
                (ctxt, canceled) ->
                {
                    panZeroValid = !canceled;
                    shooter.tracer.traceInfo(
                        instanceName, "Pan zero calibration %s: pos=%.2f",
                        canceled? "canceled": "done", shooter.getPanMotor().getPosition());
                },
                null);
            shooter.getPanMotor().zeroCalibrate(
                owner, PanMotorParams.ZERO_CAL_POWER, panEvent, PanMotorParams.ZERO_CAL_TIMEOUT);
        }

        if (shooter.getTiltMotor() != null && TILT_DRIVE == TiltDrive.DcMotor)
        {
            tiltEvent = new TrcEvent(instanceName + ".tiltZeroCal");
            shooter.getTiltMotor().zeroCalibrate(
                owner, TiltMotorParams.ZERO_CAL_POWER, tiltEvent, TiltMotorParams.ZERO_CAL_TIMEOUT);
        }

        if (completionEvent != null)
        {
            if (panEvent == null && tiltEvent == null)
            {
                completionEvent.signal();
            }
            else
            {
                completionEvent.signalOnEvents(true, false, panEvent, tiltEvent);
            }
        }
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // To tuck away the pan and tilt for turtle mode, add the code here.
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem: the tilt and the pan, by speed
     * within their limits (AltFunc: manual override, no PID control). The pan refuses position control until its angle
     * is valid.
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies an array of analog values: the tilt power, then the pan power.
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        TrcMotor tiltMotor = shooter.getTiltMotor();
        TrcMotor panMotor = shooter.getPanMotor();
        // The power limit protects the mechanism from a strong motor, with and without PID control.
        double power = inputs[0]*TiltMotorParams.POWER_LIMIT;

        if (isCharacterizationActive())
        {
            // The characterization drives the motor by itself: ignore the gamepad.
            return;
        }

        // Also when AltFunc changes while the stick is held, or the motor keeps running without PID control.
        if (tiltMotor != null && (power != prevTiltPower || power != 0.0 && altFunc != prevAltFunc))
        {
            if (altFunc)
            {
                tiltMotor.setPower(power);
            }
            else
            {
                tiltMotor.setPidPower(
                    power, TiltMotorParams.POWER_LIMIT, TiltMotorParams.MIN_POS, TiltMotorParams.MAX_POS, true);
            }
            prevTiltPower = power;
        }

        power = inputs[1]*PanMotorParams.POWER_LIMIT;
        if (panMotor != null && (power != prevPanPower || power != 0.0 && altFunc != prevAltFunc))
        {
            if (altFunc)
            {
                panMotor.setPower(power);
            }
            else if (isPanAngleValid())
            {
                panMotor.setPidPower(
                    power, PanMotorParams.POWER_LIMIT, PanMotorParams.MIN_POS, PanMotorParams.MAX_POS, true);
            }
            else if (prevAltFunc)
            {
                // AltFunc released without a valid position: PID control is not possible, so stop.
                panMotor.setPower(0.0);
            }
            prevPanPower = power;
        }
        prevAltFunc = altFunc;
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action (ToggleManualShoot: ManualShootParams, null for
     *        defaultManualShootParams).
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        switch (action)
        {
            case ToggleAutoShoot:
                if (robot.autoShootTask == null)
                {
                    shooter.tracer.traceWarn(instanceName, "Auto Shoot needs TaskAutoShoot (useAutoShoot).");
                }
                else if (robot.autoShootTask.isActive())
                {
                    robot.autoShootTask.cancel();
                    shooter.tracer.traceInfo(instanceName, ">>>>> Cancel Auto Shoot");
                }
                else
                {
                    robot.autoShootTask.autoShoot(instanceName, null, 3, 6.0);
                    shooter.tracer.traceInfo(instanceName, ">>>>> Auto Shoot");
                }
                break;

            case ToggleManualShoot:
                if (shooter.isActive())
                {
                    cancelManualShoot();
                    shooter.tracer.traceInfo(instanceName, ">>>>> Cancel Manual Shoot");
                }
                else
                {
                    startManualShoot(
                        context != null? (ManualShootParams) context: defaultManualShootParams);
                }
                break;

            case ToggleManualTransfer:
                if (transfer != null)
                {
                    // Toggle on the actual motor state, so it also turns off a transfer started by a shoot.
                    if (transfer.getPower() == 0.0)
                    {
                        transfer.setPower(FeederParams.TRANSFER_POWER);
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer On");
                    }
                    else
                    {
                        stopFeeder();
                        shooter.tracer.traceInfo(instanceName, ">>>>> Manual Transfer Off");
                    }
                }
                else if (gate != null)
                {
                    boolean open = gate.getPosition() != FeederParams.GATE_OPEN_POS;
                    gate.setPosition(open? FeederParams.GATE_OPEN_POS: FeederParams.GATE_CLOSED_POS);
                    shooter.tracer.traceInfo(instanceName, ">>>>> Manual Gate " + (open? "Open": "Closed"));
                }
                break;

            case ToggleTargetTracking:
                if (isTargetTrackingEnabled())
                {
                    disableTargetTracking();
                }
                else
                {
                    enableTargetTracking(TargetParams.TRACK_FLYWHEEL_DEFAULT, HAS_TILT, HAS_PAN);
                }
                shooter.tracer.traceInfo(instanceName, ">>>>> TargetTracking=" + isTargetTrackingEnabled());
                break;

            case IncShooterVelocity:
            case DecShooterVelocity:
                if (action == Action.IncShooterVelocity)
                {
                    shootMotorVelocity.upValue();
                }
                else
                {
                    shootMotorVelocity.downValue();
                }
                Dashboard.TuneShootTable.shootMotor1Velocity = shootMotorVelocity.getValue();
                shooter.tracer.traceInfo(
                    instanceName, ">>>>> Shooter velocity: %.0f RPM", shootMotorVelocity.getValue());
                break;

            case IncShooterVelIncrement:
            case DecShooterVelIncrement:
                if (action == Action.IncShooterVelIncrement)
                {
                    shootMotorVelocity.upIncrement();
                }
                else
                {
                    shootMotorVelocity.downIncrement();
                }
                shooter.tracer.traceInfo(
                    instanceName, ">>>>> Shooter velocity increment: %.0f RPM", shootMotorVelocity.getIncrement());
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop). Flywheel: GoToTarget spins it at the Dashboard RPM, NextTargetUp/NextTargetDown step the RPM, Stop
     * stops it. Pan and tilt: GoToTarget moves to the Dashboard target, NextTargetUp/NextTargetDown to the next preset,
     * Stop stops it (the pan only moves with a valid angle). Characterization items: GoToTarget starts, Stop stops.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        TuneHelper.CharacterizationItem charItem = getCharItem(tuneItemName);
        TrcMotor panMotor = shooter.getPanMotor();
        TrcMotor tiltMotor = shooter.getTiltMotor();
        Double target = null;

        if (charItem != null)
        {
            if (action == TuneAction.Stop)
            {
                charItem.stop();
            }
            else if (action == TuneAction.GoToTarget)
            {
                if (charItem == panCharItem && !isPanAngleValid())
                {
                    shooter.tracer.traceWarn(instanceName, "Pan angle not valid, %s not started.", tuneItemName);
                }
                else
                {
                    charItem.start();
                }
            }
        }
        else if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME) ||
                 shooter.getShootMotor2() != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME))
        {
            boolean isMotor2 = tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME);

            switch (action)
            {
                case GoToTarget:
                case NextTargetUp:
                case NextTargetDown:
                    target =
                        action == TuneAction.GoToTarget? Dashboard.TuneSubsystem.target:
                        action == TuneAction.NextTargetUp? shootMotorVelocity.upValue():
                            shootMotorVelocity.downValue();
                    shootMotorVelocity.setValue(target);
                    // Tune one motor at a time.
                    shooter.setShootMotorRPM(isMotor2? null: target, isMotor2? target: null);
                    break;

                case Stop:
                    shooter.stopShootMotors();
                    break;
            }
        }
        else if (panMotor != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            if (action == TuneAction.Stop || isPanAngleValid())
            {
                target = tuneMotorPosition(panMotor, action);
            }
            else
            {
                shooter.tracer.traceWarn(instanceName, "Pan angle not valid, tune target not set.");
            }
        }
        else if (tiltMotor != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            target = tuneMotorPosition(tiltMotor, action);
        }

        if (target != null && action != TuneAction.GoToTarget)
        {
            // Preset or stepped target: show it on the Dashboard.
            TuneHelper.showTarget(target);
        }
        shooter.tracer.traceInfo(instanceName, "Tune %s: action=%s, target=%s", tuneItemName, action, target);
    }   //tuneSubsystem

    /**
     * This method returns the characterization item of a tune item name.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @return characterization item, null if the name is not a characterization item of this robot.
     */
    private TuneHelper.CharacterizationItem getCharItem(String tuneItemName)
    {
        return tuneItemName.equalsIgnoreCase(TUNE_FLYWHEEL_CHAR_NAME)? flywheelCharItem:
               tuneItemName.equalsIgnoreCase(TUNE_PAN_CHAR_NAME)? panCharItem:
               tuneItemName.equalsIgnoreCase(TUNE_TILT_CHAR_NAME)? tiltCharItem: null;
    }   //getCharItem

    /**
     * This method performs a tune action on a pan or tilt motor: GoToTarget moves to the Dashboard target,
     * NextTargetUp/NextTargetDown to the next preset, Stop stops it.
     *
     * @param motor specifies the pan or tilt motor.
     * @param action specifies the tune action.
     * @return the new target, null for Stop.
     */
    private Double tuneMotorPosition(TrcMotor motor, TuneAction action)
    {
        Double target = null;

        switch (action)
        {
            case GoToTarget:
                target = Dashboard.TuneSubsystem.target;
                motor.setPosition(instanceName, 0.0, target, true, null, null, 0.0);
                break;

            case NextTargetUp:
                target = motor.presetPositionUp(null, null);
                break;

            case NextTargetDown:
                target = motor.presetPositionDown(null, null);
                break;

            case Stop:
                motor.cancel();
                break;
        }

        return target;
    }   //tuneMotorPosition

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // Not applicable for FTC.
    }   //publishToDashboard

    /**
     * This method appends the shooter state to its data log entries: flywheels, pan, tilt, feeder and the elements
     * left. The current costs a hardware read (not in the bulk cache), so it is logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        TrcMotor motor = shooter.getShootMotor1();

        flywheelRpmEntry.append(shooter.getShootMotor1RPM());
        flywheelTargetRpmEntry.append(shooter.getShootMotor1TargetRPM());
        flywheelPowerEntry.append(motor.getPower());
        if (slowLoop)
        {
            flywheelCurrentEntry.append(motor.getCurrent());
        }

        if (getFlywheel2Rpm(0.0) != null)
        {
            flywheel2RpmEntry.append(shooter.getShootMotor2RPM());
            flywheel2TargetRpmEntry.append(shooter.getShootMotor2TargetRPM());
        }

        motor = shooter.getPanMotor();
        if (motor != null)
        {
            panAngleEntry.append(motor.getPosition());
            panTargetEntry.append(motor.getPidTarget());
            panPowerEntry.append(motor.getPower());
        }

        motor = shooter.getTiltMotor();
        if (motor != null)
        {
            tiltAngleEntry.append(motor.getPosition());
            tiltTargetEntry.append(motor.getPidTarget());
            tiltPowerEntry.append(motor.getPower());
        }

        if (transfer != null)
        {
            feederEntry.append(transfer.getPower());
        }
        else if (gate != null)
        {
            feederEntry.append(gate.getPosition());
        }

        if (shootSequencer != null)
        {
            elementsEntry.append(shootSequencer.getBallsRemaining());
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
        String tuneItemName = getTuneItemName();
        TuneHelper.CharacterizationItem tuneCharItem = tuneItemName != null? getCharItem(tuneItemName): null;

        // Load a characterization result into its manual tune item once it ends.
        flywheelCharItem.checkFinished();
        if (panCharItem != null)
        {
            panCharItem.checkFinished();
        }
        if (tiltCharItem != null)
        {
            tiltCharItem.checkFinished();
        }

        if (slowLoop)
        {
            dashboard.displayPrintf(
                lineNum++, "%sFlywheel: power=%.3f, current=%.3f, rpm=%.0f/%.0f",
                SUBSYSTEM_NAME, flywheelPowerEntry.getLastValue(), flywheelCurrentEntry.getLastValue(),
                flywheelRpmEntry.getLastValue(), flywheelTargetRpmEntry.getLastValue());
            if (getFlywheel2Rpm(0.0) != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sFlywheel2: rpm=%.0f/%.0f",
                    SUBSYSTEM_NAME, flywheel2RpmEntry.getLastValue(), flywheel2TargetRpmEntry.getLastValue());
            }

            if (shooter.getPanMotor() != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sPan: power=%.3f, pos=%.1f/%.1f, valid=%s",
                    SUBSYSTEM_NAME, panPowerEntry.getLastValue(), panAngleEntry.getLastValue(),
                    panTargetEntry.getLastValue(), isPanAngleValid());
            }

            if (shooter.getTiltMotor() != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sTilt: power=%.3f, pos=%.1f/%.1f",
                    SUBSYSTEM_NAME, tiltPowerEntry.getLastValue(), tiltAngleEntry.getLastValue(),
                    tiltTargetEntry.getLastValue());
            }

            if (shootSequencer != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "%sFeeder: %s=%.3f, elementsLeft=%.0f",
                    SUBSYSTEM_NAME, transfer != null? "power": "gatePos", feederEntry.getLastValue(),
                    elementsEntry.getLastValue());
            }

            if (tuneCharItem != null)
            {
                lineNum = tuneCharItem.displayStatus(lineNum);
            }
        }

        // The tune graph needs the fast loop.
        if (tuneItemName != null)
        {
            if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
            {
                TuneHelper.updateGraph(0.0, flywheelTargetRpmEntry.getLastValue(), flywheelRpmEntry.getLastValue());
            }
            else if (getFlywheel2Rpm(0.0) != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME))
            {
                TuneHelper.updateGraph(
                    0.0, flywheel2TargetRpmEntry.getLastValue(), flywheel2RpmEntry.getLastValue());
            }
            else if (shooter.getPanMotor() != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
            {
                TuneHelper.updateGraph(
                    PanMotorParams.MIN_POS, panTargetEntry.getLastValue(), panAngleEntry.getLastValue());
            }
            else if (shooter.getTiltMotor() != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
            {
                TuneHelper.updateGraph(
                    TiltMotorParams.MIN_POS, tiltTargetEntry.getLastValue(), tiltAngleEntry.getLastValue());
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
        TrcMotor.PidParams pidParams = null;
        double target = 0.0;
        double graphLow = 0.0;

        if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            pidParams = ShootMotorParams.motorPidParams;
            target = shootMotorVelocity.getValue();
        }
        else if (getFlywheel2Rpm(0.0) != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME))
        {
            pidParams = ShootMotorParams.motor2PidParams;
            target = shootMotorVelocity.getValue();
        }
        else if (shooter.getPanMotor() != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            pidParams =
                PAN_DRIVE == PanDrive.PositionServo? PanMotorParams.servoPidParams: PanMotorParams.motorPidParams;
            target = PanMotorParams.FRONT_POS;
            graphLow = PanMotorParams.MIN_POS;
        }
        else if (shooter.getTiltMotor() != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            pidParams = TiltMotorParams.motorPidParams;
            target = TiltMotorParams.MIN_POS;
            graphLow = TiltMotorParams.MIN_POS;
        }

        if (pidParams != null)
        {
            TuneHelper.setDashboardParams(pidParams, 0.0, target);
            if (tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME) && PAN_DRIVE != PanDrive.PositionServo)
            {
                if (PanMotorParams.USE_MOTION_PROFILE)
                {
                    TuneHelper.setDashboardProfile(
                        PanMotorParams.PROFILE_MAX_VEL, PanMotorParams.PROFILE_MAX_ACCEL,
                        PanMotorParams.PROFILE_MAX_DECEL, PanMotorParams.PROFILE_NEG_MAX_VEL,
                        PanMotorParams.PROFILE_NEG_MAX_ACCEL, PanMotorParams.PROFILE_NEG_MAX_DECEL);
                }
            }
            else if (tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
            {
                if (TiltMotorParams.USE_MOTION_PROFILE)
                {
                    TuneHelper.setDashboardProfile(
                        TiltMotorParams.PROFILE_MAX_VEL, TiltMotorParams.PROFILE_MAX_ACCEL,
                        TiltMotorParams.PROFILE_MAX_DECEL, TiltMotorParams.PROFILE_NEG_MAX_VEL,
                        TiltMotorParams.PROFILE_NEG_MAX_ACCEL, TiltMotorParams.PROFILE_NEG_MAX_DECEL);
                }
            }
            TuneHelper.startGraph(graphLow);
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. It doesn't move the item (see
     * tuneSubsystem). A position servo pan only takes the tolerance (it runs its own position loop).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        TrcMotor.PidParams pidParams = TuneHelper.getDashboardPidParams();
        TrcMotor motor = null;

        if (tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR1_NAME))
        {
            shooter.getShootMotor1().setVelocityPidParameters(pidParams, null);
            motor = shooter.getShootMotor1();
        }
        else if (getFlywheel2Rpm(0.0) != null && tuneItemName.equalsIgnoreCase(ShootMotorParams.MOTOR2_NAME))
        {
            shooter.getShootMotor2().setVelocityPidParameters(pidParams, null);
            motor = shooter.getShootMotor2();
        }
        else if (shooter.getPanMotor() != null && tuneItemName.equalsIgnoreCase(PanMotorParams.MOTOR_NAME))
        {
            if (PAN_DRIVE == PanDrive.PositionServo)
            {
                pidParams = new TrcMotor.PidParams().setPidControlParams(Dashboard.TuneSubsystem.pidTolerance, false);
            }
            shooter.getPanMotor().setPositionPidParameters(pidParams, null);
            if (PAN_DRIVE != PanDrive.PositionServo)
            {
                TuneHelper.applyDashboardProfile(shooter.getPanMotor());
            }
            motor = shooter.getPanMotor();
        }
        else if (shooter.getTiltMotor() != null && tuneItemName.equalsIgnoreCase(TiltMotorParams.MOTOR_NAME))
        {
            shooter.getTiltMotor().setPositionPidParameters(pidParams, null);
            TuneHelper.applyDashboardProfile(shooter.getTiltMotor());
            motor = shooter.getTiltMotor();
        }

        if (motor != null)
        {
            shooter.tracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
    }   //updateParamsFromDashboard

}   //class Shooter
