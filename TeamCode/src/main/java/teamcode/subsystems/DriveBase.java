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

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import ftclib.drivebase.FtcDifferentialBase;
import ftclib.drivebase.FtcMecanumBase;
import ftclib.drivebase.FtcRobotBase;
import ftclib.drivebase.FtcRobotBase.IndicatorInfo;
import ftclib.drivebase.FtcRobotBase.IndicatorType;
import ftclib.drivebase.FtcSwerveBase;
import ftclib.driverio.FtcDashboard;
import ftclib.motor.FtcMotorActuator;
import ftclib.sensor.FtcPinpointOdometry;
import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import teamcode.vision.Vision;
import trclib.command.CmdDriveCharacterization;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcUtil;
import trclib.drivebase.TrcDriveBase;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.drivebase.TrcMecanumDrive;
import trclib.drivebase.TrcSwerveDrive;
import trclib.drivebase.TrcSwerveSteerTuner;
import trclib.drivebase.TrcTestArea;
import trclib.motor.TrcMotor;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcEvent;
import trclib.subsystem.TrcSubsystem;

/**
 * This class creates the appropriate Robot Drive Base according to the specified robot type.
 */
public class DriveBase extends TrcSubsystem<DriveBase.Action>
{
    public enum Action
    {
        ToggleDriveMode,
        ToggleGyroAssist,
        SetSlowDrive,
        ResetSwerveSteering,
        RelocalizeToCorner
    }   //enum Action

    public static final String SUBSYSTEM_NAME = "DriveBase";
    private static final boolean NEED_ZERO_CAL = false;
    // Tune items (Dashboard TuneSubsystem.subsystemName): the X, Y and Turn PID controllers of PurePursuit drive
    // (GyroAssist uses the same turn controller). The tune target is a position from the tune origin (the robot pose
    // when the tune params are loaded): inches for X and Y, degrees for Turn.
    public static final String TUNE_X_NAME = SUBSYSTEM_NAME + ".X";
    public static final String TUNE_Y_NAME = SUBSYSTEM_NAME + ".Y";
    public static final String TUNE_TURN_NAME = SUBSYSTEM_NAME + ".Turn";
    // Tune item that runs the drive characterization (CmdDriveCharacterization) with the Dashboard
    // DriveCharacterization parameters: the Start button runs it, the Back button stops it. The robot drives by itself.
    public static final String TUNE_CHARACTERIZE_NAME = SUBSYSTEM_NAME + ".Characterize";
    // Swerve only. DriveBase.SteerZero: steer zero calibration. AltFunc+Start frees the wheels to point them straight
    // forward by hand, the Start button samples the steer encoders, saves the zeros and applies them, the Back button
    // cancels.
    // DriveBase.SteerManualTunePid: steer motor PID fine-tuning under rolling load (TrcSwerveSteerTuner). The Start
    // button makes the robot roll back and forth in the Dashboard test area while its travel direction sweeps;
    // pressing it again while it runs applies edited Dashboard values; the Back button stops it and writes the final
    // coefficients to the trace log.
    public static final String TUNE_STEER_ZERO_NAME = SUBSYSTEM_NAME + ".SteerZero";
    public static final String TUNE_STEER_MANUAL_PID_NAME = SUBSYSTEM_NAME + ".SteerManualTunePid";
    private static final double STEER_ZERO_SAMPLE_TIME = 1.0;           //in seconds
    // Corner relocalization (RelocalizeToCorner, a manual override when vision can't localize): the robot is pushed
    // square into a field corner, facing any of the four directions; the corner and the direction are worked out from
    // the current odometry pose.
    // USE_CORNER_LOCALIZATION: set to false if the season's field has game elements in the corners.
    // USE_OPPONENT_CORNERS: true to also allow the two corners at the opponent's alliance wall (set to false if the
    // game penalizes entering them).
    private static final boolean USE_CORNER_LOCALIZATION = true;
    private static final boolean USE_OPPONENT_CORNERS = true;
    // Refuse if the odometry pose is closer than this to a field center line (it can't tell the corners apart, e.g.
    // odometry was never localized and is still at 0, 0, 0).
    private static final double CORNER_CENTER_MARGIN = 24.0;            //in inches
    // Refuse if the odometry heading is further than this from a multiple of 90 degrees (it can't tell which way the
    // robot faces).
    private static final double CORNER_HEADING_TOLERANCE = 30.0;        //in degrees
    // Default tune targets when loading the tune params.
    private static final double DEF_TUNE_DRIVE_TARGET = 24.0;
    private static final double DEF_TUNE_TURN_TARGET = 90.0;

    /**
     * When the season starts, the competition robot may not be ready for programmers. It's crucial to save time by
     * developing code on robots of previous seasons. By adding previous robots to the list of RobotType, one can
     * easily switch the code to handle different robots.
     */
    public enum RobotType
    {
        // Generic Swerve Drive Base Robot
        SwerveRobot,
        // Generic Mecanum Drive Base Robot
        MecanumRobot,
        // Generic Differential Drive Base Robot
        DifferentialRobot,
        // This is useful for developing Vision code where all you need is a Robot Controller and camera.
        VisionOnly
    }   //enum RobotType

    /**
     * This class contains the Swerve Robot Parameters.
     */
    public static class SwerveRobotInfo extends FtcSwerveBase.SwerveInfo
    {
        private static final double ROBOT_LENGTH = 18.0;    // in inches
        private static final double ROBOT_WIDTH = 18.0;     // in inches

        private static final TrcPidController.PidCoefficients drivePidCoeffs =
            new TrcPidController.PidCoefficients(0.035, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.018, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients pathVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0125, 0.0);
        private static final TrcPidController.PidCoefficients steerPidCoeffs =
            new TrcPidController.PidCoefficients(0.0054, 0.0, 0.00039, 0.0, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
            .setRobotDimensions(ROBOT_WIDTH, ROBOT_LENGTH, 336.0*TrcUtil.INCHES_PER_MM, 336.0*TrcUtil.INCHES_PER_MM)
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(drivePidCoeffs, 0.5)
            .setYPidParams(drivePidCoeffs, 0.5)
            .setTurnPidParams(turnPidCoeffs, 0.25)
            .setPathVelocityPidParams(pathVelPidCoeffs)
            .setMotionProfileParams(30.0, 150.0, 150.0);
        public static TrcSwerveDrive.SwerveParams swerveParams = new TrcSwerveDrive.SwerveParams()
            .setSteerMotorPidParams(
                new TrcMotor.PidParams()
                    .setPidCoefficients(steerPidCoeffs)
                    .setPidControlParams(1.0, true));

        public SwerveRobotInfo()
        {
            this.setBaseParams(baseParams)
                // The drive base uses the Pinpoint heading: the hub IMU is not created for it, its info is for the
                // Pinpoint heading check (RobotParams.Preferences.usePinpointHeadingCheck).
                .setIMUInfo(
                    "imu",
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD,
                    false)
                .setDriveMotorInfo(
                    FtcMotorActuator.MotorType.DcMotor,
                    new String[] {"flDriveMotor", "frDriveMotor", "blDriveMotor", "brDriveMotor"},
                    new boolean[] {true, false, true, false})
                .setPinpointOdometry(
                    "pinpointOdo", 0.0, -24.0 * 8, GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                    true, false, -180.0, 180.0)
                .setPidStallDetectionEnabled(true)
                .setPidDriveParams(false)
                .setPurePursuitDriveParams(6.0, true, false)
                .setVisionInfo(Vision.webcam1Info, null, Vision.limelightInfo)
                .setIndicators(
                    new IndicatorInfo(IndicatorType.RevBlinkin, LEDIndicator.STATUS_LED_NAME),
                    new IndicatorInfo(IndicatorType.GoBildaIndicatorLight, LEDIndicator.COLOR_BLOB_LED_NAME));
            this.setSwerveParams(swerveParams)
                .setSteerEncoderInfo(
                    new String[] {"flSteerEncoder", "frSteerEncoder", "blSteerEncoder", "brSteerEncoder"},
                    // Steer angles are counter-clockwise positive (as WPILib): steer encoders and motors inverted.
                    new boolean[] {true, true, true, true},
                    new double[] {0.7333581066135926, 0.244980314089807, 0.1889143994691428, 0.49038870456389433},
                    RobotParams.Robot.steerZeroCalFile)
                .setSteerMotorInfo(
                    FtcMotorActuator.MotorType.CRServo,
                    new String[] {"flSteerServo", "frSteerServo", "blSteerServo", "brSteerServo"},
                    new boolean[] {true, true, true, true})
                .setSwerveModuleNames(new String[] {"flWheel", "frWheel", "blWheel", "brWheel"});
        }   //SwerveRobotInfo
    }   //class SwerveRobotInfo

    /**
     * This class contains the Mecanum Robot Parameters.
     */
    public static class MecanumRobotInfo extends FtcRobotBase.RobotInfo
    {
        private static final double ROBOT_LENGTH = 18.0;    // in inches
        private static final double ROBOT_WIDTH = 18.0;     // in inches

        private static final TrcPidController.PidCoefficients xDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.025, 0.02, 0.003, 0.0, 5.0);
        private static final TrcPidController.PidCoefficients yDrivePidCoeffs =
            new TrcPidController.PidCoefficients(0.06, 0.0, 0.0001, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.04, 0.0, 0.002, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients pathVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
            .setRobotDimensions(ROBOT_WIDTH, ROBOT_LENGTH, 336.0*TrcUtil.INCHES_PER_MM, 336.0*TrcUtil.INCHES_PER_MM)
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(xDrivePidCoeffs, 1.0)
            .setYPidParams(yDrivePidCoeffs, 1.0)
            .setTurnPidParams(turnPidCoeffs, 0.5)
            .setPathVelocityPidParams(pathVelPidCoeffs)
            .setMotionProfileParams(30.0, 150.0, 150.0);

        public MecanumRobotInfo()
        {
            this.setBaseParams(baseParams)
                // The drive base uses the Pinpoint heading: the hub IMU is not created for it, its info is for the
                // Pinpoint heading check (RobotParams.Preferences.usePinpointHeadingCheck).
                .setIMUInfo(
                    "imu",
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD,
                    false)
                .setDriveMotorInfo(
                    FtcMotorActuator.MotorType.DcMotor,
                    new String[] {"flDriveMotor", "frDriveMotor", "blDriveMotor", "brDriveMotor"},
                    new boolean[] {true, false, true, false})
                .setPinpointOdometry(
                    "pinpointOdo", 0.0, -24.0 * 8, GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD,
                    true, true, -180.0, 180.0)
                .setPidStallDetectionEnabled(true)
                .setPidDriveParams(false)
                .setPurePursuitDriveParams(6.0, true, false)
                .setVisionInfo(Vision.webcam1Info, null, Vision.limelightInfo)
                .setIndicators(
                    new IndicatorInfo(IndicatorType.RevBlinkin, LEDIndicator.STATUS_LED_NAME),
                    new IndicatorInfo(IndicatorType.GoBildaIndicatorLight, LEDIndicator.COLOR_BLOB_LED_NAME));
        }   //MecanumRobotInfo
    }   //class MecanumRobotInfo

    /**
     * This class contains the Differential Robot Parameters.
     */
    public static class DifferentialRobotInfo extends FtcRobotBase.RobotInfo
    {
        private static final double ROBOT_LENGTH = 18.0;    // in inches
        private static final double ROBOT_WIDTH = 18.0;     // in inches

        private static final TrcPidController.PidCoefficients drivePidCoeffs =
            new TrcPidController.PidCoefficients(0.035, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients turnPidCoeffs =
            new TrcPidController.PidCoefficients(0.018, 0.0, 0.0, 0.0, 0.0);
        private static final TrcPidController.PidCoefficients pathVelPidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0125, 0.0);

        public static TrcDriveBase.BaseParams baseParams = new TrcDriveBase.BaseParams()
            .setRobotDimensions(ROBOT_WIDTH, ROBOT_LENGTH, 336.0*TrcUtil.INCHES_PER_MM, 336.0*TrcUtil.INCHES_PER_MM)
            .setPidTolerances(2.0, 2.0)
            .setXPidParams(drivePidCoeffs, 0.5)
            .setTurnPidParams(turnPidCoeffs, 0.25)
            .setPathVelocityPidParams(pathVelPidCoeffs)
            .setMotionProfileParams(30.0, 150.0, 150.0);

        public DifferentialRobotInfo()
        {
            this.setBaseParams(baseParams)
                // Motor odometry: the drive base uses the hub IMU for heading.
                .setIMUInfo(
                    "imu",
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD,
                    true)
                .setDriveMotorInfo(
                    FtcMotorActuator.MotorType.DcMotor,
                    new String[] {"flDriveMotor", "frDriveMotor"},
                    new boolean[] {true, false})
                .setMotorOdometry(0.02166184604662450653409090909091)
                .setPidStallDetectionEnabled(true)
                .setPidDriveParams(false)
                .setPurePursuitDriveParams(6.0, true, false);
        }   //DifferentialRobotInfo
    }   //class DifferentialRobotInfo

    /**
     * This class contains the VisionOnly Parameters. This is for tuning vision with only the Control Hub and no
     * robot.
     */
    public static class VisionOnlyInfo extends FtcRobotBase.RobotInfo
    {
        public VisionOnlyInfo()
        {
            this.setVisionInfo(Vision.webcam1Info, Vision.webcam2Info, Vision.limelightInfo);
        }   //VisionOnlyInfo
    }   //class VisionOnlyInfo

    private final Robot robot;
    private final FtcDashboard dashboard;
    private final FtcRobotBase.RobotInfo robotInfo;
    private final FtcRobotBase robotBase;
    private boolean slowDrive = false;
    private TrcPose2D tuneOrigin = null;
    // Position from the tune origin the robot is driving to: the Dashboard target or 0 (back to the origin).
    private double tuneGoal = 0.0;
    private TrcEvent tuneDriveEvent = null;
    // Created once at init (null without a drive base); each Start sets its parameters. Started at least once, so
    // the dashboard shows its status and results instead of the setup instructions.
    private final CmdDriveCharacterization characterization;
    private boolean characterizationStarted = false;
    // Steer zero calibration: wheels freed for pointing forward by hand (FtcSwerveBase does the sampling).
    private boolean steerZeroAligning = false;
    // Steer PID tuning under rolling load (created on first use).
    private TrcSwerveSteerTuner steerTuner = null;
    // Data log entries (see updateDataLog). updateStatus displays their last values instead of reading them again.
    // Robot field pose: AdvantageScope shows it on its field views and replays the robot's movement on the game field.
    private final TrcDataLog.Pose2dEntry poseEntry = new TrcDataLog.Pose2dEntry(SUBSYSTEM_NAME + "/pose");
    // Drive target while PID drive or Pure Pursuit drive is active, and the path point Pure Pursuit is following:
    // AdvantageScope shows them as ghost robots next to the robot pose.
    private final TrcDataLog.Pose2dEntry targetPoseEntry = new TrcDataLog.Pose2dEntry(SUBSYSTEM_NAME + "/targetPose");
    private final TrcDataLog.Pose2dEntry followingPointEntry =
        new TrcDataLog.Pose2dEntry(SUBSYSTEM_NAME + "/followingPoint");
    // Motor values: one value per motor, in MotorIndex order.
    private final TrcDataLog.DoubleArrayEntry driveEncEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/driveEnc", null);
    private final TrcDataLog.DoubleArrayEntry drivePowerEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/drivePower", null);
    private final TrcDataLog.DoubleArrayEntry driveVelEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/driveVel", null);
    private final TrcDataLog.DoubleArrayEntry driveTargetVelEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/driveTargetVel", null);
    private final TrcDataLog.DoubleArrayEntry driveCurrentEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/driveCurrent", "A");
    private final TrcDataLog.DoubleArrayEntry steerAngleEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/steerAngle", "deg");
    private final TrcDataLog.DoubleArrayEntry steerTargetEntry =
        new TrcDataLog.DoubleArrayEntry(SUBSYSTEM_NAME + "/steerTarget", "deg");
    // Values of one motor group, reused by updateDataLog so it allocates nothing on the IO thread (each entry copies
    // them). Created on the first call.
    private double[] driveValues = null;
    private double[] steerValues = null;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object to access other subsystems if necessary.
     */
    public DriveBase(Robot robot)
    {
        super(SUBSYSTEM_NAME, NEED_ZERO_CAL);

        this.robot = robot;
        dashboard = FtcDashboard.getInstance();
        switch (RobotParams.Preferences.robotType)
        {
            case SwerveRobot:
                robotInfo = new SwerveRobotInfo();
                robotBase = RobotParams.Preferences.useDriveBase? new FtcSwerveBase((SwerveRobotInfo) robotInfo): null;
                break;

            case MecanumRobot:
                robotInfo = new MecanumRobotInfo();
                robotBase = RobotParams.Preferences.useDriveBase? new FtcMecanumBase(robotInfo): null;
                break;

            case DifferentialRobot:
                robotInfo = new DifferentialRobotInfo();
                robotBase = RobotParams.Preferences.useDriveBase? new FtcDifferentialBase(robotInfo): null;
                break;

            case VisionOnly:
                robotInfo = new VisionOnlyInfo();
                robotBase = null;
                break;

            default:
                robotInfo = null;
                robotBase = null;
                break;
        }

        if (robotBase != null && RobotParams.Preferences.usePinpointHeadingCheck && robotInfo.imuName != null &&
            robotInfo.absoluteOdometry instanceof FtcPinpointOdometry)
        {
            // Check the Pinpoint heading against the Control Hub IMU (see FtcPinpointOdometry.enableHeadingCheck).
            ((FtcPinpointOdometry) robotInfo.absoluteOdometry).enableHeadingCheck(
                robotInfo.imuName, robotInfo.hubLogoDirection, robotInfo.hubUsbDirection,
                RobotParams.Preferences.correctPinpointHeading);
        }

        characterization = robotBase != null?
            new CmdDriveCharacterization(instanceName + ".characterization", robotBase.driveBase): null;
    }   //DriveBase

    /**
     * This method returns the created RobotInfo object.
     *
     * @return created robot info.
     */
    public FtcRobotBase.RobotInfo getRobotInfo()
    {
        return robotInfo;
    }   //getRobotInfo

    /**
     * This method returns the created RobotBase object.
     *
     * @return created robot drive.
     */
    public FtcRobotBase getRobotBase()
    {
        return robotBase;
    }   //getRobotBase

    /**
     * This method sets the drive orientation mode and updates the LED to indicate so.
     *
     * @param orientation specifies the drive orientation (FIELD, ROBOT, INVERTED).
     */
    public void setDriveOrientation(TrcDriveBase.DriveOrientation orientation)
    {
        if (robotBase != null)
        {
            robot.globalTracer.traceInfo(instanceName, "driveOrientation=" + orientation);
            robotBase.driveBase.setDriveOrientation(orientation, false);

            if (orientation == TrcDriveBase.DriveOrientation.Field)
            {
                robot.robotBase.driveBase.setFieldForwardHeading(
                    Dashboard.DashboardParams.alliance == Robot.Alliance.Red? 0.0: 180.0);
            }

            if (robot.ledIndicator != null)
            {
                robot.ledIndicator.setDriveOrientation(orientation);
            }
        }
    }   //setDriveOrientation

    //
    // Implements TrcSubsystem abstract methods.
    //

    /**
     * This method cancels any pending operations.
     */
    @Override
    public void cancel()
    {
        if (robotBase != null)
        {
            stopCharacterization();
            stopSteerTuning();
            // A tune move owns the drive base: only its owner can cancel it (its callback then releases the drive
            // base). Canceling with a null owner is ignored while the drive base is owned.
            robotBase.cancel(tuneDriveEvent != null? instanceName: null);
        }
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
        // DriveBase does not need zero calibration.
    }   //zeroCalibrate

    /**
     * This method resets the subsystem state. Typically, this is used to retract the subsystem for turtle mode.
     */
    @Override
    public void resetState()
    {
        // DriveBase does not support resetState.
    }   //resetState

    /**
     * This method is called when gamepad analog control is operated on the subsystem.
     *
     * @param altFunc specifies true if the gamepad AltFunc button is pressed, false otherwise.
     * @param inputs specifies the unscaled x, y and rotation powers (e.g. from FtcGamepad.getDriveInputs). They are
     *        scaled by the Dashboard normal or slow scales according to the slow drive mode (see SetSlowDrive).
     */
    @Override
    public void subsystemControl(boolean altFunc, double... inputs)
    {
        double driveScale, turnScale;

        // The drive characterization drives the robot by itself, and the steer tune items control the steering.
        if (isCharacterizationActive() || steerZeroAligning || isSteerZeroSampling() ||
            steerTuner != null && steerTuner.isActive())
        {
            return;
        }

        if (slowDrive)
        {
            driveScale = Dashboard.SubsystemDrivebase.driveSlowScale;
            turnScale = Dashboard.SubsystemDrivebase.turnSlowScale;
        }
        else
        {
            driveScale = Dashboard.SubsystemDrivebase.driveNormalScale;
            turnScale = Dashboard.SubsystemDrivebase.turnNormalScale;
        }
        double xPower = inputs[0]*driveScale;
        double yPower = inputs[1]*driveScale;
        double turnPower = inputs[2]*turnScale;

        if (robotBase.driveBase.supportsHolonomicDrive())
        {
            robotBase.driveBase.holonomicDrive(
                null, xPower, yPower, turnPower, robotBase.driveBase.getDriveGyroAngle());
        }
        else
        {
            robotBase.driveBase.arcadeDrive(xPower, turnPower);
        }

        if (dashboard.isDashboardUpdateEnabled() && RobotParams.Preferences.showDriveBaseStatus)
        {
            dashboard.displayPrintf(
                14, "RobotDrive: Power=(x=%.2f,y=%.2f,rot=%.2f),Mode:%s",
                xPower, yPower, turnPower, robotBase.driveBase.getDriveOrientation());
        }
    }   //subsystemControl

    /**
     * This method is called to perform the subsystem action.
     *
     * @param action specifies the subsystem action to perform.
     * @param context specifies the context object for the action: Boolean true/false to turn slow drive on/off for
     *        SetSlowDrive, a Runnable called if the relocalization is refused (null for none) for RelocalizeToCorner,
     *        not used by the other actions.
     */
    @Override
    public void subsystemAction(Action action, Object context)
    {
        if (robotBase == null)
        {
            return;
        }

        switch (action)
        {
            case ToggleDriveMode:
                if (robotBase.driveBase.supportsHolonomicDrive())
                {
                    if (robotBase.driveBase.getDriveOrientation() != TrcDriveBase.DriveOrientation.Field)
                    {
                        setDriveOrientation(TrcDriveBase.DriveOrientation.Field);
                        robot.globalTracer.traceInfo(instanceName, ">>>>> Enabling FIELD mode.");
                    }
                    else
                    {
                        setDriveOrientation(TrcDriveBase.DriveOrientation.Robot);
                        robot.globalTracer.traceInfo(instanceName, ">>>>> Enabling ROBOT mode.");
                    }
                }
                break;

            case ToggleGyroAssist:
                if (robotBase.driveBase.isGyroAssistEnabled())
                {
                    robotBase.driveBase.setGyroAssistEnabled(null);
                    robot.globalTracer.traceInfo(instanceName, ">>>>> Disabling GyroAssist.");
                }
                else if (robotBase.purePursuitDrive != null)
                {
                    robotBase.driveBase.setGyroAssistEnabled(robotBase.purePursuitDrive.getTurnPidCtrl());
                    robot.globalTracer.traceInfo(instanceName, ">>>>> Enabling GyroAssist.");
                }
                break;

            case SetSlowDrive:
                slowDrive = (Boolean) context;
                robot.globalTracer.traceInfo(instanceName, ">>>>> DrivePower " + (slowDrive? "slow.": "normal."));
                break;

            case ResetSwerveSteering:
                // Point all swerve wheels forward. Does nothing if the drive base is not a Swerve Drive.
                if (robotBase instanceof FtcSwerveBase)
                {
                    robot.globalTracer.traceInfo(instanceName, ">>>>> Set SteerAngle to zero.");
                    ((FtcSwerveBase) robotBase).setSteerAngle(0.0, false, false);
                }
                break;

            case RelocalizeToCorner:
                if (!relocalizeToCorner() && context != null)
                {
                    ((Runnable) context).run();
                }
                break;

            default:
                break;
        }
    }   //subsystemAction

    /**
     * This method relocalizes the robot to the field corner it is pushed square into. Everything is in field
     * coordinates: the corner is the one on the same side of both field center lines as the odometry pose, and the
     * heading is the odometry heading snapped to the nearest multiple of 90 degrees. Which robot side lies along which
     * wall follows from that heading, so the robot may face any direction. It refuses, leaving the pose unchanged, if
     * USE_CORNER_LOCALIZATION is false or if the odometry pose can't tell: within CORNER_CENTER_MARGIN of a center
     * line, at the opponent's alliance wall without USE_OPPONENT_CORNERS, or more than CORNER_HEADING_TOLERANCE from
     * a multiple of 90 degrees.
     *
     * @return true if the robot was relocalized, false if refused.
     */
    private boolean relocalizeToCorner()
    {
        if (!USE_CORNER_LOCALIZATION)
        {
            robot.globalTracer.traceInfo(instanceName, "Corner relocalization is disabled (USE_CORNER_LOCALIZATION).");
            return false;
        }

        TrcPose2D robotPose = robotBase.driveBase.getFieldPosition();
        // The blue alliance wall is at +X, the red one at -X (on mirrored and rotated fields alike).
        double allianceWallSign = Dashboard.DashboardParams.alliance == Robot.Alliance.Blue? 1.0: -1.0;
        double snappedHeading = Math.round(robotPose.angle/90.0)*90.0;
        double headingError = robotPose.angle - snappedHeading;
        boolean success = false;

        if (Math.abs(robotPose.x) < CORNER_CENTER_MARGIN || Math.abs(robotPose.y) < CORNER_CENTER_MARGIN ||
            !USE_OPPONENT_CORNERS && Math.signum(robotPose.x) != allianceWallSign ||
            Math.abs(headingError) > CORNER_HEADING_TOLERANCE)
        {
            robot.globalTracer.traceWarn(
                instanceName, "Corner relocalization refused: odometry pose %s can't tell the corner.", robotPose);
        }
        else
        {
            // Facing 0 or 180 degrees, the robot's length lies along X; facing +-90, its width does.
            boolean sideways = Math.abs(TrcUtil.normalizeAngle(snappedHeading)) == 90.0;
            double halfX =
                (sideways? RobotParams.Robot.baseParams.robotWidth: RobotParams.Robot.baseParams.robotLength)/2.0;
            double halfY =
                (sideways? RobotParams.Robot.baseParams.robotLength: RobotParams.Robot.baseParams.robotWidth)/2.0;
            TrcPose2D cornerPose = new TrcPose2D(
                Math.signum(robotPose.x)*(RobotParams.Field.halfFieldInches - halfX),
                Math.signum(robotPose.y)*(RobotParams.Field.halfFieldInches - halfY),
                snappedHeading);

            robotBase.driveBase.setFieldPosition(cornerPose);
            robot.globalTracer.traceInfo(
                instanceName, "Corner relocalization: robotPose=%s, cornerPose=%s", robotPose, cornerPose);
            success = true;
        }

        return success;
    }   //relocalizeToCorner

    /**
     * This method is called to move the tune item after its tune parameters were applied from the Dashboard (except
     * for Stop). For the PID items, the robot drives with PurePursuit along the tuned axis only: GoToTarget and
     * NextTargetUp drive to the Dashboard target position from the tune origin, NextTargetDown drives back to the tune
     * origin. The drive base is owned by the tune move, so gamepad drive is ignored until the move ends or stops. For
     * DriveBase.Characterize, GoToTarget runs the drive characterization and Stop stops it.
     *
     * @param action specifies the tune action to perform.
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void tuneSubsystem(TuneAction action, String tuneItemName)
    {
        if (robotBase != null)
        {
            if (tuneItemName.equalsIgnoreCase(TUNE_STEER_ZERO_NAME))
            {
                // GoToTarget (Start) samples the steer encoders, Stop (Back) cancels, DpadUp/DpadDown do nothing.
                if (action == TuneAction.GoToTarget)
                {
                    startSteerZeroSampling();
                }
                else if (action == TuneAction.Stop)
                {
                    stopSteerTuning();
                }
            }
            else if (tuneItemName.equalsIgnoreCase(TUNE_STEER_MANUAL_PID_NAME))
            {
                // GoToTarget (Start) starts the rolling sweep, or while it runs, just applies the Dashboard values
                // (TrcSubsystem applied them before this call). Stop (Back) stops it. DpadUp/DpadDown do nothing.
                if (action == TuneAction.GoToTarget)
                {
                    startSteerPidTuning();
                }
                else if (action == TuneAction.Stop)
                {
                    stopSteerTuning();
                }
            }
            else if (tuneItemName.equalsIgnoreCase(TUNE_CHARACTERIZE_NAME))
            {
                // GoToTarget (Start) runs the characterization, Stop (Back) stops it, DpadUp/DpadDown do nothing.
                if (action == TuneAction.GoToTarget)
                {
                    startCharacterization();
                }
                else if (action == TuneAction.Stop)
                {
                    stopCharacterization();
                }
            }
            else if (getTunePidCtrl(tuneItemName) != null)
            {
                if (action == TuneAction.Stop)
                {
                    // The move's event callback releases the drive base.
                    robotBase.purePursuitDrive.cancel(instanceName);
                    robot.globalTracer.traceInfo(instanceName, "Tune %s: Stop.", tuneItemName);
                }
                else
                {
                    // Two positions, like a two-position servo: GoToTarget (Start) and NextTargetUp (DpadUp) both
                    // drive to the Dashboard target, NextTargetDown (DpadDown) drives back to the tune origin.
                    tuneGoal = action == TuneAction.NextTargetDown? 0.0: Dashboard.TuneSubsystem.target;
                    if (tuneOrigin == null)
                    {
                        tuneOrigin = robotBase.driveBase.getFieldPosition();
                    }
                    TrcPose2D targetPose = tuneOrigin.addRelativePose(
                        new TrcPose2D(
                            tuneItemName.equalsIgnoreCase(TUNE_X_NAME)? tuneGoal: 0.0,
                            tuneItemName.equalsIgnoreCase(TUNE_Y_NAME)? tuneGoal: 0.0,
                            tuneItemName.equalsIgnoreCase(TUNE_TURN_NAME)? tuneGoal: 0.0));

                    if (robotBase.driveBase.acquireExclusiveAccess(instanceName))
                    {
                        // Replace a move in progress (its callback is ignored, see tuneDriveDone).
                        TrcEvent event = new TrcEvent(instanceName + ".tuneDrive");
                        tuneDriveEvent = event;
                        event.setCallback(this::tuneDriveDone, event);
                        robotBase.purePursuitDrive.start(
                            instanceName, event, 0.0, false, robotInfo.baseParams.profiledMaxDriveVelocity,
                            robotInfo.baseParams.profiledMaxDriveAcceleration,
                            robotInfo.baseParams.profiledMaxDriveDeceleration, null, targetPose);
                        robot.globalTracer.traceInfo(
                            instanceName, "Tune %s: action=%s, goal=%.1f, targetPose=%s",
                            tuneItemName, action, tuneGoal, targetPose);
                    }
                    else
                    {
                        robot.globalTracer.traceWarn(
                            instanceName, "Tune %s: drive base is owned by someone else, not moving.", tuneItemName);
                    }
                }
            }
        }
    }   //tuneSubsystem

    /**
     * This method returns the PurePursuit PID controller of the tune item.
     *
     * @param tuneItemName specifies the name of the tune item.
     * @return PID controller of the tune item, null if the tune item is not a DriveBase item or the drive base doesn't
     *         have it (e.g. no X on a differential drive).
     */
    private TrcPidController getTunePidCtrl(String tuneItemName)
    {
        TrcPidController pidCtrl = null;

        if (robotBase != null && robotBase.purePursuitDrive != null)
        {
            if (tuneItemName.equalsIgnoreCase(TUNE_X_NAME))
            {
                pidCtrl = robotBase.purePursuitDrive.getXPosPidCtrl();
            }
            else if (tuneItemName.equalsIgnoreCase(TUNE_Y_NAME))
            {
                pidCtrl = robotBase.purePursuitDrive.getYPosPidCtrl();
            }
            else if (tuneItemName.equalsIgnoreCase(TUNE_TURN_NAME))
            {
                pidCtrl = robotBase.purePursuitDrive.getTurnPidCtrl();
            }
        }

        return pidCtrl;
    }   //getTunePidCtrl

    /**
     * This method is called when a tune move ends or is canceled. It releases the drive base.
     *
     * @param context specifies the event of the tune move.
     * @param canceled specifies true if the move was canceled, false if it finished.
     */
    private void tuneDriveDone(Object context, boolean canceled)
    {
        // Ignore a replaced move: the new move owns the drive base now.
        if (context == tuneDriveEvent)
        {
            tuneDriveEvent = null;
            robotBase.driveBase.releaseExclusiveAccess(instanceName);
            robot.globalTracer.traceInfo(
                instanceName, "Tune move %s: robotPose=%s",
                canceled? "canceled": "done", robotBase.driveBase.getFieldPosition());
        }
    }   //tuneDriveDone

    /**
     * This method starts the drive characterization with the Dashboard DriveCharacterization parameters. Once
     * started, the command runs itself on the main robot thread (TrcCommand) until it finishes or is stopped. It needs
     * the wheel position scale unless drive velocity control has already scaled the drive motors to inches.
     */
    private void startCharacterization()
    {
        TrcDriveBase.DriveVelocityParams velParams = robotBase.driveBase.getDriveVelocityParams();
        boolean motorsScaled = velParams != null && velParams.wheelPosScale != null;
        TrcTestArea testArea = getTestArea(true, robotBase.driveBase instanceof TrcMecanumDrive);

        if (isCharacterizationActive())
        {
            robot.globalTracer.traceInfo(instanceName, "Tune %s: already running.", TUNE_CHARACTERIZE_NAME);
        }
        else if (!motorsScaled && Dashboard.DriveCharacterization.wheelPosScale <= 0.0)
        {
            robot.globalTracer.traceWarn(
                instanceName, "Tune %s: set Dashboard DriveCharacterization.wheelPosScale first.",
                TUNE_CHARACTERIZE_NAME);
        }
        else if (testArea.error != null)
        {
            robot.globalTracer.traceWarn(instanceName, "Tune %s: %s.", TUNE_CHARACTERIZE_NAME, testArea.error);
        }
        else
        {
            CmdDriveCharacterization.Params params =
                new CmdDriveCharacterization.Params(testArea.runDistance)
                    .setStartOffset(testArea.startOffset)
                    .setMinBatteryVoltage(Dashboard.DriveCharacterization.minBatteryVoltage);

            if (!motorsScaled)
            {
                params.setWheelPosScale(Dashboard.DriveCharacterization.wheelPosScale);
            }
            characterization.setParams(params);
            // Once started, TrcCommand runs it (runCmdTask): nothing here drives it.
            characterization.start();
            characterizationStarted = true;
            robot.globalTracer.traceInfo(instanceName, "Tune %s: started.", TUNE_CHARACTERIZE_NAME);
        }
    }   //startCharacterization

    /**
     * This method returns the test area layout from the Dashboard DriveCharacterization test area and the robot size.
     *
     * @param turnsInPlace specifies true if the test turns the robot in place at the start position.
     * @param strafes specifies true if the test also strafes.
     * @return test area layout.
     */
    private TrcTestArea getTestArea(boolean turnsInPlace, boolean strafes)
    {
        return new TrcTestArea(
            Dashboard.DriveCharacterization.testAreaLength, Dashboard.DriveCharacterization.testAreaWidth,
            RobotParams.Robot.baseParams.robotLength, RobotParams.Robot.baseParams.robotWidth, turnsInPlace, strafes);
    }   //getTestArea

    /**
     * This method stops the drive characterization if it is running.
     */
    private void stopCharacterization()
    {
        if (isCharacterizationActive())
        {
            characterization.cancel();
            robot.globalTracer.traceInfo(instanceName, "Tune %s: stopped.", TUNE_CHARACTERIZE_NAME);
        }
    }   //stopCharacterization

    /**
     * This method checks if the drive characterization is running.
     *
     * @return true if the drive characterization is running, false otherwise.
     */
    public boolean isCharacterizationActive()
    {
        return characterization != null && characterization.isActive();
    }   //isCharacterizationActive

    /**
     * This method returns the swerve drive base.
     *
     * @return swerve drive base, null if the drive base is not a swerve drive.
     */
    private FtcSwerveBase getSwerveBase()
    {
        return robotBase instanceof FtcSwerveBase? (FtcSwerveBase) robotBase: null;
    }   //getSwerveBase

    /**
     * This method frees the steer motors so the wheels can be turned by hand for the steer zero calibration.
     */
    private void startSteerZeroAligning()
    {
        FtcSwerveBase swerveBase = getSwerveBase();

        if (swerveBase != null)
        {
            stopSteerTuning();
            for (TrcMotor motor: swerveBase.steerMotors)
            {
                motor.cancel();
            }
            steerZeroAligning = true;
            robot.globalTracer.traceInfo(
                instanceName, "Tune %s: point all wheels straight forward by hand, then press Start.",
                TUNE_STEER_ZERO_NAME);
        }
    }   //startSteerZeroAligning

    /**
     * This method starts sampling the steer encoders for the steer zero calibration. FtcSwerveBase samples them for
     * STEER_ZERO_SAMPLE_TIME, then saves and applies the zeros.
     */
    private void startSteerZeroSampling()
    {
        FtcSwerveBase swerveBase = getSwerveBase();

        if (swerveBase != null && !swerveBase.isSteeringCalibrationActive())
        {
            if (!steerZeroAligning)
            {
                // Start without AltFunc+Start first: the wheels are where the steer motors held them.
                startSteerZeroAligning();
            }
            swerveBase.startSteeringCalibration(STEER_ZERO_SAMPLE_TIME);
            // The steer motors stay free while FtcSwerveBase samples (isSteerZeroSampling blocks driving).
            steerZeroAligning = false;
        }
    }   //startSteerZeroSampling

    /**
     * This method checks if the steer zero calibration is sampling the steer encoders.
     *
     * @return true if sampling, false otherwise.
     */
    private boolean isSteerZeroSampling()
    {
        FtcSwerveBase swerveBase = getSwerveBase();

        return swerveBase != null && swerveBase.isSteeringCalibrationActive();
    }   //isSteerZeroSampling

    /**
     * This method starts the steer PID tuning run in the Dashboard test area. If it is already running, it only traces
     * the Dashboard values that were just applied.
     */
    private void startSteerPidTuning()
    {
        FtcSwerveBase swerveBase = getSwerveBase();

        if (swerveBase != null && !swerveBase.isSteeringCalibrationActive())
        {
            TrcTestArea testArea = getTestArea(false, false);

            if (steerTuner == null)
            {
                steerTuner = new TrcSwerveSteerTuner(
                    instanceName + ".steerTuner", robotBase.driveBase, swerveBase.steerMotors);
            }

            if (steerTuner.isActive())
            {
                robot.globalTracer.traceInfo(
                    instanceName, "Tune %s: applied %s", TUNE_STEER_MANUAL_PID_NAME, Dashboard.TuneSubsystem.pidCoeffs);
            }
            else if (testArea.error != null)
            {
                robot.globalTracer.traceWarn(instanceName, "Tune %s: %s.", TUNE_STEER_MANUAL_PID_NAME, testArea.error);
            }
            else
            {
                steerZeroAligning = false;
                steerTuner.start(testArea);
            }
        }
    }   //startSteerPidTuning

    /**
     * This method stops the steer tune items: it cancels a steer zero calibration without saving, and stops the steer
     * PID tuning run (which writes the final coefficients to the trace log).
     */
    private void stopSteerTuning()
    {
        FtcSwerveBase swerveBase = getSwerveBase();

        if (swerveBase != null)
        {
            if (swerveBase.isSteeringCalibrationActive())
            {
                swerveBase.cancelSteeringCalibration();
                robot.globalTracer.traceInfo(instanceName, "Tune %s: canceled.", TUNE_STEER_ZERO_NAME);
            }
            steerZeroAligning = false;

            if (steerTuner != null)
            {
                steerTuner.stop();
            }
        }
    }   //stopSteerTuning

    /**
     * This method publishes the NetworkTable entries for the subsystem to the Dashboard.
     */
    @Override
    public void publishToDashboard()
    {
        // Not applicable for FTC.
    }   //publishToDashboard

    /**
     * This method appends the drive base state to its data log entries: the robot field pose, the drive target and
     * the Pure Pursuit following point while driving to a target or following a path, encoder, power and,
     * with velocity control, velocity and target velocity of each drive motor, the steer angles and targets of a
     * swerve base, and the drive currents. The pose is fresh: the odometry task runs earlier in the same IO loop. The
     * currents cost a hardware read (not in the bulk cache), so they are logged only on the slow loop.
     *
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     */
    @Override
    public void updateDataLog(boolean slowLoop)
    {
        if (robotBase != null)
        {
            TrcMotor[] driveMotors = robotBase.driveMotors;
            FtcSwerveBase swerveBase = getSwerveBase();

            if (driveValues == null)
            {
                driveValues = new double[driveMotors.length];
            }

            poseEntry.append(robotBase.driveBase.getFieldPosition());
            if (robotBase.purePursuitDrive != null && robotBase.purePursuitDrive.isActive())
            {
                TrcPose2D targetPose = robotBase.purePursuitDrive.getTargetFieldPosition();
                TrcPose2D followingPoint = robotBase.purePursuitDrive.getFollowingPointFieldPosition();

                if (targetPose != null)
                {
                    targetPoseEntry.append(targetPose);
                }

                if (followingPoint != null)
                {
                    followingPointEntry.append(followingPoint);
                }
            }
            else if (robotBase.pidDrive != null && robotBase.pidDrive.isActive())
            {
                TrcPose2D targetPose = robotBase.pidDrive.getAbsoluteTargetPose();

                if (targetPose != null)
                {
                    targetPoseEntry.append(targetPose);
                }
            }

            for (int i = 0; i < driveMotors.length; i++)
            {
                driveValues[i] = driveMotors[i].getPosition();
            }
            driveEncEntry.append(driveValues);

            for (int i = 0; i < driveMotors.length; i++)
            {
                driveValues[i] = driveMotors[i].getPower();
            }
            drivePowerEntry.append(driveValues);

            if (robotBase.driveBase.isDriveVelocityControlEnabled())
            {
                for (int i = 0; i < driveMotors.length; i++)
                {
                    driveValues[i] = driveMotors[i].getVelocity();
                }
                driveVelEntry.append(driveValues);

                for (int i = 0; i < driveMotors.length; i++)
                {
                    driveValues[i] = driveMotors[i].getPidTarget();
                }
                driveTargetVelEntry.append(driveValues);
            }

            if (slowLoop)
            {
                for (int i = 0; i < driveMotors.length; i++)
                {
                    driveValues[i] = driveMotors[i].getCurrent();
                }
                driveCurrentEntry.append(driveValues);
            }

            if (swerveBase != null)
            {
                TrcMotor[] steerMotors = swerveBase.steerMotors;

                if (steerValues == null)
                {
                    steerValues = new double[steerMotors.length];
                }

                for (int i = 0; i < steerMotors.length; i++)
                {
                    steerValues[i] = steerMotors[i].getPosition();
                }
                steerAngleEntry.append(steerValues);

                for (int i = 0; i < steerMotors.length; i++)
                {
                    steerValues[i] = steerMotors[i].getPidTarget();
                }
                steerTargetEntry.append(steerValues);
            }
        }
    }   //updateDataLog

    /**
     * This method update the dashboard with the subsystem status. The motor values come from the data log entries
     * (updateDataLog); values that are not logged are read here.
     *
     * @param lineNum specifies the starting line number to print the subsystem status.
     * @param slowLoop specifies true if this is a slow loop, false otherwise.
     * @return updated line number for the next subsystem to print.
     */
    @Override
    public int updateStatus(int lineNum, boolean slowLoop)
    {
        if (robotBase == null)
        {
            return lineNum;
        }

        if (slowLoop && RobotParams.Preferences.showDriveBaseStatus)
        {
            double[] driveEnc = driveEncEntry.getLastValue();

            dashboard.displayPrintf(lineNum++, "Robot: %s", poseEntry.getLastValue());
            if (driveEnc != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "DriveEnc: fl=%.0f,fr=%.0f,bl=%.0f,br=%.0f",
                    driveEnc[MotorIndex.FrontLeft.value], driveEnc[MotorIndex.FrontRight.value],
                    driveEnc[MotorIndex.BackLeft.value], driveEnc[MotorIndex.BackRight.value]);
            }

            if (robotBase instanceof FtcSwerveBase)
            {
                FtcSwerveBase swerveDrive = (FtcSwerveBase) robotBase;
                dashboard.displayPrintf(
                    lineNum++, "SteerEnc: fl=%.2f, fr=%.2f, bl=%.2f, br=%.2f",
                    swerveDrive.steerEncoders[MotorIndex.FrontLeft.value].getScaledPosition(),
                    swerveDrive.steerEncoders[MotorIndex.FrontRight.value].getScaledPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackLeft.value].getScaledPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackRight.value].getScaledPosition());
                dashboard.displayPrintf(
                    lineNum++, "SteerRaw: fl=%.2f, fr=%.2f, bl=%.2f, br=%.2f",
                    swerveDrive.steerEncoders[MotorIndex.FrontLeft.value].getRawPosition(),
                    swerveDrive.steerEncoders[MotorIndex.FrontRight.value].getRawPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackLeft.value].getRawPosition(),
                    swerveDrive.steerEncoders[MotorIndex.BackRight.value].getRawPosition());
            }

            if (robotBase.ftcImu != null)
            {
                dashboard.displayPrintf(
                    lineNum++, "Imu(x,y,z): Heading=(%.1f,%.1f,%.1f), Rate=(%.3f,%.3f,%.3f)",
                    robotBase.ftcImu.getXHeading().value, robotBase.ftcImu.getYHeading().value,
                    robotBase.ftcImu.getZHeading().value, robotBase.ftcImu.getXRotationRate().value,
                    robotBase.ftcImu.getYRotationRate().value,
                    robotBase.ftcImu.getZRotationRate().value);
            }

            if (RobotParams.Preferences.showDrivePid)
            {
                TrcPidController xPidCtrl = robotBase.purePursuitDrive.getXPosPidCtrl();
                if (xPidCtrl != null)
                {
                    xPidCtrl.displayPidInfo(lineNum);
                    lineNum += 2;
                }
                robotBase.purePursuitDrive.getYPosPidCtrl().displayPidInfo(lineNum);
                lineNum += 2;
                robotBase.purePursuitDrive.getTurnPidCtrl().displayPidInfo(lineNum);
                lineNum += 2;
            }
        }

        if (RobotParams.Preferences.showDriveBaseGraph)
        {
            double[] driveVel = driveVelEntry.getLastValue();
            double[] driveTargetVel = driveTargetVelEntry.getLastValue();

            if (robotBase.driveBase.isDriveVelocityControlEnabled() && driveVel != null && driveTargetVel != null)
            {
                // Wheel velocity graph: only meaningful when the drive base commands wheel velocities.
                for (int i = 0; i < robotBase.driveMotors.length; i++)
                {
                    String motorName = robotBase.driveMotors[i].getName();
                    dashboard.putNumber(motorName + ".Velocity", driveVel[i]);
                    dashboard.putNumber(motorName + ".TargetVel", driveTargetVel[i]);
                }
                dashboard.putNumber(
                    "DriveMotorMaxVel", robotBase.driveBase.getDriveVelocityParams().maxWheelVelocity);
                dashboard.putNumber("DriveMotorMinVel", 0.0);
            }

            double[] steerAngle = steerAngleEntry.getLastValue();
            double[] steerTarget = steerTargetEntry.getLastValue();

            if (robotBase instanceof FtcSwerveBase && steerAngle != null && steerTarget != null)
            {
                FtcSwerveBase swerveDrive = (FtcSwerveBase) robotBase;
                for (int i = 0; i < swerveDrive.steerMotors.length; i++)
                {
                    String motorName = swerveDrive.steerMotors[i].getName();
                    dashboard.putNumber(motorName + ".Angle", steerAngle[i]%360.0);
                    dashboard.putNumber(motorName + ".TargetAngle", steerTarget[i]%360.0);
                }
                dashboard.putNumber("SteerMinAngle", 0.0);
                dashboard.putNumber("SteerMaxAngle", 360.0);
            }
        }

        // Tune status and graph: position from the tune origin along the tuned axis (graph needs fast updates).
        String tuneItemName = getTuneItemName();
        FtcSwerveBase swerveBase = getSwerveBase();
        if (swerveBase != null && tuneItemName != null && tuneItemName.equalsIgnoreCase(TUNE_STEER_ZERO_NAME) &&
            slowLoop)
        {
            if (swerveBase.isSteeringCalibrationActive())
            {
                lineNum = swerveBase.displaySteerZeroCalibration(lineNum);
            }
            else
            {
                dashboard.displayPrintf(
                    lineNum++, "SteerZero: %s",
                    steerZeroAligning? "point all wheels straight forward by hand, then press Start.":
                        "AltFunc+Start frees the wheels for pointing them forward.");
            }
        }
        else if (swerveBase != null && tuneItemName != null &&
                 tuneItemName.equalsIgnoreCase(TUNE_STEER_MANUAL_PID_NAME))
        {
            if (steerTuner != null && steerTuner.isActive())
            {
                if (slowLoop)
                {
                    lineNum = steerTuner.displayStatus(lineNum);
                }
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, -90.0);
                dashboard.putNumber(Dashboard.TUNE_TARGET, steerTuner.getWorstTarget());
                dashboard.putNumber(Dashboard.TUNE_INPUT, steerTuner.getWorstTarget() + steerTuner.getWorstError());
            }
            else if (slowLoop)
            {
                TrcTestArea testArea = getTestArea(false, false);
                dashboard.displayPrintf(
                    lineNum++, "SteerTune: %s",
                    testArea.error != null? testArea.error + ".":
                        "back against the area end, centered; Start rolls it back and forth, sweeping steering.");
            }
        }
        if (slowLoop && tuneItemName != null && tuneItemName.equalsIgnoreCase(TUNE_CHARACTERIZE_NAME))
        {
            if (characterizationStarted)
            {
                lineNum = characterization.displayStatus(lineNum);
            }
            else
            {
                TrcTestArea testArea = getTestArea(true, robotBase.driveBase instanceof TrcMecanumDrive);

                if (testArea.error != null)
                {
                    dashboard.displayPrintf(lineNum++, "DriveChar: %s.", testArea.error);
                }
                else
                {
                    dashboard.displayPrintf(
                        lineNum++, "DriveChar: back against the area end, centered; Start drives %.1f in forward,",
                        testArea.startOffset);
                    dashboard.displayPrintf(
                        lineNum++, "then runs %.0f in (wheelPosScale=%f).",
                        testArea.runDistance, Dashboard.DriveCharacterization.wheelPosScale);
                }
            }
        }
        TrcPidController tunePidCtrl = tuneItemName != null? getTunePidCtrl(tuneItemName): null;
        if (tunePidCtrl != null && tuneOrigin != null)
        {
            TrcPose2D tunePose = robotBase.driveBase.getFieldPosition().relativeTo(tuneOrigin);

            if (slowLoop)
            {
                dashboard.displayPrintf(lineNum++, "Tune %s: tunePose=%s", tuneItemName, tunePose);
                tunePidCtrl.displayPidInfo(lineNum);
                lineNum += 2;
            }
            dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
            dashboard.putNumber(Dashboard.TUNE_TARGET, tuneGoal);
            dashboard.putNumber(
                Dashboard.TUNE_INPUT,
                tuneItemName.equalsIgnoreCase(TUNE_X_NAME)? tunePose.x:
                tuneItemName.equalsIgnoreCase(TUNE_Y_NAME)? tunePose.y: tunePose.angle);
        }

        return lineNum;
    }   //updateStatus

    /**
     * This method is called to copy the current tune parameters of the tune item to the Dashboard. It also sets the
     * tune origin to the current robot pose.
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsToDashboard(String tuneItemName)
    {
        FtcSwerveBase swerveBase = getSwerveBase();

        if (swerveBase != null && tuneItemName.equalsIgnoreCase(TUNE_STEER_ZERO_NAME))
        {
            startSteerZeroAligning();
        }
        else if (swerveBase != null && tuneItemName.equalsIgnoreCase(TUNE_STEER_MANUAL_PID_NAME))
        {
            TrcMotor.PidParams steerParams = swerveBase.swerveInfo.swerveParams.steerMotorPidParams;

            Dashboard.TuneSubsystem.pidCoeffs.setAs(steerParams.pidCoeffs);
            if (steerParams.ffCoeffs != null)
            {
                Dashboard.TuneSubsystem.ffCoeffs.setAs(steerParams.ffCoeffs);
            }
            else
            {
                Dashboard.TuneSubsystem.ffCoeffs.kS = Dashboard.TuneSubsystem.ffCoeffs.kV =
                    Dashboard.TuneSubsystem.ffCoeffs.kA = 0.0;
            }
            Dashboard.TuneSubsystem.voltageGain = steerParams.voltageGainEnabled;
            Dashboard.TuneSubsystem.staticFrictionRamp =
                steerParams.staticFrictionRamp != null? steerParams.staticFrictionRamp: steerParams.pidTolerance;
            Dashboard.TuneSubsystem.pidTolerance = steerParams.pidTolerance;
            Dashboard.TuneSubsystem.useSoftwarePid = steerParams.useSoftwarePid;
            dashboard.updateFtcDashboardConfig();
            robot.globalTracer.traceInfo(
                instanceName, "%s: pidCoeffs=%s, ffCoeffs=%s, voltageGain=%s, pidTolerance=%.1f",
                tuneItemName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.ffCoeffs,
                Dashboard.TuneSubsystem.voltageGain, Dashboard.TuneSubsystem.pidTolerance);
        }
        else if (tuneItemName.equalsIgnoreCase(TUNE_CHARACTERIZE_NAME))
        {
            // Its parameters are the Dashboard DriveCharacterization values, read when Start runs it.
            robot.globalTracer.traceInfo(
                instanceName, "%s: testArea=%.1fx%.1f, wheelPosScale=%f, minBatteryVoltage=%.1f",
                tuneItemName, Dashboard.DriveCharacterization.testAreaLength,
                Dashboard.DriveCharacterization.testAreaWidth, Dashboard.DriveCharacterization.wheelPosScale,
                Dashboard.DriveCharacterization.minBatteryVoltage);
        }
        else
        {
            TrcPidController pidCtrl = getTunePidCtrl(tuneItemName);
            // Tuning DriveBase PID: X, Y, TURN.
            if (pidCtrl != null)
            {
                boolean isTurn = tuneItemName.equalsIgnoreCase(TUNE_TURN_NAME);

                Dashboard.TuneSubsystem.pidCoeffs.setAs(pidCtrl.getPidCoefficients());
                // The PurePursuit PID controllers have no feedforward.
                Dashboard.TuneSubsystem.ffCoeffs.kS = Dashboard.TuneSubsystem.ffCoeffs.kV =
                    Dashboard.TuneSubsystem.ffCoeffs.kA = 0.0;
                Dashboard.TuneSubsystem.voltageGain = false;
                Dashboard.TuneSubsystem.staticFrictionRamp = 0.0;
                Dashboard.TuneSubsystem.pidTolerance =
                    isTurn? robotInfo.baseParams.turnPidTolerance: robotInfo.baseParams.drivePidTolerance;
                Dashboard.TuneSubsystem.target = isTurn? DEF_TUNE_TURN_TARGET: DEF_TUNE_DRIVE_TARGET;
                // Tune targets are positions from where the robot is now.
                tuneOrigin = robotBase.driveBase.getFieldPosition();
                tuneGoal = 0.0;
                dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, 0.0);
                dashboard.putNumber(Dashboard.TUNE_TARGET, tuneGoal);
                dashboard.putNumber(Dashboard.TUNE_INPUT, 0.0);
                dashboard.updateFtcDashboardConfig();
                robot.globalTracer.traceInfo(
                    instanceName, "%s: pidCoeffs=%s, pidTolerance=%.1f, target=%.1f, tuneOrigin=%s",
                    tuneItemName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.pidTolerance,
                    Dashboard.TuneSubsystem.target, tuneOrigin);
            }
        }
    }   //updateParamsToDashboard

    /**
     * This method is called to apply the Dashboard tune parameters to the tune item. It doesn't move the robot (see
     * tuneSubsystem).
     *
     * @param tuneItemName specifies the name of the tune item.
     */
    @Override
    public void updateParamsFromDashboard(String tuneItemName)
    {
        TrcPidController pidCtrl = getTunePidCtrl(tuneItemName);
        FtcSwerveBase swerveBase = getSwerveBase();

        if (swerveBase != null && tuneItemName.equalsIgnoreCase(TUNE_STEER_MANUAL_PID_NAME))
        {
            // Copies of the Dashboard coefficients, so the steer motors don't share the Dashboard objects. The
            // software PID setting stays as configured.
            TrcMotor.PidParams steerParams = swerveBase.swerveInfo.swerveParams.steerMotorPidParams;
            TrcPidController.PidCoefficients dashCoeffs = Dashboard.TuneSubsystem.pidCoeffs;
            TrcPidController.FFCoefficients dashFF = Dashboard.TuneSubsystem.ffCoeffs;
            TrcMotor.PidParams pidParams = new TrcMotor.PidParams()
                .setPidCoefficients(
                    new TrcPidController.PidCoefficients(
                        dashCoeffs.kP, dashCoeffs.kI, dashCoeffs.kD, dashCoeffs.kF, dashCoeffs.iZone))
                .setFFCoefficients(dashFF.kS, dashFF.kV, dashFF.kA)
                .setVoltageGainEnabled(Dashboard.TuneSubsystem.voltageGain)
                .setStaticFrictionRamp(Dashboard.TuneSubsystem.staticFrictionRamp)
                .setPidControlParams(Dashboard.TuneSubsystem.pidTolerance, steerParams.useSoftwarePid);

            for (TrcMotor motor: swerveBase.steerMotors)
            {
                motor.setPositionPidParameters(pidParams, null);
            }
            robot.globalTracer.traceInfo(instanceName, "Tune %s: pidParams=%s", tuneItemName, pidParams);
        }
        else if (pidCtrl != null)
        {
            // Copy the values into the controller's own coefficients (setPidCoefficients would share the Dashboard
            // object with the controller).
            pidCtrl.getPidCoefficients().setAs(Dashboard.TuneSubsystem.pidCoeffs);

            if (tuneItemName.equalsIgnoreCase(TUNE_TURN_NAME))
            {
                robotBase.purePursuitDrive.setTurnTolerance(Dashboard.TuneSubsystem.pidTolerance);
            }
            else
            {
                // PurePursuit has one position tolerance for X and Y.
                robotBase.purePursuitDrive.setPositionTolerance(Dashboard.TuneSubsystem.pidTolerance);
            }
            robot.globalTracer.traceInfo(
                instanceName, "Tune %s: pidCoeffs=%s, pidTolerance=%.1f",
                tuneItemName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.pidTolerance);
        }
    }   //updateParamsFromDashboard

}   //class DriveBase
