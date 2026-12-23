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

package teamcode;

import androidx.annotation.NonNull;

import ftclib.robotcore.FtcRobot;
import teamcode.autotasks.TaskAutoPickup;
import teamcode.autotasks.TaskAutoShoot;
import teamcode.indicators.LEDIndicator;
import teamcode.subsystems.CrServoArm;
import teamcode.subsystems.DiffyMotorWrist;
import teamcode.subsystems.DiffyServoWrist;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Elevator;
import teamcode.subsystems.Intake;
import teamcode.subsystems.Latch;
import teamcode.subsystems.MotorArm;
import teamcode.subsystems.ServoClaw;
import teamcode.subsystems.ServoExtender;
import teamcode.subsystems.ServoWrist;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.TelescopeArm;
import teamcode.subsystems.Turret;
import teamcode.vision.Vision;
import teamcode.vision.VisionLocalizer;
import trclib.motor.TrcMotor;
import trclib.motor.TrcServo;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcRobot;
import trclib.subsystem.TrcRollerIntake;
import trclib.subsystem.TrcServoClaw;
import trclib.subsystem.TrcShooter;
import trclib.subsystem.TrcSubsystem;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class creates the robot object that consists of sensors, indicators, drive base and all the subsystems. The
 * housekeeping that is the same every season (robot mode start/stop, Auto pose kept for TeleOp, alliance pose
 * conversion) is in FtcRobot.
 */
public class Robot extends FtcRobot
{
    private final String moduleName = getClass().getSimpleName();

    // Robot Drive.
    public DriveBase robotDriveBase;
    // Indicators.
    public LEDIndicator ledIndicator;
    // Vision.
    public Vision vision;
    public VisionLocalizer visionLocalizer;
    //
    // Other subsystems.
    //
    public MotorArm motorArmSubsystem;
    public TrcMotor motorArm;
    public CrServoArm crServoArmSubsystem;
    public TrcMotor crServoArm;
    public TelescopeArm telescopeArm;
    public Elevator elevatorSubsystem;
    public TrcMotor elevator;
    public Turret turretSubsystem;
    public TrcMotor turret;
    public Intake intakeSubsystem;
    public TrcRollerIntake intake;
    public Shooter shooterSubsystem;
    public TrcShooter shooter;
    public DiffyServoWrist diffyServoWrist;
    public DiffyMotorWrist diffyMotorWrist;
    public ServoWrist servoWristSubsystem;
    public TrcServo servoWrist;
    public ServoExtender servoExtenderSubsystem;
    public TrcServo servoExtender;
    public ServoClaw servoClawSubsystem;
    public TrcServoClaw servoClaw;
    public Latch latchSubsystem;
    public TrcServo latch;
    //
    // Auto Tasks.
    //
    public TaskAutoShoot autoShootTask;
    public TaskAutoPickup autoPickupTask;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param runMode specifies robot running mode (Auto, TeleOp, Test), can be used to create and initialize mode
     *        specific sensors and subsystems if necessary.
     */
    public Robot(TrcRobot.RunMode runMode)
    {
        super(RobotParams.Field.mirroredField, RobotParams.Preferences.useBatteryMonitor);
        // Create and initialize DriveBase and RobotInfo. This must be done early because subsequent components may
        // require it.
        robotDriveBase = new DriveBase(this);
        setRobotBase(robotDriveBase.getRobotInfo(), robotDriveBase.getRobotBase());

        // Create and initialize indicators.
        ledIndicator = RobotParams.Preferences.useLED && robotInfo.indicatorsInfo != null?
            new LEDIndicator(robotInfo.indicatorsInfo): null;

        // Create and initialize Vision subsystem.
        if (RobotParams.Preferences.useVision && robotInfo.camInfos != null && robotInfo.camInfos.length > 0)
        {
            vision = new Vision(this);
            if (RobotParams.Preferences.visionLocalizationEnabled && robotBase != null)
            {
                visionLocalizer = new VisionLocalizer(this);
            }
        }

        //
        // Create and initialize other subsystems.
        //

        // If robotType is VisionOnly, the robot controller is disconnected from the robot for testing vision.
        // In this case, we should not instantiate any robot hardware.
        if (RobotParams.Preferences.robotType != DriveBase.RobotType.VisionOnly)
        {
            if (RobotParams.Preferences.useSubsystems)
            {
                // Create subsystems.
                if (RobotParams.Preferences.useMotorArm)
                {
                    motorArmSubsystem = new MotorArm();
                    motorArm = motorArmSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useCrServoArm)
                {
                    crServoArmSubsystem = new CrServoArm();
                    crServoArm = crServoArmSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useTelescopeArm)
                {
                    telescopeArm = new TelescopeArm();
                }

                if (RobotParams.Preferences.useElevator)
                {
                    elevatorSubsystem = new Elevator();
                    elevator = elevatorSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useTurret)
                {
                    turretSubsystem = new Turret();
                    turret = turretSubsystem.getMotor();
                }

                if (RobotParams.Preferences.useIntake)
                {
                    intakeSubsystem = new Intake(this);
                    intake = intakeSubsystem.getIntake();
                }

                if (RobotParams.Preferences.useShooter)
                {
                    shooterSubsystem = new Shooter(this);
                    shooter = shooterSubsystem.getShooter();
                }

                if (RobotParams.Preferences.useDiffyWrist)
                {
                    diffyServoWrist = new DiffyServoWrist();
                }

                if (RobotParams.Preferences.useDiffyMotorWrist)
                {
                    // The arm angle above horizontal, for the wrist's tilt gravity compensation (if it rides on it).
                    diffyMotorWrist = new DiffyMotorWrist(
                        motorArm != null? () -> motorArm.getPosition() - MotorArm.Params.HORIZONTAL_POS: null);
                }

                if (RobotParams.Preferences.useServoWrist)
                {
                    servoWristSubsystem = new ServoWrist();
                    servoWrist = servoWristSubsystem.getServo();
                }

                if (RobotParams.Preferences.useServoExtender)
                {
                    servoExtenderSubsystem = new ServoExtender();
                    servoExtender = servoExtenderSubsystem.getServo();
                }

                if (RobotParams.Preferences.useServoClaw)
                {
                    servoClawSubsystem = new ServoClaw();
                    servoClaw = servoClawSubsystem.getClaw();
                }

                if (RobotParams.Preferences.useLatch)
                {
                    latchSubsystem = new Latch();
                    latch = latchSubsystem.getServo();
                }

                // Create autotasks.
                if (RobotParams.Preferences.useAutoShoot && shooter != null)
                {
                    autoShootTask = new TaskAutoShoot(this);
                }

                if (RobotParams.Preferences.useAutoPickup && intake != null)
                {
                    autoPickupTask = new TaskAutoPickup(this);
                }
            }
        }

        finishInit(runMode);

        Dashboard.DashboardParams.updateDashboardEnabled = RobotParams.Preferences.updateDashboard;
        if (Dashboard.DashboardParams.updateDashboardEnabled)
        {
            dashboard.enableDashboardUpdate(1, true);
        }
        // The data log task calls each subsystem's updateDataLog to log its state. Run it when the data log is on,
        // and when the Dashboard shows the subsystem status, which displays the logged values.
        if (RobotParams.Preferences.useDataLog || Dashboard.DashboardParams.updateDashboardEnabled)
        {
            TrcSubsystem.startDataLogTask();
        }
    }   //Robot

    /**
     * This method returns the instance name.
     *
     * @return instance name.
     */
    @NonNull
    @Override
    public String toString()
    {
        return RobotParams.Preferences.robotType.toString();
    }   //toString

    /**
     * This method is called by subsystemsInit to initialize the season's subsystems way before the match starts.
     *
     * @param runMode specifies robot running mode (Auto, TeleOp, Test).
     * @param doLocalization specifies true to perform robot localization by vision, false to skip it.
     * @param localizePositionOnly specifies true to localize robot for position only (not heading), false otherwise.
     */
    @Override
    protected void initSubsystems(TrcRobot.RunMode runMode, boolean doLocalization, boolean localizePositionOnly)
    {
        // The CR servo arm's absolute encoder reads 0 until its servo is powered: wake it and wait for a valid angle.
        if (crServoArmSubsystem != null)
        {
            crServoArmSubsystem.initAbsoluteEncoder();
        }
        // Same for a turret with an absolute encoder (it does nothing without one).
        if (turretSubsystem != null)
        {
            turretSubsystem.initAbsoluteEncoder();
        }
        // And for the shooter's pan and tilt absolute encoders (it does nothing without them).
        if (shooterSubsystem != null)
        {
            shooterSubsystem.initAbsoluteEncoders();
        }
        // The CR servo motor wrist's absolute encoders track turns: sync them with the wrist in its start pose.
        if (diffyMotorWrist != null)
        {
            diffyMotorWrist.syncPosition();
        }
        // Enable AprilTag vision, which is required by Vision Localization.
        if (vision != null && vision.hasVisionJob(null, Vision.VisionJob.AprilTag))
        {
            vision.setVisionJobEnabled(null, Vision.VisionJob.AprilTag, true);
        }
        // If we have Vision Localization, do it. If we don't, let's hope the robot knows where it is.
        if (doLocalization && visionLocalizer != null)
        {
            // Auto localizes during init, while the robot may still be carried or adjusted: keep localizing
            // (Continuous, stable poses only) until Start, so the final placement wins. onStartMode ends it.
            visionLocalizer.setLocalizationMode(
                runMode == TrcRobot.RunMode.AUTO_MODE?
                    TrcVisionLocalizer.LocalizationMode.Continuous: TrcVisionLocalizer.LocalizationMode.OneShot,
                localizePositionOnly);
        }
    }   //initSubsystems

    /**
     * This method is called by startMode for the season's start work.
     *
     * @param runMode specifies the robot mode it is about to start.
     */
    @Override
    protected void onStartMode(TrcRobot.RunMode runMode)
    {
        // End the pre-match Continuous localization, if any (keeps the last stable pose, or OneShot if none).
        if (visionLocalizer != null)
        {
            visionLocalizer.stopContinuousLocalization();
        }
    }   //onStartMode

    /**
     * This method is called by stopMode for the season's stop work.
     *
     * @param runMode specifies the robot mode it is about to stop.
     */
    @Override
    protected void onStopMode(TrcRobot.RunMode runMode)
    {
        // Stop logging the subsystem state before the subsystems are cleaned up.
        TrcSubsystem.stopDataLogTask();
        if (vision != null)
        {
            globalTracer.traceInfo(moduleName, "Disabling all vision.");
            vision.setCameraStreamEnabled(false);
            vision.disableStatusUpdate();
            vision.disableAllVisionJobs();
            vision.close();
        }

        if (ledIndicator != null)
        {
            globalTracer.traceInfo(moduleName, "Turning all LED indicators OFF.");
            ledIndicator.reset();
        }
    }   //onStopMode

    /**
     * This method sets the robot's starting position according to the autonomous choices.
     *
     * @param autoChoices specifies all the auto choices.
     */
    public void setRobotStartPosition(FtcAuto.AutoChoices autoChoices)
    {
        TrcPose2D startPose = adjustPoseByAlliance(
            Dashboard.DashboardParams.alliance,
            autoChoices.startPos == FtcAuto.AutoStartPos.Left?
                RobotParams.Game.STARTPOSE_BLUE_LEFT: RobotParams.Game.STARTPOSE_BLUE_RIGHT);
        robotBase.driveBase.setFieldPosition(startPose);
    }   //setRobotStartPosition

}   //class Robot
