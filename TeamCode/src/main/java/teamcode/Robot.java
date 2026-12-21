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
import teamcode.indicators.LEDIndicator;
import teamcode.subsystems.DriveBase;
import teamcode.vision.Vision;
import teamcode.vision.VisionLocalizer;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcRobot;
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

    //
    // Auto Tasks.
    //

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

                // Create autotasks.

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
