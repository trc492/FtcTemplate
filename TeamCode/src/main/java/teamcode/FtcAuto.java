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

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import ftclib.driverio.FtcChoiceMenu;
import ftclib.driverio.FtcDashboard;
import ftclib.driverio.FtcMatchInfo;
import ftclib.driverio.FtcMenu;
import ftclib.driverio.FtcValueMenu;
import ftclib.robotcore.FtcOpMode;
import teamcode.autocommands.CmdAutoStartPosLeft;
import trclib.command.CmdPidDrive;
import trclib.command.CmdPurePursuitDrive;
import trclib.command.CmdTimedDrive;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcDataLog;
import trclib.robotcore.TrcDbgTrace;
import trclib.robotcore.TrcRobot;
import trclib.timer.TrcTimer;

/**
 * This class contains the Autonomous Mode program.
 */
@Autonomous(name="FtcAutonomous", group="Ftc3543", preselectTeleOp="FtcTeleOp")
public class FtcAuto extends FtcOpMode
{
    private final String moduleName = getClass().getSimpleName();
    //
    // Auto choices enums.
    //
    public enum AutoStartPos
    {
        Left,
        Right
    }   //enum AutoStartPos

    public enum AutoStrategy
    {
        StartPosLeftAuto,
        PurePursuitDrive,
        PidDrive,
        TimedDrive,
        DoNothing
    }   //enum AutoStrategy

    public enum PurePursuitDrivePath
    {
        Path1,
        Path2
    }   //enum PurePursuitDrivePath

    /**
     * This class stores the autonomous menu choices.
     */
    public static class AutoChoices
    {
        // Standard choice menus.
        private FtcChoiceMenu<Robot.Alliance> allianceMenu;
        private FtcChoiceMenu<AutoStartPos> startPosMenu;
        private FtcValueMenu startDelayMenu;
        private FtcChoiceMenu<AutoStrategy> strategyMenu;
        private FtcChoiceMenu<PurePursuitDrivePath> ppDrivePathMenu;
        private FtcValueMenu xTargetMenu;
        private FtcValueMenu yTargetMenu;
        private FtcValueMenu turnTargetMenu;
        private FtcValueMenu drivePowerMenu;
        private FtcValueMenu turnPowerMenu;
        private FtcValueMenu timedDrivePowerMenu;
        private FtcValueMenu timedDriveTimeMenu;
        // Game specific choice menus.
        private FtcChoiceMenu<Boolean> useVisionMenu;
        private FtcChoiceMenu<Boolean> scorePreloadMenu;
        // Standard auto choices.
        public AutoStartPos startPos = null;
        public AutoStrategy strategy = null;
        public double startDelay = 0.0;
        public double xDriveDistance = 0.0;
        public double yDriveDistance = 0.0;
        public double turnAngle = 0.0;
        public double drivePower = 0.0;
        public double turnPower = 0.0;
        public double timedDrivePower = 0.0;
        public double timedDriveTime = 0.0;
        public String purePursuitPathFile = null;
        // Game specific choices.
        public boolean useVision = false;
        public boolean scorePreload = false;

        /**
         * This method creates all the AutoChoices menus. This method must be called after FtcDashboard is created.
         * This means this method cannot be called before FtcOpMode.runOpMode is called. In other words, don't call
         * this during static object instantiation time.
         */
        private void createMenus()
        {
            //
            // Construct menus.
            //
            // Standard choice menus.
            allianceMenu = new FtcChoiceMenu<>("Alliance:");
            startPosMenu = new FtcChoiceMenu<>("Start Position:");
            strategyMenu = new FtcChoiceMenu<>("Auto Strategies:");
            ppDrivePathMenu = new FtcChoiceMenu<>("PurePursuit Drive Path:");
            // Game specific choice menus.
            useVisionMenu = new FtcChoiceMenu<>("Use Vision:");
            scorePreloadMenu = new FtcChoiceMenu<>("Score Preloads:");
            // Standard value menus. Each is created after its child menu so it can be linked as it is created: the last
            // menu of each chain first.
            turnPowerMenu = new FtcValueMenu("Turn power:", -1.0, 1.0, 0.1, 0.5, " %.1f");
            drivePowerMenu = new FtcValueMenu("Drive power:", -1.0, 1.0, 0.1, 0.5, " %.1f")
                .setChildMenu(turnPowerMenu);
            turnTargetMenu = new FtcValueMenu("turnTarget:", -180.0, 180.0, 5.0, 90.0, " %.0f deg")
                .setChildMenu(drivePowerMenu);
            yTargetMenu = new FtcValueMenu("yTarget:", -12.0, 12.0, 0.5, 4.0, " %.1f ft")
                .setChildMenu(turnTargetMenu);
            xTargetMenu = new FtcValueMenu("xTarget:", -12.0, 12.0, 0.5, 4.0, " %.1f ft")
                .setChildMenu(yTargetMenu);
            timedDriveTimeMenu = new FtcValueMenu("Drive time:", 0.0, 30.0, 1.0, 5.0, " %.0f sec");
            timedDrivePowerMenu = new FtcValueMenu("Drive power:", -1.0, 1.0, 0.1, 0.5, " %.1f")
                .setChildMenu(timedDriveTimeMenu);
            startDelayMenu = new FtcValueMenu("Start delay:", 0.0, 30.0, 1.0, 0.0, " %.0f sec")
                .setChildMenu(strategyMenu);
            //
            // Populate choice menus.
            //
            allianceMenu.addChoice("Red", Robot.Alliance.Red, true, startPosMenu);
            allianceMenu.addChoice("Blue", Robot.Alliance.Blue, false, startPosMenu);

            startPosMenu.addChoice("Start Position Left", AutoStartPos.Left, true, startDelayMenu);
            startPosMenu.addChoice("Start Position Right", AutoStartPos.Right, false, startDelayMenu);

            strategyMenu.addChoice("Left Auto", AutoStrategy.StartPosLeftAuto, false, useVisionMenu);
            strategyMenu.addChoice("PurePursuit Drive", AutoStrategy.PurePursuitDrive, false, ppDrivePathMenu);
            strategyMenu.addChoice("PID Drive", AutoStrategy.PidDrive, false, xTargetMenu);
            strategyMenu.addChoice("Timed Drive", AutoStrategy.TimedDrive, false, timedDrivePowerMenu);
            strategyMenu.addChoice("Do nothing", AutoStrategy.DoNothing, true);

            ppDrivePathMenu.addChoice("Path 1", PurePursuitDrivePath.Path1, true);
            ppDrivePathMenu.addChoice("Path 2", PurePursuitDrivePath.Path2, false);

            // Game specific choices.
            useVisionMenu.addChoice("Yes", Boolean.TRUE, true, scorePreloadMenu);
            useVisionMenu.addChoice("No", Boolean.FALSE, false, scorePreloadMenu);

            scorePreloadMenu.addChoice("Yes", Boolean.TRUE, true);
            scorePreloadMenu.addChoice("No", Boolean.FALSE, false);
        }   //createMenus

        /**
         * This method displays the Auto Choice menus for selection and stores the choices.
         */
        private void fetchChoices(FtcDashboard dashboard)
        {
            if (allianceMenu == null)
            {
                createMenus();
            }
            //
            // Traverse menus.
            //
            FtcMenu.walkMenuTree(allianceMenu);
            //
            // Fetch choices.
            //
            Dashboard.DashboardParams.alliance = allianceMenu.getCurrentChoiceObject();
            startPos = startPosMenu.getCurrentChoiceObject();
            startDelay = startDelayMenu.getCurrentValue();
            strategy = strategyMenu.getCurrentChoiceObject();
            xDriveDistance = xTargetMenu.getCurrentValue();
            yDriveDistance = yTargetMenu.getCurrentValue();
            turnAngle = turnTargetMenu.getCurrentValue();
            drivePower = drivePowerMenu.getCurrentValue();
            turnPower = turnPowerMenu.getCurrentValue();
            timedDrivePower = timedDrivePowerMenu.getCurrentValue();
            timedDriveTime = timedDriveTimeMenu.getCurrentValue();
            switch (ppDrivePathMenu.getCurrentChoiceObject())
            {
                case Path1:
                    purePursuitPathFile = RobotParams.Robot.purePursuitPathFile1;
                    break;

                case Path2:
                    purePursuitPathFile = RobotParams.Robot.purePursuitPathFile2;
                    break;

                default:
                    purePursuitPathFile = null;
                    break;
            }
            // Game specific choices.
            useVision = useVisionMenu.getCurrentChoiceObject();
            scorePreload = scorePreloadMenu.getCurrentChoiceObject();
            //
            // Show choices.
            //
            if (dashboard != null)
            {
                dashboard.displayPrintf(1, "Auto Choices[%s]: %s", Dashboard.DashboardParams.alliance, autoChoices);
            }
        }   //fetchChoices

        /**
         * This method returns the string representation of the auto choices.
         *
         * @return auto choices string.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "alliance=\"" + Dashboard.DashboardParams.alliance + "\" " +
                   "startPos=\"" + startPos + "\" " +
                   "strategy=\"" + strategy + "\" " +
                   "startDelay=" + startDelay + " sec " +
                   "xDistance=" + xDriveDistance + " ft " +
                   "yDistance=" + yDriveDistance + " ft " +
                   "turnDegrees=" + turnAngle + " deg " +
                   "drivePower=" + drivePower + " " +
                   "turnPower=" + turnPower + " " +
                   "timedDrivePower=" + timedDrivePower + " " +
                   "timedDriveTime=" + timedDriveTime + " sec " +
                   "ppPathFile=\"" + purePursuitPathFile + "\" " +
                   // Game specific choices.
                   "useVision=" + useVision + " " +
                   "scorePreload=" + scorePreload;
        }   //toString
    }   //class AutoChoices

    //
    // Global objects.
    //
    public static final AutoChoices autoChoices = new AutoChoices();
    private Robot robot;
    private TrcCommand autoCommand;
    private boolean autoInitPending = false;

    //
    // Implements FtcOpMode abstract method.
    //

    /**
     * This method is called to initialize the robot. In FTC, this is called when the "Init" button on the Driver
     * Station is pressed.
     */
    @Override
    public void robotInit()
    {
        //
        // Get the match info first so the trace log has the match name from the start (a log closed by a crash keeps
        // it). The menus don't need the robot.
        //
        Robot.matchInfo = FtcMatchInfo.getMatchInfo();
        //
        // Open trace log before creating the robot so robot init is logged too. stopMode renames it with the match
        // start timestamp.
        //
        if (RobotParams.Preferences.useTraceLog)
        {
            TrcDbgTrace.openTraceLog(RobotParams.Robot.logFolderPath, Robot.matchInfo.getLogName("Auto"));
            TrcDbgTrace.setTraceLogEnabled(true);
        }
        // Open the data log next to the trace log with the same name: the numbers of this mode (subsystem state,
        // poses) go into a wpilog file for AdvantageScope. stopMode renames it like the trace log.
        if (RobotParams.Preferences.useDataLog)
        {
            TrcDataLog.open(RobotParams.Robot.logFolderPath, Robot.matchInfo.getLogName("Auto"));
        }
        //
        // Create and initialize robot object.
        //
        robot = new Robot(TrcRobot.getRunMode());
        autoChoices.fetchChoices(robot.dashboard);
        //
        // Create autonomous command according to chosen strategy.
        //
        switch (autoChoices.strategy)
        {
            case StartPosLeftAuto:
                if (robot.robotBase != null)
                {
                    autoCommand = new CmdAutoStartPosLeft(robot, autoChoices);
                }
                break;

            case PurePursuitDrive:
                if (robot.robotBase != null && robot.robotBase.purePursuitDrive != null)
                {
                    autoCommand = new CmdPurePursuitDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase,
                        robot.robotInfo.baseParams.xDrivePidCoeffs,
                        robot.robotInfo.baseParams.yDrivePidCoeffs, robot.robotInfo.baseParams.turnPidCoeffs,
                        robot.robotInfo.baseParams.pathVelPidCoeffs);
                }
                break;

            case PidDrive:
                if (robot.robotBase != null && robot.robotBase.pidDrive != null)
                {
                    autoCommand = new CmdPidDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase, robot.robotBase.pidDrive);
                }
                break;

            case TimedDrive:
                if (robot.robotBase != null)
                {
                    // TimedDrive only goes in the Y direction. Set up the robot to aim where you want to go.
                    autoCommand = new CmdTimedDrive(
                        moduleName + ".autoCommand", robot.robotBase.driveBase, autoChoices.startDelay,
                        autoChoices.timedDriveTime, 0.0,
                        autoChoices.timedDrivePower, 0.0);
                }
                break;

            case DoNothing:
            default:
                autoCommand = null;
                break;
        }
        // Init subsystems for every strategy: it also enables odometry, which the drive strategies need.
        autoInitPending = true;
    }   //robotInit

    /**
     * This method is called once by doPendingAutoInit, after we fetched auto choices but before the match starts.
     * This contains code to set things up for autonomous. This saves time because we are doing all these before the
     * match starts.
     */
    private void autoInit()
    {
        // Start pre-match vision localization (position and heading, Continuous until Start). initPeriodic localizes
        // on stable AprilTag poses. Until then, the robot uses the start position set from the auto choices below.
        robot.subsystemsInit(TrcRobot.RunMode.AUTO_MODE, true, false);
        // Set up robot start position according to auto choices (after odometry is enabled, which resets the pose).
        if (robot.robotBase != null)
        {
            robot.setRobotStartPosition(autoChoices);
        }
    }   //autoInit

    /**
     * This method calls autoInit once if robotInit selected an auto that needs it. It is called from initPeriodic,
     * and from startMode in case Start was pressed before initPeriodic ever ran.
     */
    private void doPendingAutoInit()
    {
        if (autoInitPending)
        {
            autoInitPending = false;
            autoInit();
        }
    }   //doPendingAutoInit

    //
    // Overrides TrcRobot.RobotMode methods.
    //

    /**
     * This method is called periodically after robotInit() is called but before competition starts. For example,
     * we can put vision code here to detect target before autonomous starts, or code to move the subsystems to a
     * particular configuration to be within the 18-inch starting restriction.
     */
    @Override
    public void initPeriodic()
    {
        // Do it here instead of robotInit, so it runs after robotInit has finished and periodic threads are running.
        doPendingAutoInit();
        // Localize before the match starts. Periodic tasks (including VisionLocalizer's) only run after Start.
        if (robot.visionLocalizer != null)
        {
            robot.visionLocalizer.initPeriodicLocalize();
        }
    }   //initPeriodic

    /**
     * This method is called when the competition mode is about to start. In FTC, this is called when the "Play"
     * button on the Driver Station is pressed. Typically, you put code that will prepare the robot for start of
     * competition here such as resetting the encoders/sensors and enabling some sensors to start sampling.
     *
     * @param prevMode specifies the previous RunMode it is coming from (always null for FTC).
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(TrcRobot.RunMode prevMode, TrcRobot.RunMode nextMode)
    {
        robot.globalTracer.traceInfo(
            moduleName, "***** Starting autonomous: " + TrcTimer.getEpochTimeString() + " *****");
        robot.globalTracer.traceInfo(moduleName, "MatchInfo: " + Robot.matchInfo);
        robot.globalTracer.traceInfo(moduleName, "AutoChoices: " + autoChoices);
        robot.dashboard.clearDisplay();
        // In case Start was pressed during the auto choice menus and initPeriodic never ran.
        doPendingAutoInit();
        //
        // Tell robot object opmode is about to start so it can do the necessary start initialization for the mode.
        //
        robot.startMode(nextMode);

        if (autoCommand != null)
        {
            if (autoChoices.strategy == AutoStrategy.PurePursuitDrive)
            {
                try
                {
                    ((CmdPurePursuitDrive) autoCommand).setPath(
                        0.0, false,
                        robot.robotInfo.baseParams.profiledMaxDriveVelocity,
                        robot.robotInfo.baseParams.profiledMaxDriveAcceleration,
                        robot.robotInfo.baseParams.profiledMaxDriveDeceleration,
                        autoChoices.drivePower, autoChoices.turnPower,
                        autoChoices.purePursuitPathFile, false);
                }
                catch (RuntimeException e)
                {
                    // The path file is missing or bad: don't move.
                    robot.globalTracer.traceErr(
                        moduleName, "Can't read the path file %s: %s", autoChoices.purePursuitPathFile, e.getMessage());
                    autoCommand = null;
                }
            }
            else if (autoChoices.strategy == AutoStrategy.PidDrive)
            {
                ((CmdPidDrive) autoCommand).setPath(
                    autoChoices.startDelay, autoChoices.drivePower, autoChoices.turnPower, null,
                    new TrcPose2D(
                        autoChoices.xDriveDistance*12.0,
                        autoChoices.yDriveDistance*12.0,
                        autoChoices.turnAngle));
            }

            if (autoCommand != null)
            {
                autoCommand.start();
            }
        }
    }   //startMode

    /**
     * This method is called when competition mode is about to end. Typically, you put code that will do clean
     * up here such as disabling the sampling of some sensors.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into (always null for FTC).
     */
    @Override
    public void stopMode(TrcRobot.RunMode prevMode, TrcRobot.RunMode nextMode)
    {
        //
        // OpMode is about to stop, cancel autonomous command in progress if any.
        //
        if (autoCommand != null)
        {
            autoCommand.cancel();
        }
        //
        // Tell robot object opmode is about to stop so it can do the necessary cleanup for the mode.
        //
        robot.stopMode(prevMode);

        robot.globalTracer.traceInfo(
            moduleName, "***** Stopping autonomous: " + TrcTimer.getEpochTimeString() + " *****");
        printPerformanceMetrics();

        // Rename the log with the match start timestamp (FtcOpMode marks the mode start) instead of the Init timestamp,
        // so the log can be matched to the match schedule. Does nothing if the trace log isn't open (e.g. useTraceLog
        // is off).
        TrcDbgTrace.closeTraceLog(Robot.matchInfo.getLogName("Auto"));
        // Same for the data log, so the two files of the match pair up. Closing it also writes out its last data.
        TrcDataLog.close(Robot.matchInfo.getLogName("Auto"));
    }   //stopMode

    /**
     * This method is called periodically on the main robot thread. Typically, you put TeleOp control code here that
     * doesn't require frequent update For example, TeleOp joystick code or status display code can be put here since
     * human responses are considered slow.
     *
     * @param elapsedTime specifies the elapsed time since the mode started.
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false otherwise.
     */
    @Override
    public void periodic(double elapsedTime, boolean slowPeriodicLoop)
    {
        // The autonomous command runs itself once started (TrcCommand).
        robot.periodic(elapsedTime, slowPeriodicLoop);
    }   //periodic
}   //class FtcAuto
