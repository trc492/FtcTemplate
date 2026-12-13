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

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import ftclib.drivebase.FtcSwerveBase;
import ftclib.driverio.FtcChoiceMenu;
import ftclib.driverio.FtcDashboard;
import ftclib.driverio.FtcGamepad;
import ftclib.driverio.FtcMenu;
import ftclib.driverio.FtcValueMenu;
import ftclib.vision.FtcVisionManager.VisionJob;
import teamcode.vision.Vision;
import trclib.command.CmdDriveMotorsTest;
import trclib.command.CmdDriveSpeedTest;
import trclib.command.CmdTimedDrive;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcRobot;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcElapsedTimer;
import trclib.vision.TrcVision;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class contains the Test Mode program. It extends FtcTeleOp so that we can teleop control the robot for
 * testing purposes. It provides numerous tests for diagnosing problems with the robot. It also provides tools
 * for tuning and calibration.
 */
@TeleOp(name="FtcTest", group="Ftc####")
public class FtcTest extends FtcTeleOp
{
    private final String moduleName = getClass().getSimpleName();
    //
    // Tests.
    //
    private enum Test
    {
        SubsystemsTest,
        DriveSpeedTest,
        DriveMotorsTest,
        XTimedDrive,
        YTimedDrive,
        TuneSubsystem,
        VisionTest,
        SwerveCalibration
    }   //enum Test

    /**
     * This class encapsulates all test choices for test mode.
     */
    private static class TestChoices
    {
        // Standard choice menus.
        private FtcChoiceMenu<Test> testMenu;
        private FtcValueMenu timedDrivePowerMenu;
        private FtcValueMenu timedDriveTimeMenu;

        private Test test = Test.SubsystemsTest;
        private double timedDrivePower = 0.0;
        private double timedDriveTime = 0.0;

        /**
         * This method creates all the TestChoices menus. This method must be called after FtcDashboard is created.
         * This means this method cannot be called before FtcOpMode.runOpMode is called. In other words, don't call
         * this during static object instantiation time.
         */
        private void createMenus()
        {
            //
            // Construct menus.
            //
            testMenu = new FtcChoiceMenu<>("Tests:", null);
            timedDrivePowerMenu = new FtcValueMenu("Drive power:", testMenu, -1.0, 1.0, 0.1, 0.5, " %.1f");
            timedDriveTimeMenu = new FtcValueMenu("Drive time:", timedDrivePowerMenu, 0.0, 30.0, 1.0, 5.0, " %.0f sec");
            //
            // Populate menus.
            //
            testMenu.addChoice("Subsystems test", Test.SubsystemsTest, true);
            testMenu.addChoice("Drive speed test", Test.DriveSpeedTest, false);
            testMenu.addChoice("Drive motors test", Test.DriveMotorsTest, false);
            testMenu.addChoice("X Timed drive", Test.XTimedDrive, false, timedDrivePowerMenu);
            testMenu.addChoice("Y Timed drive", Test.YTimedDrive, false, timedDrivePowerMenu);
            testMenu.addChoice("Tune Subsystem", Test.TuneSubsystem, false);
            testMenu.addChoice("Vision test", Test.VisionTest, false);
            testMenu.addChoice("Calibrate Swerve Steering", Test.SwerveCalibration, false);
            //
            // Link Value Menus to their children.
            //
            timedDrivePowerMenu.setChildMenu(timedDriveTimeMenu);
        }   //createMenus

        /**
         * This method displays the Auto Choice menus for selection and stores the choices.
         */
        private void fetchChoices(FtcDashboard dashboard)
        {
            if (testMenu == null)
            {
                createMenus();
            }
            //
            // Traverse menus.
            //
            FtcMenu.walkMenuTree(testMenu);
            //
            // Fetch choices.
            //
            test = testMenu.getCurrentChoiceObject();
            timedDrivePower = timedDrivePowerMenu.getCurrentValue();
            timedDriveTime = timedDriveTimeMenu.getCurrentValue();
            //
            // Show choices.
            //
            if (dashboard != null)
            {
                dashboard.displayPrintf(1, "Test Choices: %s", testChoices);
            }
        }   //fetchChoices

        @NonNull
        @Override
        public String toString()
        {
            return "test=\"" + test + "\" " +
                   "timedDrivePower=" + timedDrivePower + " " +
                   "timedDriveTime=" + timedDriveTime + " sec ";
        }   //toString
    }   //class TestChoices

    private static final TestChoices testChoices = new TestChoices();
    private static final TrcElapsedTimer loopPerfTimer =
        RobotParams.Preferences.useLoopPerformanceMonitor? new TrcElapsedTimer("loopPerfMonitor", 2.0): null;
    private TrcRobot.RobotCommand testCommand = null;
    // Vision.
    private boolean runVisionTest = true;

    //
    // Overrides FtcOpMode abstract method.
    //

    /**
     * This method is called to initialize the robot. In FTC, this is called when the "Init" button on the Driver
     * Station is pressed.
     */
    @Override
    public void robotInit()
    {
        //
        // TeleOp initialization.
        //
        super.robotInit();
        testChoices.fetchChoices(robot.dashboard);
    }   //robotInit

    //
    // Extending TrcRobot.RunMode methods in FtcTeleOp.
    //

    /**
     * This method is called before test mode is about to start so it can initialize appropriate subsystems for the
     * test.
     *
     * @param prevMode specifies the previous RunMode it is coming from (always null for FTC).
     * @param nextMode specifies the next RunMode it is going into.
     */
    @Override
    public void startMode(TrcRobot.RunMode prevMode, TrcRobot.RunMode nextMode)
    {
        //
        // Call TeleOp startMode.
        //
        super.startMode(prevMode, nextMode);
        robot.globalTracer.logInfo(moduleName, "TestChoices", "%s", testChoices);

        switch (testChoices.test)
        {
            case DriveSpeedTest:
                if (robot.robotBase != null)
                {
                    // Drive the robot with the gamepad: it measures max velocity, acceleration, deceleration and
                    // turn rate.
                    testCommand = new CmdDriveSpeedTest(robot.robotBase.driveBase);
                    testCommand.start();
                }
                break;

            case DriveMotorsTest:
                if (robot.robotBase != null)
                {
                    testCommand = new CmdDriveMotorsTest(
                        robot.robotBase.driveBase, robot.robotBase.driveMotors, 5.0, 0.5);
                    testCommand.start();
                }
                break;

            case XTimedDrive:
            case YTimedDrive:
                if (robot.robotBase != null &&
                    (testChoices.test == Test.YTimedDrive || robot.robotBase.driveBase.supportsHolonomicDrive()))
                {
                    double xPower, yPower;

                    xPower = yPower = testChoices.timedDrivePower;
                    if (testChoices.test == Test.XTimedDrive)
                    {
                        yPower = 0.0;
                    }
                    else
                    {
                        xPower = 0.0;
                    }
                    robot.robotBase.driveBase.resetOdometry();
                    testCommand = new CmdTimedDrive(
                        robot.robotBase.driveBase, 0.0, testChoices.timedDriveTime, xPower, yPower, 0.0);
                    testCommand.start();
                }
                break;

            case VisionTest:
                if (robot.vision != null)
                {
                    // Enable every vision job the cameras have. The Limelight runs one job at a time (the last
                    // enabled one): DpadDown switches it.
                    for (VisionJob job: VisionJob.values())
                    {
                        if (robot.vision.hasVisionJob(job))
                        {
                            robot.vision.setVisionJobEnabled(job, true);
                        }
                    }
                    robot.vision.setCameraStreamEnabled(true);
                }
                break;

            case SwerveCalibration:
                if (robot.robotBase != null && robot.robotBase instanceof FtcSwerveBase)
                {
                    robot.globalTracer.traceInfo(moduleName, "Start Swerve Calibration.");
                    setControlsEnabled(false);
                    ((FtcSwerveBase) robot.robotBase).startSteeringCalibration();
                }
                break;
        }
    }   //startMode

    /**
     * This method is called before test mode is about to exit so it can do appropriate cleanup.
     *
     * @param prevMode specifies the previous RunMode it is coming from.
     * @param nextMode specifies the next RunMode it is going into (always null for FTC).
     */
    @Override
    public void stopMode(TrcRobot.RunMode prevMode, TrcRobot.RunMode nextMode)
    {
        switch (testChoices.test)
        {
            case SwerveCalibration:
                if (robot.robotBase != null && robot.robotBase instanceof FtcSwerveBase)
                {
                    robot.globalTracer.traceInfo(moduleName, "Stop Swerve Calibration.");
                    ((FtcSwerveBase) robot.robotBase).stopSteeringCalibration();
                }
                break;

            default:
                break;
        }

        if (testCommand != null)
        {
            testCommand.cancel();
        }

        super.stopMode(prevMode, nextMode);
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
        int lineNum = 1;
        //
        // Run the testCommand if any.
        //
        if (testCommand != null)
        {
            testCommand.cmdPeriodic(elapsedTime);
        }
        //
        // Display test status.
        //
        switch (testChoices.test)
        {
            case DriveSpeedTest:
                if (testCommand != null && slowPeriodicLoop)
                {
                    lineNum = ((CmdDriveSpeedTest) testCommand).displayStatus(lineNum);
                }
                break;

            case XTimedDrive:
            case YTimedDrive:
                if (slowPeriodicLoop && robot.robotBase != null)
                {
                    robot.dashboard.displayPrintf(
                        lineNum++, "RobotPose=%s", robot.robotBase.driveBase.getFieldPosition());
                    robot.dashboard.displayPrintf(
                        lineNum++, "rawEnc=fl:%.0f,fr:%.0f,bl:%.0f,br:%.0f",
                        robot.robotBase.driveMotors[MotorIndex.FrontLeft.value].getPosition(),
                        robot.robotBase.driveMotors[MotorIndex.FrontRight.value].getPosition(),
                        robot.robotBase.driveMotors[MotorIndex.BackLeft.value].getPosition(),
                        robot.robotBase.driveMotors[MotorIndex.BackRight.value].getPosition());
                }
                break;

            case VisionTest:
                if (robot.vision != null && runVisionTest && slowPeriodicLoop)
                {
                    if (robot.robotBase != null)
                    {
                        robot.dashboard.displayPrintf(
                            lineNum++, "RobotPose: " + robot.robotBase.driveBase.getFieldPosition());
                    }

                    if (robot.vision.isVisionJobEnabled(VisionJob.AprilTag))
                    {
                        TrcVision.TargetInfo aprilTag = robot.vision.detectAnySingleAprilTag();
                        robot.dashboard.displayPrintf(
                            lineNum++, "AprilTag: %s", aprilTag != null? aprilTag: "Not found.");
                        if (RobotParams.Game.aprilTagClusters.length > 0)
                        {
                            TrcVision.TargetInfo cluster = robot.vision.detectAnyAprilTagCluster();
                            robot.dashboard.displayPrintf(
                                lineNum++, "Cluster: %s", cluster != null? cluster: "Not found.");
                        }
                    }

                    if (robot.vision.isVisionJobEnabled(VisionJob.GameElement))
                    {
                        TrcVision.TargetInfo gameElement = robot.vision.detectGameElement(null);
                        robot.dashboard.displayPrintf(
                            lineNum++, "GameElement: %s", gameElement != null? gameElement: "Not found.");
                    }
                }
                break;

            case SwerveCalibration:
                if (robot.robotBase != null && robot.robotBase instanceof FtcSwerveBase && slowPeriodicLoop)
                {
                    FtcSwerveBase swerveBase = (FtcSwerveBase) robot.robotBase;
                    swerveBase.runSteeringCalibration();
                    swerveBase.displaySteerZeroCalibration(lineNum);
                }
                break;

            default:
                break;
        }
        //
        // Call super.runPeriodic only if you need TeleOp control of the robot for some tests.
        //
        if (testChoices.test == Test.SubsystemsTest || testChoices.test == Test.TuneSubsystem ||
            testChoices.test == Test.VisionTest || testChoices.test == Test.DriveSpeedTest)
        {
            super.periodic(elapsedTime, true);
        }

        if (loopPerfTimer != null)
        {
            loopPerfTimer.recordPeriodTime();
            robot.dashboard.displayPrintf(
                14, "Period: %.3f(%.3f/%.3f)",
                loopPerfTimer.getAverageElapsedTime(), loopPerfTimer.getMinElapsedTime(),
                loopPerfTimer.getMaxElapsedTime());
        }
    }   //periodic

    /**
     * This method tunes the drive motors velocity control as well as steering PID if it's a Swerve Drive Base.
     *
     * @param velocity specifies the velocity to be set to all drive motors.
     * @param steerAngle specifies the steer angle if it is swerve drive. For other drive bases, steer angle 0 and 90
     *        will turn drive motors forward, 180 and 270 will turn them backward. This allows the user to run the
     *        robot back and forth for tuning drive motor velocity control PID. It also allows the user to tune
     *        steer motor PID.
     */
    private void tuneDriveMotors(double velocity, double steerAngle)
    {
        if (robot.robotBase instanceof FtcSwerveBase)
        {
            FtcSwerveBase swerveDrive = (FtcSwerveBase) robot.robotBase;
            swerveDrive.setSteerAngle(steerAngle, false, true);
        }
        else if (steerAngle == 180.0 || steerAngle == 270.0)
        {
            velocity = -velocity;
        }

        if (Dashboard.SubsystemDrivebase.driveBaseParams.driveMotorVelControlEnabled &&
            Dashboard.SubsystemDrivebase.driveBaseParams.driveMotorVelPidCoeffs != null)
        {
            // DriveMotor velocity control is enabled, let's tune DriveMotor velocity PID.
            for (TrcMotor motor: robot.robotBase.driveMotors)
            {
                motor.setVelocity(velocity);
            }
        }
    }   //tuneDriveMotors

    //
    // Overrides TrcGameController.ButtonHandler in TeleOp.
    //

    /**
     * This method is called when driver gamepad button event is detected.
     *
     * @param button specifies the button that generates the event.
     * @param pressed specifies true if the button is pressed, false otherwise.
     */
    @Override
    public void driverButtonEvent(FtcGamepad.ButtonType button, boolean pressed)
    {
        boolean passToTeleOp = true;
        //
        // In addition to or instead of the gamepad controls handled by FtcTeleOp, we can add to or override the
        // FtcTeleOp gamepad actions.
        //
        if (traceButtonEvents)
        {
            robot.globalTracer.traceInfo(moduleName, "##### button=" + button + ", pressed=" + pressed);
        }
        robot.dashboard.displayPrintf(15, "Driver: " + button + "=" + (pressed? "pressed": "released"));
        switch (button)
        {
            case A:
                if (testChoices.test == Test.VisionTest && robot.vision != null)
                {
                    // Release to run Vision Test, press to pause. This is useful to freeze the debug console so we
                    // can examine the data.
                    runVisionTest = !pressed;
                    passToTeleOp = false;
                }
                break;

            case X:
            case B:
            case Y:
            case LeftBumper:
            case RightBumper:
                break;

            case DpadUp:
                if (testChoices.test == Test.SubsystemsTest)
                {
                    if (RobotParams.Preferences.tuneDriveBase && robot.robotBase != null)
                    {
                        // We are controlling drive base motors, make sure TeleOp doesn't interfere.
                        if (pressed)
                        {
                            setControlsEnabled(false);
                            tuneDriveMotors(Dashboard.SubsystemDrivebase.driveBaseParams.driveMotorMaxVelocity, 0.0);
                        }
                        else
                        {
                            robot.robotBase.cancel();
                            setControlsEnabled(true);
                        }
                    }
                    passToTeleOp = false;
                }
                else if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        // Apply the Dashboard tune parameters and move to the next preset target.
                        TrcSubsystem.performTuneAction(
                            TrcSubsystem.TuneAction.NextTargetUp, Dashboard.TuneSubsystem.subsystemName);
                        robot.globalTracer.traceInfo(
                            moduleName, ">>>>> Tune NextTargetUp: " + Dashboard.TuneSubsystem.subsystemName);
                    }
                    passToTeleOp = false;
                }
                else if (testChoices.test == Test.VisionTest && robot.vision != null)
                {
                    if (pressed)
                    {
                        // With two webcams, switch the active one.
                        WebcamName webcam1 = robot.vision.getWebcam(Vision.webcam1Info);
                        WebcamName webcam2 = robot.vision.getWebcam(Vision.webcam2Info);
                        if (webcam1 != null && webcam2 != null)
                        {
                            robot.vision.setActiveWebcam(
                                robot.vision.getActiveWebcam() == webcam1? webcam2: webcam1);
                            robot.globalTracer.traceInfo(
                                moduleName, "Switch active webcam to " + robot.vision.getActiveWebcam());
                        }
                    }
                    passToTeleOp = false;
                }
                break;

            case DpadDown:
                if (testChoices.test == Test.SubsystemsTest)
                {
                    if (RobotParams.Preferences.tuneDriveBase && robot.robotBase != null)
                    {
                        // We are controlling drive base motors, make sure TeleOp doesn't interfere.
                        if (pressed)
                        {
                            setControlsEnabled(false);
                            tuneDriveMotors(Dashboard.SubsystemDrivebase.driveBaseParams.driveMotorMaxVelocity, 180.0);
                        }
                        else
                        {
                            robot.robotBase.cancel();
                            setControlsEnabled(true);
                        }
                    }
                    passToTeleOp = false;
                }
                else if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        // Apply the Dashboard tune parameters and move to the next preset target.
                        TrcSubsystem.performTuneAction(
                            TrcSubsystem.TuneAction.NextTargetDown, Dashboard.TuneSubsystem.subsystemName);
                        robot.globalTracer.traceInfo(
                            moduleName, ">>>>> Tune NextTargetDown: " + Dashboard.TuneSubsystem.subsystemName);
                    }
                    passToTeleOp = false;
                }
                else if (testChoices.test == Test.VisionTest && robot.vision != null)
                {
                    if (pressed && robot.vision.getLimelightVision() != null)
                    {
                        // Switch the Limelight to its other job (no-op if it has only one).
                        VisionJob nextJob =
                            robot.vision.getLimelightJob() == VisionJob.AprilTag?
                                VisionJob.GameElement: VisionJob.AprilTag;
                        robot.vision.setVisionJobEnabled(nextJob, true);
                        robot.globalTracer.traceInfo(
                            moduleName, "Limelight job: " + robot.vision.getLimelightJob());
                    }
                    passToTeleOp = false;
                }
                break;

            case DpadLeft:
                if (testChoices.test == Test.SubsystemsTest)
                {
                    if (RobotParams.Preferences.tuneDriveBase && robot.robotBase != null)
                    {
                        // We are controlling drive base motors, make sure TeleOp doesn't interfere.
                        if (pressed)
                        {
                            setControlsEnabled(false);
                            tuneDriveMotors(Dashboard.SubsystemDrivebase.driveBaseParams.driveMotorMaxVelocity, 270.0);
                        }
                        else
                        {
                            robot.robotBase.cancel();
                            setControlsEnabled(true);
                        }
                    }
                    passToTeleOp = false;
                }
                break;

            case DpadRight:
                if (testChoices.test == Test.SubsystemsTest)
                {
                    if (RobotParams.Preferences.tuneDriveBase && robot.robotBase != null)
                    {
                        // We are controlling drive base motors, make sure TeleOp doesn't interfere.
                        if (pressed)
                        {
                            setControlsEnabled(false);
                            tuneDriveMotors(Dashboard.SubsystemDrivebase.driveBaseParams.driveMotorMaxVelocity, 90.0);
                        }
                        else
                        {
                            robot.robotBase.cancel();
                            setControlsEnabled(true);
                        }
                    }
                    passToTeleOp = false;
                }
                break;

            case Back:
                if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        // Stop the tune item.
                        TrcSubsystem.performTuneAction(
                            TrcSubsystem.TuneAction.Stop, Dashboard.TuneSubsystem.subsystemName);
                        robot.globalTracer.traceInfo(
                            moduleName, ">>>>> Tune Stop: " + Dashboard.TuneSubsystem.subsystemName);
                    }
                    passToTeleOp = false;
                }
                break;

            case Start:
                if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        if (driverAltFunc)
                        {
                            // Load the tune item's current tune parameters to the Dashboard and start graphing.
                            TrcSubsystem.loadTuneParams(Dashboard.TuneSubsystem.subsystemName);
                            robot.globalTracer.traceInfo(
                                moduleName, ">>>>> Tune LoadParams: " + Dashboard.TuneSubsystem.subsystemName);
                        }
                        else
                        {
                            // Apply the Dashboard tune parameters and move to the Dashboard target.
                            TrcSubsystem.performTuneAction(
                                TrcSubsystem.TuneAction.GoToTarget, Dashboard.TuneSubsystem.subsystemName);
                            robot.globalTracer.traceInfo(
                                moduleName, ">>>>> Tune GoToTarget: " + Dashboard.TuneSubsystem.subsystemName);
                        }
                    }
                    passToTeleOp = false;
                }
                else if (testChoices.test == Test.VisionTest)
                {
                    if (robot.vision != null)
                    {
                        if (pressed)
                        {
                            if (!driverAltFunc)
                            {
                                if (robot.visionLocalizer != null)
                                {
                                    robot.visionLocalizer.setLocalizationMode(
                                        TrcVisionLocalizer.LocalizationMode.OneShot, true);
                                    robot.globalTracer.traceInfo(
                                        moduleName, "LocalizeRobot: robotPose= %s",
                                        robot.robotBase.driveBase.getFieldPosition());
                                }
                            }
                            else
                            {
                                Dashboard.DashboardParams.alliance =
                                    Dashboard.DashboardParams.alliance == Robot.Alliance.Blue?
                                        Robot.Alliance.Red: Robot.Alliance.Blue;
                                robot.globalTracer.traceInfo(
                                    moduleName,
                                    ">>>>> Toggle alliance: alliance=" + Dashboard.DashboardParams.alliance);
                            }
                        }
                        passToTeleOp = false;
                    }
                }
                break;

            default:
                break;
        }
        //
        // If the button event was not processed by this method, pass it back to TeleOp.
        //
        if (passToTeleOp)
        {
            super.driverButtonEvent(button, pressed);
        }
    }   //driverButtonEvent

    /**
     * This method is called when operator gamepad button event is detected.
     *
     * @param button specifies the button that generates the event.
     * @param pressed specifies true if the button is pressed, false otherwise.
     */
    @Override
    public void operatorButtonEvent(FtcGamepad.ButtonType button, boolean pressed)
    {
        boolean passToTeleOp = true;
        //
        // In addition to or instead of the gamepad controls handled by FtcTeleOp, we can add to or override the
        // FtcTeleOp gamepad actions.
        //
        if (traceButtonEvents)
        {
            robot.globalTracer.traceInfo(moduleName, "##### button=" + button + ", pressed=" + pressed);
        }
        robot.dashboard.displayPrintf(15, "Operator: " + button + "=" + (pressed? "pressed": "released"));
        switch (button)
        {
            case A:
            case B:
            case X:
            case Y:
            case LeftBumper:
            case RightBumper:
            case DpadUp:
            case DpadDown:
            case DpadLeft:
            case DpadRight:
            case Back:
            case Start:
            default:
                break;
        }
        //
        // If the button event was not processed by this method, pass it back to TeleOp.
        //
        if (passToTeleOp)
        {
            super.operatorButtonEvent(button, pressed);
        }
    }   //operatorButtonEvent

}   //class FtcTest
