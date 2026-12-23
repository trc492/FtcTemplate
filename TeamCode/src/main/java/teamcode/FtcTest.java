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

import ftclib.driverio.FtcChoiceMenu;
import ftclib.driverio.FtcDashboard;
import ftclib.driverio.FtcGamepad;
import ftclib.driverio.FtcMenu;
import ftclib.driverio.FtcValueMenu;
import ftclib.vision.FtcVisionManager.VisionJob;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.Shooter;
import teamcode.subsystems.TuneHelper;
import teamcode.vision.Vision;
import trclib.command.CmdDriveMotorsTest;
import trclib.command.CmdDriveSpeedTest;
import trclib.command.CmdTimedDrive;
import trclib.drivebase.TrcDriveBase.MotorIndex;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcRobot;
import trclib.subsystem.TrcShootSequencer;
import trclib.subsystem.TrcShooter.AimInfo;
import trclib.subsystem.TrcSubsystem;
import trclib.timer.TrcElapsedTimer;
import trclib.vision.TrcVision;

/**
 * This class contains the Test Mode program. It extends FtcTeleOp so that we can teleop control the robot for
 * testing purposes. It provides numerous tests for diagnosing problems with the robot. It also provides tools
 * for tuning and calibration.
 */
@TeleOp(name="FtcTest", group="Ftc3543")
public class FtcTest extends FtcTeleOp
{
    private final String moduleName = getClass().getSimpleName();
    // Tune Shoot Table: elements to shoot per A press and the shoot timeout in seconds.
    private static final int TUNE_SHOOT_ELEMENTS = 3;
    private static final double TUNE_SHOOT_TIMEOUT = 5.0;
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
        TuneShootTable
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
            testMenu = new FtcChoiceMenu<>("Tests:");
            // Value menus are created after their child menu so they can be linked as they are created.
            timedDriveTimeMenu = new FtcValueMenu("Drive time:", 0.0, 30.0, 1.0, 5.0, " %.0f sec");
            timedDrivePowerMenu = new FtcValueMenu("Drive power:", -1.0, 1.0, 0.1, 0.5, " %.1f")
                .setChildMenu(timedDriveTimeMenu);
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
            testMenu.addChoice("Tune Shoot Table", Test.TuneShootTable, false);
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
    private TrcCommand testCommand = null;
    // Vision.
    private boolean runVisionTest = true;
    private Vision.GameElementType gameElementFilter = null;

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
        robot.globalTracer.traceInfo(moduleName, "TestChoices: " + testChoices);

        switch (testChoices.test)
        {
            case DriveSpeedTest:
                if (robot.robotBase != null)
                {
                    // Drive the robot with the gamepad: it measures max velocity, acceleration, deceleration and
                    // turn rate.
                    testCommand = new CmdDriveSpeedTest(moduleName + ".testCommand", robot.robotBase.driveBase);
                    testCommand.start();
                }
                break;

            case DriveMotorsTest:
                if (robot.robotBase != null)
                {
                    testCommand = new CmdDriveMotorsTest(
                        moduleName + ".testCommand", robot.robotBase.driveBase, robot.robotBase.driveMotors, 5.0, 0.5);
                    testCommand.start();
                }
                break;

            case XTimedDrive:
            case YTimedDrive:
                if (robot.robotBase != null &&
                    (testChoices.test == Test.XTimedDrive || robot.robotBase.driveBase.supportsHolonomicDrive()))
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
                        moduleName + ".testCommand", robot.robotBase.driveBase, 0.0, testChoices.timedDriveTime,
                        xPower, yPower, 0.0);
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
                        if (robot.vision.hasVisionJob(null, job))
                        {
                            robot.vision.setVisionJobEnabled(null, job, true);
                        }
                    }
                    robot.vision.setCameraStreamEnabled(true);
                }
                break;

            case TuneShootTable:
                if (robot.shooterSubsystem != null)
                {
                    // Tracking would override the Dashboard values.
                    robot.shooterSubsystem.disableTargetTracking();
                    // The turret is aimed by hand while tuning (the table has no pan angle), so release its hold.
                    if (robot.shooter.panMotor != null)
                    {
                        robot.shooter.panMotor.cancel();
                    }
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
        // The testCommand, if any, runs itself once started (TrcCommand).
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

                    if (robot.vision.isVisionJobEnabled(null, VisionJob.AprilTag))
                    {
                        displayTarget(lineNum++, "AprilTag", robot.vision.detectAnySingleAprilTag(null, null));
                        if (RobotParams.Game.aprilTagClusters.length > 0)
                        {
                            displayTarget(lineNum++, "Cluster", robot.vision.detectAnyAprilTagCluster(null, null));
                        }
                    }

                    if (robot.vision.isVisionJobEnabled(null, VisionJob.GameElement))
                    {
                        displayTarget(
                            lineNum++, "GameElement(" + (gameElementFilter != null? gameElementFilter: "any") + ")",
                            robot.vision.detectGameElement(null, null, gameElementFilter));
                    }
                }
                break;

            default:
                break;

            case TuneShootTable:
                if (robot.shooterSubsystem != null && slowPeriodicLoop)
                {
                    // Show the distance to the target, which is the shoot table's lookup key.
                    TrcPose2D targetPose = robot.shooterSubsystem.getAimer().getShooterToTargetPose(
                        Dashboard.SubsystemShooter.aimByVision);
                    if (targetPose != null)
                    {
                        Dashboard.TuneShootTable.targetDistance = Math.hypot(targetPose.x, targetPose.y);
                    }
                    robot.dashboard.displayPrintf(
                        lineNum++, "TargetDistance: %.1f in", Dashboard.TuneShootTable.targetDistance);
                }
                break;
        }
        //
        // Call super.runPeriodic only if you need TeleOp control of the robot for some tests.
        //
        if (testChoices.test == Test.SubsystemsTest || testChoices.test == Test.TuneSubsystem ||
            testChoices.test == Test.TuneShootTable || testChoices.test == Test.VisionTest ||
            testChoices.test == Test.DriveSpeedTest)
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
     * This method shows a detected target on one Dashboard line: its label, its distance from the camera in inches
     * and its bearing from the robot center in degrees (NaN if the target doesn't provide it). The full target info
     * goes to the trace log.
     *
     * @param lineNum specifies the Dashboard line number.
     * @param name specifies the detection name shown before the target.
     * @param target specifies the detected target, null if not found.
     */
    private void displayTarget(int lineNum, String name, TrcVision.TargetInfo target)
    {
        if (target == null)
        {
            robot.dashboard.displayPrintf(lineNum, "%s: Not found.", name);
        }
        else
        {
            Double distance = target.getTargetDistance();
            Double bearing = target.getTargetBearing();
            robot.dashboard.displayPrintf(
                lineNum, "%s: %s dist=%.1f bearing=%.1f", name, target.label,
                distance != null? distance: Double.NaN, bearing != null? bearing: Double.NaN);
            robot.globalTracer.traceInfo(moduleName, "%s: %s", name, target);
        }
    }   //displayTarget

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

        if (testChoices.test == Test.TuneSubsystem && robot.robotDriveBase.isCharacterizationActive())
        {
            // The drive characterization drives the robot by itself: any driver button stops it, whatever tune item
            // the Dashboard shows now.
            if (pressed)
            {
                TrcSubsystem.performTuneAction(TrcSubsystem.TuneAction.Stop, DriveBase.TUNE_CHARACTERIZE_NAME);
            }
            return;
        }

        if (testChoices.test == Test.TuneSubsystem && TuneHelper.CharacterizationItem.isAnyActive())
        {
            // Same for a subsystem's characterization (TuneHelper): any driver button stops it.
            if (pressed)
            {
                TuneHelper.CharacterizationItem.stopActive();
            }
            return;
        }

        switch (button)
        {
            case A:
                if (testChoices.test == Test.TuneShootTable && robot.shooterSubsystem != null)
                {
                    if (pressed)
                    {
                        // The aim finishes once on target, so use the flywheel target to check if it is spinning.
                        if (robot.shooter.getShootMotor1TargetRPM() > 0.0)
                        {
                            if (robot.shooter.shootMotor1.isVelocityOnTarget())
                            {
                                // Shooter is up to speed, shoot.
                                TrcShootSequencer.ShootRequest tuneShootRequest =
                                    new TrcShootSequencer.ShootRequest(
                                        TUNE_SHOOT_ELEMENTS, TUNE_SHOOT_TIMEOUT,
                                        Dashboard.TuneShootTable.useMeteredFeed?
                                            TrcShootSequencer.FeedMode.Metered:
                                            TrcShootSequencer.FeedMode.Continuous);
                                robot.shooterSubsystem.shoot(moduleName, null, tuneShootRequest);
                            }
                            else
                            {
                                robot.globalTracer.traceInfo(moduleName, "Shooter not up to speed yet.");
                            }
                        }
                        else
                        {
                            robot.shooter.aimShooter(moduleName, getTuneShootAimInfo());
                            robot.globalTracer.traceInfo(moduleName, "Shooter is not active, start it up and aim.");
                        }
                    }
                    passToTeleOp = false;
                }
                else if (testChoices.test == Test.VisionTest && robot.vision != null)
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
                if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        // Apply the Dashboard tune parameters and move to the next target (subsystem motors: next
                        // preset; drive base: Dashboard target).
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
                if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        // Apply the Dashboard tune parameters and move to the previous target (subsystem motors:
                        // previous preset; drive base: tune origin).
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
                        if (robot.vision.hasVisionJob(Vision.limelightInfo, nextJob))
                        {
                            robot.vision.setVisionJobEnabled(Vision.limelightInfo, nextJob, true);
                        }
                        robot.globalTracer.traceInfo(
                            moduleName, "Limelight job: " + robot.vision.getLimelightJob());
                    }
                    passToTeleOp = false;
                }
                break;

            case DpadLeft:
                if (testChoices.test == Test.VisionTest && robot.vision != null)
                {
                    if (pressed)
                    {
                        // Cycle the game element to detect: any, then each game element type.
                        Vision.GameElementType[] types = Vision.GameElementType.values();
                        int index = gameElementFilter == null? 0: gameElementFilter.ordinal() + 1;
                        gameElementFilter = index < types.length? types[index]: null;
                        robot.globalTracer.traceInfo(
                            moduleName, "Game element: " + (gameElementFilter != null? gameElementFilter: "any"));
                    }
                    passToTeleOp = false;
                }
                break;

            case DpadRight:
                if (testChoices.test == Test.VisionTest && robot.vision != null)
                {
                    if (pressed)
                    {
                        // Step the color blob video output of the active webcam (input frame, color space converted
                        // frame, color threshold masks, ...) to tune the color thresholds. The output shows only with
                        // Preferences.streamWebcamToDashboard set.
                        robot.vision.setNextColorBlobVideoOutput();
                    }
                    passToTeleOp = false;
                }
                break;

            case Back:
                if (testChoices.test == Test.TuneSubsystem)
                {
                    if (pressed)
                    {
                        // Stop the tune item that was last loaded or moved (the one running), not the one the Dashboard
                        // shows now: the name may have been changed while it was moving.
                        String tuneItemName = TrcSubsystem.getTuneItemName();
                        TrcSubsystem.performTuneAction(TrcSubsystem.TuneAction.Stop, tuneItemName);
                        robot.globalTracer.traceInfo(moduleName, ">>>>> Tune Stop: " + tuneItemName);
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
                else if (testChoices.test == Test.TuneShootTable && robot.shooterSubsystem != null)
                {
                    if (pressed)
                    {
                        if (!driverAltFunc)
                        {
                            // Apply the Dashboard flywheel velocity and tilt angle and spin up to aim.
                            robot.shooter.aimShooter(moduleName, getTuneShootAimInfo());
                        }
                        else
                        {
                            // Shut down the shooter.
                            robot.shooterSubsystem.cancelShootAction();
                            robot.shooter.cancel(moduleName);
                        }
                    }
                    passToTeleOp = false;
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
     * This method creates the aim info from the Tune Shoot Table Dashboard values. The pan angle is left out because
     * the turret is aimed by hand while tuning. Flywheel 2 gets its own velocity only if it is not a follower.
     *
     * @return aim info for the shooter.
     */
    private AimInfo getTuneShootAimInfo()
    {
        return new AimInfo(
            Dashboard.TuneShootTable.shootMotor1Velocity,
            Shooter.hasIndependentShootMotor2()? Dashboard.TuneShootTable.shootMotor2Velocity: null,
            null,
            robot.shooter.tiltMotor != null? Dashboard.TuneShootTable.tiltAngle: null);
    }   //getTuneShootAimInfo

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
