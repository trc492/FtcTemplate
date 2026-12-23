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

import com.acmerobotics.dashboard.config.Config;

import teamcode.subsystems.Shooter;
import teamcode.vision.Vision;
import trclib.controller.TrcPidController;
import trclib.dataprocessor.TrcLookupTable;
import trclib.drivebase.TrcDriveBase;
import trclib.driverio.TrcGameController;
import trclib.vision.TrcOpenCvColorBlobPipeline;

/**
 * This class creates the robot object that consists of sensors, indicators, drive base and all the subsystems.
 */
public class Dashboard
{
    // Dashboard graph keys for tuning (see TrcSubsystem tuning).
    public static final String TUNE_TARGET = "TuneTarget";
    public static final String TUNE_INPUT = "TuneInput";
    public static final String INPUT_RANGE_LOW = "InputRangeLow";

    @Config
    public static class DashboardParams
    {
        public static boolean updateDashboardEnabled = RobotParams.Preferences.updateDashboard;
        public static Robot.Alliance alliance = Robot.Alliance.Blue;
        public static FtcAuto.AutoChoices autoChoices = FtcAuto.autoChoices;
    }   //class DashboardParams

    @Config
    public static class SubsystemDrivebase
    {
        public static TrcDriveBase.BaseParams driveBaseParams = RobotParams.Robot.baseParams;
        public static TrcGameController.DriveMode driveMode = TrcGameController.DriveMode.Arcade;
        public static TrcDriveBase.DriveOrientation driveOrientation  = TrcDriveBase.DriveOrientation.Robot;
        public static double driveSlowScale = 0.3;
        public static double driveNormalScale = 1.0;
        public static double turnSlowScale = 0.3;
        public static double turnNormalScale = 0.5;
    }   //class SubsystemDrivebase

    @Config
    public static class SubsystemVision
    {
        public static TrcOpenCvColorBlobPipeline.PipelineParams colorBlobVision = Vision.colorBlobPipelineParams;
    }   //class SubsystemVision

    @Config
    public static class TuneSubsystem
    {
        public static String subsystemName = "";
        public static TrcPidController.PidCoefficients pidCoeffs =
            new TrcPidController.PidCoefficients(0.0, 0.0, 0.0, 0.0, 0.0);
        // Feedforward kS, kV, kA; voltageGain: the gains are in volts (scaled by the battery voltage), not power;
        // staticFrictionRamp: position error range over which kS is phased in past the hold deadband.
        public static TrcPidController.FFCoefficients ffCoeffs = new TrcPidController.FFCoefficients(0.0, 0.0, 0.0);
        public static boolean voltageGain = false;
        public static double staticFrictionRamp = 0.0;
        public static double pidTolerance = 0.0;
        public static boolean useSoftwarePid = false;
        public static double gravityPower = 0.0;
        // Motion profile (TrcTrapezoidProfile, profileMaxVel 0 for none): max velocity, acceleration and deceleration
        // in the positive direction, then in the negative direction (decreasing position).
        public static double profileMaxVel = 0.0;
        public static double profileMaxAccel = 0.0;
        public static double profileMaxDecel = 0.0;
        public static double profileNegMaxVel = 0.0;
        public static double profileNegMaxAccel = 0.0;
        public static double profileNegMaxDecel = 0.0;
        public static double target = 0.0;
    }   //class TuneSubsystem

    @Config
    public static class DriveCharacterization
    {
        // The clear test area: the robot starts with its back against one end (e.g. a wall), centered on the width,
        // facing down the length. The length is the longer side.
        public static double testAreaLength = 0.0;          //in inches
        public static double testAreaWidth = 0.0;           //in inches
        public static double wheelPosScale = 0.0;           //in inches per encoder count, 0 if motors report inches
        public static double minBatteryVoltage = 12.0;      //in volts, resting voltage at which batteries are swapped
    }   //class DriveCharacterization

    @Config
    public static class SubsystemShooter
    {
        // Shoot table interpolation, shooting on the move, aiming by vision (else odometry), the AutoShoot aim
        // timeout, bang-bang flywheel recovery after a shot, and metered feed (one element at a time, else
        // continuous).
        public static TrcLookupTable.Interpolation interpolation = TrcLookupTable.Interpolation.LinearInterpolation;
        public static boolean useSOTM = true;
        public static boolean aimByVision = false;
        public static double autoShootAimTimeout = 1.5;     //in seconds
        public static boolean useBangBang = true;
        public static boolean useMeteredFeed = true;
    }   //class SubsystemShooter

    @Config
    public static class TuneShootTable
    {
        // FtcTest Tune Shoot Table: targetDistance is shown (from the aimer), the rest is set for the test shots.
        public static double targetDistance = 0.0;          //in inches
        public static double shootMotor1Velocity = Shooter.ShootMotorParams.DEF_VEL;   //in RPM
        public static double shootMotor2Velocity = Shooter.ShootMotorParams.DEF_VEL;   //in RPM, independent motor 2
        public static double tiltAngle = Shooter.TiltMotorParams.MIN_POS;              //in degrees
        public static boolean useMeteredFeed = false;       //true to test with the metered feed
    }   //class TuneShootTable
}   //class Dashboard
