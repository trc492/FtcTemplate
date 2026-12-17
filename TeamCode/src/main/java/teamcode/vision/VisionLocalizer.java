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

package teamcode.vision;

import java.util.function.BooleanSupplier;
import java.util.function.Function;

import ftclib.sensor.FtcPinpointOdometry;
import teamcode.Robot;
import teamcode.RobotParams;
import trclib.dataprocessor.TrcUtil;
import trclib.pathdrive.TrcPose2D;
import trclib.vision.TrcVision;
import trclib.vision.TrcVisionLocalizer;

/**
 * This class implements a Vision Localizer. It supports robot vision localization while it is moving. The generic
 * part is TrcVisionLocalizer, this class supplies the vision source and the odometry fault source. If the camera is
 * on a mechanism that moves relative to the robot (e.g. turret), the subsystem of that mechanism sets the robot pose
 * converter and the camera still check (setRobotPoseConverter, setCameraStillCheck).
 */
public class VisionLocalizer
{
    private final String moduleName = getClass().getSimpleName();

    private final Robot robot;
    private final TrcVisionLocalizer trcVisionLocalizer;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object for accessing drive base odometry and vision.
     */
    public VisionLocalizer(Robot robot)
    {
        this.robot = robot;
        TrcVisionLocalizer.Params params = new TrcVisionLocalizer.Params()
            .setVisionPoseSource(this::getVisionPose)
            // Only use vision poses that stay consistent, e.g. not while the robot is carried during setup.
            .setStabilityCheck();
        // Watch the Pinpoint for heading drift or reset and relocalize by vision when it happens.
        if (RobotParams.Preferences.relocalizeOnPinpointFault &&
            robot.robotBase.robotInfo.absoluteOdometry instanceof FtcPinpointOdometry)
        {
            FtcPinpointOdometry pinpointOdo = (FtcPinpointOdometry) robot.robotBase.robotInfo.absoluteOdometry;
            params.setFaultRelocalization(
                () -> pinpointOdo.getHeadingDriftCount() + pinpointOdo.getResetCount(), this::isPathFollowing);
        }
        trcVisionLocalizer = new TrcVisionLocalizer(moduleName, robot.robotBase.driveBase, params);
    }   //VisionLocalizer

    /**
     * This method sets the localization mode.
     *
     * @param localizationMode specifies the localization mode.
     * @param positionOnly specifies true to localize robot position only (not heading), false otherwise.
     */
    public void setLocalizationMode(TrcVisionLocalizer.LocalizationMode localizationMode, boolean positionOnly)
    {
        trcVisionLocalizer.setLocalizationMode(localizationMode, positionOnly);
    }   //setLocalizationMode

    /**
     * This method sets the method to convert the vision pose to the robot field pose. The subsystem carrying the
     * camera sets it if the camera is on a mechanism that moves relative to the robot (e.g. turret).
     *
     * @param robotPoseConverter specifies the method to convert the vision pose to the robot field pose.
     */
    public void setRobotPoseConverter(Function<TrcPose2D, TrcPose2D> robotPoseConverter)
    {
        trcVisionLocalizer.setRobotPoseConverter(robotPoseConverter);
    }   //setRobotPoseConverter

    /**
     * This method sets the method to check if the camera is still relative to the robot. The subsystem carrying the
     * camera sets it if the camera is on a mechanism that moves relative to the robot (e.g. turret).
     *
     * @param cameraStillSupplier specifies the method to check if the camera is still relative to the robot.
     */
    public void setCameraStillCheck(BooleanSupplier cameraStillSupplier)
    {
        trcVisionLocalizer.setCameraStillCheck(cameraStillSupplier);
    }   //setCameraStillCheck

    /**
     * This method ends the pre-match Continuous localization when the match starts: it keeps the last stable pose,
     * or switches to OneShot if there was none.
     */
    public void stopContinuousLocalization()
    {
        trcVisionLocalizer.stopContinuousLocalization();
    }   //stopContinuousLocalization

    /**
     * This method runs one localization step from the OpMode's initPeriodic. Periodic tasks only run after Start, so
     * without this, OneShot localization armed during init waits for the first loop after Start.
     */
    public void initPeriodicLocalize()
    {
        trcVisionLocalizer.periodicLocalize();
    }   //initPeriodicLocalize

    /**
     * This method returns the robot field pose from vision: the closest single AprilTag or AprilTag cluster (see
     * RobotParams.Game localization targets) seen by any camera with the AprilTag job. If the camera is on a moving
     * mechanism, it is the camera field pose and the robot pose converter turns it into the robot field pose.
     *
     * @return robot (or camera) field pose from vision, null if none this loop.
     */
    private TrcVisionLocalizer.VisionPose getVisionPose()
    {
        TrcVisionLocalizer.VisionPose visionPose = null;

        if (robot.vision.getLimelightJob() == Vision.VisionJob.AprilTag)
        {
            // For Limelight MegaTag2 localization.
            robot.vision.getLimelightVision().updateRobotHeading(
                TrcUtil.normalizeAngle(-robot.robotBase.driveBase.getFieldPosition().angle));
        }

        TrcVision.TargetInfo aprilTagInfo = RobotParams.Game.LOCALIZE_ON_CLUSTERS?
            robot.vision.detectAprilTag(null, null, RobotParams.Game.localizationClusterNames):
            robot.vision.detectAprilTag(null, null, RobotParams.Game.localizationAprilTagIds);
        if (aprilTagInfo != null)
        {
            if (aprilTagInfo.isPoseSolutionValid())
            {
                visionPose = new TrcVisionLocalizer.VisionPose(
                    aprilTagInfo.label, aprilTagInfo.getRobotPose(), aprilTagInfo.getFrameAge());
            }
            else
            {
                robot.globalTracer.traceWarn(
                    moduleName, "Rejected %s pose solution: targetPose3d=%s",
                    aprilTagInfo.label, aprilTagInfo.getTargetPose3d());
            }
        }

        return visionPose;
    }   //getVisionPose

    /**
     * This method checks if the robot is following a path (Pure Pursuit or PID drive).
     *
     * @return true if following a path, false otherwise.
     */
    private boolean isPathFollowing()
    {
        return robot.robotBase.purePursuitDrive != null && robot.robotBase.purePursuitDrive.isActive() ||
               robot.robotBase.pidDrive != null && robot.robotBase.pidDrive.isActive();
    }   //isPathFollowing

}   //class VisionLocalizer
