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

import android.annotation.SuppressLint;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.config.Config;

import java.util.Arrays;

import ftclib.vision.FtcVisionManager.GameElementMethod;
import ftclib.vision.FtcVisionManager.VisionJob;
import teamcode.subsystems.DriveBase;
import teamcode.subsystems.DriveBase.RobotType;
import trclib.pathdrive.TrcPose2D;
import trclib.pathdrive.TrcPose3D;

/**
 * This class contains robot constants and parameters.
 */
public class RobotParams
{
    /**
     * This class contains robot preferences. It enables/disables various robot features. This is especially useful
     * during robot development where some subsystems may not be available or ready yet. By disabling unavailable
     * subsystems, one can test the rest of the robot without the fear of code crashing when some subsystems are not
     * found.
     */
    @Config
    public static class Preferences
    {
        // Global config
        public static RobotType robotType                       = RobotType.MecanumRobot;
        public static boolean inCompetition                     = false;
        public static boolean useTraceLog                       = true;
        public static boolean useLoopPerformanceMonitor         = true;
        public static boolean useBatteryMonitor                 = false;
        // Driver feedback
        // Status Update: Dashboard Update may affect robot loop time, don't do it when in competition.
        public static boolean updateDashboard                   = !inCompetition;   // Start up default value.
        public static boolean useLED                            = false;
        public static boolean useRumble                         = false;
        // Vision
        public static boolean useVision                         = false;
        public static boolean debugVision                       = false;
        public static boolean showVisionStatus                  = !inCompetition && debugVision;
        public static boolean visionLocalizationEnabled         = false;
        public static boolean useLimelightVision                = false;
        public static boolean useCameraStreamProcessor          = !inCompetition && debugVision;
        public static boolean useWebCam                         = false;
        public static boolean lockWebcamFocus                   = false;
        public static boolean useManualExposure                 = false;
        public static boolean useSolvePnp                       = false;
        // Vision view for both HDMI and Dashboard, vision stat for HDMI.
        public static boolean showVisionView                    = !inCompetition && debugVision;
        public static boolean showVisionStat                    = !inCompetition && debugVision;
        public static boolean streamWebcamToDashboard           = !inCompetition && debugVision;
        // Vision jobs of each camera: AprilTag (single AprilTags and AprilTag clusters) and GameElement. Any
        // combination is allowed: a camera can have both jobs and several cameras can share a job (e.g. front and back
        // AprilTag webcams). A camera without jobs is not used. Webcams detect game elements by color blob; the
        // Limelight uses limelightGameElementMethod. A Limelight with both jobs switches pipelines between them,
        // which costs a few frames. These are final: not tunable from Dashboard.
        public static final VisionJob[] limelightJobs           = {VisionJob.GameElement};
        public static final GameElementMethod limelightGameElementMethod = GameElementMethod.Python;
        public static final VisionJob[] webcam1Jobs             = {VisionJob.AprilTag};
        public static final VisionJob[] webcam2Jobs             = {};
        // Subsystem Switches
        public static boolean useSubsystems                     = true;
        // Drive Base Subsystem
        public static boolean useDriveBase                      = false;
        public static boolean debugDriveBase                    = false;
        public static boolean showDriveBaseStatus               = !inCompetition && debugDriveBase;
        public static boolean showDrivePid                      = false;
        public static boolean showDriveBaseGraph                = false;
        public static boolean tuneDriveBase                     = false;
        // goBILDA Pinpoint odometry only: check the Pinpoint heading against the Control Hub IMU, log drift, and
        // optionally correct it.
        public static boolean usePinpointHeadingCheck           = true;
        public static boolean correctPinpointHeading            = false;
        // Arm a OneShot vision relocalization when the Pinpoint heading drifts or the Pinpoint resets.
        public static boolean relocalizeOnPinpointFault         = true;
        // Other Subsystems
        // Auto Tasks
    }   //class Preferences

    /**
     * This class contains Robot parameters.
     */
    public static class Robot
    {
        @SuppressLint("SdCardPath")
        public static final String teamFolderPath               = "/sdcard/FIRST/ftc3543";
        public static final String logFolderPath                = teamFolderPath + "/tracelogs";
        public static final String purePursuitPathFile1         = teamFolderPath + "/PurePursuitPath1.csv";
        public static final String purePursuitPathFile2         = teamFolderPath + "/PurePursuitPath2.csv";
        public static final String steerZeroCalFile             = teamFolderPath + "/SteerZeroCalibration.txt";
        private static final double[] robotDimensions           = getRobotDimensions();
        public static final double robotLength                  = robotDimensions[0];   // in inches
        public static final double robotWidth                   = robotDimensions[1];   // in inches

        /**
         * This method is called to fetch the selected robot length and width. They are needed before the robot base
         * is created, so they come from the robot info constants of the selected robot type.
         *
         * @return selected robot length and width.
         */
        private static double[] getRobotDimensions()
        {
            double[] dimensions;

            switch (Preferences.robotType)
            {
                case SwerveRobot:
                    dimensions = new double[]
                        {DriveBase.SwerveRobotInfo.ROBOT_LENGTH, DriveBase.SwerveRobotInfo.ROBOT_WIDTH};
                    break;

                case MecanumRobot:
                    dimensions = new double[]
                        {DriveBase.MecanumRobotInfo.ROBOT_LENGTH, DriveBase.MecanumRobotInfo.ROBOT_WIDTH};
                    break;

                case DifferentialRobot:
                    dimensions = new double[]
                        {DriveBase.DifferentialRobotInfo.ROBOT_LENGTH, DriveBase.DifferentialRobotInfo.ROBOT_WIDTH};
                    break;

                case VisionOnly:
                default:
                    dimensions = new double[] {0.0, 0.0};
                    break;
            }

            return dimensions;
        }   //getRobotDimensions
    }   //class Robot

    /**
     * This class contains season specific game element information.
     */
    public static class Game
    {
        //
        // Game elapsed times.
        //
        public static final double AUTO_PERIOD                  = 30.0;     // 30 seconds auto period
        public static final double TELEOP_PERIOD                = 120.0;    // 2 minutes teleop period
        public static final double PARKING_TIME                 = 10.0;
        public static final double ENDGAME_THRESHOLD            = TELEOP_PERIOD - PARKING_TIME;
        //
        // AprilTag locations. Vision computes the robot field pose from the field pose of the detected single
        // AprilTag (by ID) or AprilTag cluster (by name). A season may have single AprilTags, clusters or both. Fill
        // in the season's values (the values below are samples). The field pose pitch and roll are the tag's
        // mounting angles (0 for a vertical tag), used to reject mirror image pose solutions.
        //
        public static class AprilTagPose
        {
            public final int id;
            public final TrcPose3D fieldPose;

            /**
             * Constructor: Creates an instance of the object.
             *
             * @param id specifies the AprilTag ID.
             * @param fieldPose specifies the AprilTag field pose.
             */
            public AprilTagPose(int id, TrcPose3D fieldPose)
            {
                this.id = id;
                this.fieldPose = fieldPose;
            }   //AprilTagPose

            /**
             * This method returns the string form of the object.
             *
             * @return string form of the object.
             */
            @NonNull
            @Override
            public String toString()
            {
                return "id=" + id + ", pose=" + fieldPose;
            }   //toString
        }   //class AprilTagPose

        public static class AprilTagCluster
        {
            public final String name;
            public final TrcPose3D fieldPose;
            public final int[] aprilTagIds;

            /**
             * Constructor: Creates an instance of the object.
             *
             * @param name specifies the cluster name.
             * @param fieldPose specifies the cluster field pose.
             * @param aprilTagIds specifies the IDs of the AprilTags in the cluster.
             */
            public AprilTagCluster(String name, TrcPose3D fieldPose, int... aprilTagIds)
            {
                this.name = name;
                this.fieldPose = fieldPose;
                this.aprilTagIds = aprilTagIds;
            }   //AprilTagCluster

            /**
             * This method returns the string form of the object.
             *
             * @return string form of the object.
             */
            @NonNull
            @Override
            public String toString()
            {
                return "name=" + name + ", pose=" + fieldPose + ", aprilTagIds=" + Arrays.toString(aprilTagIds);
            }   //toString
        }   //class AprilTagCluster

        public static final int BLUE_APRILTAG_ID                = 20;
        public static final int RED_APRILTAG_ID                 = 24;
        public static final AprilTagPose[] aprilTagPoses        =
        {
            new AprilTagPose(BLUE_APRILTAG_ID, new TrcPose3D(0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
            new AprilTagPose(RED_APRILTAG_ID, new TrcPose3D(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
        };
        public static final AprilTagCluster[] aprilTagClusters  = {};
        // What vision localization looks for: single AprilTags (null for any) or AprilTag clusters (null for any).
        public static final boolean LOCALIZE_ON_CLUSTERS        = false;
        public static final int[] localizationAprilTagIds       = null;
        public static final String[] localizationClusterNames   = null;

        /**
         * This method returns the field pose of the single AprilTag with the given ID.
         *
         * @param aprilTagId specifies the AprilTag ID.
         * @return AprilTag field pose, null if not found.
         */
        public static TrcPose3D getAprilTagFieldPose(int aprilTagId)
        {
            TrcPose3D fieldPose = null;

            for (AprilTagPose aprilTagPose: aprilTagPoses)
            {
                if (aprilTagPose.id == aprilTagId)
                {
                    fieldPose = aprilTagPose.fieldPose;
                    break;
                }
            }

            return fieldPose;
        }   //getAprilTagFieldPose

        /**
         * This method returns the field pose of the AprilTag cluster with the given name.
         *
         * @param clusterName specifies the cluster name.
         * @return cluster field pose, null if not found.
         */
        public static TrcPose3D getAprilTagClusterFieldPose(String clusterName)
        {
            TrcPose3D fieldPose = null;

            for (AprilTagCluster cluster: aprilTagClusters)
            {
                if (cluster.name.equals(clusterName))
                {
                    fieldPose = cluster.fieldPose;
                    break;
                }
            }

            return fieldPose;
        }   //getAprilTagClusterFieldPose
        //
        // Robot starting locations.
        //
        public static final double STARTPOS_X                       = 1.5 * Field.fullTileInches;
        public static final double STARTPOS_Y                       = Field.halfFieldInches - Robot.robotLength/2.0;
        public static final TrcPose2D STARTPOSE_BLUE_LEFT           = new TrcPose2D(STARTPOS_X, STARTPOS_Y, 180.0);
        public static final TrcPose2D STARTPOSE_BLUE_RIGHT          = new TrcPose2D(-STARTPOS_X, STARTPOS_Y, 180.0);
        //
        // Corner relocalization poses: robot pushed square into an alliance-wall corner, back against the alliance
        // wall, facing the field (heading 180). Left/right are from the Blue driver's perspective.
        //
        public static final double CORNER_RELOCALIZE_HEADING        = 180.0;
        public static final TrcPose2D CORNER_POSE_BLUE_LEFT         = new TrcPose2D(
            Field.halfFieldInches - Robot.robotWidth/2.0, Field.halfFieldInches - Robot.robotLength/2.0,
            CORNER_RELOCALIZE_HEADING);
        public static final TrcPose2D CORNER_POSE_BLUE_RIGHT        = new TrcPose2D(
            -Field.halfFieldInches + Robot.robotWidth/2.0, Field.halfFieldInches - Robot.robotLength/2.0,
            CORNER_RELOCALIZE_HEADING);
        //
        // Game element locations.
        //
    }   //class Game

    /**
     * This class contains field dimension constants. Generally, these should not be changed.
     */
    public static class Field
    {
        public static final double fullFieldInches              = 141.24;
        public static final double halfFieldInches              = fullFieldInches/2.0;
        public static final double fullTileInches               = fullFieldInches/6.0;
        public static final boolean mirroredField               = true;
    }   //class Field

    /**
     * This class contains Gobilda motor parameters.
     */
    public static class MotorSpec
    {
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-71-2-1-ratio-24mm-length-8mm-rex-shaft-84-rpm-3-3-5v-encoder/
        public static final double GOBILDA_84_ENC_PPR           =
            (((1.0+46.0/17.0)*(1.0+46.0/17.0)*(1.0+46.0/11.0))*28.0);
        public static final double GOBILDA_84_MAX_RPM           = 84.0;
        public static final double GOBILDA_84_MAX_VEL_PPS       = GOBILDA_84_ENC_PPR*GOBILDA_84_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-26-9-1-ratio-24mm-length-8mm-rex-shaft-223-rpm-3-3-5v-encoder/
        public static final double GOBILDA_223_ENC_PPR          = (((1.0+46.0/11.0)*(1.0+46.0/11.0))*28.0);
        public static final double GOBILDA_223_MAX_RPM          = 223.0;
        public static final double GOBILA_223_MAX_VEL_PPS       = GOBILDA_223_ENC_PPR*GOBILDA_223_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-19-2-1-ratio-24mm-length-8mm-rex-shaft-312-rpm-3-3-5v-encoder/
        public static final double GOBILDA_312_ENC_PPR          = (((1.0+46.0/17.0)*(1.0+46.0/11.0))*28.0);
        public static final double GOBILDA_312_MAX_RPM          = 312.0;
        public static final double GOBILA_312_MAX_VEL_PPS       = GOBILDA_312_ENC_PPR*GOBILDA_312_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-13-7-1-ratio-24mm-length-8mm-rex-shaft-435-rpm-3-3-5v-encoder/
        public static final double GOBILDA_435_ENC_PPR          = (((1.0+46.0/17.0)*(1.0+46.0/17.0))*28.0);
        public static final double GOBILDA_435_MAX_RPM          = 435.0;
        public static final double GOBILDA_435_MAX_VEL_PPS      = GOBILDA_435_ENC_PPR*GOBILDA_435_MAX_RPM/60.0;
        //https://www.gobilda.com/5203-series-yellow-jacket-planetary-gear-motor-5-2-1-ratio-24mm-length-8mm-rex-shaft-1150-rpm-3-3-5v-encoder/
        public static final double GOBILDA_1150_ENC_PPR         = ((1.0+(46.0/11.0))*28.0);
        public static final double GOBILDA_1150_MAX_RPM         = 1150.0;
        public static final double GOBILDA_1150_MAX_VEL_PPS     = GOBILDA_1150_ENC_PPR*GOBILDA_1150_MAX_RPM/60.0;
        //https://www.gobilda.com/5000-series-12vdc-motor/
        public static final double GOBILDA_5000_ENC_PPR         = 28.0;
        public static final double GOBILDA_5000_MAX_RPM         = 5800.0;
        public static final double GOBILDA_5000_MAX_VEL_PPS     = GOBILDA_5000_ENC_PPR*GOBILDA_5000_MAX_RPM/60.0;
        //https://www.revrobotics.com/rev-41-1300/
        public static final double REV_COREHEX_ENC_PPR          = 288.0;
        public static final double REV_COREHEX_MAX_RPM          = 125.0;
        public static final double REV_COREHEX_MAX_VEL_PPS      = REV_COREHEX_ENC_PPR*REV_COREHEX_MAX_RPM/60.0;
    }   //class MotorSpec

}   //class RobotParams
