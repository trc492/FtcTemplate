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

import ftclib.vision.FtcLimelightVision;
import ftclib.vision.FtcVisionAprilTag;
import ftclib.vision.FtcVisionManager;
import teamcode.Robot;
import teamcode.RobotParams;
import teamcode.indicators.LEDIndicator;
import trclib.pathdrive.TrcPose3D;
import trclib.vision.TrcHomographyMapper;
import trclib.vision.TrcOpenCvColorBlobPipeline;
import trclib.vision.TrcVision;

/**
 * This class implements the season's vision. The camera management, vision jobs and detection are in
 * FtcVisionManager; this class supplies the season's data: camera info, color thresholds, game elements, AprilTag
 * field poses and target sizes, and reacts to detections with the LED indicator.
 * <p>
 * Each camera (Limelight, webcam 1, webcam 2) is given a list of vision jobs in RobotParams.Preferences (AprilTag,
 * GameElement). Webcams detect game elements by color blob; the Limelight uses the game element method set in
 * RobotParams.Preferences (ColorBlob, Python or NeuralNet). Delete what the season doesn't need.
 */
public class Vision extends FtcVisionManager
{
    private static final String moduleName = Vision.class.getSimpleName();

    /**
     * This enum specifies the game elements of this sample and how each game element method recognizes them: the
     * color blob label (webcam EOCV color blob), the Python script input ID (Limelight Python) and the NeuralNet class
     * name (Limelight NeuralNet).
     */
    public enum GameElementType implements FtcVisionManager.GameElement
    {
        Red(LEDIndicator.RED_BLOB, 1, "Red"),
        Blue(LEDIndicator.BLUE_BLOB, 2, "Blue");

        private final String colorBlobLabel;
        private final double pythonInputId;
        private final String neuralNetClassName;

        GameElementType(String colorBlobLabel, double pythonInputId, String neuralNetClassName)
        {
            this.colorBlobLabel = colorBlobLabel;
            this.pythonInputId = pythonInputId;
            this.neuralNetClassName = neuralNetClassName;
        }   //GameElementType

        /**
         * This method returns the label of the color threshold set of the game element (webcam EOCV color blob).
         *
         * @return color blob label.
         */
        @Override
        public String getColorBlobLabel()
        {
            return colorBlobLabel;
        }   //getColorBlobLabel

        /**
         * This method returns the input ID of the game element for the Limelight Python script.
         *
         * @return Python input ID.
         */
        @Override
        public double getPythonInputId()
        {
            return pythonInputId;
        }   //getPythonInputId

        /**
         * This method returns the class name of the game element for the Limelight NeuralNet.
         *
         * @return NeuralNet class name.
         */
        @Override
        public String getNeuralNetClassName()
        {
            return neuralNetClassName;
        }   //getNeuralNetClassName

        /**
         * This method returns the game element of a detected target, by the target label (webcam color blob label
         * or Limelight NeuralNet class name) or by the target ID (Limelight Python input ID).
         *
         * @param target specifies the detected target.
         * @return game element of the target, null if unknown (e.g. Limelight built-in color pipeline).
         */
        public static GameElementType fromTarget(TrcVision.TargetInfo target)
        {
            Object pythonId =
                target instanceof FtcLimelightVision.TargetInfo &&
                ((FtcLimelightVision.TargetInfo) target).resultType == FtcLimelightVision.ResultType.Python?
                    ((FtcLimelightVision.TargetInfo) target).objId: null;

            GameElementType gameElementType = null;

            for (GameElementType type: values())
            {
                if (pythonId instanceof Double && (Double) pythonId == type.pythonInputId ||
                    pythonId == null &&
                    (target.label.equals(type.colorBlobLabel) || target.label.equals(type.neuralNetClassName)))
                {
                    gameElementType = type;
                    break;
                }
            }

            return gameElementType;
        }   //fromTarget
    }   //enum GameElementType

    // Each camera's properties (camera info, mounting pose) are followed by its vision jobs: AprilTag (single
    // AprilTags and AprilTag clusters) and GameElement. A camera's jobs depend on how it is mounted, so change them
    // together with its camera pose. Any combination is allowed: a camera can have both jobs and several cameras can
    // share a job (e.g. front and back AprilTag webcams). A camera without jobs is not used. Webcams detect game
    // elements by color blob; the Limelight uses limelightGameElementMethod. A Limelight with both jobs switches
    // pipelines between them, which costs a few frames. To turn a camera off without changing its jobs, use
    // Preferences.useLimelightVision/useWebCam.
    // Limelight camera properties
    public static final TrcVision.CameraInfo limelightInfo = new TrcVision.CameraInfo()
        .setCameraInfo("Limelight3a", 640, 480)
        .setCameraFOV(54.505, 42.239)
        .setCameraPose(0.0, 0.0, 16.361, 18.0, 0.0, 0.0);
    public static final VisionJob[] limelightJobs = {VisionJob.GameElement};
    public static final GameElementMethod limelightGameElementMethod = GameElementMethod.Python;
    // Webcam 1 property
    public static final TrcVision.CameraInfo webcam1Info = new TrcVision.CameraInfo()
        .setCameraInfo("Webcam 1", 640, 480)
        .setCameraPose(5.5, 4.25, 10.608, -32.362413299, 1.689555090, -1.070390452);
    public static final VisionJob[] webcam1Jobs = {VisionJob.AprilTag};
    // Webcam 2 properties
    public static final TrcVision.CameraInfo webcam2Info = new TrcVision.CameraInfo()
        .setCameraInfo("Webcam 2", 640, 480)
        .setCameraPose(2.0, 0.0, 9.75, 15.0, 0.0, 0.0)
        .setHomographyParams(
            new TrcHomographyMapper.Rectangle(
                0.0, 120.0,                     // Camera Top Left
                639.0, 120.0,                   // Camera Top Right
                0.0, 479.0,                     // Camera Bottom Left
                639.0, 479.0),                  // Camera Bottom Right
            new TrcHomographyMapper.Rectangle(
                48.0 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, 12.5626,     // World Top Left
                44.75 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, -11.4375,   // World Top Right
                21.0 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, 2.5625,      // World Bottom Left
                21.0 - RobotParams.Robot.baseParams.robotLength/2.0 - 2.0, -2.5626));   // World Bottom Right
    public static final VisionJob[] webcam2Jobs = {};
    // Fixed focus length for the webcams (camera specific units, see the focus trace for the range), used if
    // Preferences.lockWebcamFocus is true.
    public static final double WEBCAM_FOCUS_LENGTH = 0.0;
    // Manual exposure for the webcams, used if Preferences.useManualExposure is true. Starting values, tune them with
    // the ranges in the exposure trace.
    public static final long WEBCAM_EXPOSURE = 6000;    // in usec
    public static final int WEBCAM_GAIN = 250;

    // Warning: EOCV converts camera stream to RGBA whereas Desktop OpenCV converts it to BGRA. Therefore, the correct
    // color conversion must be RGBA (or RGB) to whatever color space you want to convert.
    // HSV Color Space.
    private static final TrcOpenCvColorBlobPipeline.ColorConversion colorConversion =
        TrcOpenCvColorBlobPipeline.ColorConversion.RGBToHSV;
    // Red wraps around the ends of the HSV hue range (0 to 180 in OpenCV), so it needs two threshold ranges: one at
    // each end. Both are added under the same name: the pipeline combines (OR) them into one mask, so a red blob is
    // detected as one even if its hue spans both ends, and they are enabled/disabled together.
    private static final double[] red1ThresholdsLow = {0.0, 80.0, 60.0};
    private static final double[] red1ThresholdsHigh = {20.0, 255.0, 255.0};
    private static final double[] red2ThresholdsLow = {160.0, 50.0, 100.0};
    private static final double[] red2ThresholdsHigh = {180.0, 255.0, 255.0};
    private static final double[] blueThresholdsLow = {100.0, 100.0, 100.0};
    private static final double[] blueThresholdsHigh = {140.0, 255.0, 255.0};

    public static final TrcOpenCvColorBlobPipeline.FilterContourParams colorBlobFilterParams =
        new TrcOpenCvColorBlobPipeline.FilterContourParams()
            .setMinArea(500.0)
            .setMinPerimeter(100.0)
            .setWidthRange(10.0, 1000.0)
            .setHeightRange(10.0, 1000.0)
            .setSolidityRange(0.0, 100.0)
            .setVerticesRange(0.0, 1000.0)
            .setAspectRatioRange(0.5, 2.5);
    // Game element size, for SolvePnp and for the target distance when the target known width is used.
    private static final double GAME_ELEMENT_WIDTH = 3.6;   // in inches
    private static final double GAME_ELEMENT_HEIGHT = 3.6;  // in inches
    // Create the pipeline parameters for the color blobs here so that Dashboard can access them.
    public static final TrcOpenCvColorBlobPipeline.PipelineParams colorBlobPipelineParams =
        new TrcOpenCvColorBlobPipeline.PipelineParams()
            .setAnnotation(false, false)
            .setColorConversion(colorConversion)
            .addColorThresholds(LEDIndicator.RED_BLOB, true, red1ThresholdsLow, red1ThresholdsHigh)
            .addColorThresholds(LEDIndicator.RED_BLOB, true, red2ThresholdsLow, red2ThresholdsHigh)
            .addColorThresholds(LEDIndicator.BLUE_BLOB, true, blueThresholdsLow, blueThresholdsHigh)
            .buildColorThresholdSets()
            .setFilterContourParams(true, colorBlobFilterParams);

    private final Robot robot;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object.
     */
    public Vision(Robot robot)
    {
        super(moduleName, createParams(robot));
        this.robot = robot;

        if (RobotParams.Preferences.showVisionStatus)
        {
            enableStatusUpdate(8);
        }
    }   //Vision

    /**
     * This method creates the vision parameters from the robot's cameras and the RobotParams preferences.
     *
     * @param robot specifies the robot object.
     * @return vision parameters.
     */
    private static Params createParams(Robot robot)
    {
        Params params = new Params()
            .setAprilTagFieldPose(Vision::getAprilTagFieldPose)
            .setColorBlobParams(colorBlobPipelineParams)
            .setTargetCallbacks(Vision::getTargetKnownWidth, Vision::getTargetGroundOffset)
            .setViewOptions(RobotParams.Preferences.showVisionView, RobotParams.Preferences.showVisionStat)
            .setStreamOptions(
                RobotParams.Preferences.useCameraStreamProcessor, RobotParams.Preferences.streamWebcamToDashboard)
            .setWebcamFocus(RobotParams.Preferences.lockWebcamFocus? WEBCAM_FOCUS_LENGTH: null)
            .setWebcamExposure(
                RobotParams.Preferences.useManualExposure? WEBCAM_EXPOSURE: null,
                RobotParams.Preferences.useManualExposure? WEBCAM_GAIN: null);

        if (RobotParams.Preferences.useSolvePnp)
        {
            params.setSolvePnp(GAME_ELEMENT_WIDTH, GAME_ELEMENT_HEIGHT);
        }

        for (TrcVision.CameraInfo camInfo: robot.robotInfo.camInfos)
        {
            if (camInfo == limelightInfo && RobotParams.Preferences.useLimelightVision)
            {
                params.setLimelight(camInfo, limelightGameElementMethod, limelightJobs);
            }
            else if (camInfo == webcam1Info && RobotParams.Preferences.useWebCam)
            {
                params.addWebcam(camInfo, webcam1Jobs);
            }
            else if (camInfo == webcam2Info && RobotParams.Preferences.useWebCam)
            {
                params.addWebcam(camInfo, webcam2Jobs);
            }
        }

        return params;
    }   //createParams

    /**
     * This method is called when a detect call finds a target. It shows the detection on the LED indicator.
     *
     * @param job specifies the vision job of the detection.
     * @param target specifies the detected target.
     */
    @Override
    protected void onTargetDetected(VisionJob job, TrcVision.TargetInfo target)
    {
        if (robot.ledIndicator != null)
        {
            if (job == VisionJob.AprilTag)
            {
                robot.ledIndicator.setStatusPattern(LEDIndicator.APRILTAG_FOUND, true);
            }
            else
            {
                // Limelight targets are labeled by Python ID or NeuralNet class name, not by LED pattern name.
                GameElementType gameElementType = GameElementType.fromTarget(target);

                if (gameElementType != null)
                {
                    robot.ledIndicator.setColorBlobPatternState(gameElementType.colorBlobLabel, true);
                }
            }
        }
    }   //onTargetDetected

    /**
     * This method is called by AprilTag vision to get the field pose of a detected single AprilTag or AprilTag
     * cluster for calculating the robot field pose.
     *
     * @param targetInfo specifies the detected AprilTag info.
     * @return AprilTag field pose, null if unknown.
     */
    private static TrcPose3D getAprilTagFieldPose(TrcVision.TargetInfo targetInfo)
    {
        Integer aprilTagId =
            targetInfo instanceof FtcVisionAprilTag.TargetInfo?
                ((FtcVisionAprilTag.TargetInfo) targetInfo).singleAprilTagId:
            targetInfo instanceof FtcLimelightVision.TargetInfo &&
            ((FtcLimelightVision.TargetInfo) targetInfo).objId instanceof Integer?
                (Integer) ((FtcLimelightVision.TargetInfo) targetInfo).objId: null;

        // A single AprilTag has an ID, a cluster has a name.
        return aprilTagId != null?
            RobotParams.Game.getAprilTagFieldPose(aprilTagId):
            RobotParams.Game.getAprilTagClusterFieldPose(targetInfo.label);
    }   //getAprilTagFieldPose

    /**
     * This method is called to get the target's real world width so that vision can accurately calculate the
     * target position from the camera.
     *
     * @param targetType specifies the detected target type: AprilTag ID (Integer), webcam color blob label, NeuralNet
     *        class name or Limelight color result (String), or Limelight Python game element ID (Double).
     * @return target real world width in inches, null if not supported or unknown.
     */
    private static Double getTargetKnownWidth(Object targetType)
    {
        // AprilTag poses don't need it. All game elements of this sample have the same size.
        return targetType instanceof Integer? null: GAME_ELEMENT_WIDTH;
    }   //getTargetKnownWidth

    /**
     * This method is called to get the target offset from ground so that vision can accurately calculate the
     * target position from the camera.
     *
     * @param targetType specifies the detected target type: AprilTag ID (Integer), webcam color blob label, NeuralNet
     *        class name or Limelight color result (String), or Limelight Python game element ID (Double).
     * @return target ground offset in inches.
     */
    private static double getTargetGroundOffset(Object targetType)
    {
        // AprilTags are at the height of their field pose, game elements are on the ground.
        TrcPose3D aprilTagPose =
            targetType instanceof Integer? RobotParams.Game.getAprilTagFieldPose((Integer) targetType): null;

        return aprilTagPose != null? aprilTagPose.z: 0.0;
    }   //getTargetGroundOffset

}   //class Vision
