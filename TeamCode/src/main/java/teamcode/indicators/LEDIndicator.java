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

package teamcode.indicators;

import ftclib.drivebase.FtcRobotBase;
import ftclib.drivebase.FtcRobotBase.IndicatorInfo;
import ftclib.driverio.FtcGobildaIndicatorLight;
import ftclib.driverio.FtcRevBlinkin;
import trclib.drivebase.TrcDriveBase;
import trclib.driverio.TrcGobildaIndicatorLight;
import trclib.driverio.TrcPriorityIndicator;
import trclib.driverio.TrcRevBlinkin.RevLedPattern;
import trclib.robotcore.TrcDbgTrace;

/**
 * This class encapsulates the LED controller to provide a priority indicator showing the status of the robot. The
 * LED devices and their types come from the robot info (DriveBase setIndicators). The status LED can be a REV Blinkin
 * or a goBILDA Prism; the color blob LED shows the detected game element.
 */
public class LEDIndicator
{
    private static final String moduleName = LEDIndicator.class.getSimpleName();
    // LED device names.
    public static final String STATUS_LED_NAME = "StatusLED";
    public static final String COLOR_BLOB_LED_NAME = "ColorBlobLED";
    // LED pattern names.
    public static final String CORNER_RELOCALIZE_REFUSED = "CornerRelocalizeRefused";
    public static final String APRILTAG_FOUND = "AprilTagFound";
    public static final String RED_APRILTAG = "RedAprilTag";
    public static final String BLUE_APRILTAG = "BlueAprilTag";
    public static final String NOT_FOUND = "NotFound";
    public static final String SEARCHING_RED_APRILTAG = "SearchingRedAprilTag";
    public static final String SEARCHING_BLUE_APRILTAG = "SearchingBlueAprilTag";
    public static final String DRIVE_FIELD_MODE = "FieldMode";
    public static final String DRIVE_ROBOT_MODE = "RobotMode";
    public static final String DRIVE_INVERTED_MODE = "InvertedMode";
    public static final String RED_BLOB = "RedBlob";
    public static final String BLUE_BLOB = "BlueBlob";
    public static final String OFF = "Off";

    private static final TrcPriorityIndicator.Pattern[] statusLEDBlinkinPatternPriorities =
    {
        // Highest priority.
        new TrcPriorityIndicator.Pattern(CORNER_RELOCALIZE_REFUSED, RevLedPattern.FixedStrobeGold, 1.0, 0.0),
        new TrcPriorityIndicator.Pattern(RED_APRILTAG, RevLedPattern.SolidRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(BLUE_APRILTAG, RevLedPattern.SolidBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(APRILTAG_FOUND, RevLedPattern.SolidLime, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(NOT_FOUND, RevLedPattern.SolidYellow, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(SEARCHING_RED_APRILTAG, RevLedPattern.SolidRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(SEARCHING_BLUE_APRILTAG, RevLedPattern.SolidBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_FIELD_MODE, RevLedPattern.SolidAqua, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_ROBOT_MODE, RevLedPattern.SolidWhite, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_INVERTED_MODE, RevLedPattern.SolidOrange, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(OFF, RevLedPattern.SolidBlack)
        // Lowest priority.
    };

    private static final TrcPriorityIndicator.Pattern[] statusLEDPrismPatternPriorities =
    {
        // Highest priority.
        new TrcPriorityIndicator.Pattern(CORNER_RELOCALIZE_REFUSED, FtcGobildaPrism.blinkMagenta, 1.0, 0.0),
        new TrcPriorityIndicator.Pattern(RED_APRILTAG, FtcGobildaPrism.solidRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(BLUE_APRILTAG, FtcGobildaPrism.solidBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(APRILTAG_FOUND, FtcGobildaPrism.solidGreen, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(NOT_FOUND, FtcGobildaPrism.solidYellow, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(SEARCHING_RED_APRILTAG, FtcGobildaPrism.blinkRed, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(SEARCHING_BLUE_APRILTAG, FtcGobildaPrism.blinkBlue, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_FIELD_MODE, FtcGobildaPrism.solidCyan, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_ROBOT_MODE, FtcGobildaPrism.solidWhite, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(DRIVE_INVERTED_MODE, FtcGobildaPrism.solidOrange, 0.5, 0.0),
        new TrcPriorityIndicator.Pattern(OFF, FtcGobildaPrism.solidBlack)
        // Lowest priority.
    };

    private static final TrcPriorityIndicator.Pattern[] colorBlobLEDPatternPriorities =
    {
        // Highest priority.
        new TrcPriorityIndicator.Pattern(RED_BLOB, TrcGobildaIndicatorLight.GobildaLedPattern.Red, 0.25, 0.25),
        new TrcPriorityIndicator.Pattern(BLUE_BLOB, TrcGobildaIndicatorLight.GobildaLedPattern.Blue, 0.25, 0.25),
        new TrcPriorityIndicator.Pattern(OFF, TrcGobildaIndicatorLight.GobildaLedPattern.Black)
        // Lowest priority.
    };

    public final TrcDbgTrace tracer;
    private TrcPriorityIndicator statusIndicator = null;
    private TrcPriorityIndicator colorBlobIndicator = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param indicatorsInfo specifies an array of indicator info, one for each LED device.
     */
    public LEDIndicator(IndicatorInfo[] indicatorsInfo)
    {
        tracer = new TrcDbgTrace();

        for (IndicatorInfo info: indicatorsInfo)
        {
            switch (info.name)
            {
                case STATUS_LED_NAME:
                    if (statusIndicator != null)
                    {
                        throw new IllegalArgumentException("statusIndicator already exists.");
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Creating " + info.name);
                        statusIndicator = createIndicator(info);
                        statusIndicator.setPatternPriorities(
                            info.type == FtcRobotBase.IndicatorType.RevBlinkin?
                                statusLEDBlinkinPatternPriorities: statusLEDPrismPatternPriorities);
                        statusIndicator.reset();
                    }
                    break;

                case COLOR_BLOB_LED_NAME:
                    if (colorBlobIndicator != null)
                    {
                        throw new IllegalArgumentException("colorBlobIndicator already exists.");
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Creating " + info.name);
                        colorBlobIndicator = createIndicator(info);
                        colorBlobIndicator.setPatternPriorities(colorBlobLEDPatternPriorities);
                        colorBlobIndicator.reset();
                    }
                    break;
            }
        }
    }   //LEDIndicator

    /**
     * This method creates the specified indicator type device.
     *
     * @param info specifies the indicator info.
     * @return created indicator type.
     */
    private TrcPriorityIndicator createIndicator(IndicatorInfo info)
    {
        TrcPriorityIndicator indicator = null;

        switch (info.type)
        {
            case RevBlinkin:
                indicator = new FtcRevBlinkin(info.name);
                break;

            case GoBildaPrism:
                indicator = new FtcGobildaPrism(info.name);
                break;

            case GoBildaIndicatorLight:
                indicator = new FtcGobildaIndicatorLight(info.name);
                break;
        }

        return indicator;
    }   //createIndicator

    /**
     * This method turns all LED indicator patterns off.
     */
    public void reset()
    {
        if (statusIndicator != null)
        {
            statusIndicator.resetAllPatternStates();
        }

        if (colorBlobIndicator != null)
        {
            colorBlobIndicator.resetAllPatternStates();
        }
    }   //reset

    /**
     * This method sets the statusLED pattern ON or OFF.
     *
     * @param patternName specifies the name of the LED pattern to turn on.
     * @param on specifies true to turn it ON, false to turn it OFF.
     */
    public void setStatusPattern(String patternName, boolean on)
    {
        if (statusIndicator != null)
        {
            statusIndicator.setPatternState(patternName, on);
        }
    }   //setStatusPattern

    /**
     * This method clears all AprilTag detected states.
     */
    public void setAprilTagPatternsOff()
    {
        if (statusIndicator != null)
        {
            statusIndicator.setPatternState(APRILTAG_FOUND, false);
            statusIndicator.setPatternState(RED_APRILTAG, false);
            statusIndicator.setPatternState(BLUE_APRILTAG, false);
            statusIndicator.setPatternState(NOT_FOUND, false);
        }
    }   //setAprilTagPatternsOff

    /**
     * This method sets the ColorBlob LED pattern state.
     *
     * @param colorBlobName specifies the colorblob name.
     * @param on specifies true to turn it ON, false to turn it OFF.
     */
    public void setColorBlobPatternState(String colorBlobName, boolean on)
    {
        if (colorBlobIndicator != null)
        {
            colorBlobIndicator.setPatternState(colorBlobName, on);
        }
    }   //setColorBlobPatternState

    /**
     * This method sets the statusLED to indicate the drive orientation mode of the robot.
     *
     * @param orientation specifies the drive orientation mode.
     */
    public void setDriveOrientation(TrcDriveBase.DriveOrientation orientation)
    {
        if (statusIndicator != null)
        {
            switch (orientation)
            {
                case Inverted:
                    statusIndicator.setPatternState(DRIVE_INVERTED_MODE, true);
                    statusIndicator.setPatternState(DRIVE_ROBOT_MODE, false);
                    statusIndicator.setPatternState(DRIVE_FIELD_MODE, false);
                    break;

                case Robot:
                    statusIndicator.setPatternState(DRIVE_INVERTED_MODE, false);
                    statusIndicator.setPatternState(DRIVE_ROBOT_MODE, true);
                    statusIndicator.setPatternState(DRIVE_FIELD_MODE, false);
                    break;

                case Field:
                    statusIndicator.setPatternState(DRIVE_INVERTED_MODE, false);
                    statusIndicator.setPatternState(DRIVE_ROBOT_MODE, false);
                    statusIndicator.setPatternState(DRIVE_FIELD_MODE, true);
                    break;
            }
        }
    }   //setDriveOrientation

}   //class LEDIndicator
