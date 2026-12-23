/*
 * Copyright (c) 2025 Titan Robotics Club (http://www.titanrobotics.com)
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

package teamcode.autocommands;

import teamcode.Dashboard;
import teamcode.FtcAuto.AutoChoices;
import teamcode.Robot;
import trclib.pathdrive.TrcPose2D;
import trclib.robotcore.TrcCommand;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcStateMachine;
import trclib.timer.TrcTimer;

/**
 * This class implements a sample autonomous strategy from the left start position:
 * <ul>
 *   <li>The robot starts where the target is in front of it, preloaded with game elements, and shoots them
 *       (TaskAutoShoot).</li>
 *   <li>It drives to a game element on the ground and picks it up (TaskAutoPickup, by vision if selected).</li>
 *   <li>It drives back to the start position and shoots it.</li>
 * </ul>
 * Steps whose subsystem the robot doesn't have (no shooter, no intake) are skipped.
 */
public class CmdAutoStartPosLeft extends TrcCommand
{
    private static final String moduleName = CmdAutoStartPosLeft.class.getSimpleName();
    // Where the game element to pick up is, for the blue alliance (adjusted for red), in inches (field frame).
    private static final TrcPose2D BLUE_PICKUP_POSE = new TrcPose2D(-36.0, -24.0, 90.0);
    private static final int PRELOADED_ELEMENTS = 3;
    private static final double SHOOT_TIMEOUT = 5.0;    // in seconds

    private enum State
    {
        START,
        SCORE_PRELOAD,
        GOTO_PICKUP_POS,
        PICKUP_OBJECT,
        GOTO_START_POS,
        SCORE_OBJECT,
        DONE
    }   //enum State

    private final Robot robot;
    private final AutoChoices autoChoices;
    private final TrcTimer timer;
    private final TrcEvent event;
    private final TrcStateMachine<State> sm;
    private TrcPose2D startPose = null;

    /**
     * Constructor: Create an instance of the object.
     *
     * @param robot specifies the robot object for providing access to various global objects.
     * @param autoChoices specifies the autoChoices object.
     */
    public CmdAutoStartPosLeft(Robot robot, AutoChoices autoChoices)
    {
        super(moduleName);
        this.robot = robot;
        this.autoChoices = autoChoices;

        timer = new TrcTimer(moduleName);
        event = new TrcEvent(moduleName);
        sm = new TrcStateMachine<>(moduleName);
    }   //CmdAutoStartPosLeft

    //
    // Implements the TrcCommand abstract methods.
    //

    /**
     * This method is called by start to set up the command to run from the beginning.
     */
    @Override
    protected void startCommand()
    {
        sm.start(State.START);
    }   //startCommand

    /**
     * This method is called when the command is completed or canceled to stop it.
     *
     * @param completed specifies true if the command completed, false if it was canceled.
     */
    @Override
    protected void stopCommand(boolean completed)
    {
        timer.cancel();
        sm.stop();
    }   //stopCommand

    /**
     * This method is called periodically on the main robot thread to run the command sequence.
     *
     * @param elapsedTime specifies the elapsed time in seconds since the start of the robot mode.
     * @return true if the command sequence is completed, false otherwise.
     */
    @Override
    protected boolean runCmdTask(double elapsedTime)
    {
        State state = sm.checkReadyAndGetState();

        if (state == null)
        {
            robot.dashboard.displayPrintf(15, "State: disabled or waiting (nextState=" + sm.getNextState() + ")...");
        }
        else
        {
            robot.dashboard.displayPrintf(15, "State: " + state);
            robot.globalTracer.tracePreStateInfo(sm.toString(), state);
            switch (state)
            {
                case START:
                    // The robot start position is set before the match (FtcAuto.autoInit) and refined by vision
                    // localization until Start. Don't set it again here, it would undo the localization. Remember it
                    // to come back to it.
                    startPose = robot.robotBase.driveBase.getFieldPosition();
                    if (autoChoices.startDelay > 0.0)
                    {
                        robot.globalTracer.traceInfo(moduleName, "***** Do delay " + autoChoices.startDelay + "s.");
                        timer.set(autoChoices.startDelay, event);
                        sm.waitForEvents(State.SCORE_PRELOAD, event);
                    }
                    else
                    {
                        sm.setState(State.SCORE_PRELOAD);
                    }
                    break;

                case SCORE_PRELOAD:
                    if (autoChoices.scorePreload && robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, PRELOADED_ELEMENTS, SHOOT_TIMEOUT);
                        sm.waitForEvents(State.GOTO_PICKUP_POS, event);
                    }
                    else
                    {
                        sm.setState(State.GOTO_PICKUP_POS);
                    }
                    break;

                case GOTO_PICKUP_POS:
                    if (robot.autoPickupTask != null)
                    {
                        robot.robotBase.purePursuitDrive.start(
                            event, 0.0, false, null,
                            robot.adjustPoseByAlliance(Dashboard.DashboardParams.alliance, BLUE_PICKUP_POSE));
                        sm.waitForEvents(State.PICKUP_OBJECT, event);
                    }
                    else
                    {
                        sm.setState(State.DONE);
                    }
                    break;

                case PICKUP_OBJECT:
                    robot.autoPickupTask.autoPickup(
                        null, event, Dashboard.DashboardParams.alliance, autoChoices.useVision);
                    sm.waitForEvents(State.GOTO_START_POS, event);
                    break;

                case GOTO_START_POS:
                    robot.robotBase.purePursuitDrive.start(event, 0.0, false, null, startPose);
                    sm.waitForEvents(State.SCORE_OBJECT, event);
                    break;

                case SCORE_OBJECT:
                    if (robot.autoShootTask != null)
                    {
                        robot.autoShootTask.autoShoot(null, event, 1, SHOOT_TIMEOUT);
                        sm.waitForEvents(State.DONE, event);
                    }
                    else
                    {
                        sm.setState(State.DONE);
                    }
                    break;

                case DONE:
                default:
                    // We are done.
                    sm.stop();
                    break;
            }
            robot.globalTracer.tracePostStateInfo(
                sm.toString(), state, robot.robotBase.driveBase, robot.robotBase.pidDrive,
                robot.robotBase.purePursuitDrive, null);
        }

        return !sm.isEnabled();
    }   //runCmdTask

}   //class CmdAutoStartPosLeft
