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

package teamcode.autotasks;

import androidx.annotation.NonNull;

import teamcode.Dashboard;
import teamcode.Robot;
import teamcode.subsystems.Shooter;
import trclib.robotcore.TrcAutoTask;
import trclib.robotcore.TrcEvent;
import trclib.robotcore.TrcOwnershipMgr;
import trclib.robotcore.TrcRobot;
import trclib.robotcore.TrcTaskMgr;
import trclib.subsystem.TrcShooter;
import trclib.timer.TrcTimer;

/**
 * This class implements the auto shoot task: it turns on full target tracking (flywheel, tilt and pan follow the
 * aimer), waits until the shooter is ready (flywheel up to speed, pan and tilt on target, or the aim timeout), shoots
 * the elements, and restores the target tracking it found when done or canceled.
 */
public class TaskAutoShoot extends TrcAutoTask<TaskAutoShoot.State>
{
    private static final String moduleName = TaskAutoShoot.class.getSimpleName();
    // Max time in seconds to wait for pan/tilt to be on target before shooting anyway in Autonomous. TeleOp uses the
    // Dashboard value; if the Dashboard value is smaller, it is used in Autonomous too.
    private static final double AUTO_MODE_AIM_TIMEOUT = 1.0;

    public enum State
    {
        START,
        CHECK_READY,
        SHOOT,
        DONE
    }   //enum State

    private static class TaskParams
    {
        final int elementsToShoot;
        final double timeout;
        final double aimTimeout;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param elementsToShoot specifies the number of elements to shoot.
         * @param timeout specifies the timeout in seconds for the whole task, 0 for none.
         * @param aimTimeout specifies the max time in seconds to wait for pan/tilt to be on target, 0 for the default.
         */
        TaskParams(int elementsToShoot, double timeout, double aimTimeout)
        {
            this.elementsToShoot = elementsToShoot;
            this.timeout = timeout;
            this.aimTimeout = aimTimeout;
        }   //TaskParams

        /**
         * This method returns the parameters in string form.
         *
         * @return parameters in string form.
         */
        @NonNull
        @Override
        public String toString()
        {
            return "elementsToShoot=" + elementsToShoot + ", timeout=" + timeout + ", aimTimeout=" + aimTimeout;
        }   //toString
    }   //class TaskParams

    private final Robot robot;
    private final TrcEvent event;
    private TaskParams taskParams = null;
    private TrcShooter.TargetTrackingParams prevTrackingParams = null;
    private double expiredTime = 0.0;

    /**
     * Constructor: Creates an instance of the object.
     *
     * @param robot specifies the robot object that contains all the necessary subsystems.
     */
    public TaskAutoShoot(Robot robot)
    {
        super(moduleName);
        this.robot = robot;
        this.event = new TrcEvent(moduleName + ".event");
    }   //TaskAutoShoot

    /**
     * This method starts the auto shoot task.
     *
     * @param owner specifies the owner to acquire subsystem ownerships, can be null if not requiring ownership.
     * @param completionEvent specifies the event to signal when done, can be null if none provided.
     * @param elementsToShoot specifies the number of elements to shoot.
     * @param timeout specifies the timeout in seconds for getting ready and shooting, 0 for none.
     * @param aimTimeout specifies the max time in seconds to wait for pan/tilt to be on target before shooting anyway,
     *        0 for the default of the run mode.
     */
    public void autoShoot(
        String owner, TrcEvent completionEvent, int elementsToShoot, double timeout, double aimTimeout)
    {
        taskParams = new TaskParams(elementsToShoot, timeout, aimTimeout);
        tracer.traceInfo(
            moduleName,
            "autoShoot(owner=" + owner + ", event=" + completionEvent + ", taskParams=(" + taskParams + "))");
        // Don't overwrite the saved tracking if a previous AutoShoot is still running (it holds full tracking).
        if (!isActive())
        {
            prevTrackingParams = robot.shooter.getTargetTrackingParams();
        }
        startAutoTask(owner, State.START, completionEvent);
    }   //autoShoot

    /**
     * This method starts the auto shoot task with the default aim timeout.
     *
     * @param owner specifies the owner to acquire subsystem ownerships, can be null if not requiring ownership.
     * @param completionEvent specifies the event to signal when done, can be null if none provided.
     * @param elementsToShoot specifies the number of elements to shoot.
     * @param timeout specifies the timeout in seconds for getting ready and shooting, 0 for none.
     */
    public void autoShoot(String owner, TrcEvent completionEvent, int elementsToShoot, double timeout)
    {
        autoShoot(owner, completionEvent, elementsToShoot, timeout, 0.0);
    }   //autoShoot

    //
    // Implement TrcAutoTask abstract methods.
    //

    /**
     * This method is called to acquire ownership of all subsystems involved in the auto task operation. This is
     * typically called before starting an auto task operation.
     *
     * @param owner specifies the owner to acquire the subsystem ownerships.
     * @return true if acquired all subsystems ownership, false otherwise. It releases all ownership if any acquire
     *         failed.
     */
    @Override
    protected boolean acquireSubsystemsOwnership(String owner)
    {
        return owner == null || robot.shooter.acquireExclusiveAccess(owner);
    }   //acquireSubsystemsOwnership

    /**
     * This method is called to release ownership of all subsystems involved in the auto task operation. This is
     * typically called if the auto task operation is completed or canceled.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void releaseSubsystemsOwnership(String owner)
    {
        if (owner != null)
        {
            TrcOwnershipMgr ownershipMgr = TrcOwnershipMgr.getInstance();
            tracer.traceInfo(
                moduleName,
                "Releasing subsystem ownership on behalf of " + owner +
                "\n\tshooter=" + ownershipMgr.getOwner(robot.shooter));
            robot.shooter.releaseExclusiveAccess(owner);
        }
    }   //releaseSubsystemsOwnership

    /**
     * This method is called to stop all the subsystems. This is typically called if the auto task operation is
     * completed or canceled. It restores the target tracking from before AutoShoot.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     */
    @Override
    protected void stopSubsystems(String owner)
    {
        tracer.traceInfo(moduleName, "Stopping subsystems.");
        robot.shooter.cancelShooterMonitor();
        robot.shooterSubsystem.cancelShootAction();
        if (prevTrackingParams == null)
        {
            robot.shooter.disableTargetTracking();
        }
        else
        {
            robot.shooter.enableTargetTracking(prevTrackingParams, robot.shooterSubsystem.getAimer());
            prevTrackingParams = null;
        }
        robot.shooterSubsystem.stopFeeder();
    }   //stopSubsystems

    /**
     * This method is called periodically to run the auto shoot task.
     *
     * @param owner specifies the owner that acquired the subsystem ownerships.
     * @param state specifies the current state of the task.
     * @param taskType specifies the type of task being run.
     * @param runMode specifies the competition mode (e.g. Autonomous, TeleOp, Test).
     * @param slowPeriodicLoop specifies true if it is running the slow periodic loop on the main robot thread,
     *        false if running the fast loop on the main robot thread.
     */
    @Override
    protected void runTaskState(
        String owner, State state, TrcTaskMgr.TaskType taskType, TrcRobot.RunMode runMode, boolean slowPeriodicLoop)
    {
        switch (state)
        {
            case START:
                // Full target tracking (a shooter without pan or tilt ignores them).
                robot.shooter.enableTargetTracking(
                    new TrcShooter.TargetTrackingParams(true, true, true), robot.shooterSubsystem.getAimer());
                expiredTime = taskParams.timeout > 0.0? TrcTimer.getCurrentTime() + taskParams.timeout: 0.0;
                // The ready event is signaled after the aim timeout even if pan/tilt never report on target.
                robot.shooter.monitorShooterReady(
                    event,
                    taskParams.aimTimeout > 0.0? taskParams.aimTimeout:
                    runMode == TrcRobot.RunMode.AUTO_MODE?
                        Math.min(Dashboard.SubsystemShooter.autoShootAimTimeout, AUTO_MODE_AIM_TIMEOUT):
                        Dashboard.SubsystemShooter.autoShootAimTimeout);
                sm.waitForEvents(State.CHECK_READY, taskParams.timeout, event);
                break;

            case CHECK_READY:
                if (sm.isTimedout())
                {
                    tracer.traceInfo(moduleName, "Timed out because the shooter is not on target.");
                    sm.setState(State.DONE);
                }
                else if (!robot.shooter.shootMotor1.isVelocityOnTarget())
                {
                    // The aim timed out but the flywheel isn't up to speed: don't shoot, wait for full ready.
                    double remaining = expiredTime > 0.0? expiredTime - TrcTimer.getCurrentTime(): 0.0;
                    if (expiredTime > 0.0 && remaining <= 0.0)
                    {
                        tracer.traceInfo(moduleName, "Timed out because the flywheel is not up to speed.");
                        sm.setState(State.DONE);
                    }
                    else
                    {
                        tracer.traceInfo(moduleName, "Aim timed out but the flywheel is not ready, keep waiting.");
                        robot.shooter.monitorShooterReady(event, 0.0);
                        sm.waitForEvents(State.CHECK_READY, remaining, event);
                    }
                }
                else
                {
                    sm.setState(State.SHOOT);
                }
                break;

            case SHOOT:
                double timeout = expiredTime > 0.0? expiredTime - TrcTimer.getCurrentTime(): 0.0;
                // Shoot if there is no timeout or if it hasn't expired yet.
                if (expiredTime == 0.0 || timeout > 0.0)
                {
                    tracer.traceInfo(moduleName, "Shoot " + taskParams.elementsToShoot + " elements.");
                    robot.shooterSubsystem.shoot(
                        null, event, Shooter.createShootRequest(taskParams.elementsToShoot, timeout));
                    sm.waitForEvents(State.DONE, event);
                }
                else
                {
                    tracer.traceInfo(moduleName, "Ran out of time!");
                    sm.setState(State.DONE);
                }
                break;

            case DONE:
            default:
                stopAutoTask(true);
                break;
        }
    }   //runTaskState

}   //class TaskAutoShoot
