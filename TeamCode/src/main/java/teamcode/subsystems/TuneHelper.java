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

package teamcode.subsystems;

import ftclib.driverio.FtcDashboard;
import teamcode.Dashboard;
import trclib.command.CmdMechanismCharacterization;
import trclib.controller.TrcMotorModel;
import trclib.controller.TrcPidController;
import trclib.controller.TrcTrapezoidProfile;
import trclib.motor.TrcMotor;
import trclib.robotcore.TrcDbgTrace;
import trclib.subsystem.TrcSubsystem;

/**
 * This class contains the helpers the sample subsystems share for their Tune Subsystem items (FtcTest), so each sample
 * needs only a few lines for tuning:
 * <ul>
 * <li>setDashboardParams / getDashboardPidParams: copy a motor's PID and feedforward parameters to the Dashboard tune
 *     fields, and build PID parameters from the Dashboard tune fields.</li>
 * <li>setDashboardProfile / getDashboardProfile / applyDashboardProfile: the same for a motion profile's limits.</li>
 * <li>showTarget / startGraph / updateGraph: the Dashboard target field and the graph of the tune item.</li>
 * <li>CharacterizationItem: a "&lt;subsystem&gt;.Characterize" tune item that runs CmdMechanismCharacterization and
 *     loads the fitted gains into the mechanism's manual tune item.</li>
 * </ul>
 */
public class TuneHelper
{
    /**
     * Constructor: Creates an instance of the object. Not used: this class has only static helpers.
     */
    private TuneHelper()
    {
    }   //TuneHelper

    /**
     * This method copies a motor's configured PID and feedforward parameters to the Dashboard tune fields, so tuning
     * starts from them, and sets the Dashboard target. It clears the motion profile fields (no profile): an item with
     * a profile calls setDashboardProfile after it.
     *
     * @param pidParams specifies the configured PID parameters of the tune item.
     * @param gravityPower specifies the configured gravity compensation, 0 if none.
     * @param target specifies the initial tune target.
     */
    public static void setDashboardParams(TrcMotor.PidParams pidParams, double gravityPower, double target)
    {
        TrcPidController.FFCoefficients ffCoeffs = pidParams.ffCoeffs;

        Dashboard.TuneSubsystem.pidCoeffs.setAs(pidParams.pidCoeffs);
        Dashboard.TuneSubsystem.ffCoeffs.kS = ffCoeffs != null? ffCoeffs.kS: 0.0;
        Dashboard.TuneSubsystem.ffCoeffs.kV = ffCoeffs != null? ffCoeffs.kV: 0.0;
        Dashboard.TuneSubsystem.ffCoeffs.kA = ffCoeffs != null? ffCoeffs.kA: 0.0;
        Dashboard.TuneSubsystem.voltageGain = pidParams.voltageGainEnabled;
        // Without a configured ramp, the motor phases kS in over the PID tolerance.
        Dashboard.TuneSubsystem.staticFrictionRamp =
            pidParams.staticFrictionRamp != null? pidParams.staticFrictionRamp: pidParams.pidTolerance;
        Dashboard.TuneSubsystem.pidTolerance = pidParams.pidTolerance;
        Dashboard.TuneSubsystem.useSoftwarePid = pidParams.useSoftwarePid;
        Dashboard.TuneSubsystem.gravityPower = gravityPower;
        Dashboard.TuneSubsystem.target = target;
        setDashboardProfile(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    }   //setDashboardParams

    /**
     * This method copies a motion profile's configured limits to the Dashboard tune fields (all 0 for no profile).
     *
     * @param maxVel specifies the positive direction maximum velocity.
     * @param maxAccel specifies the positive direction maximum acceleration.
     * @param maxDecel specifies the positive direction maximum deceleration.
     * @param negMaxVel specifies the negative direction maximum velocity.
     * @param negMaxAccel specifies the negative direction maximum acceleration.
     * @param negMaxDecel specifies the negative direction maximum deceleration.
     */
    public static void setDashboardProfile(
        double maxVel, double maxAccel, double maxDecel, double negMaxVel, double negMaxAccel, double negMaxDecel)
    {
        Dashboard.TuneSubsystem.profileMaxVel = maxVel;
        Dashboard.TuneSubsystem.profileMaxAccel = maxAccel;
        Dashboard.TuneSubsystem.profileMaxDecel = maxDecel;
        Dashboard.TuneSubsystem.profileNegMaxVel = negMaxVel;
        Dashboard.TuneSubsystem.profileNegMaxAccel = negMaxAccel;
        Dashboard.TuneSubsystem.profileNegMaxDecel = negMaxDecel;
    }   //setDashboardProfile

    /**
     * This method builds a motion profile from the Dashboard tune fields.
     *
     * @return motion profile, null if profileMaxVel is 0 (no profile) or a limit is not greater than 0.
     */
    public static TrcTrapezoidProfile getDashboardProfile()
    {
        TrcTrapezoidProfile profile = null;

        if (Dashboard.TuneSubsystem.profileMaxVel > 0.0)
        {
            try
            {
                profile = new TrcTrapezoidProfile(
                    Dashboard.TuneSubsystem.profileMaxVel, Dashboard.TuneSubsystem.profileMaxAccel,
                    Dashboard.TuneSubsystem.profileMaxDecel)
                    .setNegativeDirectionLimits(
                        Dashboard.TuneSubsystem.profileNegMaxVel, Dashboard.TuneSubsystem.profileNegMaxAccel,
                        Dashboard.TuneSubsystem.profileNegMaxDecel);
            }
            catch (IllegalArgumentException e)
            {
                new TrcDbgTrace().traceWarn("TuneHelper", "Dashboard motion profile ignored: " + e.getMessage());
            }
        }

        return profile;
    }   //getDashboardProfile

    /**
     * This method applies the Dashboard motion profile to a motor: the profile from getDashboardProfile, or none
     * (plain PID) if the Dashboard has none.
     *
     * @param motor specifies the motor.
     */
    public static void applyDashboardProfile(TrcMotor motor)
    {
        TrcTrapezoidProfile profile = getDashboardProfile();

        if (profile != null)
        {
            motor.enableMotionProfile(profile);
        }
        else
        {
            motor.disableMotionProfile();
        }
    }   //applyDashboardProfile

    /**
     * This method builds PID parameters from the Dashboard tune fields (PID and feedforward coefficients, voltage
     * gain, static friction ramp, tolerance, software PID).
     *
     * @return PID parameters.
     */
    public static TrcMotor.PidParams getDashboardPidParams()
    {
        TrcPidController.FFCoefficients ffCoeffs = Dashboard.TuneSubsystem.ffCoeffs;

        return new TrcMotor.PidParams()
            .setPidCoefficients(Dashboard.TuneSubsystem.pidCoeffs)
            .setFFCoefficients(ffCoeffs.kS, ffCoeffs.kV, ffCoeffs.kA)
            .setVoltageGainEnabled(Dashboard.TuneSubsystem.voltageGain)
            .setStaticFrictionRamp(Dashboard.TuneSubsystem.staticFrictionRamp)
            .setPidControlParams(Dashboard.TuneSubsystem.pidTolerance, Dashboard.TuneSubsystem.useSoftwarePid);
    }   //getDashboardPidParams

    /**
     * This method writes a new tune target to the Dashboard, e.g. after a preset move, so the Dashboard shows where
     * the item went.
     *
     * @param target specifies the new tune target.
     */
    public static void showTarget(double target)
    {
        Dashboard.TuneSubsystem.target = target;
        FtcDashboard.getInstance().updateFtcDashboardConfig();
    }   //showTarget

    /**
     * This method starts the Dashboard graph of a tune item: the graph's low end, the target and the input, and
     * refreshes the Dashboard tune fields.
     *
     * @param inputRangeLow specifies the low end of the graph (e.g. the mechanism's lowest position).
     */
    public static void startGraph(double inputRangeLow)
    {
        FtcDashboard dashboard = FtcDashboard.getInstance();

        dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, inputRangeLow);
        dashboard.putNumber(Dashboard.TUNE_TARGET, Dashboard.TuneSubsystem.target);
        dashboard.putNumber(Dashboard.TUNE_INPUT, 0.0);
        dashboard.updateFtcDashboardConfig();
    }   //startGraph

    /**
     * This method updates the Dashboard graph of a tune item. Call it on every updateStatus while the item is being
     * tuned (the graph needs the fast loop).
     *
     * @param inputRangeLow specifies the low end of the graph.
     * @param target specifies the current target.
     * @param input specifies the current input (e.g. the measured position).
     */
    public static void updateGraph(double inputRangeLow, double target, double input)
    {
        FtcDashboard dashboard = FtcDashboard.getInstance();

        dashboard.putNumber(Dashboard.INPUT_RANGE_LOW, inputRangeLow);
        dashboard.putNumber(Dashboard.TUNE_TARGET, target);
        dashboard.putNumber(Dashboard.TUNE_INPUT, input);
    }   //updateGraph

    /**
     * This class implements a characterization tune item ("&lt;subsystem&gt;.Characterize"): the Start button runs
     * CmdMechanismCharacterization on the mechanism, the Back button (or any driver button, FtcTest) stops it. When it
     * ends with a usable result, the fitted gains are loaded into the mechanism's manual tune item, as AltFunc+Start
     * would load it, so the Start button on the manual item tries them. Only one characterization runs at a time.
     * <p>
     * Use: create it once in the subsystem's constructor; in tuneSubsystem, GoToTarget calls start() and Stop calls
     * stop(); in updateStatus, call checkFinished() on every call and displayStatus() on the slow loop while it is the
     * tune item.
     * </p>
     */
    public static class CharacterizationItem
    {
        // The characterization that is running, null if none (FtcTest stops it on any driver button).
        private static CharacterizationItem activeItem = null;

        public final String tuneItemName;
        private final String manualItemName;
        private final TrcMotor motor;
        private final CmdMechanismCharacterization.Params charParams;
        // Created on the first start, so a subsystem that is never characterized doesn't carry the command (and its
        // sample buffer, allocated by setParams).
        private CmdMechanismCharacterization charCmd = null;
        private final TrcDbgTrace tracer;
        // True from start until the result is handled by checkFinished.
        private boolean running = false;

        /**
         * Constructor: Creates an instance of the object.
         *
         * @param tuneItemName specifies the name of the characterization tune item.
         * @param manualItemName specifies the name of the mechanism's manual tune item that gets the fitted gains.
         * @param motor specifies the mechanism's motor (its followers get the same power).
         * @param charParams specifies the characterization parameters (mechanism type, travel range, power model,
         *        maximum power).
         */
        public CharacterizationItem(
            String tuneItemName, String manualItemName, TrcMotor motor, CmdMechanismCharacterization.Params charParams)
        {
            this.tuneItemName = tuneItemName;
            this.manualItemName = manualItemName;
            this.motor = motor;
            this.charParams = charParams;
            this.tracer = new TrcDbgTrace();
        }   //CharacterizationItem

        /**
         * This method starts the characterization, unless one is already running.
         */
        public void start()
        {
            if (activeItem != null && activeItem.isActive())
            {
                tracer.traceInfo(tuneItemName, "%s is already running.", activeItem.tuneItemName);
            }
            else
            {
                if (charCmd == null)
                {
                    charCmd = new CmdMechanismCharacterization(tuneItemName, motor);
                }
                charCmd.setParams(charParams);
                // Once started, TrcCommand runs it: nothing here drives it.
                charCmd.start();
                activeItem = this;
                running = true;
                tracer.traceInfo(tuneItemName, "Started: %s", charParams);
            }
        }   //start

        /**
         * This method stops the characterization if it is running. The samples are discarded, nothing is loaded.
         */
        public void stop()
        {
            if (isActive())
            {
                charCmd.cancel();
                tracer.traceInfo(tuneItemName, "Stopped.");
            }
        }   //stop

        /**
         * This method checks if this characterization is running.
         *
         * @return true if it is running, false otherwise.
         */
        public boolean isActive()
        {
            return charCmd != null && charCmd.isActive();
        }   //isActive

        /**
         * This method checks if any characterization item is running.
         *
         * @return true if one is running, false otherwise.
         */
        public static boolean isAnyActive()
        {
            return activeItem != null && activeItem.isActive();
        }   //isAnyActive

        /**
         * This method stops the characterization item that is running, if any.
         */
        public static void stopActive()
        {
            if (activeItem != null)
            {
                activeItem.stop();
            }
        }   //stopActive

        /**
         * This method displays the characterization status on the Dashboard (nothing before the first start).
         *
         * @param lineNum specifies the first Dashboard line to use.
         * @return next available Dashboard line.
         */
        public int displayStatus(int lineNum)
        {
            return charCmd != null? charCmd.displayStatus(lineNum): lineNum;
        }   //displayStatus

        /**
         * This method checks if the characterization has ended and, the first time it sees that, handles the result:
         * with a usable result, it loads the manual tune item and replaces its Dashboard gains with the fitted ones.
         * Call it on every updateStatus.
         */
        public void checkFinished()
        {
            if (running && !isActive())
            {
                running = false;
                if (activeItem == this)
                {
                    activeItem = null;
                }

                if (!charCmd.hasUsableResult())
                {
                    tracer.traceWarn(
                        tuneItemName,
                        "No usable result (stopped, or poor fit: see the trace log), Dashboard unchanged.");
                }
                else
                {
                    loadResult();
                }
            }
        }   //checkFinished

        /**
         * This method loads the manual tune item (its configured parameters go to the Dashboard), then replaces its
         * gains with the fitted ones: kS, kV, kA, kG for an elevator or arm, the feedback gains (velocity kP, or
         * position kP and kD), and for a position mechanism the motion profile limits.
         */
        private void loadResult()
        {
            TrcMotorModel.Fit fit = charCmd.getFit();

            TrcSubsystem.loadTuneParams(manualItemName);
            Dashboard.TuneSubsystem.subsystemName = manualItemName;
            if (charParams.mechanismType == CmdMechanismCharacterization.MechanismType.Velocity)
            {
                Dashboard.TuneSubsystem.pidCoeffs.setAs(
                    new TrcPidController.PidCoefficients(charCmd.getVelocityKp(), 0.0, 0.0, 0.0, 0.0));
            }
            else
            {
                TrcMotorModel.PositionGains gains = charCmd.getPositionGains();
                Dashboard.TuneSubsystem.pidCoeffs.setAs(
                    new TrcPidController.PidCoefficients(gains.kP, 0.0, gains.kD, 0.0, 0.0));
            }
            Dashboard.TuneSubsystem.ffCoeffs.kS = fit.kS;
            Dashboard.TuneSubsystem.ffCoeffs.kV = fit.kV;
            Dashboard.TuneSubsystem.ffCoeffs.kA = fit.kA;
            if (charParams.hasGravity())
            {
                // Elevator or arm: kG (same units as kS/kV/kA), applied by the subsystem as kG*g.
                Dashboard.TuneSubsystem.gravityPower = fit.kG;
            }
            TrcMotorModel.ProfileLimits profileLimits = charCmd.getProfileLimits();
            if (profileLimits != null)
            {
                // Position mechanism: limits the mechanism can follow (with headroom left for the feedback).
                setDashboardProfile(
                    profileLimits.maxVelocity, profileLimits.maxAcceleration, profileLimits.maxDeceleration,
                    profileLimits.negMaxVelocity, profileLimits.negMaxAcceleration, profileLimits.negMaxDeceleration);
            }
            // The gains are in volts unless the fit used power (e.g. a CR servo).
            Dashboard.TuneSubsystem.voltageGain = !charParams.powerModel;
            FtcDashboard.getInstance().updateFtcDashboardConfig();
            tracer.traceInfo(
                tuneItemName, "Loaded into %s: pidCoeffs=%s, ffCoeffs=%s, voltageGain=%s, profile=%s.",
                manualItemName, Dashboard.TuneSubsystem.pidCoeffs, Dashboard.TuneSubsystem.ffCoeffs,
                Dashboard.TuneSubsystem.voltageGain, profileLimits);
        }   //loadResult

    }   //class CharacterizationItem

}   //class TuneHelper
