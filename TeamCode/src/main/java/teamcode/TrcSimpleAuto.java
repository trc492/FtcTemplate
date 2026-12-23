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

// >>> Change to the appropriate package path below.
package teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * This class implements a simple timed Autonomous for an alliance partner that has no Autonomous of its own. It uses
 * only the FTC SDK, so the partner can copy this one file into their project. It drives forward for
 * FORWARD_DRIVE_TIME to leave the starting position, then backward for BACKWARD_DRIVE_TIME to the park location,
 * then stops. Update the constants marked with >>> for the partner's robot.
 */
@Autonomous(name="Trc: Simple Auto", group="Autonomous")
// >>> Comment out the Disabled line below.
@Disabled
public class TrcSimpleAuto extends LinearOpMode
{
    // >>> Update the following constants appropriately.
    // >>> Update the motor names to their corresponding motor names.
    private static final boolean IS_4MOTOR_DRIVE = true;
    private static final String FL_DRIVE_NAME = "flDriveMotor";
    private static final String FR_DRIVE_NAME = "frDriveMotor";
    private static final String BL_DRIVE_NAME = "blDriveMotor";
    private static final String BR_DRIVE_NAME = "brDriveMotor";
    // >>> Update their motor directions correspondingly.
    private static final DcMotorSimple.Direction FL_DRIVE_DIRECTION = DcMotor.Direction.REVERSE;
    private static final DcMotorSimple.Direction FR_DRIVE_DIRECTION = DcMotor.Direction.FORWARD;
    private static final DcMotorSimple.Direction BL_DRIVE_DIRECTION = DcMotor.Direction.REVERSE;
    private static final DcMotorSimple.Direction BR_DRIVE_DIRECTION = DcMotor.Direction.FORWARD;
    // >>> Update to the appropriate auto running time and auto running power.
    private static final double FORWARD_DRIVE_TIME = 0.0;   //Time it takes you to drive forwards (in milli-sec)
    private static final double BACKWARD_DRIVE_TIME = 0.0;  //Time it takes you to drive backwards (in milli-sec)
    private static final double FORWARD_RUN_POWER = 0.5;
    private static final double BACKWARD_RUN_POWER = -0.1;
    private DcMotor flDrive, frDrive, blDrive, brDrive;

    /**
     * This method is called by the FTC SDK to run the OpMode.
     */
    @Override
    public void runOpMode()
    {
        final ElapsedTime runtime = new ElapsedTime();
        boolean runningForward = true;

        flDrive = initDriveMotor(FL_DRIVE_NAME, FL_DRIVE_DIRECTION);
        frDrive = initDriveMotor(FR_DRIVE_NAME, FR_DRIVE_DIRECTION);
        if (IS_4MOTOR_DRIVE)
        {
            blDrive = initDriveMotor(BL_DRIVE_NAME, BL_DRIVE_DIRECTION);
            brDrive = initDriveMotor(BR_DRIVE_NAME, BR_DRIVE_DIRECTION);
        }
        telemetry.addData("Phase", "Ready");
        telemetry.update();

        waitForStart();

        runtime.reset();
        while (opModeIsActive())
        {
            if (runningForward)
            {
                if (runtime.milliseconds() < FORWARD_DRIVE_TIME)
                {
                    setDrivePower(FORWARD_RUN_POWER);
                    showPhase("Leaving start", runtime.milliseconds(), FORWARD_DRIVE_TIME);
                }
                else
                {
                    setDrivePower(0.0);
                    runningForward = false;
                    runtime.reset();
                }
            }
            else
            {
                if (runtime.milliseconds() < BACKWARD_DRIVE_TIME)
                {
                    setDrivePower(BACKWARD_RUN_POWER);
                    showPhase("Parking", runtime.milliseconds(), BACKWARD_DRIVE_TIME);
                }
                else
                {
                    setDrivePower(0.0);
                    telemetry.addData("Phase", "Done");
                    telemetry.update();
                    break;
                }
            }
        }
    }   //runOpMode

    /**
     * This method gets a drive motor from the hardware map and sets its direction and brake mode. Brake mode stops
     * the robot right away when the power is set to zero, so the timed moves end at the same place every time.
     *
     * @param name specifies the motor name in the robot configuration.
     * @param direction specifies the motor direction.
     * @return the drive motor.
     */
    private DcMotor initDriveMotor(String name, DcMotorSimple.Direction direction)
    {
        DcMotor motor = hardwareMap.get(DcMotor.class, name);

        motor.setDirection(direction);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return motor;
    }   //initDriveMotor

    /**
     * This method sets the power of all drive motors.
     *
     * @param power specifies the motor power (range -1.0 to 1.0).
     */
    private void setDrivePower(double power)
    {
        flDrive.setPower(power);
        frDrive.setPower(power);
        if (IS_4MOTOR_DRIVE)
        {
            blDrive.setPower(power);
            brDrive.setPower(power);
        }
    }   //setDrivePower

    /**
     * This method shows the current phase and its progress on the Driver Station.
     *
     * @param phase specifies the phase name.
     * @param elapsedTime specifies the time in milli-sec since the phase started.
     * @param phaseTime specifies the duration of the phase in milli-sec.
     */
    private void showPhase(String phase, double elapsedTime, double phaseTime)
    {
        telemetry.addData("Phase", phase);
        telemetry.addData("Time", "%.0f / %.0f ms", elapsedTime, phaseTime);
        telemetry.update();
    }   //showPhase
}   //class TrcSimpleAuto
