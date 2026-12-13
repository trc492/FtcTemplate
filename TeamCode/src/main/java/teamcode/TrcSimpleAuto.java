// >>> Change to the appropriate package path below.
package teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name="Trc: Simple Auto", group="Autonomous")
// >>> Comment out the Disabled line below.
@Disabled
public class TrcSimpleAuto extends LinearOpMode {
    // >>> Update the following constants appropriately.
    // >>> Update the motor names to their corresponding motor names.
    private static final Boolean IS_4MOTOR_DRIVE = true;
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
    private static final double FORWARD_DRIVE_TIME = 0.0;   // Time it takes you to drive forwards (in milli-sec)
    private static final double BACKWARD_DRIVE_TIME = 0.0;  // Time it takes you to drive backwards (in milli-sec)
    private static final double FORWARD_RUN_POWER = 0.5;
    private static final double BACKWARD_RUN_POWER = -0.1;
    private boolean runningForward = true;

    @Override
    public void runOpMode()
    {
        final ElapsedTime runtime = new ElapsedTime();
        final DcMotor flDrive, frDrive, blDrive, brDrive;

        flDrive = hardwareMap.get(DcMotor.class, FL_DRIVE_NAME);
        frDrive = hardwareMap.get(DcMotor.class, FR_DRIVE_NAME);
        flDrive.setDirection(FL_DRIVE_DIRECTION);
        frDrive.setDirection(FR_DRIVE_DIRECTION);
        if (IS_4MOTOR_DRIVE)
        {
            blDrive = hardwareMap.get(DcMotor.class, BL_DRIVE_NAME);
            brDrive = hardwareMap.get(DcMotor.class, BR_DRIVE_NAME);
            blDrive.setDirection(BL_DRIVE_DIRECTION);
            brDrive.setDirection(BR_DRIVE_DIRECTION);
        }
        else
        {
            blDrive = null;
            brDrive = null;
        }

        waitForStart();

        runtime.reset();
        while (opModeIsActive())
        {
            if (runningForward)
            {
                if (runtime.milliseconds() < FORWARD_DRIVE_TIME)
                {
                    flDrive.setPower(FORWARD_RUN_POWER);
                    frDrive.setPower(FORWARD_RUN_POWER);
                    if (IS_4MOTOR_DRIVE)
                    {
                        blDrive.setPower(FORWARD_RUN_POWER);
                        brDrive.setPower(FORWARD_RUN_POWER);
                    }
                }
                else
                {
                    flDrive.setPower(0.0);
                    frDrive.setPower(0.0);
                    if (IS_4MOTOR_DRIVE)
                    {
                        blDrive.setPower(0.0);
                        brDrive.setPower(0.0);
                    }
                    runningForward = false;
                    runtime.reset();
                }
            }
            else
            {
                if (runtime.milliseconds() < BACKWARD_DRIVE_TIME)
                {
                    flDrive.setPower(BACKWARD_RUN_POWER);
                    frDrive.setPower(BACKWARD_RUN_POWER);
                    if (IS_4MOTOR_DRIVE)
                    {
                        blDrive.setPower(BACKWARD_RUN_POWER);
                        brDrive.setPower(BACKWARD_RUN_POWER);
                    }
                }
                else
                {
                    flDrive.setPower(0.0);
                    frDrive.setPower(0.0);
                    if (IS_4MOTOR_DRIVE)
                    {
                        blDrive.setPower(0.0);
                        brDrive.setPower(0.0);
                    }
                    break;
                }
            }
        }
    }
}
