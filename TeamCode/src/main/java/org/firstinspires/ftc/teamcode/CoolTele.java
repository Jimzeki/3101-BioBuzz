package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;


/**
 * This file contains an minimal example of a Linear "OpMode". An OpMode is a 'program' that runs in either
 * the autonomous or the teleop period of an FTC match. The names of OpModes appear on the menu
 * of the FTC Driver Station. When an selection is made from the menu, the corresponding OpMode
 * class is instantiated on the Robot Controller and executed.
 *
 * This particular OpMode includes all the skeletal structure that all linear OpModes contain.
 */

@TeleOp(name="TeleOpMode", group="Intro2Robotics")
public class CoolTele extends LinearOpMode {


    private boolean previousAState = false;
    private boolean previousBState = false;

    public boolean reversed = false;



    // Declare OpMode members.
    @Override
    public void runOpMode() {

      //  DcMotor outtakeMotor;
      //   DcMotor intakeMotor;

        telemetry.addData("State", "Initializing robot hardware" );
        telemetry.update();

        Robot driveTrain = new Robot( hardwareMap, false );
        SmartGamepad myGamepad1 = new SmartGamepad( gamepad1 );

      //  outtakeMotor = hardwareMap.get(DcMotor.class, "outtakeMotor");
     //  intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor");

        // Wait for the game to start (driver presses PLAY)
        waitForStart();

        telemetry.addData("State", "Running");
        telemetry.update();



        while( opModeIsActive()  ) {

         //   boolean currentXState = gamepad1.x;
         //   boolean currentYState = gamepad1.y;
/*
            outtakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
*/
            double leftStickY = -myGamepad1.getLeftStickY(); // Remember, this is reversed!
            double leftStickX = myGamepad1.getLeftStickX() * 1.1; // Counteract imperfect strafing
            double rightStickX = myGamepad1.getRightStickX();

            telemetry.addData("leftStick X", leftStickX);
            telemetry.addData("leftStick Y", leftStickY);
            telemetry.addData("rightStick X", rightStickX);
            telemetry.update();

            // Read current button states
            boolean currentAState = gamepad1.a;
            boolean currentBState = gamepad1.b;

            // Check if Button A was JUST pressed (Button Edge Detection)
            if (currentAState && !previousAState) {
                reversed = true;
            }

            // Check if Button B was JUST pressed
            if (currentBState && !previousBState) {
                reversed = false;
            }

            // Save the current states for the next loop iteration
            previousAState = currentAState;
            previousBState = currentBState;

            driveTrain.drive(leftStickX, rightStickX, leftStickY, reversed);
        /*
            // Check if Button Y was JUST pressed (Button Edge Detection)
            if (currentYState && !previousYState) {
                intakeMotor.setPower(1); // Max speed
                outtakeMotor.setPower(0.2); // Slower speed
            }

            // Check if Button X was JUST pressed
            if (currentXState && !previousXState) {
                intakeMotor.setPower(0);
                outtakeMotor.setPower(0); // Turn off
            }

            // Save the current states for the next loop iteration
            previousYState = currentYState;
            previousXState = currentXState;

*/



        }

    }

}
