package org.firstinspires.ftc.teamcode.Programs;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous
public class prototypeAutoParkShort extends LinearOpMode {

    private DcMotor rightFront, leftFront, rightBack, leftBack;
    private ElapsedTime runtime = new ElapsedTime();

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize motors
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");

        // Set motor behaviors
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Display initialization status
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for the game to start (driver presses PLAY)
        waitForStart();
        runtime.reset();

        // Run until the end of the match (driver presses STOP)
        if (opModeIsActive()) {
            // Drive forward for 1 second
            telemetry.addData("Status", "Driving forward");
            telemetry.update();

            leftFront.setPower(-0.5);
            rightFront.setPower(0.5);
            leftBack.setPower(-0.5);
            rightBack.setPower(0.5);

            sleep(2000);

            // Stop the robot
            telemetry.addData("Status", "Stopping");
            telemetry.update();

            leftFront.setPower(0);
            rightFront.setPower(0);
            leftBack.setPower(0);
            rightBack.setPower(0);

            sleep(500); // Brief pause before ending
        }

        // Display final status
        telemetry.addData("Status", "Autonomous mode complete");
        telemetry.update();
    }
}
