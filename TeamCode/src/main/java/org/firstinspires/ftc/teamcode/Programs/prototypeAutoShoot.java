package org.firstinspires.ftc.teamcode.Programs;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@Autonomous
public class prototypeAutoShoot extends LinearOpMode {

    private DcMotor rightFront, leftFront, rightBack, leftBack;
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotorEx pollenShooter;
    private CRServo pollenTransfer, transferServo;
    private DcMotor intake;

    static final double TICKS_PER_REV = 28.0;
    static final double MAX_RPM = 6000.0;
    private double targetRPMPollen = 1700;
    private double targetTPSPollen;
    public static double kF = 0.00038;
    public static double kP = 0.00060;
    private VoltageSensor battery;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize motors
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        intake = hardwareMap.get(DcMotor.class, "intake");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        pollenTransfer = hardwareMap.get(CRServo.class, "pollenTransfer");
        transferServo = hardwareMap.get(CRServo.class, "transferServo");

        // Set motor behaviors
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        pollenTransfer.setDirection(CRServo.Direction.FORWARD);


        transferServo.setDirection(CRServo.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        battery = hardwareMap.voltageSensor.iterator().next();

        // Display initialization status
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for the game to start (driver presses PLAY)
        waitForStart();
        runtime.reset();

        // Run until the end of the match (driver presses STOP)
        if (opModeIsActive()) {

            // Get motors up to speed with PID

            targetTPSPollen = targetRPMPollen / 60 * TICKS_PER_REV;
            double currentTPSPollen = pollenShooter.getVelocity();
            double voltageErrorFix = 12.8 / battery.getVoltage();
            double currentRpmPollen = (currentTPSPollen / 60) * TICKS_PER_REV;
            double errorPollen = targetTPSPollen - currentTPSPollen;
            double feedForwardPollen = kF * targetTPSPollen;
            double proportionalPollen = kP * errorPollen;

            double commandedPowerPollen = Range.clip(feedForwardPollen + proportionalPollen, 0.0, 1.0);
            pollenShooter.setPower(commandedPowerPollen * voltageErrorFix);

            sleep(2000);

            // Shooting time baby

            telemetry.addData("PollenRPM", currentRpmPollen);
            telemetry.update();

            transferServo.setPower(0.1);
            pollenTransfer.setPower(0.3);
            intake.setPower(.2);

            sleep(10000);

            // We going forward now

            transferServo.setPower(0);
            pollenTransfer.setPower(0);

            leftFront.setPower(.5 * voltageErrorFix);
            rightFront.setPower(.5 * voltageErrorFix);
            leftBack.setPower(.5 * voltageErrorFix);
            rightBack.setPower(.5 * voltageErrorFix);

            sleep(100);

            // NVM we going left

            leftFront.setPower(-.5 * voltageErrorFix);
            rightFront.setPower(.5 * voltageErrorFix);
            leftBack.setPower(.5 * voltageErrorFix);
            rightBack.setPower(-.5 * voltageErrorFix);

            sleep(1450);

            // NOW we go forward

            leftFront.setPower(.5 * voltageErrorFix);
            rightFront.setPower(.5 * voltageErrorFix);
            leftBack.setPower(.5 * voltageErrorFix);
            rightBack.setPower(.5 * voltageErrorFix);

            sleep(2000);

            // Go left just a smidge

            leftFront.setPower(-.5 * voltageErrorFix);
            rightFront.setPower(.5 * voltageErrorFix);
            leftBack.setPower(.5 * voltageErrorFix);
            rightBack.setPower(-.5 * voltageErrorFix);

            sleep(250);

            // STOP

            leftFront.setPower(0);
            rightFront.setPower(0);
            leftBack.setPower(0);
            rightBack.setPower(0);
            intake.setPower(0);

        }
    }
}
