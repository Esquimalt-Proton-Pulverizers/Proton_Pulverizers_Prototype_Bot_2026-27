package org.firstinspires.ftc.teamcode.Programs;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp
public class Mecanum_Drive_TeleOp_Prototype_Bot extends OpMode {

    private DcMotor rightFront, leftFront, rightBack, leftBack;

    private DcMotor intake;

    private DcMotorEx nectarShooter;
    private DcMotorEx pollenShooter;

    private CRServo pollenTransfer, transferServo;
    private Servo nectarTransfer;

    private IMU imu;





    //These are all the variables for the PIDF For the FlyWheel 1
    static final double TICKS_PER_REV = 28.0;
    static final double MAX_RPM = 6000.0;
    static final double MAX_TPS = MAX_RPM / 60 * TICKS_PER_REV; // 2800
    static final double NOMINAL_VOLTS = 12.0;

    // ---- Gains: edit these and redeploy ----
    public static double kF = 0.00038; // Feedforward gain
    public static double kP = 0.00060; // Proportional gain


    static final double RPM_STEP = 50;

    private VoltageSensor battery;
    private final ElapsedTime timer = new ElapsedTime();

    private double targetRPMPollen = 4300;
    private double targetRPMNectar = 3650;
    private double targetTPSPollen;
    private double targetTPSNectar;


    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastRight = false;
    private boolean lastLeft = false;



    @Override
    public void init() {
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");

        nectarShooter = hardwareMap.get(DcMotorEx.class, "nectarShooter");
        pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
        intake = hardwareMap.get(DcMotor.class, "intake");

        pollenTransfer = hardwareMap.get(CRServo.class, "pollenTransfer");
        nectarTransfer = hardwareMap.get(Servo.class, "nectarTransfer");
        transferServo = hardwareMap.get(CRServo.class, "transferServo");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

        nectarShooter.setDirection(DcMotorSimple.Direction.FORWARD);
        pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        pollenTransfer.setDirection(CRServo.Direction.FORWARD);
        nectarTransfer.setDirection(Servo.Direction.FORWARD);
        transferServo.setDirection(CRServo.Direction.FORWARD);

        rightFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftFront.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        leftBack.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectarShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);


        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);



        imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;


        RevHubOrientationOnRobot orientationOnRobot = new
                RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        battery = hardwareMap.voltageSensor.iterator().next();



        nectarShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // flywheel.setDirection(DcMotor.Direction.REVERSE);


        telemetry.addLine("D-pad Up/Down: target +/- " + (int) RPM_STEP + " RPM");
        //telemetry.addLine("X: stop flywheel");
        telemetry.update();
    }

    @Override
    public void loop() {

        //Variables for the PIDF Control for the Flywheel
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean intakebool = false;
        long stopTime = 0;




        double voltageErrorFix = 12.8 / battery.getVoltage();

        if (up && !lastUp) targetRPMPollen = Math.min(MAX_RPM, targetRPMPollen + RPM_STEP);
        if (down && !lastDown) targetRPMPollen = Math.max(0.0  , targetRPMPollen - RPM_STEP);
        if (right && !lastRight) targetRPMNectar = Math.min(MAX_RPM, targetRPMNectar + RPM_STEP);
        if (left && !lastLeft) targetRPMNectar = Math.max(0.0  , targetRPMNectar - RPM_STEP);

        targetTPSPollen = targetRPMPollen / 60 * TICKS_PER_REV;
        targetTPSNectar = targetRPMNectar / 60 * TICKS_PER_REV;

        lastUp = up;
        lastDown = down;
        lastRight = right;
        lastLeft = left;

        // Target velocity in encoder counts per second
        // I think this part is reapeated? double targetTicksPerSec = (targetRPMPollen / 60.0) * TICKS_PER_REV;

        // Current speed readings
        double currentTPSNectar = nectarShooter.getVelocity();
        double currentRpmNectar = (currentTPSNectar / 60) * TICKS_PER_REV;
        double currentTPSPollen = pollenShooter.getVelocity();
        double currentRpmPollen = (currentTPSPollen / 60) * TICKS_PER_REV;
        // PF algorithm math
        double errorNectar = targetTPSNectar - currentTPSNectar;
        double feedForwardNectar = kF * targetTPSNectar;
        double proportionalNectar = kP * errorNectar;

        // Prevent reversing by clamping lower bound to 0.0
        double commandedPowerNectar = Range.clip(feedForwardNectar + proportionalNectar, 0.0, 1.0);

        double errorPollen = targetTPSPollen - currentTPSPollen;
        double feedForwardPollen = kF * targetTPSPollen;
        double proportionalPollen = kP * errorPollen;

        double commandedPowerPollen = Range.clip(feedForwardPollen + proportionalPollen, 0.0, 1.0);


        pollenShooter.setPower(commandedPowerPollen * voltageErrorFix);
        nectarShooter.setPower(commandedPowerNectar * voltageErrorFix);

        //Field Centric Code
        double y  = -gamepad1.left_stick_y;
        double x  =  gamepad1.left_stick_x;
        double rx =  gamepad1.right_stick_x;

        double speed = gamepad1.right_bumper ? 0.4 : 1.0; // slow mode
        if (gamepad1.options || gamepad1.back) {
            imu.resetYaw();
        }

        double botHeading = getHeadingRadians();

        // Rotate the translation vector by -heading
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX *= 1.1; // counteract imperfect strafing

        // Normalize so no wheel exceeds 1.0 and ratios are preserved
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double flPower = (rotY + rotX + rx) / denominator;
        double blPower = (rotY - rotX + rx) / denominator;
        double frPower = (rotY - rotX - rx) / denominator;
        double brPower = (rotY + rotX - rx) / denominator;



        leftFront.setPower(flPower * speed * voltageErrorFix);
        leftBack.setPower(blPower * speed * 0.8 * voltageErrorFix);
        rightFront.setPower(frPower * speed * voltageErrorFix);
        rightBack.setPower(brPower * speed * 0.8 * voltageErrorFix);

        telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
        telemetry.addData("FL/FR", "%.2f / %.2f", flPower, frPower);
        telemetry.addData("BL/BR", "%.2f / %.2f", blPower, brPower);
        telemetry.addData("Target RPM for pollen", targetRPMPollen);
        telemetry.addData("Target RPM for nectar", targetRPMNectar);
        double actualRPMPollen = (pollenShooter.getVelocity() / 60.0) * TICKS_PER_REV;
        double actualRPMNectar = (nectarShooter.getVelocity() / 60.0) * TICKS_PER_REV;
        telemetry.addData("Actual RPM Pollen", "%.0f", actualRPMPollen);
        telemetry.addData("Actual RPM Nectar", "%.0f", actualRPMNectar);


        // ---- Telemetry ----

        /*telemetry.addData("Target RPM Nectar", "%.0f", targetRPMNectar);

        telemetry.addData("Error RPM Nectar", "%.0f", targetRPMNectar - actualRPMNectar);
        telemetry.addData("Power Nectar", "%.3f", nectarShooter.getPower());

        telemetry.addData("Target RPM Pollen", "%.0f", targetRPMPollen);

        telemetry.addData("Error RPM Pollen", "%.0f", targetRPMPollen - actualRPMPollen);
        telemetry.addData("Power Pollen", "%.3f", pollenShooter.getPower());
        telemetry.addData("Battery", "%.2f V", battery.getVoltage());
        telemetry.update();*/



        //this is for the transfer servo
        if(gamepad1.right_trigger>0.1){
            nectarTransfer.setPosition(75 );
            transferServo.setPower(0.1);
        }else if (gamepad1.left_trigger>0.1){
            transferServo.setPower(0.1);
            pollenTransfer.setPower(0.2);
        }else{
            nectarTransfer.setPosition(0);
            transferServo.setPower(0);
            pollenTransfer.setPower(0);
        }
        
// This code is for the pollenTransfer to shoot one pollen at a time per click of "a" (not done)

//        if (gamepad1.a) {
//            stopTime = System.currentTimeMillis() + 1000;
//        }
//
//        if(stopTime > System.currentTimeMillis()) {
//            pollenTransfer.setPower(0.2);
//        } else {
//            pollenTransfer.setPower(0.0);
//        }


        //Controls Intake Motor
        if(gamepad1.a) {
            if (!intakebool) {
                intakebool = true;
            } else {
                intakebool = false;
            }
        }

        if(gamepad1.x){
            intake.setPower(-0.1);
        } else if(intakebool) {
            intake.setPower(0.2);
        } else {
            intake.setPower(0.0);
        }



    }

    @Override
    public void stop() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        intake.setPower(0);
        nectarShooter.setPower(0);
        transferServo.setPower(0);
    }

    private double getHeadingRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

}