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

    //These are all the variables for the PIDF For both shooters
    static final double TICKS_PER_REV = 28.0;
    static final double MAX_RPM = 6000.0;
    static final double MAX_TPS = MAX_RPM / 60 * TICKS_PER_REV; // 2800
    static final double NOMINAL_VOLTS = 12.0;

    // PID stuff
    private static final double kP = 0.0002;   // Proportional gain
    private static final double kI = 0.00000;   // Integral gain
    private static final double kD = 0.00000;   // Derivative gain
    private static final double kF = 0.00038;   // Feedforward gain (dominant term)

    private static final double RPM_STEP = 50.0;       // RPM change per D-pad press

    private VoltageSensor battery;
    private final ElapsedTime timer = new ElapsedTime();

    // Adjust these to change starting RPM

    private double targetRPMPollen = 4300;
    private double targetRPMNectar = 3400;
    private double targetTPSPollen;
    private double targetTPSNectar;
    private double pollenPreviousError = 0.0;
    private double nectarPreviousError = 0.0;
    private double pollenIntegral = 0.0;
    private double nectarIntegral = 0.0;
    private double pollenLastTime = 0.0;
    private double nectarLastTime = 0.0;

    // These are used to make single press inputs

    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastRight = false;
    private boolean lastLeft = false;
    private boolean lastA = false;

    // Intake toggle state
    private boolean intakeOn = false;



    @Override
    public void init() {

        // All the amazing startup thingies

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

        timer.reset();
        pollenLastTime = timer.time();
        nectarLastTime = timer.time();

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

        telemetry.addLine("D-pad Up/Down: target pollen +/- " + (int) RPM_STEP + " RPM");
        telemetry.addLine("D-pad Right/Left: target nectar +/- " + (int) RPM_STEP + " RPM");
        telemetry.update();
    }

    @Override
    public void loop() {

        // Let you change the RPM 1 step at a time
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean A = gamepad1.a;

        lastUp = up;
        lastDown = down;
        lastRight = right;
        lastLeft = left;

        // Temp fix of voltage so the bot is more consistant

        double voltageErrorFix = 12.8 / battery.getVoltage();

        // RPM stepping code

        if (up && !lastUp) targetRPMPollen = Math.min(MAX_RPM, targetRPMPollen + RPM_STEP);
        if (down && !lastDown) targetRPMPollen = Math.max(0.0  , targetRPMPollen - RPM_STEP);
        if (right && !lastRight) targetRPMNectar = Math.min(MAX_RPM, targetRPMNectar + RPM_STEP);
        if (left && !lastLeft) targetRPMNectar = Math.max(0.0  , targetRPMNectar - RPM_STEP);

        // Hardware things

        targetTPSPollen = targetRPMPollen / 60 * TICKS_PER_REV;
        targetTPSNectar = targetRPMNectar / 60 * TICKS_PER_REV;


        double now = timer.time();
        double pollendT = now - pollenLastTime;
        if (pollendT <= 0.0001) {
            pollendT = 0.0001;
        }
        double nectarT = now - nectarLastTime;
        if (nectarT <= 0.0001) {
            nectarT = 0.0001;
        }

        // Convert target RPM to TPS (ticks per second)
        double pollenTargetTPS = targetRPMPollen / 60.0 * TICKS_PER_REV;
        double nectarTargetTPS = targetRPMNectar / 60.0 * TICKS_PER_REV;

        // Read current velocity in TPS
        double pollenCurrentTPS = pollenShooter.getVelocity();
        double pollenCurrentRPM = (pollenCurrentTPS / TICKS_PER_REV) * 60.0;
        double nectarCurrentTPS = nectarShooter.getVelocity();
        double nectarCurrentRPM = (pollenCurrentTPS / TICKS_PER_REV) * 60.0;

        // Error in TPS
        double pollenError = pollenTargetTPS - pollenCurrentTPS;
        double nectarError = nectarTargetTPS - nectarCurrentTPS;

        // Proportional term
        double pollenProportional = kP * pollenError;
        double nectarProportional = kP * nectarError;

        // Integral term (accumulate error over time)
        pollenIntegral += pollenError * pollendT;
        double pollenIntegralTerm = kI * pollenIntegral;
        nectarIntegral += nectarError * nectarT;
        double nectarIntegralTerm = kI * nectarIntegral;

        // Derivative term (rate of change of error)
        double pollenDerivative = (pollenError - pollenPreviousError) / pollendT;
        double pollenDerivativeTerm = kD * pollenDerivative;
        double nectarDerivative = (nectarError - nectarPreviousError) / nectarT;
        double nectarDerivativeTerm = kD * nectarDerivative;

        // Feedforward term (based on target, not error)
        double pollenFeedForward = kF * pollenTargetTPS;
        double nectarFeedForward = kF * nectarTargetTPS;

        // Total output power
        double pollenOutput = pollenProportional + pollenIntegralTerm + pollenDerivativeTerm + pollenFeedForward;
        double nectarOutput = nectarProportional + nectarIntegralTerm + nectarDerivativeTerm + nectarFeedForward;

        // Clamp output to [0, 1] (prevent reverse)
        pollenOutput = Range.clip(pollenOutput, 0.0, 1.0);
        nectarOutput = Range.clip(nectarOutput, 0.0, 1.0);

        // Set motor power
        pollenShooter.setPower(pollenOutput);
        nectarShooter.setPower(nectarOutput);

        pollenPreviousError = pollenError;
        pollenLastTime = now;
        nectarPreviousError = nectarError;
        nectarLastTime = now;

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

        //this is for the transfer servos
        if(gamepad1.right_trigger>0.1){
            nectarTransfer.setPosition(70);
            transferServo.setPower(0.1);
        }else if (gamepad1.left_trigger>0.1){
            transferServo.setPower(0.1);
            pollenTransfer.setPower(0.2);
        }else{
            nectarTransfer.setPosition(0);
            transferServo.setPower(0);
            pollenTransfer.setPower(0);
        }
        



        //Controls Intake Motor - Toggle with A button
        if(A && !lastA) {
            intakeOn = !intakeOn;
        }
        lastA = A;

        if(gamepad1.x){
            // X button reverses intake
            intake.setPower(-0.1);
        } else if(intakeOn) {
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