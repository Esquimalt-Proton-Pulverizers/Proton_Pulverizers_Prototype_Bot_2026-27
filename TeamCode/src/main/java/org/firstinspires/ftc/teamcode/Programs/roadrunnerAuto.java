package org.firstinspires.ftc.teamcode.Programs;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.ftc.Actions;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous
public class roadrunnerAuto extends LinearOpMode {
    public class shooterSystem {
        public shooterSystem(){
            pollenShooter = hardwareMap.get(DcMotorEx.class, "pollenShooter");
            pollenTransfer = hardwareMap.get(CRServo.class, "pollenTransfer");
            transferServo = hardwareMap.get(CRServo.class, "transferServo");
            pollenShooter.setDirection(DcMotorSimple.Direction.REVERSE);
            pollenTransfer.setDirection(CRServo.Direction.FORWARD);
            transferServo.setDirection(CRServo.Direction.FORWARD);
            pollenShooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            pollenShooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        void shoot(){
            targetTPSPollen = targetRPMPollen / 60 * TICKS_PER_REV;
            double currentTPSPollen = pollenShooter.getVelocity();
            double voltageErrorFix = 12.8 / battery.getVoltage();
            double currentRpmPollen = (currentTPSPollen / 60) * TICKS_PER_REV;
            double errorPollen = targetTPSPollen - currentTPSPollen;
            double feedForwardPollen = kF * targetTPSPollen;
            double proportionalPollen = kP * errorPollen;

            double commandedPowerPollen = Range.clip(feedForwardPollen + proportionalPollen, 0.0, 1.0);
            pollenShooter.setPower(commandedPowerPollen * voltageErrorFix);
            sleep(1000);
            transferServo.setPower(0.1);
            pollenTransfer.setPower(0.3);
            intake.setPower(.2);
        }
    }
    public class driveSystem {
        public double DISTANCE = 64;
        public MecanumDrive drive;
        public driveSystem(){
            rightFront = hardwareMap.get(DcMotor.class, "rightFront");
            leftFront = hardwareMap.get(DcMotor.class, "leftFront");
            rightBack = hardwareMap.get(DcMotor.class, "rightBack");
            leftBack = hardwareMap.get(DcMotor.class, "leftBack");

            rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

            leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
            leftBack.setDirection(DcMotorSimple.Direction.REVERSE);

            drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        }
    }
    private shooterSystem shootersystem;
    private driveSystem drivesystem;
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
        intake = hardwareMap.get(DcMotor.class, "intake");

        // Initialize sub systems
        shootersystem = new shooterSystem();
        drivesystem = new driveSystem();

        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        battery = hardwareMap.voltageSensor.iterator().next();

        // Display initialization status
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for the game to start (driver presses PLAY)
        waitForStart();
        runtime.reset();

        // Run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            Actions.runBlocking(
                    drivesystem.drive.actionBuilder(new Pose2d(-16, -62, Math.toRadians(90)))
                            .turn(Math.toRadians(90))
                            .stopAndAdd(telemetryPacket -> {
                                shootersystem.shoot();
                                return false;
                            })
                            .lineToX(-61)
                            .lineToX(-39)
                            .turn(Math.toRadians(-90))
                            .lineToY(58)
                            .turn(Math.toRadians(-90))
                            .lineToX(-14)
                            .turn(Math.toRadians(-90))
                            .stopAndAdd(telemetryPacket -> {
                                shootersystem.shoot();
                                return false;
                            })
                            .strafeTo(new Vector2d(-61, 58))
                            .lineToY(53)
                            .build()
            );
            break;
        }
    }
}
