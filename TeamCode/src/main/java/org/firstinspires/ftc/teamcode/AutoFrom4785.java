package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@Autonomous(name = "Autonomous from 4785")
public class AutoFrom4785 extends LinearOpMode {
    public DcMotor frontLeftMotor, frontRightMotor, backLeftMotor, backRightMotor;
    public DcMotorEx intake, bigLauncher, smallLauncher;
    public Servo windmillServo;
    @Override
    public void runOpMode() throws InterruptedException {

        frontLeftMotor = hardwareMap.get(DcMotor.class, "frontLeftMotor"); //CH 0
        frontRightMotor = hardwareMap.get(DcMotor.class, "frontRightMotor"); //CH 1
        backLeftMotor = hardwareMap.get(DcMotor.class, "backLeftMotor");//CH 2
        backRightMotor = hardwareMap.get(DcMotor.class, "backRightMotor"); //CH 3

        intake = hardwareMap.get(DcMotorEx.class, "intake");//EH 0
        smallLauncher = hardwareMap.get(DcMotorEx.class, "smallLauncher"); //CH 1

        windmillServo = hardwareMap.get(Servo.class, "windmillServo"); //CH 0

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        smallLauncher.setDirection(DcMotor.Direction.REVERSE);
        smallLauncher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        smallLauncher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));

        waitForStart();

        while (opModeIsActive()) {
            smallLauncher.setVelocity(28 * 42.5);
            windmillServo.setPosition(0.0);
            sleep(4000);

            if (smallLauncher.getVelocity() > (28 * 42.5)) {
                windmillServo.setPosition(0.5);
                sleep(250);
                intake.setPower(1);
                sleep(10000);
            }

            return;

        }
    }
}
