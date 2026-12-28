package org.firstinspires.ftc.teamcode.Opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "MultiSTA")

public class MultiSTA extends LinearOpMode {

    DcMotor frontLeft;
    DcMotor frontRight;
    DcMotor rearLeft;
    DcMotor rearRight;
    DcMotor intake;
    DcMotor launchmotor;
    DcMotor overtake;
    Servo leftrightservo;
    Servo updownservo;

    private double clamp(double input, double Min, double Max) {
        return input = Math.max(Min, Math.min(Max, input));
    }
    private double deadzone(double input, double Lower, double Upper, double center) {
        if(input>Lower && input<Upper){
            input = center;
        }
        return input;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight= hardwareMap.get(DcMotor.class, "frontRight");
        rearLeft = hardwareMap.get(DcMotor.class, "rearLeft");
        rearRight = hardwareMap.get(DcMotor.class, "rearRight");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launchmotor = hardwareMap.get(DcMotor.class, "launchmotor");
        overtake = hardwareMap.get(DcMotor.class, "overtake");
        updownservo = hardwareMap.get(Servo.class, "turretupdown");
        leftrightservo = hardwareMap.get(Servo.class, "turretleftright");

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rearRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launchmotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        double horiservopos = 0.68;
        double vertiservopos = 0.0;
        double leftrightstepfactor = 0.001;
        double updownstepfactor = 0.001;

        double launchspeed = 0.8;

        waitForStart();

        while (opModeIsActive()) {
            double turret_x = gamepad2.right_stick_x;
            double turret_y = -gamepad2.left_stick_y;

            turret_x = deadzone(turret_x, -0.2, 0.2, 0);
            turret_y = deadzone(turret_y, -0.2, 0.2, 0);

            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            double rb2 = gamepad1.right_trigger;
            double intakecontrol = gamepad1.right_bumper ? 1.0 : 0.0;
            double intakecontrolreverse = gamepad1.left_bumper ? -1.0 : 0.0;
            double overtakecontrol = gamepad1.left_trigger;

            x = deadzone(x, -0.05, 0.05, 0);
            y = deadzone(y, -0.05, 0.05, 0);
            rx = deadzone(rx, -0.05, 0.05, 0);

            double fLPwr = -y-x-rx;
            double fRPwr = y-x-rx;
            double rLPwr = -y+x-rx;
            double rRPwr = y+x-rx;

            double max = Math.max(1,Math.max(fLPwr, Math.max(fRPwr, Math.max(rLPwr, rRPwr))));

            fLPwr = fLPwr/max;
            fRPwr = fRPwr/max;
            rLPwr = rLPwr/max;
            rRPwr = rRPwr/max;

            double launchpower = rb2;
            double intakepower = 0;

            if (intakecontrol == 0) {
                intakepower = intakecontrolreverse / 2; // IntakeBack is 2x as slow to control which balls to let out more carefully
            } else {
                intakepower = intakecontrol;
            }

            //Motorsnelheden toewijzen
            frontLeft.setPower(fLPwr);
            frontRight.setPower(fRPwr);
            rearLeft.setPower(rLPwr);
            rearRight.setPower(rRPwr);
            launchmotor.setPower(launchpower*launchspeed);
            intake.setPower(intakepower);
            overtake.setPower(overtakecontrol);

            horiservopos -= (turret_x*leftrightstepfactor);
            vertiservopos += (turret_y*updownstepfactor);

            horiservopos = clamp(horiservopos, 0.35, 0.95);
            vertiservopos = clamp(vertiservopos, 0.30, 0.50);

            leftrightservo.setPosition(horiservopos);
            updownservo.setPosition(vertiservopos);

            telemetry.addData("HoriServopos", horiservopos);
            telemetry.addData("Vertiservopos", vertiservopos);

            telemetry.addData("fLPwr", fLPwr);
            telemetry.addData("fRPwr", fRPwr);
            telemetry.addData("rLPwr", rLPwr);
            telemetry.addData("rRPwr", rRPwr);
            telemetry.update();
        }
    }
}