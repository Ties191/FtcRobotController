package org.firstinspires.ftc.teamcode.Opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "MainSTA")

public class MainSTA extends LinearOpMode {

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
    private double deadzone(double input, double Lower, double Upper, double center){
        if(input>Lower && input<Upper){
            input = center;
        }
        return input;
    }

    private double runhoriaimbot(double horipos){
        //aimbot code
        return horipos;
    }
    private double runvertiaimbot(double vertipos){
        //aimbot code
        return vertipos;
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

        //Multidriverservostuff
        double horiservopos = 0.68;
        double vertiservopos = 0.0;
        double leftrightstepfactor = 0.001;
        double updownstepfactor = 0.001;
        //Singledriverservostuff
        boolean lastleft = false;
        boolean lastright = false;
        boolean lastup = false;
        boolean lastdown = false;
        double leftrightstep = 0.02;
        double updownstep = 0.01;

        double launchspeed = 0.8;

        double countloop_servo = 0;
        double countloop = 0;

        boolean prevslowmodeinput = false;
        boolean slowmode = false;
        double slowspeed = 0.4;

        waitForStart();

        while (opModeIsActive()) {
            countloop_servo += 1;
            //Multidriverservostuff
            double turret_x = deadzone(gamepad2.right_stick_x, -0.2, 0.2, 0);
            double turret_y = deadzone(-gamepad2.left_stick_y, -0.2, 0.2, 0);
            //Singledriverservostuff
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean down = gamepad1.dpad_up;
            boolean up = gamepad1.dpad_down;

            boolean slowmodeinput = gamepad1.x;

            if(slowmodeinput && !prevslowmodeinput){
                slowmode = !slowmode;
            }

            prevslowmodeinput = slowmodeinput;

            //Drivetrain + in-, over, outtake (ex. outtake aim)
            double y = deadzone(-gamepad1.left_stick_y, -0.05, 0.05, 0);
            double x = deadzone(gamepad1.left_stick_x, -0.05, 0.05, 0);
            double rx = deadzone(gamepad1.right_stick_x, -0.05, 0.05, 0);
            double launchpower = gamepad1.right_trigger;
            double intakecontrol = gamepad1.right_bumper ? 1.0 : 0.0;
            double intakecontrolreverse = gamepad1.left_bumper ? -1.0 : 0.0;
            double overtakecontrol = gamepad1.left_trigger;
            boolean overtakereverse = gamepad1.y;

            double fLPwr = -y-x-rx;
            double fRPwr = y-x-rx;
            double rLPwr = -y+x-rx;
            double rRPwr = y+x-rx;

            double max = Math.max(1,Math.max(fLPwr, Math.max(fRPwr, Math.max(rLPwr, rRPwr))));

            if(slowmode) {
                fLPwr = fLPwr/max/slowspeed;
                fRPwr = fRPwr/max/slowspeed;
                rLPwr = rLPwr/max/slowspeed;
                rRPwr = rRPwr/max/slowspeed;
            } else {
                fLPwr = fLPwr/max;
                fRPwr = fRPwr/max;
                rLPwr = rLPwr/max;
                rRPwr = rRPwr/max;
            }

            double intakepower = 0;
            if (intakecontrol == 0) {intakepower = intakecontrolreverse / 2;}
            else {intakepower = intakecontrol;}

            if(overtakereverse){
                overtakecontrol -= 1;}

            //Motorsnelheden toewijzen
            frontLeft.setPower(fLPwr);
            frontRight.setPower(fRPwr);
            rearLeft.setPower(rLPwr);
            rearRight.setPower(rRPwr);
            launchmotor.setPower(launchpower*launchspeed);
            intake.setPower(intakepower);
            overtake.setPower(overtakecontrol);

            //Als a ingedrukt dan mikt ie met de aimbot anders handmatig
            if(gamepad1.a){
                runhoriaimbot(horiservopos);
                runvertiaimbot(vertiservopos);
            } else {
                if(left && !lastleft) { horiservopos += leftrightstep; }
                if(right && !lastright) { horiservopos -= leftrightstep; }
                if(up && !lastup) { vertiservopos += updownstep; }
                if(down && !lastdown) { vertiservopos -= updownstep; }

                lastleft = left;
                lastright = right;
                lastup = up;
                lastdown = down;

                if (countloop_servo > 500) {
                    lastleft = false;
                    lastright = false;
                    lastup = false;
                    lastdown = false;
                    countloop_servo = 0;
                }

                horiservopos -= (turret_x*leftrightstepfactor);
                vertiservopos += (turret_y*updownstepfactor);
            }

            leftrightservo.setPosition(clamp(horiservopos, 0, 1));
            updownservo.setPosition(clamp(vertiservopos, 0.33, 1));

            telemetry.addData("HoriServopos", horiservopos);
            telemetry.addData("Vertiservopos", vertiservopos);
            telemetry.addData("fLPwr", fLPwr);
            telemetry.addData("fRPwr", fRPwr);
            telemetry.addData("rLPwr", rLPwr);
            telemetry.addData("rRPwr", rRPwr);
            telemetry.addData("launchspeed", launchpower*launchspeed);
            telemetry.addData("horiservopos", horiservopos);
            telemetry.addData("vertriservopos", vertiservopos);
            telemetry.addData("loopcount", countloop);
            telemetry.update();
        }
    }
}