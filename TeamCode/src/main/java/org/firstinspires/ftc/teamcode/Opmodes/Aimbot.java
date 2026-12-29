package org.firstinspires.ftc.teamcode.Opmodes;

import android.util.Size;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotor;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.Arrays;
import java.util.List;

@TeleOp(name = "AimbotTest", group = "Linear OpMode")
public class Aimbot extends LinearOpMode {

    // Vaakgebruikte classes, deze moeten buiten de runopmode zijn
    public static class Coords3D { // Deze class is voor de 3D coordinaten
        public double x, y, z;
        public Coords3D(double x, double y, double z) {
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    public static class Coords2D { // Deze class is voor de 2D coordinaten
        public double x, y;

        public Coords2D(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    @Override
    public void runOpMode() { // XYZ - X = Breedte, Y = Diepte, Z = Hoogte!

        // SETTINGS + SETUP VARIABLES
        boolean isTeamBlauw = true; // true = alleen Team Blauw tags, false = alleen Team Rood tags
        List<Integer> blauweTags = Arrays.asList(38, 39, 40, 41, 42, 43, 44, 45); // Alle BIOBUZZ Blauwe Hive IDs
        List<Integer> rodeTags = Arrays.asList(30, 31, 32, 33, 34, 35, 36, 37);   // Alle BIOBUZZ Rode Hive IDs
        List<Integer> toegestaneTags = isTeamBlauw ? blauweTags : rodeTags;        // Kiest automatisch de juiste lijst
        int cameraResX = 640;
        int cameraResY = 480;
        double launcherVelocity = 300.0; // in cm/s - moeten we calibraten
        int nulPositie = 5; // Op welke positie de servo van de turret start
        int maxPositie = 60; // Wat de MAX positie van de servo is voor zegmaar naar beneden richten
        double maxYawDegrees = 90.0; // Wat de MAX positie van de servo is voor naar links en rechts richten
        double yawCenterPosition = 0.5; // Als het goed is start de servo nu naar voren gericht
        boolean previousRightBumperState = false;
        boolean launcherEnabled = false;

        boolean previousShareState = false;

        Coords3D cameraOffset = new Coords3D(0, 0, 5); // XYZ - Offset van de camera relatief tot waar de ballen de turret verlaten
        Coords3D goalOffset = new Coords3D(0, 0, 0);   // XYZ - Offset van het doel relatief tot de apriltag zodat we niet op de apriltag zelf aimen
        double cameraTiltAngle = nulPositie;           // Hoeveel graden de camera gedraaid is - In principe is dit 't zelfde als de turret angle

        // Initialize de camera hier + AprilTagProcessor
        double tagBreedteCm = 8.25;

        AprilTagLibrary.Builder libBuilder = new AprilTagLibrary.Builder();
        for (int id = 30; id <= 45; id++) {
            libBuilder.addTag(id, "Tag_" + id, tagBreedteCm, DistanceUnit.CM);
        }

        AprilTagProcessor aprilTag = new AprilTagProcessor.Builder()
                .setTagLibrary(libBuilder.build())
                .setOutputUnits(DistanceUnit.CM, AngleUnit.DEGREES)
                .build();


        VisionPortal visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "TurretCam"))
                .setCameraResolution(new Size(cameraResX, cameraResY))
                .addProcessor(aprilTag)
                .build();


        Servo hoodServo = hardwareMap.get(Servo.class, "HoodServo");
        Servo yawServo = hardwareMap.get(Servo.class, "YawServo");
        DcMotor launchMotor = hardwareMap.get(DcMotor.class, "LaunchMotor");
        waitForStart();

        while (opModeIsActive()) {
            boolean currentRightBumperState = gamepad1.right_bumper;
            if (currentRightBumperState && !previousRightBumperState) {
                launcherEnabled = !launcherEnabled;
            }
            previousRightBumperState = currentRightBumperState;
            launchMotor.setPower(launcherEnabled ? 1.0 : 0.0); // Launcher aanzetten met toggle

            boolean currentShareState = gamepad1.share;
            if (currentShareState && !previousShareState) {
                isTeamBlauw = !isTeamBlauw;
                toegestaneTags = isTeamBlauw ? blauweTags : rodeTags; // Ik check hier of we team blauw of team rood zijn
            }

            previousShareState = currentShareState;
            if (isTeamBlauw) {
                gamepad1.setLedColor(0, 0, 255, 1000); // Team blauw
            } else {
                gamepad1.setLedColor(255, 0, 0, 1000); // Team rood
            }
            List<AprilTagDetection> detections = aprilTag.getDetections();

            // Kiest de dichtbijzijndste tag zodat ie niet gaat switchen tussen meerdere tags continue
            AprilTagDetection closestTag = null;
            double closestDistance = Double.MAX_VALUE;
            for (AprilTagDetection tag : detections) {
                telemetry.addData("RAW ZICHTBAAR", "ID: %d | ftcPose null?: %b", tag.id, (tag.ftcPose == null));
            }
            for (AprilTagDetection tag : detections) {
                // Sla deze tag over als hij NIET bij ons team hoort
                if (!toegestaneTags.contains(tag.id)) {
                    continue;
                }

                // Real world coördinaten in centimeters van de AprilTag - DE APRILTAG MOET WEL IN DE LIBRARY STAAN! anders werkt dit nie
                if (tag.ftcPose != null) {
                    double dist = Math.hypot(tag.ftcPose.x, tag.ftcPose.y);
                    if (dist < closestDistance) {
                        closestDistance = dist;
                        closestTag = tag;
                    }
                }
            }

            // 2. Voer de berekening alleen uit op de dichtstbijzijnde tag (als er eentje is gevonden)
            if (closestTag != null) {
                // Hier krijg je de Tag ID, zodat we weten welke het op het veld is
                int id = closestTag.id;

                // XY coördinaten van de tag op het camerabeeld - dis in pixels
                double pixelX = closestTag.center.x;
                double pixelY = closestTag.center.y;

                double xCm = closestTag.ftcPose.x;
                double yCm = closestTag.ftcPose.y;
                double zCm = closestTag.ftcPose.z;

                // Camera kanteling corrigeren en offsets optellen -- A.K.A zorgen dat de launcher niet door kleine errors er steeds naast gaat
                double tiltRad = Math.toRadians(cameraTiltAngle);
                double yFlat = yCm * Math.cos(tiltRad) - zCm * Math.sin(tiltRad);
                double zFlat = yCm * Math.sin(tiltRad) + zCm * Math.cos(tiltRad);

                Coords3D target = new Coords3D(
                        xCm + cameraOffset.x + goalOffset.x,
                        yFlat + cameraOffset.y + goalOffset.y,
                        zFlat + cameraOffset.z + goalOffset.z
                );

                // Horizontale draaihoek van de turret berekenen (in graden) -- A.K.A moet ie naar links of naar rechts draaien
                double turretYawDegrees = Math.toDegrees(Math.atan2(target.x, target.y));

                // Afstand over de vloer en schiethoek (hood angle) berekenen -- A.K.A uitrekenen waar alles heen moet.
                double distance = Math.hypot(target.x, target.y); // Rechte afstand op de vloer in cm
                double g = 981.24; // Zwaartekracht in cm/s² -- Dit is de zwaartekracht in Delft
                double v2 = launcherVelocity * launcherVelocity;
                double v4 = v2 * v2;

                double discriminant = v4 - g * (g * distance * distance + 2 * target.z * v2);

                if (discriminant >= 0) {
                    // Gebruik '+' voor een hoge boog, of '-' voor een vlakkere baan -- als je + doet dan launcht ie bijv. met 70 graden, doe je - dat launcht ie met like 30 graden, komt op hetzelfde uit maar de ene is direct de ander met een hoge parabool
                    double hoodAngleRad = Math.atan((v2 + Math.sqrt(discriminant)) / (g * distance));
                    double hoodAngleDegrees = Math.toDegrees(hoodAngleRad);
                    double hoodServoAngle = 90.0 - hoodAngleDegrees - nulPositie; // ServoPositie berekenen
                    hoodServoAngle = Math.max(nulPositie, Math.min(maxPositie, hoodServoAngle)); // Zorgen dat ie niet langs de max-positie gaat
                    double hoodServoPosition = hoodServoAngle / 180.0; // Servopositie in een value van 0-1 er vanuitgaand dat de servo 180 graden is.
                    double yawServoPosition = yawCenterPosition - (yawClamped / 180.0);

                    telemetry.addData("Team", isTeamBlauw ? "BLAUW" : "ROOD");
                    telemetry.addData("Dichtstbijzijnde Tag ID", id);
                    telemetry.addData("Turret Yaw", "%.1f graden", turretYawDegrees);
                    telemetry.addData("Hood Angle", "%.1f graden", hoodAngleDegrees);
                    telemetry.addData("Servo Angle", "%.1f graden", servoAngle);
                    hoodServo.setPosition(HoodservoPosition);
                    yawServo.setPosition(yawServoPosition);
                } else {
                    telemetry.addLine("Doel is buiten bereik met huidige LauncherVelocity!");
                }

            } else {
                // Als er geen apriltag is blijft de turret op zijn positie zodat ie niet per ongeluk een keer keihard terug gaat naar zijn oude positie
                telemetry.addData("Status", "Geen AprilTag gedetecteerd voor team %s", isTeamBlauw ? "BLAUW" : "ROOD");
            }
            telemetry.update();
        }
        visionPortal.close();
    }
}