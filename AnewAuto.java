package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Autonomous(name = "AnewAuto", group = "Match", preselectTeleOp = "AnewTeleopOdo")
public class AnewAuto extends LinearOpMode {

    DcMotorEx intakeL, intakeR, shooter;
    DcMotorEx leftFront, leftBack, rightFront, rightBack;
    Servo blocker;
    GoBildaPinpointDriver pinpoint;

    double open = 0.5;
    double closed = 0.1;

    double trim = 0;
    double[] spot = {-29.15, 22.2, 1370}; // spot B from TeleOp: offset from the CELL + velocity
    double shootTime = 2.0;               // seconds of feeding once at the spot

    // park: RED LOADING ZONE is on the red wall, rear side (y 24 to 47, 12 in deep). BLUE is the same rotated
    // square to the wall at x -62: back edge ~3 in off the wall (keeps LEAVE), back 9 in still inside the zone (PARK)
    double parkX = -62, parkY = 35.5;

    // last known position + alliance, read by AnewTeleopOdo (the Pinpoint resets when TeleOp starts)
    public static Pose2D savedPose = null;
    public static boolean savedRed = true;

    boolean red = true;          // init: dpad left = RED, dpad right = BLUE
    boolean leftCellUp = false;  // match start: the RIGHT CELL is up (seen from your own wall). Back = switch
    double robotHalfLength = 7.1;

    @Override
    public void runOpMode() {
        ini();

        while (opModeInInit()) {
            if (gamepad1.dpadLeftWasPressed()) red = true;
            if (gamepad1.dpadRightWasPressed()) red = false;
            if (gamepad1.backWasPressed()) leftCellUp = !leftCellUp;
            telemetry.addData("Alliance", red ? "RED  (dpad right = blue)" : "BLUE  (dpad left = red)");
            telemetry.addData("Up CELL", (leftCellUp ? "LEFT" : "RIGHT") + "  (back = switch)");
            telemetry.addLine("Shooter end against your alliance wall, centered on the middle seam");
            telemetry.update();
        }

        double startX = red ? -72 + robotHalfLength : 72 - robotHalfLength;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startX, 0, AngleUnit.DEGREES, red ? 0 : 180));
        savedRed = red;

        double cellX = red ? -12.75 : 12.75;
        double cellY = (leftCellUp == red) ? 19 : -19;
        double spotX = cellX + (red ? spot[0] : -spot[0]);
        double spotY = cellY + (cellY > 0 ? spot[1] : -spot[1]);
        ElapsedTime timer = new ElapsedTime();

        // 1. drive to the spot and aim, flywheel spinning up on the way
        while (opModeIsActive() && timer.seconds() < 6) {
            pinpoint.update();
            boolean there = driveTo(spotX, spotY, aimAt(cellX, cellY));
            spinShooter(spot[2]);
            if (there) break;
        }

        // 2. shoot: hold the spot and aim, feed whenever the flywheel is at speed
        timer.reset();
        while (opModeIsActive() && timer.seconds() < shootTime) {
            pinpoint.update();
            driveTo(spotX, spotY, aimAt(cellX, cellY));
            intakeL.setPower(1);
            intakeR.setPower(1);
            if (spinShooter(spot[2])) blocker.setPosition(open);
        }
        shooter.setPower(0);
        intakeL.setPower(0);
        intakeR.setPower(0);
        blocker.setPosition(closed);

        // 3. park in the LOADING ZONE, square to the wall (shooter end toward the wall, like the start)
        double tx = red ? parkX : -parkX;
        double ty = red ? parkY : -parkY;
        double parkHeading = red ? 0 : 180;
        timer.reset();
        while (opModeIsActive() && timer.seconds() < 5) {
            pinpoint.update();
            if (driveTo(tx, ty, parkHeading)) break;
        }
        drive(0, 0, 0);

        while (opModeIsActive()) {
            pinpoint.update();
            savedPose = pinpoint.getPosition();
            telemetry.addData("done, x / y / heading", "%.1f / %.1f / %.1f",
                    pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                    pinpoint.getHeading(AngleUnit.DEGREES));
            telemetry.update();
        }
    }

    // heading that points the shooter (back of the robot) at the CELL
    public double aimAt(double cellX, double cellY) {
        Pose2D pose = pinpoint.getPosition();
        return Math.toDegrees(Math.atan2(cellY - pose.getY(DistanceUnit.INCH), cellX - pose.getX(DistanceUnit.INCH))) + 180 + trim;
    }

    // same math as TeleOp B; returns true when within 1.5 in and 2 deg
    public boolean driveTo(double tx, double ty, double targetHeading) {
        Pose2D pose = pinpoint.getPosition();
        savedPose = pose;
        double px = pose.getX(DistanceUnit.INCH);
        double py = pose.getY(DistanceUnit.INCH);
        double heading = pose.getHeading(AngleUnit.DEGREES);

        double ex = tx - px;
        double ey = ty - py;
        double dist = Math.hypot(ex, ey);
        double error = AngleUnit.normalizeDegrees(targetHeading - heading);

        double x = 0, y = 0, rx = 0;
        if (dist > 1) {
            double h = Math.toRadians(heading);
            double forward = ex * Math.cos(h) + ey * Math.sin(h);
            double left = -ex * Math.sin(h) + ey * Math.cos(h);
            double power = Math.min(1, 0.06 * dist + 0.1);
            y = power * forward / dist;
            x = -power * left / dist;
        }
        if (Math.abs(error) > 1.5) {
            rx = -(error * 0.02 + 0.1 * Math.signum(error));
        }
        drive(x, y, rx);

        telemetry.addData("dist / aim error", "%.1f / %.1f", dist, error);
        telemetry.update();
        return dist < 1.5 && Math.abs(error) < 2;
    }

    public void drive(double x, double y, double rx) {
        leftFront.setPower((y - rx + x) * 0.5);
        leftBack.setPower((y - rx - x) * 0.5);
        rightFront.setPower((y + rx - x) * 0.5);
        rightBack.setPower((y + rx + x) * 0.5);
    }

    // bang-bang like TeleOp; returns true when within 50 of the target
    public boolean spinShooter(double target) {
        double currentVelo = Math.abs(shooter.getVelocity());
        shooter.setPower(currentVelo < target ? 1 : 0);
        return Math.abs(currentVelo - target) < 50;
    }

    public void ini() {
        intakeR = hardwareMap.get(DcMotorEx.class, "R");
        intakeL = hardwareMap.get(DcMotorEx.class, "L");

        leftFront = hardwareMap.get(DcMotorEx.class, "leftFront");
        leftBack = hardwareMap.get(DcMotorEx.class, "leftBack");
        rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
        rightBack = hardwareMap.get(DcMotorEx.class, "rightBack");

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        leftFront.setDirection(DcMotorEx.Direction.REVERSE);
        leftBack.setDirection(DcMotorEx.Direction.REVERSE);
        intakeR.setDirection(DcMotorEx.Direction.REVERSE);

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        blocker = hardwareMap.get(Servo.class, "blocker");
        blocker.setPosition(closed);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setOffsets(30, 0, DistanceUnit.MM);
        pinpoint.setEncoderResolution(35.133, DistanceUnit.MM);
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pinpoint.resetPosAndIMU(); // auton starts fresh; TeleOp loads savedPose
    }
}