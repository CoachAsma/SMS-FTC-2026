package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@TeleOp(name = "AnewTeleopOdo", group = "Match")
public class AnewTeleopOdo extends LinearOpMode {

    DcMotorEx intakeL, intakeR, shooter;
    DcMotorEx leftFront, leftBack, rightFront, rightBack;
    Servo blocker;
    GoBildaPinpointDriver pinpoint;

    double open = 0.5;
    double closed = 0.1;

    double trim = 0;            // aim was spot on at 0 in testing

    // 3 secure spots: offset from the CELL + velocity, measured for the RED LEFT CELL
    // x points toward your own wall, y points away from the field's middle line, so they mirror to all 4 CELLS
    // hold dpad up/down while shooting = +-20 for that shot
    double[][] spots = {
            {-29.15, 22.2, 1370},   // B: -41.9, 41.2 your chosen spot
            {-21.85, 26.1, 1390},   // X: -34.6, 45.1 scored at 1380 and 1400
            {-24.9, 23.65, 1360}    // Y: -37.65, 42.65 scored twice at 1360
    };
    int spot = 0;               // last spot picked, A shoots at its velocity

    boolean red = true;         // pick during init (either gamepad): dpad left = RED, dpad right = BLUE
    boolean leftCellUp = true;  // LEFT/RIGHT as seen standing behind your own alliance wall. Back = switch
    double robotHalfLength = 7.1; // from CAD: drive center to back of frame

    @Override
    public void runOpMode() {
        ini();

        // auton saves its position in AnewAuto.savedPose (null = no auton since the robot app started)
        Pose2D saved = AnewAuto.savedPose;
        if (saved != null) red = AnewAuto.savedRed;
        int reloads = 0;

        // practice without auton: X during init resets to the start spot. Both gamepads work everywhere
        while (opModeInInit()) {
            boolean redPick = gamepad1.dpadLeftWasPressed() | gamepad2.dpadLeftWasPressed();
            boolean bluePick = gamepad1.dpadRightWasPressed() | gamepad2.dpadRightWasPressed();
            boolean backPick = gamepad1.backWasPressed() | gamepad2.backWasPressed();
            boolean xPick = gamepad1.xWasPressed() | gamepad2.xWasPressed();
            if (redPick) red = true;
            if (bluePick) red = false;
            if (backPick) leftCellUp = !leftCellUp;
            if (xPick) {
                resetPose();
                saved = null; // start spot chosen, stop restoring the auton position
            }
            pinpoint.update();

            // the robot sits still during init, so if the Pinpoint reads anything other than the saved
            // auton position it was reset (rebooted): write the saved position back
            boolean ready = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
            if (saved != null && ready
                    && (Math.abs(pinpoint.getPosX(DistanceUnit.INCH) - saved.getX(DistanceUnit.INCH)) > 1
                    || Math.abs(pinpoint.getPosY(DistanceUnit.INCH) - saved.getY(DistanceUnit.INCH)) > 1
                    || Math.abs(AngleUnit.normalizeDegrees(pinpoint.getHeading(AngleUnit.DEGREES)
                    - saved.getHeading(AngleUnit.DEGREES))) > 2)) {
                pinpoint.setPosition(saved);
                reloads++;
            }

            telemetry.addData("Alliance", red ? "RED  (dpad right = blue)" : "BLUE  (dpad left = red)");
            telemetry.addData("Up CELL", (leftCellUp ? "LEFT" : "RIGHT") + "  (back = switch)");
            telemetry.addData("Pinpoint now", "%.1f / %.1f / %.1f  (%s)", pinpoint.getPosX(DistanceUnit.INCH),
                    pinpoint.getPosY(DistanceUnit.INCH), pinpoint.getHeading(AngleUnit.DEGREES), pinpoint.getDeviceStatus());
            if (saved != null) {
                telemetry.addData("Auton saved", "%.1f / %.1f / %.1f", saved.getX(DistanceUnit.INCH),
                        saved.getY(DistanceUnit.INCH), saved.getHeading(AngleUnit.DEGREES));
                telemetry.addData("Restored", reloads == 0 ? "not needed, Pinpoint kept it" : reloads + " time(s), Pinpoint had been reset");
            } else {
                telemetry.addLine("No auton position. Put the robot at the start spot and press X");
            }
            telemetry.update();
        }
        AnewAuto.savedPose = null; // used up, a later practice run starts fresh

        while (opModeIsActive()) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            double px = pose.getX(DistanceUnit.INCH);
            double py = pose.getY(DistanceUnit.INCH);
            double heading = pose.getHeading(AngleUnit.DEGREES);

            // both gamepads have every control; sticks are added together
            boolean backPress = gamepad1.backWasPressed() | gamepad2.backWasPressed();
            boolean resetPress = gamepad1.rightStickButtonWasPressed() | gamepad2.rightStickButtonWasPressed();
            if (backPress) leftCellUp = !leftCellUp;
            if (resetPress) resetPose(); // click right stick, only at the start spot

            boolean b = gamepad1.b || gamepad2.b;
            boolean xButton = gamepad1.x || gamepad2.x;
            boolean yButton = gamepad1.y || gamepad2.y;
            boolean a = gamepad1.a || gamepad2.a;
            boolean going = b || xButton || yButton;
            if (b) spot = 0;
            else if (xButton) spot = 1;
            else if (yButton) spot = 2;

            // field coords in inches: origin = field center, x toward the blue wall
            // the robot starts facing +x on red, -x on blue, so "left" is +y on red and -y on blue
            double cellX = red ? -12.75 : 12.75;
            double cellY = (leftCellUp == red) ? 19 : -19;
            double spotX = cellX + (red ? spots[spot][0] : -spots[spot][0]);
            double spotY = cellY + (cellY > 0 ? spots[spot][1] : -spots[spot][1]);
            double ex = spotX - px;
            double ey = spotY - py;
            double dist = Math.hypot(ex, ey);

            double x = Math.max(-1, Math.min(1, gamepad1.left_stick_x + gamepad2.left_stick_x));
            double y = Math.max(-1, Math.min(1, -gamepad1.left_stick_y - gamepad2.left_stick_y));
            double rx = Math.max(-1, Math.min(1, gamepad1.right_stick_x + gamepad2.right_stick_x));

            // +180: the shooter is on the back, opposite the intake
            double aim = Math.toDegrees(Math.atan2(cellY - py, cellX - px)) + 180 + trim;
            double error = AngleUnit.normalizeDegrees(aim - heading);
            if (going || a) { // B, X or Y: aim + slide onto that spot. A alone: aim only
                if (going && dist > 1) {
                    double h = Math.toRadians(heading);
                    double forward = ex * Math.cos(h) + ey * Math.sin(h);
                    double left = -ex * Math.sin(h) + ey * Math.cos(h);
                    double kpDrive = 0.06;
                    double kfDrive = 0.1;
                    double power = Math.min(1, kpDrive * dist + kfDrive);
                    y = power * forward / dist;
                    x = -power * left / dist;
                } else if (going) {
                    x = 0;
                    y = 0;
                }

                double tolerance = 1.5;
                double kp = 0.02;
                double kf = 0.1;
                if (Math.abs(error) > tolerance) {
                    rx = -(error * kp + kf * Math.signum(error));
                } else {
                    rx = 0;
                }
            }

            double currentVelo = Math.abs(shooter.getVelocity());
            double shotVelocity = spots[spot][2];
            if (gamepad1.dpad_up || gamepad2.dpad_up) shotVelocity += 20;
            if (gamepad1.dpad_down || gamepad2.dpad_down) shotVelocity -= 20;
            double intakeIn = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
            double intakeOut = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);

            if (a) { // hold A to shoot
                intakeL.setPower(1);
                intakeR.setPower(1);
                if (currentVelo < shotVelocity) {
                    shooter.setPower(1);
                } else {
                    shooter.setPower(0);
                }
                if (Math.abs(currentVelo - shotVelocity) < 50) {
                    blocker.setPosition(open);
                }
            } else {
                shooter.setPower(0);
                if (intakeIn > 0.1) {
                    blocker.setPosition(closed);
                    intakeL.setPower(1);
                    intakeR.setPower(1);
                } else if (intakeOut > 0.1) {
                    intakeL.setPower(-1);
                    intakeR.setPower(-1);
                    blocker.setPosition(open);
                } else {
                    intakeL.setPower(0);
                    intakeR.setPower(0);
                    blocker.setPosition(closed);
                }
            }

            double frontLeftPower = (y - rx + x) * 0.8;
            double backLeftPower = (y - rx - x) * 0.8;
            double frontRightPower = (y + rx - x) * 0.8;
            double backRightPower = (y + rx + x) * 0.8;

            leftFront.setPower(frontLeftPower);
            leftBack.setPower(backLeftPower);
            rightFront.setPower(frontRightPower);
            rightBack.setPower(backRightPower);

            boolean ready = dist < 1.5 && Math.abs(error) < 2;
            telemetry.addData("SPOT " + "BXY".charAt(spot), ready ? "READY - SHOOT" : String.format("%.1f in away", dist));
            telemetry.addData("target", (red ? "RED " : "BLUE ") + (leftCellUp ? "LEFT CELL" : "RIGHT CELL"));
            telemetry.addData("aim error", "%.1f", error);
            telemetry.addData("velocity / current", "%.0f / %.0f", shotVelocity, currentVelo);
            telemetry.addData("x / y / heading", "%.1f / %.1f / %.1f", px, py, heading);
            telemetry.update();
        }
    }

    public void resetPose() {
        double startX = red ? -72 + robotHalfLength : 72 - robotHalfLength;
        double startHeading = red ? 0 : 180;
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, startX, 0, AngleUnit.DEGREES, startHeading));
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
        pinpoint.setOffsets(30, 0, DistanceUnit.MM);                  // from OdoCheck
        pinpoint.setEncoderResolution(35.133, DistanceUnit.MM);       // from OdoCheck
        pinpoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.FORWARD);
        // no reset here: runOpMode loads the position auton saved
    }
}