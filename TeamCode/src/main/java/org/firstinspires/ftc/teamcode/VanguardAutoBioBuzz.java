package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import com.acmerobotics.dashboard.config.Config;

import java.util.Locale;

/**
 * Shoots, follows a path to parking, and stops.
 */
@Config
@Autonomous(name = "VanguardAutoBioBuzz", group = "Autonomous")
public class VanguardAutoBioBuzz extends LinearOpMode {

    // Waypoints are X and Y in millimeters, followed by heading in degrees.
    static final Pose2D[] FLOWER_PATH = {
            new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0),          // SHOOTING1
            new Pose2D(DistanceUnit.MM, -330, -1018, AngleUnit.DEGREES, 0),    // PICKUP
            new Pose2D(DistanceUnit.MM, -2207, -1167, AngleUnit.DEGREES, -93)  // PARKING
    };
    static final Pose2D[] HIVE_PATH = {
            new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, 0),          // SHOOTING1
            new Pose2D(DistanceUnit.MM, -2489, 33, AngleUnit.DEGREES, 0),    // PICKUP
            new Pose2D(DistanceUnit.MM, -2762, -1169, AngleUnit.DEGREES, 0)  // PARKING
    };

    public static final double LAUNCHER_TARGET_VELOCITY = 1250;
    public static final double LAUNCHER_MIN_VELOCITY = 1200;
    public static final double FEED_DURATION_SECONDS = 5.0;
    public static final double STOP_SPEED = 0.0;
    public static Pose2D[] SELECTED_PATH = FLOWER_PATH;

    private PCMSRoboticsDrive drive;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo rightintakeservo;
    private CRServo leftintakeservo;
    private CRServo windmillservo;

    private enum State {
        IDLE,
        SHOOT,
        DRIVE_TO_PARK,
        STOP
    }

    private State currentState = State.IDLE;
    private int pathStep = 0;
    private final ElapsedTime feedTimer = new ElapsedTime();
    private double feedTimeSeconds = 0;
    private boolean feeding = false;
    private double oldTime = 0.0;

    @Override
    public void runOpMode() {
        initHardware();

        try {
            telemetry.addData("Status", "Initialized and Ready");
            if (gamepad1.b) {
                SELECTED_PATH = FLOWER_PATH;
                telemetry.addData("Path", "FLOWER_PATH");
            } else if (gamepad1.y) {
                SELECTED_PATH = HIVE_PATH;
                telemetry.addData("Path", "HIVE_PATH");
            } else {
                telemetry.addData("Path", "NO_PATH_SELECTED_RIP");
            }
            telemetry.update();

            waitForStart();
            transitionTo(State.SHOOT);

            while (opModeIsActive()) {
                double newTime = getRuntime();
                double loopTime = newTime - oldTime;
                double frequency = (loopTime > 0) ? (1 / loopTime) : 0;
                oldTime = newTime;

                drive.update();
                updateStateLogic();
                updateTelemetryData(frequency);
            }
        } finally {
            stopFeedersAndLauncher();
            drive.mecanumDrive(0, 0, 0);
        }
    }

    private void initHardware() {
        drive = new VanguardDrive(hardwareMap);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftintakeservo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightintakeservo = hardwareMap.get(CRServo.class, "right_intake_servo");
        intake = hardwareMap.get(DcMotor.class, "intake");
        windmillservo = hardwareMap.get(CRServo.class, "windmillServo");

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftintakeservo.setDirection(DcMotorSimple.Direction.REVERSE);
        stopFeedersAndLauncher();
    }

    private void updateStateLogic() {
        switch (currentState) {
            case IDLE:
                stopFeedersAndLauncher();
                drive.mecanumDrive(0, 0, 0);
                break;

            case SHOOT:
                launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
                // Only count time when the feeders were actually running.
                if (feeding) {
                    feedTimeSeconds += feedTimer.seconds();
                }
                feedTimer.reset();

                if (feedTimeSeconds >= FEED_DURATION_SECONDS) {
                    stopFeedersAndLauncher();
                    transitionTo(State.DRIVE_TO_PARK);
                } else {
                    feeding = launcher.getVelocity() > LAUNCHER_MIN_VELOCITY;
                    windmillservo.setPower(feeding ? -1 : STOP_SPEED);
                    intake.setPower(feeding ? 0.75 : STOP_SPEED);
                }
                break;

            case DRIVE_TO_PARK:
                if (followPath(SELECTED_PATH)) {
                    transitionTo(State.STOP);
                }
                break;

            case STOP:
                stopFeedersAndLauncher();
                drive.mecanumDrive(0, 0, 0);
                break;
        }
    }

    // Call once per loop; move to the next waypoint only after reaching the current one.
    private boolean followPath(Pose2D[] path) {
        if (pathStep < path.length && drive.driveToLocation(path[pathStep])) {
            pathStep++;
        }
        return pathStep >= path.length;
    }

    private void stopFeedersAndLauncher() {
        leftintakeservo.setPower(STOP_SPEED);
        rightintakeservo.setPower(STOP_SPEED);
        windmillservo.setPower(STOP_SPEED);
        intake.setPower(STOP_SPEED);
        launcher.setVelocity(STOP_SPEED);
    }

    private void transitionTo(State newState) {
        currentState = newState;
        pathStep = 0;
        feedTimeSeconds = 0;
        feeding = false;
        feedTimer.reset();
    }

    private void updateTelemetryData(double frequency) {
        GoBildaPinpointDriver odo = drive.getOdo();
        if (odo != null) {
            Pose2D pos = odo.getPosition();
            String posData = String.format(Locale.US, "{X: %.3f, Y: %.3f, H: %.3f}", pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM), pos.getHeading(AngleUnit.DEGREES));
            String velData = String.format(Locale.US, "{XVel: %.3f, YVel: %.3f, HVel: %.3f}", odo.getVelX(DistanceUnit.MM), odo.getVelY(DistanceUnit.MM), odo.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));

            telemetry.addData("Position", posData);
            telemetry.addData("Velocity", velData);
            telemetry.addData("Distance to Origin", String.format(Locale.US, "%.1f mm", Math.hypot(pos.getX(DistanceUnit.MM), pos.getY(DistanceUnit.MM))));
            telemetry.addData("Pinpoint Status", odo.getDeviceStatus());
            telemetry.addData("Pinpoint Frequency", odo.getFrequency());
        }
        telemetry.addData("REV Hub Frequency", frequency);
        telemetry.addData("State", currentState);
        if (currentState == State.DRIVE_TO_PARK) {
            telemetry.addData("Waypoint", "%d / %d", pathStep + 1, FLOWER_PATH.length);
        }
        if (currentState == State.SHOOT) {
            telemetry.addData("Feed time", "%.1f / %.1f seconds", feedTimeSeconds, FEED_DURATION_SECONDS);
        }
        telemetry.addData("Current Velocity", launcher.getVelocity());
        telemetry.update();
    }
}
