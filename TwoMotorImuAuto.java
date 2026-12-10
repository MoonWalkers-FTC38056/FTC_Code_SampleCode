package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@Autonomous(name = "2-Motor Encoder + IMU Auto")
public class TwoMotorImuAuto extends OpMode {

    private DcMotor leftDrive, rightDrive, intake;
    private DcMotorEx launcher;
    private CRServo leftIntakeServo, rightIntakeServo, windmill;
    private IMU imu;

    // --- ROBOT CONSTANTS (Adjust for your Starter Bot) ---
    // Example: goBILDA 312 RPM motor = 537.7 ticks/rev; 96mm (3.78 in) wheels; 1:1 chain/gear ratio
    static final double MOTOR_TICKS_PER_REV = 537.7;
    static final double EXTERNAL_GEAR_RATIO = 1.0; // Change to (wheelTeeth / motorTeeth) if geared/chained
    static final double WHEEL_DIAMETER_IN = 3.7795; // 96mm in inches (use 4.0945 for 104mm)
    static final double TICKS_PER_INCH = (MOTOR_TICKS_PER_REV * EXTERNAL_GEAR_RATIO) / (WHEEL_DIAMETER_IN * Math.PI);

    // --- TUNING CONSTANTS ---
    static final double DRIVE_KP = 0.02;           // Steering correction while driving straight
    static final double TURN_KP = 0.012;           // Turn speed proportional gain
    static final double TURN_KD = 0.0015;          // Turn braking derivative gain
    static final double BASE_MIN_TURN_POWER = 0.24; // Minimum power to overcome 6-wheel scrub friction
    static final double HEADING_TOLERANCE = 1.5;   // Acceptable angle error in degrees
    static final double SETTLE_TIME_SEC = 0.25;    // Time robot must stay within tolerance to finish turn

    enum State { DRIVE_FORWARD, TURN_LEFT_90, DRIVE_TO_PARK, DONE }
    State currentState = State.DRIVE_FORWARD;
    boolean stateInitialized = false;

    // Turn control tracking variables
    private ElapsedTime settleTimer = new ElapsedTime();
    private double lastError = 0;
    private double lastTime = 0;
    private double stallBoost = 0;

    @Override
    public void init() {
        // Match these names to your Driver Station Robot Configuration
        leftDrive = hardwareMap.get(DcMotor.class, "left_drive");
        rightDrive = hardwareMap.get(DcMotor.class, "right_drive");

        // Reverse one side so positive power moves both sides forward
        leftDrive.setDirection(DcMotorSimple.Direction.FORWARD);
        rightDrive.setDirection(DcMotorSimple.Direction.REVERSE);

        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Initialize Control Hub IMU (match Logo & USB orientation to how your hub is mounted)
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters params = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        ));
        imu.initialize(params);

        // Additional Starter Bot mechanisms
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake_servo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake_servo");
        windmill = hardwareMap.get(CRServo.class, "windmill");

        intake.setDirection(DcMotor.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Status", "Initialized - Press Play to Reset Yaw & Start");
    }

    @Override
    public void start() {
        // Reset yaw right when Play is pressed so pre-match bumps don't skew 0 degrees
        imu.resetYaw();
    }

    @Override
    public void loop() {
        switch (currentState) {
            case DRIVE_FORWARD:
                // Drive 24 inches forward while holding 0 degrees heading
                if (driveStraight(24.0, 0.5, 0.0)) {
                    transitionTo(State.TURN_LEFT_90);
                }
                break;

            case TURN_LEFT_90:
                // Turn counter-clockwise (left) to +90 degrees
                if (turnToAngle(90.0, 0.5)) {
                    transitionTo(State.DRIVE_TO_PARK);
                }
                break;

            case DRIVE_TO_PARK:
                // Drive 18 inches forward while holding +90 degrees heading
                if (driveStraight(18.0, 0.5, 90.0)) {
                    transitionTo(State.DONE);
                }
                break;

            case DONE:
                stopMotors();
                break;
        }

        telemetry.addData("State", currentState);
        telemetry.addData("Heading (deg)", "%.1f", getHeading());
        telemetry.addData("Stall Boost", "%.3f", stallBoost);
        telemetry.addData("Left Ticks", leftDrive.getCurrentPosition());
        telemetry.addData("Right Ticks", rightDrive.getCurrentPosition());
    }

    // =========================================================================
    // HELPER METHODS
    // =========================================================================

    private boolean driveStraight(double inches, double maxSpeed, double targetHeading) {
        int targetTicks = (int) Math.round(inches * TICKS_PER_INCH);

        if (!stateInitialized) {
            leftDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

            // Use RUN_USING_ENCODER so internal PID doesn't fight manual steering corrections
            leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

            stateInitialized = true;
        }

        double avgTicks = (Math.abs(leftDrive.getCurrentPosition()) + Math.abs(rightDrive.getCurrentPosition())) / 2.0;

        if (avgTicks >= Math.abs(targetTicks)) {
            stopMotors();
            return true;
        }

        // Heading correction keeps the robot from drifting left or right
        double error = normalizeAngle(targetHeading - getHeading());
        double turnCorrection = error * DRIVE_KP;

        double direction = Math.signum(inches);
        double leftPower = Range.clip((maxSpeed * direction) - turnCorrection, -1.0, 1.0);
        double rightPower = Range.clip((maxSpeed * direction) + turnCorrection, -1.0, 1.0);

        leftDrive.setPower(leftPower);
        rightDrive.setPower(rightPower);

        return false;
    }

    private boolean turnToAngle(double targetAngle, double maxSpeed) {
        if (!stateInitialized) {
            leftDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            rightDrive.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            settleTimer.reset();
            lastError = normalizeAngle(targetAngle - getHeading());
            lastTime = getRuntime();
            stallBoost = 0;
            stateInitialized = true;
        }

        double currentTime = getRuntime();
        double dt = currentTime - lastTime;
        double error = normalizeAngle(targetAngle - getHeading());

        // Check if within tolerance and settled
        if (Math.abs(error) <= HEADING_TOLERANCE) {
            stopMotors();
            stallBoost = 0;
            if (settleTimer.seconds() >= SETTLE_TIME_SEC) {
                return true;
            }
            return false;
        } else {
            settleTimer.reset();
        }

        // PD Calculation
        double derivative = (dt > 0) ? (error - lastError) / dt : 0;
        double turnPower = (error * TURN_KP) + (derivative * TURN_KD);

        // Anti-stall boost: ramps up minimum power if the robot stops moving while still off target
        if (Math.abs(error) > HEADING_TOLERANCE && Math.abs(derivative) < 1.5) {
            stallBoost += 0.002;
        } else {
            stallBoost = 0;
        }

        double effectiveMinPower = Range.clip(BASE_MIN_TURN_POWER + stallBoost, BASE_MIN_TURN_POWER, 0.40);
        if (Math.abs(turnPower) < effectiveMinPower) {
            turnPower = Math.copySign(effectiveMinPower, turnPower);
        }

        turnPower = Range.clip(turnPower, -maxSpeed, maxSpeed);

        // Positive error (CCW / left turn) -> left side backward, right side forward
        leftDrive.setPower(-turnPower);
        rightDrive.setPower(turnPower);

        lastError = error;
        lastTime = currentTime;
        return false;
    }

    private void transitionTo(State nextState) {
        currentState = nextState;
        stateInitialized = false;
    }

    private double getHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private double normalizeAngle(double angle) {
        while (angle > 180) angle -= 360;
        while (angle <= -180) angle += 360;
        return angle;
    }

    private void stopMotors() {
        leftDrive.setPower(0);
        rightDrive.setPower(0);
    }
}
