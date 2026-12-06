package org.firstinspires.ftc.teamtestcode.functiontest.cameratest;

import com.pedropathing.localization.Localizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamtestcode.other.robot.opmode.FieldPoints;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalAim;
import org.firstinspires.ftc.teamtestcode.other.robot.opmode.GoalScanner;
import org.firstinspires.ftc.teamtestcode.panels.PanelsBridge;
import org.firstinspires.ftc.teamtestcode.other.robot.pedroPathing.Constants;

public abstract class CameraTestBase extends OpMode {

    protected static final double STICK_DEADZONE = 0.12;
    private static final double STATUS_READ_SECONDS = 0.5;

    protected GoalScanner scanner;
    protected Localizer localizer;
    protected String localizerFault = "";
    protected GoalScanner.Alliance alliance = FieldPoints.DEFAULT_ALLIANCE;
    protected Pose pose;
    protected double turnRateDegPerSec = 0.0;

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;
    private double lastHeading = Double.NaN;
    private double lastHeadingAt = -1.0;
    private GoBildaPinpointDriver pinpoint;
    private String pinpointStatus = "not read yet";
    private double statusReadAt = -1.0;
    private Pose zeroPose = null;
    private double zeroAt = 0.0;
    private boolean sticksTouched = false;

    protected abstract String testName();

    protected abstract String[] instructions();

    protected boolean usesDrive() {
        return true;
    }

    protected void testInit() {
    }

    protected abstract void testLoop();

    protected void testStop() {
    }

    @Override
    public final void init() {
        try {
            localizer = Constants.createLocalizer(hardwareMap);
            localizer.setPose(GoalAim.startPose(alliance));
        } catch (RuntimeException e) {
            localizer = null;
            localizerFault = e.getMessage();
        }
        if (usesDrive()) {
            leftFront = motor(Constants.FRONT_LEFT_MOTOR_NAME, true);
            leftBack = motor(Constants.BACK_LEFT_MOTOR_NAME, true);
            rightFront = motor(Constants.FRONT_RIGHT_MOTOR_NAME, false);
            rightBack = motor(Constants.BACK_RIGHT_MOTOR_NAME, false);
        } else {
            for (String name : new String[]{Constants.FRONT_LEFT_MOTOR_NAME, Constants.BACK_LEFT_MOTOR_NAME,
                    Constants.FRONT_RIGHT_MOTOR_NAME, Constants.BACK_RIGHT_MOTOR_NAME}) {
                DcMotor m = hardwareMap.tryGet(DcMotor.class, name);
                if (m != null) {
                    m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                    m.setPower(0.0);
                }
            }
        }
        try {
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.PINPOINT_NAME);
        } catch (RuntimeException e) {
            pinpoint = null;
            pinpointStatus = "not found";
        }
        scanner = new GoalScanner(hardwareMap, true);
        testInit();
    }

    @Override
    public final void init_loop() {
        GoalScanner.Alliance picked = alliance;
        if (gamepad1.x) {
            picked = GoalScanner.Alliance.BLUE;
        }
        if (gamepad1.b && !gamepad1.start) {
            picked = GoalScanner.Alliance.RED;
        }
        if (picked != alliance || gamepad1.backWasPressed()) {
            alliance = picked;
            rezero();
        }
        sense();
        header();
        telemetry.addData("ALLIANCE", "%s   (gp1 X = BLUE, B = RED, BACK = re-zero at start pose)", alliance);
        telemetry.addLine("Wait for camera STREAMING, then press START.");
        telemetry.update();
    }

    @Override
    public final void loop() {
        if (gamepad1.backWasPressed()) {
            rezero();
        }
        sense();
        header();
        testLoop();
        telemetry.update();
    }

    @Override
    public final void stop() {
        drive(0.0, 0.0, 0.0);
        testStop();
        scanner.close();
    }

    private void rezero() {
        if (localizer != null) {
            localizer.setPose(GoalAim.startPose(alliance));
        }
        lastHeading = Double.NaN;
        zeroPose = null;
        sticksTouched = false;
    }

    private void sense() {
        pose = null;
        if (localizer != null) {
            localizer.update();
            pose = localizer.pose();
        }
        double now = getRuntime();
        if (pinpoint != null && (statusReadAt < 0 || now - statusReadAt >= STATUS_READ_SECONDS)) {
            statusReadAt = now;
            try {
                pinpointStatus = pinpoint.getDeviceStatus().name();
            } catch (RuntimeException e) {
                pinpointStatus = "read failed";
            }
        }
        if (Math.abs(gamepad1.left_stick_x) > STICK_DEADZONE || Math.abs(gamepad1.left_stick_y) > STICK_DEADZONE
                || Math.abs(gamepad1.right_stick_x) > STICK_DEADZONE) {
            sticksTouched = true;
        }
        if (pose != null && zeroPose == null) {
            zeroPose = pose;
            zeroAt = now;
        }
        if (pose != null) {
            if (!Double.isNaN(lastHeading) && now > lastHeadingAt) {
                double rate = Math.toDegrees(GoalAim.normalizeRadians(pose.heading() - lastHeading)) / (now - lastHeadingAt);
                turnRateDegPerSec += 0.3 * (Math.abs(rate) - turnRateDegPerSec);
            }
            lastHeading = pose.heading();
            lastHeadingAt = now;
        }
        scanner.update(pose);
        PanelsBridge.drawRobot(pose);
    }

    private void header() {
        telemetry.addLine("== " + testName() + " ==");
        for (String line : instructions()) {
            telemetry.addLine(line);
        }
        telemetry.addData("Camera", scanner.isAvailable() ? scanner.cameraState() : "NOT AVAILABLE  " + scanner.fault());
        if (pose == null) {
            telemetry.addData("Pose", "NO LOCALIZER  %s", localizerFault);
        } else {
            telemetry.addData("Pose", "%s   turning %.0f deg/s", GoalAim.formatPose(pose), turnRateDegPerSec);
            telemetry.addData("Pinpoint", "%s%s", pinpointStatus,
                    "READY".equals(pinpointStatus) ? "" : "  !! must say READY - keep the robot still, or power-cycle it");
            if (zeroPose != null) {
                double moved = Math.hypot(pose.x() - zeroPose.x(), pose.y() - zeroPose.y());
                double turned = Math.toDegrees(GoalAim.normalizeRadians(pose.heading() - zeroPose.heading()));
                telemetry.addData("Pose drift", "%.2f in  %+.2f deg in %.0f s since zero (BACK)%s", moved, turned,
                        getRuntime() - zeroAt,
                        sticksTouched ? "  (sticks were used)"
                                : moved > 0.5 || Math.abs(turned) > 1.0 ? "  !! robot not moved but pose changed" : "  OK");
            }
        }
    }

    protected void driveFromSticks(double scale, double extraYaw) {
        drive(deadzone(-gamepad1.left_stick_y) * scale, deadzone(gamepad1.left_stick_x) * scale,
                deadzone(gamepad1.right_stick_x) * scale + extraYaw);
    }

    protected void drive(double axial, double lateral, double yaw) {
        if (leftFront == null) {
            return;
        }
        double[] p = {axial + lateral + yaw, axial - lateral + yaw, axial - lateral - yaw, axial + lateral - yaw};
        double max = 1.0;
        for (double v : p) {
            max = Math.max(max, Math.abs(v));
        }
        leftFront.setPower(p[0] / max);
        leftBack.setPower(p[1] / max);
        rightFront.setPower(p[2] / max);
        rightBack.setPower(p[3] / max);
    }

    protected double aimYaw(double headingErrorRadians) {
        if (Math.abs(Math.toDegrees(headingErrorRadians)) <= Constants.AIM_TOLERANCE_DEGREES) {
            return 0.0;
        }
        double power = Range.clip(Math.abs(headingErrorRadians) * Constants.AIM_KP,
                Constants.AIM_MIN_TURN_POWER, Constants.AIM_MAX_TURN_POWER);
        return -Math.signum(headingErrorRadians) * power;
    }

    protected static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0.0 : Range.clip(value, -1.0, 1.0);
    }

    protected double mapBearingDegrees(Pose goal) {
        double dx = goal.x() - pose.x();
        double dy = goal.y() - pose.y();
        double forward = dx * Math.cos(pose.heading()) + dy * Math.sin(pose.heading());
        double left = -dx * Math.sin(pose.heading()) + dy * Math.cos(pose.heading());
        return Math.toDegrees(Math.atan2(left, forward));
    }

    protected double mapDistance(Pose goal) {
        return Math.hypot(goal.x() - pose.x(), goal.y() - pose.y());
    }

    private DcMotor motor(String name, boolean left) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(left ? Constants.LEFT_SIDE_DIRECTION : Constants.RIGHT_SIDE_DIRECTION);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setPower(0.0);
        return m;
    }
}
