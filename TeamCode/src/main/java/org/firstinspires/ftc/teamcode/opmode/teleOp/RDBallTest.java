package org.firstinspires.ftc.teamcode.opmode.teleOp;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.opmode.RdBallCamera;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

@Configurable
@TeleOp(name = "RD Ball Test", group = "Testing")
public class RDBallTest extends OpMode {

    public static double CALIBRATION_DISTANCE_INCHES = 24.0;

    private static final int MAX_BALLS_SHOWN = 5;

    private static final class Ball {
        String color;
        double pixelX;
        double pixelY;
        double radius;
        double ahead;
        double right;
        double distance;
        double angle;
    }

    private final String[] names = {"YELLOW", "RED", "BLUE"};
    private final ColorRange[] ranges = {ColorRange.YELLOW, ColorRange.RED, ColorRange.BLUE};
    private final int[] boxColors = {0xFFFFFF00, 0xFFFF0000, 0xFF0000FF};
    private final boolean[] enabled = {true, true, true};
    private final ColorBlobLocatorProcessor[] locators = new ColorBlobLocatorProcessor[3];

    private VisionPortal portal;
    private String fault = "";
    private String calibrationNote = "not calibrated yet - distances are a first guess";

    @Override
    public void init() {
        try {
            VisionPortal.Builder builder = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, RdBallCamera.CAMERA_NAME))
                    .setCameraResolution(new Size(RdBallCamera.WIDTH, RdBallCamera.HEIGHT));
            for (int i = 0; i < locators.length; i++) {
                locators[i] = new ColorBlobLocatorProcessor.Builder()
                        .setTargetColorRange(ranges[i])
                        .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                        .setRoi(ImageRegion.entireFrame())
                        .setDrawContours(true)
                        .setCircleFitColor(boxColors[i])
                        .setBlurSize(5)
                        .setDilateSize(5)
                        .setErodeSize(5)
                        .build();
                builder.addProcessor(locators[i]);
            }
            portal = builder.build();
        } catch (Exception e) {
            portal = null;
            fault = e.getClass().getSimpleName() + ": " + e.getMessage();
        }
    }

    @Override
    public void init_loop() {
        run();
    }

    @Override
    public void loop() {
        run();
    }

    @Override
    public void stop() {
        if (portal != null) {
            portal.close();
        }
    }

    private void run() {
        if (portal == null) {
            showMissingCamera();
            telemetry.update();
            return;
        }
        handleToggles();
        List<Ball> balls = findBalls();
        handleCalibration(balls);

        telemetry.addData("Camera", "%s  %s  %.0f fps", RdBallCamera.CAMERA_NAME, portal.getCameraState(), portal.getFps());
        telemetry.addData("Looking for", "yellow %s (Y)   red %s (B)   blue %s (X)",
                onOff(enabled[0]), onOff(enabled[1]), onOff(enabled[2]));
        if (balls.isEmpty()) {
            telemetry.addLine("NO BALL SEEN");
        } else {
            Ball nearest = balls.get(0);
            telemetry.addData("NEAREST", "%s  %.1f in away  %s", nearest.color, nearest.distance, direction(nearest));
            telemetry.addData("Balls seen", balls.size());
            for (int i = 0; i < Math.min(balls.size(), MAX_BALLS_SHOWN); i++) {
                Ball ball = balls.get(i);
                telemetry.addData("#" + (i + 1), String.format(Locale.US,
                        "%s  ahead %.1f in  %s %.1f in  angle %+.0f deg  pixel (%.0f, %.0f) r %.0f",
                        ball.color, ball.ahead, ball.right >= 0 ? "right" : "left", Math.abs(ball.right),
                        ball.angle, ball.pixelX, ball.pixelY, ball.radius));
            }
        }
        telemetry.addData("Calibrate", "put ONE yellow ball %.0f in from the lens, press A (dpad up/down = change distance)",
                CALIBRATION_DISTANCE_INCHES);
        telemetry.addData("Focal pixels", "%.0f  %s", RdBallCamera.FOCAL_PIXELS, calibrationNote);
        telemetry.addLine("Video: Driver Station menu > Camera Stream (during INIT)");
        telemetry.update();
    }

    private void showMissingCamera() {
        telemetry.addData("!! Camera not opened", fault);
        telemetry.addData("Wanted name", RdBallCamera.CAMERA_NAME);
        StringBuilder found = new StringBuilder();
        for (WebcamName webcam : hardwareMap.getAll(WebcamName.class)) {
            for (String name : hardwareMap.getNamesOf(webcam)) {
                found.append('"').append(name).append("\"  ");
            }
        }
        telemetry.addData("Webcams in the robot configuration", found.length() == 0 ? "none" : found.toString());
        telemetry.addLine("Name the webcam in Configure Robot exactly like RdBallCamera.CAMERA_NAME, save, and restart.");
    }

    private void handleToggles() {
        boolean[] pressed = {gamepad1.yWasPressed(), gamepad1.bWasPressed() && !gamepad1.start, gamepad1.xWasPressed()};
        for (int i = 0; i < pressed.length; i++) {
            if (pressed[i]) {
                enabled[i] = !enabled[i];
                portal.setProcessorEnabled(locators[i], enabled[i]);
            }
        }
        if (gamepad1.dpadUpWasPressed()) {
            CALIBRATION_DISTANCE_INCHES += 6.0;
        }
        if (gamepad1.dpadDownWasPressed()) {
            CALIBRATION_DISTANCE_INCHES = Math.max(6.0, CALIBRATION_DISTANCE_INCHES - 6.0);
        }
    }

    private void handleCalibration(List<Ball> balls) {
        boolean pressed = gamepad1.aWasPressed() && !gamepad1.start;
        if (!pressed) {
            return;
        }
        Ball biggest = null;
        for (Ball ball : balls) {
            if (names[0].equals(ball.color) && (biggest == null || ball.radius > biggest.radius)) {
                biggest = ball;
            }
        }
        if (biggest == null) {
            calibrationNote = "calibration failed - no yellow ball in view";
            return;
        }
        RdBallCamera.FOCAL_PIXELS = 2.0 * biggest.radius * CALIBRATION_DISTANCE_INCHES / RdBallCamera.POLLEN_DIAMETER_INCHES;
        calibrationNote = String.format(Locale.US, "calibrated at %.0f in - write this number into FOCAL_PIXELS",
                CALIBRATION_DISTANCE_INCHES);
    }

    private List<Ball> findBalls() {
        List<Ball> balls = new ArrayList<>();
        double tilt = Math.toRadians(RdBallCamera.CAMERA_TILT_DOWN_DEGREES);
        for (int i = 0; i < locators.length; i++) {
            if (!enabled[i]) {
                continue;
            }
            List<ColorBlobLocatorProcessor.Blob> blobs = new ArrayList<>(locators[i].getBlobs());
            for (ColorBlobLocatorProcessor.Blob blob : blobs) {
                if (blob.getContourArea() < RdBallCamera.MIN_AREA_PIXELS || blob.getCircularity() < RdBallCamera.MIN_CIRCULARITY) {
                    continue;
                }
                double radius = blob.getCircle().getRadius();
                if (radius <= 0) {
                    continue;
                }
                Ball ball = new Ball();
                ball.color = names[i];
                ball.pixelX = blob.getCircle().getX();
                ball.pixelY = blob.getCircle().getY();
                ball.radius = radius;
                double diameter = i == 0 ? RdBallCamera.POLLEN_DIAMETER_INCHES : RdBallCamera.NECTAR_DIAMETER_INCHES;
                double depth = RdBallCamera.FOCAL_PIXELS * diameter / (2.0 * radius);
                double up = (RdBallCamera.HEIGHT / 2.0 - ball.pixelY) * depth / RdBallCamera.FOCAL_PIXELS;
                ball.right = (ball.pixelX - RdBallCamera.WIDTH / 2.0) * depth / RdBallCamera.FOCAL_PIXELS;
                ball.ahead = depth * Math.cos(tilt) + up * Math.sin(tilt);
                ball.distance = Math.hypot(ball.ahead, ball.right);
                ball.angle = Math.toDegrees(Math.atan2(ball.right, ball.ahead));
                balls.add(ball);
            }
        }
        Collections.sort(balls, new Comparator<Ball>() {
            @Override
            public int compare(Ball a, Ball b) {
                return Double.compare(a.distance, b.distance);
            }
        });
        return balls;
    }

    private static String direction(Ball ball) {
        if (Math.abs(ball.angle) < 3.0) {
            return "STRAIGHT AHEAD";
        }
        return String.format(Locale.US, "turn %s %.0f deg", ball.angle > 0 ? "RIGHT" : "LEFT", Math.abs(ball.angle));
    }

    private static String onOff(boolean value) {
        return value ? "ON" : "off";
    }
}
