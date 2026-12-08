package org.firstinspires.ftc.teamcode.opmode;

import android.util.Size;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;

import java.util.ArrayList;
import java.util.List;

@Configurable
public final class RdBallCamera {

    public static String CAMERA_NAME = "RD";
    public static double FOCAL_PIXELS = 554.0;
    public static double CAMERA_TILT_DOWN_DEGREES = 0.0;
    public static double CAMERA_FORWARD_INCHES = 7.0;
    public static double CAMERA_LEFT_INCHES = 0.0;
    public static double POLLEN_DIAMETER_INCHES = 2.8;
    public static double NECTAR_DIAMETER_INCHES = 3.6;
    public static double MIN_AREA_PIXELS = 150.0;
    public static double MIN_CIRCULARITY = 0.6;
    public static final int WIDTH = 640;
    public static final int HEIGHT = 480;

    private VisionPortal portal;
    private ColorBlobLocatorProcessor yellow;
    private String fault = "";

    public RdBallCamera(HardwareMap hardwareMap) {
        try {
            yellow = new ColorBlobLocatorProcessor.Builder()
                    .setTargetColorRange(ColorRange.YELLOW)
                    .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                    .setRoi(ImageRegion.entireFrame())
                    .setDrawContours(false)
                    .setBlurSize(5)
                    .setDilateSize(5)
                    .setErodeSize(5)
                    .build();
            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, CAMERA_NAME))
                    .setCameraResolution(new Size(WIDTH, HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .enableLiveView(false)
                    .addProcessor(yellow)
                    .build();
        } catch (Exception e) {
            portal = null;
            fault = e.getClass().getSimpleName() + ": " + e.getMessage();
        }
    }

    public boolean isStreaming() {
        return portal != null && portal.getCameraState() == VisionPortal.CameraState.STREAMING;
    }

    public String state() {
        return portal == null ? "NOT OPEN " + fault : String.valueOf(portal.getCameraState());
    }

    public List<double[]> balls() {
        List<double[]> found = new ArrayList<>();
        if (!isStreaming()) {
            return found;
        }
        double tilt = Math.toRadians(CAMERA_TILT_DOWN_DEGREES);
        for (ColorBlobLocatorProcessor.Blob blob : new ArrayList<>(yellow.getBlobs())) {
            if (blob.getContourArea() < MIN_AREA_PIXELS || blob.getCircularity() < MIN_CIRCULARITY) {
                continue;
            }
            double radius = blob.getCircle().getRadius();
            if (radius <= 0) {
                continue;
            }
            double depth = FOCAL_PIXELS * POLLEN_DIAMETER_INCHES / (2.0 * radius);
            double up = (HEIGHT / 2.0 - blob.getCircle().getY()) * depth / FOCAL_PIXELS;
            double right = (blob.getCircle().getX() - WIDTH / 2.0) * depth / FOCAL_PIXELS;
            double ahead = depth * Math.cos(tilt) + up * Math.sin(tilt);
            found.add(new double[]{ahead + CAMERA_FORWARD_INCHES, CAMERA_LEFT_INCHES - right});
        }
        return found;
    }

    public void close() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}
