package org.firstinspires.ftc.teamcode.Subsystems;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;

public class Vision {
    private final VisionPortal _visionPortal;
    private final AprilTagProcessor _aprilTagProcessor;
    private WebcamName _webcamName;

    public Vision(WebcamName _webcamName) {
        this._webcamName = _webcamName;
        _aprilTagProcessor = new AprilTagProcessor.Builder()
                .setDrawTagID(true)
                .setDrawTagOutline(true)
                .setDrawCubeProjection(true)
                .build();
        _visionPortal = new VisionPortal.Builder()
                .setCamera(_webcamName)
                .addProcessor(_aprilTagProcessor)
                .enableLiveView(true)
                .setAutoStopLiveView(false)
                .build();
    }

    public ArrayList<AprilTagDetection> sampleAprilTags() {
        return _aprilTagProcessor.getDetections();
    }
}
