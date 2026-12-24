package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Limelight {
    public final Limelight3A device;
    public static final int BLUE_PIPELINE = 0;
    public static final int RED_PIPELINE = 1;
    private static final int MIN_TAGS_VISIBLE = 2;

    public Limelight(HardwareMap hardwareMap, boolean activated) {
        device = hardwareMap.get(Limelight3A.class, "limelight");
        if (!activated) {
            device.pipelineSwitch(2);
            device.stop();
        }
        else
            device.start();
    }

    public boolean isTipped() {
        LLResult result = device.getLatestResult();
        if (result == null || !result.isValid()) {
            return true;
        }
        return result.getFiducialResults().size() < MIN_TAGS_VISIBLE;
    }
}