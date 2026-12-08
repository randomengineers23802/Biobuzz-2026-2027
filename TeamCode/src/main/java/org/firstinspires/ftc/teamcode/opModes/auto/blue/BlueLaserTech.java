package org.firstinspires.ftc.teamcode.opModes.auto.blue;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.opModes.auto.base.LaserTech;
import org.firstinspires.ftc.teamcode.opModes.auto.base.RightSide;

@Autonomous
public class BlueLaserTech extends LaserTech {
    private final Pose start = poseFactory.of(100, 134.312, 270);
    private final Pose path1 = poseFactory.of(100, 128, 90);
    private final Pose path2 = poseFactory.of(134.5, 132, 90);
    private final Pose path2Control1 = poseFactory.of(120.8612, 112.3705, 0);
    private final Pose point3 = poseFactory.of(108, 128, 90);
    private final Pose path4Start = poseFactory.of(108, 128, 90);
    private final Pose path4 = poseFactory.of(124.5, 93, 0);
    private final Pose path4Control1 = poseFactory.of(92.8408, 105.8701, 0);
    private final Pose path5 = poseFactory.of(100, 128, 0);
    private final Pose path6 = poseFactory.of(129, 46, 109.4766);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, path2Control1, path2).constant(path2);
    }

    public Path path3() {
        return Paths.line(path2, point3).constant(point3);
    }

    public Path path4() {
        return Paths.curve(path4Start, path4Control1, path4).linear(path4Start, path4, 0.5);
    }

    public Path path5() {
        return Paths.line(path4, path5).constant(path5);
    }

    public Path path6() {
        return Paths.line(path5, path6).reverseTangent();
    }

    public Path pullOutPath4() {
        return Paths.line(path4, poseFactory.of(114.5, 93, 0)).reverseTangent();
    }

    public Path goInPath4() {
        return Paths.line(poseFactory.of(114.5, 93, 0), path4).tangent();
    }

    @Override
    public void init() {
        super.init();
        follower.setPose(start);
        robot.setAlliance(Alliance.BLUE);
    }
}
