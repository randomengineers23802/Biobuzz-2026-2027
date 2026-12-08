package org.firstinspires.ftc.teamcode.opModes.auto.red;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.opModes.auto.base.LaserTech;

@Autonomous
public class RedLaserTech extends LaserTech {
    private final Pose start = poseFactory.of(44, 9.688, 90);
    private final Pose path1 = poseFactory.of(44, 16, 270);
    private final Pose path2 = poseFactory.of(9.5, 12, 270);
    private final Pose path2Control1 = poseFactory.of(23.1388, 31.6295, 180);
    private final Pose point3 = poseFactory.of(36, 16, 270);
    private final Pose path4Start = poseFactory.of(36, 16, 270);
    private final Pose path4 = poseFactory.of(19.5, 51, 180);
    private final Pose path4Control1 = poseFactory.of(51.1592, 38.1299, 180);
    private final Pose path5 = poseFactory.of(44, 16, 180);
    private final Pose path6 = poseFactory.of(15, 98, 289.4766);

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
        return Paths.line(path4, poseFactory.of(29.5, 51, 180)).reverseTangent();
    }

    public Path goInPath4() {
        return Paths.line(poseFactory.of(29.5, 51, 180), path4).tangent();
    }

    @Override
    public void init() {
        super.init();
        follower.setPose(start);
        robot.setAlliance(Alliance.RED);
    }
}