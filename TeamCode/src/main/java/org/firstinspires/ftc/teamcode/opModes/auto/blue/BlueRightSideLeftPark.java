package org.firstinspires.ftc.teamcode.opModes.auto.blue;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.opModes.auto.base.RightSide;

@Autonomous
public class BlueRightSideLeftPark extends RightSide {
    private final Pose start = poseFactory.of(100, 134.312, 270);
    private final Pose path1 = poseFactory.of(100, 112, 0);
    private final Pose path2 = poseFactory.of(134.5, 131.5, 90);
    private final Pose path2Control1 = poseFactory.of(120.8612, 112.3705, 0);
    private final Pose path3Start = poseFactory.of(134.5, 131.5, 90);
    private final Pose path3 = poseFactory.of(94.5, 21, 270);
    private final Pose path3Control1 = poseFactory.of(97.5144, 96.2865, 0);
    private final Pose path3Control2 = poseFactory.of(128.8546, 56.0483, 0);
    private final Pose path4 = poseFactory.of(93.5, 11.5, 270);
    private final Pose path5 = poseFactory.of(93.5, 16, -90);
    private final Pose path6Start = poseFactory.of(93.5, 16, 270);
    private final Pose path6 = poseFactory.of(124.5, 93, 0);
    private final Pose path6Control1 = poseFactory.of(118.6349, 33.589, 0);
    private final Pose path6Control2 = poseFactory.of(87.3586, 100.7756, 0);
    private final Pose path7Start = poseFactory.of(124.5, 93, 0);
    private final Pose path7 = poseFactory.of(94.5, 21, 270);
    private final Pose path7Control1 = poseFactory.of(107.116, 99.1057, 0);
    private final Pose path7Control2 = poseFactory.of(115.9136, 38.9573, 0);
    private final Pose path8 = poseFactory.of(127, 21, 158.1544);
    private final Pose path8Control1 = poseFactory.of(92.6511, 34.7703, 0);
    private final Pose extraShotStart = poseFactory.of(94.5, 21, 270);
    private final Pose extraShot = poseFactory.of(100, 112, 0);
    private final Pose extraShotControl1 = poseFactory.of(126.1143, 63.9457, 0);
    private final Pose extraShotControl2 = poseFactory.of(111.8993, 108.74, 0);
    private final Pose extraShotPark = poseFactory.of(127, 21, -166.131);
    private final Pose extraShotParkControl1 = poseFactory.of(124.9096, 104.6362, 0);
    private final Pose extraShotParkControl2 = poseFactory.of(93.5065, 12.7304, 0);

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, path2Control1, path2).constant(path2);
    }

    public Path path3() {
        return Paths.curve(path3Start, path3Control1, path3Control2, path3).linear(path3Start, path3);
    }

    public Path path4() {
        return Paths.line(path3, path4).constant(path4);
    }

    public Path path5() {
        return Paths.line(path4, path5).reverseTangent();
    }

    public Path path6() {
        return Paths.curve(path6Start, path6Control1, path6Control2, path6).linear(path6Start, path6);
    }

    public Path path7() {
        return Paths.curve(path7Start, path7Control1, path7Control2, path7).linear(path7Start, path7);
    }

    public Path path8() {
        return Paths.curve(path7, path8Control1, path8).reverseTangent();
    }

    public Path pullOutPath6() {
        return Paths.line(path6, poseFactory.of(114.5, 93, 0)).reverseTangent();
    }

    public Path goInPath6() {
        return Paths.line(poseFactory.of(114.5, 93, 0), path6).tangent();
    }

    public Path pullOutPath4() {
        return Paths.line(path4, path3).reverseTangent();
    }

    public Path goInPath4() {
        return Paths.line(path3, path4).tangent();
    }
    public Path extraShot() {
        return Paths.curve(extraShotStart, extraShotControl1, extraShotControl2, extraShot).linear(extraShotStart, extraShot);
    }
    public Path extraShotPark() {
        return Paths.curve(extraShot, extraShotParkControl1, extraShotParkControl2, extraShotPark).reverseTangent();
    }

    @Override
    public void init() {
        super.init();
        follower.setPose(start);
        robot.setAlliance(Alliance.BLUE);
    }
}
