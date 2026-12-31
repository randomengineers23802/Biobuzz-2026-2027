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
    private final Pose path3 = poseFactory.of(93.5, 21, 270);
    private final Pose path3Control1 = poseFactory.of(97.5144, 96.2865, 0);
    private final Pose path3Control2 = poseFactory.of(116.9304, 53.4363, 0);
    private final Pose path4 = poseFactory.of(93.5, 12.5, 270);
    private final Pose path5 = poseFactory.of(93.5, 16, -90);
    private final Pose path6Start = poseFactory.of(93.5, 16, 270);
    private final Pose path6 = poseFactory.of(124.5, 93, 0);
    private final Pose path6Control1 = poseFactory.of(118.6349, 33.589, 0);
    private final Pose path6Control2 = poseFactory.of(87.3586, 100.7756, 0);
    private final Pose path7 = poseFactory.of(100, 112, 0);
    private final Pose path7Control1 = poseFactory.of(104.1634, 90.3614, 0);
    private final Pose extraShotStart = poseFactory.of(100, 112, 0);
    private final Pose extraShot = poseFactory.of(81, 21, 270);
    private final Pose extraShotControl1 = poseFactory.of(78.647, 116.7604, 0);
    private final Pose extraShotControl2 = poseFactory.of(77.0349, 109.2306, 0);
    private final Pose extraShotPark = poseFactory.of(128, 21, 270);
    private final Pose normalPark = poseFactory.of(127, 21, -166.131);
    private final Pose normalParkControl1 = poseFactory.of(124.9096, 104.6362, 0);
    private final Pose normalParkControl2 = poseFactory.of(93.5065, 12.7304, 0);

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
        return Paths.curve(path6, path7Control1, path7).constant(path7);
    }

    public Path extraShot() {
        return Paths.curve(extraShotStart, extraShotControl1, extraShotControl2, extraShot).linear(extraShotStart, extraShot, 0.2);
    }

    public Path extraShotPark() {
        return Paths.line(extraShot, extraShotPark).constant(extraShotPark);
    }
    public Path extraShotReverse() {
        return Paths.curve(
                extraShot().endPose(),
                extraShotControl2,
                extraShotControl1,
                extraShotStart
        ).constant(path2);
    }

    public Path normalPark() {
        return Paths.curve(path7, normalParkControl1, normalParkControl2, normalPark).reverseTangent();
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

    @Override
    public void init() {
        super.init();
        follower.setPose(start);
        robot.setAlliance(Alliance.BLUE);
    }
}
