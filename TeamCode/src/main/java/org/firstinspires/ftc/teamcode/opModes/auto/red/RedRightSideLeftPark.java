package org.firstinspires.ftc.teamcode.opModes.auto.red;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.opModes.auto.base.RightSide;

@Autonomous
public class RedRightSideLeftPark extends RightSide {
    private final Pose start = poseFactory.of(44, 9.688, 90);
    private final Pose path1 = poseFactory.of(44, 32, 180);
    private final Pose path2 = poseFactory.of(9.5, 12.5, 270);
    private final Pose path2Control1 = poseFactory.of(23.1388, 31.6295, 180);
    private final Pose path3Start = poseFactory.of(9.5, 12.5, 270);
    private final Pose path3 = poseFactory.of(50.5, 123, 90);
    private final Pose path3Control1 = poseFactory.of(46.4856, 47.7135, 180);
    private final Pose path3Control2 = poseFactory.of(27.0696, 90.5637, 180);
    private final Pose path4 = poseFactory.of(50.5, 131.5, 90);
    private final Pose path5 = poseFactory.of(50.5, 128, 90);
    private final Pose path6Start = poseFactory.of(50.5, 128, 90);
    private final Pose path6 = poseFactory.of(19.5, 51, 180);
    private final Pose path6Control1 = poseFactory.of(25.3651, 110.411, 180);
    private final Pose path6Control2 = poseFactory.of(56.6414, 43.2244, 180);
    private final Pose path7 = poseFactory.of(44, 32, 180);
    private final Pose path7Control1 = poseFactory.of(39.8366, 53.6386, 180);
    private final Pose extraShotStart = poseFactory.of(44, 32, 180);
    private final Pose extraShot = poseFactory.of(63, 123, 90);
    private final Pose extraShotControl1 = poseFactory.of(65.353, 27.2396, 180);
    private final Pose extraShotControl2 = poseFactory.of(66.9651, 34.7694, 180);
    private final Pose extraShotPark = poseFactory.of(16, 123, 90);
    private final Pose normalPark = poseFactory.of(17, 123, 13.869);
    private final Pose normalParkControl1 = poseFactory.of(19.0904, 39.3638, 180);
    private final Pose normalParkControl2 = poseFactory.of(50.4935, 131.2696, 180);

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
    public Path extraShotReverse() {
        return Paths.curve(
                extraShot().endPose(),
                extraShotControl2,
                extraShotControl1,
                extraShotStart
        ).constant(path2);
    }

    public Path extraShotPark() {
        return Paths.line(extraShot, extraShotPark).constant(extraShotPark);
    }

    public Path normalPark() {
        return Paths.curve(path7, normalParkControl1, normalParkControl2, normalPark).reverseTangent();
    }

    public Path pullOutPath6() {
        return Paths.line(path6, poseFactory.of(29.5, 51, 180)).reverseTangent();
    }

    public Path goInPath6() {
        return Paths.line(poseFactory.of(29.5, 51, 180), path6).tangent();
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
        robot.setAlliance(Alliance.RED);
    }
}