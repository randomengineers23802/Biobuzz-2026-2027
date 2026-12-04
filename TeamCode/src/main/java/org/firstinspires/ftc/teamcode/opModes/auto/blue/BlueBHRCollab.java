package org.firstinspires.ftc.teamcode.opModes.auto.blue;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.opModes.auto.base.BHRCollabBase;
import org.firstinspires.ftc.teamcode.opModes.auto.base.RightSide;

@Autonomous
public class BlueBHRCollab extends BHRCollabBase {

    private final Pose start = poseFactory.of(100, 131.5, 90);
    private final Pose point1 = poseFactory.of(134, 134, 90);
    private final Pose point1Control1 = poseFactory.of(130, 122, 0);
    private final Pose point2Start = poseFactory.of(134, 134, 90);
    private final Pose point2 = poseFactory.of(109, 132, 90);
    private final Pose point3Start = poseFactory.of(109, 132, 90);
    private final Pose point3 = poseFactory.of(126, 95.5, 0);
    private final Pose point3Control1 = poseFactory.of(109.2093, 88.2024, 0);
    private final Pose point4 = poseFactory.of(99.8241, 129.8196, 0);
    private final Pose point4Control1 = poseFactory.of(109.4602, 88.1065, 0);
    private final Pose point5 = poseFactory.of(127, 51, 0);

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3,0.4);
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4).constant(point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).constant(point5);
    }
    public Path pullOutPath4() {
        return Paths.line(point4, poseFactory.of(114.5, 93, 0)).reverseTangent();
    }

    public Path goInPath4() {
        return Paths.line(poseFactory.of(114.5, 93, 0), point4).tangent();
    }


    @Override
    public void init() {
        super.init();
        follower.setPose(start);
        robot.setAlliance(Alliance.BLUE);
    }
}
