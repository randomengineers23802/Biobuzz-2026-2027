package org.firstinspires.ftc.teamcode.base;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.control.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class AutoOpMode extends RobotOpMode {
    protected abstract Command autoRoutine();
    protected final PoseFactory poseFactory = PoseFactory.degrees();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, true);
        Scheduler.reset();
        robot.descore.up.schedule();
        robot.stopper.close.schedule();
        robot.turret.turretStart();
    }

    @Override
    public void init_loop() {
        super.init_loop();
        if (gamepad1.left_trigger_pressed) {
            robot.transfer.on.schedule();
            robot.intake.on.schedule();
        }
        else {
            robot.transfer.realOff.schedule();
            robot.intake.off.schedule();
        }
    }

    @Override
    public void loop() {
        follower.update();
        robot.shooter.updatePF();
        robot.updateHybridShooterNoSOTM(10);
        robot.transfer.updatePollenState();
        robot.lights.update();
        Scheduler.execute();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    protected CommandBuilder follow(Path path) {
        return PedroCommands.follow(follower, path);
    }

    protected Command followWithActionAt(Path path, Command action, double completion) {
        return parallel(
                follow(path),
                sequential(
                        waitUntil(() -> follower.completion() >= completion),
                        action
                )
        );
    }

    protected Path toPose(Pose pose) {
        Pose current = follower.pose();
        return Paths.line(current, pose).constant(current);
    }
}
