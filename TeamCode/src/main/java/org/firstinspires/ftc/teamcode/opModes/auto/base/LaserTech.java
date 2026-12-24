package org.firstinspires.ftc.teamcode.opModes.auto.base;


import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.*;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.base.AutoOpMode;

public abstract class LaserTech extends AutoOpMode {
    protected abstract Path path1();
    protected abstract Path path2();
    protected abstract Path path3();
    protected abstract Path path4();
    protected abstract Path path5();
    protected abstract Path path6();
    protected abstract Path pullOutPath4();
    protected abstract Path goInPath4();

    @Override
    protected Command autoRoutine() {
        return sequential(
                follow(path1()),
                waitMs(2500),
                robot.shoot(),
                race(
                        followWithActionAt(path2(), parallel(robot.intake.on, robot.transfer.on), 0.5),
                        waitMs( 3000),
                        waitUntil(() -> robot.transfer.isFull())
                ),
                followWithActionAt(path3(), parallel(robot.intake.off, robot.transfer.off), 0.5),
                waitMs(10000), //time for laser to score
                robot.shoot(),
                race(
                        followWithActionAt(path4(), parallel(robot.intake.on, robot.transfer.on, robot.descore.down), 0.4),
                        waitMs(3000)
                ),
                race(
                        waitUntil(() -> robot.transfer.isFull()),
                        waitMs(1500)
                ),
                conditional(
                        () -> robot.transfer.isFull(),
                        instant(() -> {}),
                        sequential(
                                follow(pullOutPath4()),
                                follow(goInPath4()),
                                race(
                                        waitMs(1500),
                                        waitUntil(() -> robot.transfer.isFull())
                                )
                        )
                ),
                followWithActionAt(path5(), parallel(robot.intake.off, robot.transfer.off, robot.descore.up), 0.4),
                robot.shoot(),
                follow(path6())
        );
    }
}
