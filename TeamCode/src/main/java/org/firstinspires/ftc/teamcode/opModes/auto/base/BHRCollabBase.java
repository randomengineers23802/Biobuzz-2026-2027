package org.firstinspires.ftc.teamcode.opModes.auto.base;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.base.AutoOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public abstract class BHRCollabBase extends AutoOpMode {
    protected abstract Path path1();
    protected abstract Path path2();
    protected abstract Path path3();
    protected abstract Path path4();
    protected abstract Path path5();
    protected abstract Path pullOutPath4();
    protected abstract Path goInPath4();

    @Override
    protected Command autoRoutine() {
        return sequential(
                waitMs(2000),
                robot.shoot(),
                race(
                    follow(path1()),
                    waitMs(2500)
                ),
                waitMs(1500),
                follow(path2()),
                waitMs(1000),
                robot.shoot(),
                race(
                        followWithActionAt(path3(), robot.descore.down, 0.4),
                        waitMs( 2500),
                        waitUntil(() -> robot.transfer.isFull())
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
                followWithActionAt(path4(), robot.descore.up, 0.4),
                waitMs(1000),
                robot.shoot(),
                follow(path5())
        );
    }
}
