package org.firstinspires.ftc.teamcode.opModes.auto.base;


import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.*;
import com.pedropathing.ivy.Command;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.base.AutoOpMode;

public abstract class RightSide extends AutoOpMode {
    protected abstract Path path1();
    protected abstract Path path2();
    protected abstract Path path3();
    protected abstract Path path4();
    protected abstract Path path5();
    protected abstract Path path6();
    protected abstract Path path7();
    protected abstract Path path8();
    protected abstract Path pullOutPath4();
    protected abstract Path goInPath4();
    protected abstract Path pullOutPath6();
    protected abstract Path goInPath6();
    protected abstract Path extraShot();
    protected abstract Path extraShotPark();

    @Override
    protected Command autoRoutine() {
        return sequential(
                follow(path1()),
                waitMs(2000),
                robot.shoot(),
                deadline(
                        waitMs( 3500),
                        followWithActionAt(path2(), parallel(robot.intake.on, robot.transfer.on), 0.5)
                ),
                conditional(
                        () -> robot.limelight.isTipped(),
                        instant(() -> {}),
                        sequential(
                                lazy(() -> follow(toPose(path1().endPose()))),
                                waitMs(500),
                                robot.shoot(),
                                race(
                                        follow(path2()),
                                        waitMs(2000)
                                )
                        )
                ),
                followWithActionAt(path3(), parallel(robot.intake.off, robot.transfer.off, robot.descore.down), 0.5),
                waitMs(500),
                robot.shoot(),
                race(
                        followWithActionAt(path4(), parallel(robot.intake.on, robot.transfer.on), 0.1),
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
                                race(
                                        follow(goInPath4()),
                                        waitMs(1500),
                                        waitUntil(() -> robot.transfer.isFull())
                                )
                        )
                ),
                followWithActionAt(path5(), parallel(robot.intake.off, robot.transfer.off), 0.4),
                waitMs(500),
                robot.shoot(),
                race(
                        followWithActionAt(path6(), parallel(robot.intake.on, robot.transfer.on), 0.5),
                        waitMs(2000)
                ),
                race(
                        waitUntil(() -> robot.transfer.isFull()),
                        waitMs(1500)
                ),
                conditional(
                        () -> robot.transfer.isFull(),
                        instant(() -> {}),
                        sequential(
                                follow(pullOutPath6()),
                                race(
                                        follow(goInPath6()),
                                        waitMs(1500),
                                        waitUntil(() -> robot.transfer.isFull())
                                )
                        )
                ),
                followWithActionAt(path7(), parallel(robot.intake.off, robot.transfer.off, robot.descore.up), 0.3),
                waitMs(300),
                conditional(
                        () -> robot.limelight.isTipped(),
                        sequential(
                                follow(extraShot()),
                                waitMs(500),
                                robot.shoot(),
                                follow(extraShotPark())
                        ),
                        sequential(
                                waitMs(500),
                                robot.shoot(),
                                follow(path8())
                        )
                )
        );
    }
}
