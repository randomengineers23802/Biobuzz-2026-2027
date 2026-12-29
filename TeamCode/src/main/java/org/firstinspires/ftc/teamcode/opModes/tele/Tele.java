package org.firstinspires.ftc.teamcode.opModes.tele;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.base.RobotOpMode;
import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.control.Passthrough;

@TeleOp
public class Tele extends RobotOpMode {
    private static final double REVERSE_DURATION_MS = 1000;
    private final ElapsedTime reverseTimer = new ElapsedTime();
    private boolean reversing = false;
    private boolean fullWasTrue = false;
    private boolean descoreDeployed = false;
    private static final double AIM_DELAY_MS = 300;
    private final ElapsedTime aimTimer = new ElapsedTime();
    private Pose holdPose;
    private Command shootCommand;

    private static final double INTAKE_LINGER_MS = 200;
    private final ElapsedTime intakeLingerTimer = new ElapsedTime();

    private static final double JOYSTICK_OVERRIDE_THRESHOLD = 0.2;
    private boolean holdCancelled = false;

    private static final Pose DEFAULT_POSE = new Pose(10, 8.56, Math.toRadians(90));

    @Override
    public void init() {
        super.init();
        if (Passthrough.pose == null || Passthrough.alliance == null) {
            follower.setPose(DEFAULT_POSE);
            robot.setAlliance(Alliance.BLUE);
        }
        else {
            follower.setPose(Passthrough.pose);
            robot.setAlliance(Passthrough.alliance);
        }
        gamepad1.setTriggerThreshold(0.2f);
        telemetry.addData("Alliance", robot.getAlliance());
        telemetry.update();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Press circle to reset robot to 10,8.56,90");
        telemetry.addLine("Press triangle for red, square for blue");
        if (gamepad1.bWasPressed()) //circle
            follower.setPose(DEFAULT_POSE);
        if (gamepad1.yWasPressed()) //triangle
            robot.setAlliance(Alliance.RED);
        if (gamepad1.xWasPressed()) //square
            robot.setAlliance(Alliance.BLUE);
        telemetry.addData("Alliance", robot.getAlliance());
    }

    @Override
    public void start() {
        robot.turret.turretStart();
        robot.descore.up.schedule();
        robot.stopper.close.schedule();
        intakeLingerTimer.reset();
    }

    @Override
    public void loop() {
        super.loop();

        if (gamepad1.rightTriggerWasPressed()) {
            aimTimer.reset();
        }

        boolean aiming = gamepad1.right_trigger_pressed
                && aimTimer.milliseconds() >= AIM_DELAY_MS;
        double turn = aiming ? robot.getHeadingAimPower() : scaleJoystickInput(-gamepad1.right_stick_x) * 0.8;

        DrivePowers powers = ManualDrive.fieldCentric(
                scaleJoystickInput(-gamepad1.left_stick_y),
                scaleJoystickInput(-gamepad1.left_stick_x),
                turn,
                follower.pose().heading(),
                robot.getTeleOpHeadingOffset()
        );

        boolean joystickInput =
                Math.abs(gamepad1.left_stick_x) > JOYSTICK_OVERRIDE_THRESHOLD
                        || Math.abs(gamepad1.left_stick_y) > JOYSTICK_OVERRIDE_THRESHOLD
                        || Math.abs(gamepad1.right_stick_x) > JOYSTICK_OVERRIDE_THRESHOLD;

        boolean shooting = shootCommand != null && shootCommand.isScheduled();

        if (!shooting)
            holdCancelled = false;
        else if (joystickInput)
            holdCancelled = true;

        if (shooting && !holdCancelled)
            follower.hold(holdPose);
        else
            follower.manual(powers);

        if (gamepad1.leftBumperWasPressed()) {
            if (descoreDeployed)
                robot.descore.up.schedule();
            else
                robot.descore.down.schedule();
            descoreDeployed = !descoreDeployed;
        }

        boolean full = robot.transfer.isFull();
        if (full && !fullWasTrue) {
            reversing = true;
            reverseTimer.reset();
            gamepad1.rumble(500);
        }
        fullWasTrue = full;

        if (reversing && reverseTimer.milliseconds() >= REVERSE_DURATION_MS)
            reversing = false;

        if (gamepad1.leftTriggerWasReleased())
            intakeLingerTimer.reset();

        boolean intakeTrigger = gamepad1.left_trigger_pressed || intakeLingerTimer.milliseconds() < INTAKE_LINGER_MS;

        if (shooting)
            robot.intake.off.schedule();
        else if (gamepad1.b) {
            robot.transfer.on.schedule();
            robot.intake.setPower(-1.0);
        }
        else if (reversing) {
            robot.transfer.on.schedule();
            robot.intake.reverse.schedule();
        }
        else if (intakeTrigger || descoreDeployed) {
            robot.transfer.on.schedule();
            robot.intake.on.schedule();
        }
        else {
            robot.transfer.off.schedule();
            robot.intake.off.schedule();
        }

        if (gamepad1.rightTriggerWasReleased()) {
            shootCommand = robot.shoot();
            shootCommand.schedule();
            holdPose = follower.pose();
            holdCancelled = false;
        }

        if (gamepad1.dpadUpWasPressed() && follower.velocity().toVector2D().magnitude() < 6) {
            follower.setPose(robot.getLocalizePose());
            gamepad1.rumble(500);
        }
    }

    private double scaleJoystickInput(double input) {
        return 0.7 * input * input * input + 0.3 * input;
    }
}