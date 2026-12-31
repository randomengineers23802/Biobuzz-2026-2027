package org.firstinspires.ftc.teamcode.opModes.tele;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.base.RobotOpMode;
import org.firstinspires.ftc.teamcode.control.Alliance;
import org.firstinspires.ftc.teamcode.control.Passthrough;
import org.firstinspires.ftc.teamcode.control.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

@TeleOp
@Configurable
//@Disabled
public class Tuner extends RobotOpMode {
    protected TelemetryManager panelsTelemetry;
    private boolean slowMode;
    private final double SLOW_MODE_MULTIPLIER = 0.25;

    private static final double REVERSE_DURATION_MS = 1000;
    private final ElapsedTime reverseTimer = new ElapsedTime();
    private boolean reversing = false;
    private boolean fullWasTrue = false;
    private boolean descoreDeployed = false;
    private double shooterVelo = 1200;
    private double hoodServoPos = 0.5;
    private double descoreServoPos = 0.0;
    private double servoTargetPos = 0;
    public static double p = 50;
    public static double f = 19.3;
    private double lastP = Double.NaN;
    private double lastF = Double.NaN;
    private DcMotorEx shooter;

    private static final Pose DEFAULT_POSE = new Pose(10, 8.56, Math.toRadians(90));

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, follower, true);
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0.0, 0.0, f));
        lastP = p;
        lastF = f;
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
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
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.update(telemetry);
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Press circle to reset robot to 9,9,90");
        telemetry.addLine("Press triangle for red, square for blue");
        if (gamepad1.bWasPressed()) //circle
            follower.setPose(DEFAULT_POSE);
        if (gamepad1.yWasPressed()) //triangle
            robot.setAlliance(Alliance.RED);
        if (gamepad1.xWasPressed()) //square
            robot.setAlliance(Alliance.BLUE);
        telemetry.addData("Alliance", robot.getAlliance());
        robot.descore.setPosition(descoreServoPos);
    }

    @Override
    public void start() {
        robot.turret.turretStart();
        //robot.descore.up.schedule();
        robot.stopper.close.schedule();
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();
        //robot.updateHybridShooterNoSOTM(0);
        robot.transfer.updatePollenState();

        double speedMultiplier = slowMode ? SLOW_MODE_MULTIPLIER : 1.0;

        boolean aiming = gamepad1.left_bumper;
        double turn = aiming ? robot.getHeadingAimPower() : -gamepad1.right_stick_x * speedMultiplier;

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * speedMultiplier,
                -gamepad1.left_stick_x * speedMultiplier,
                turn,
                follower.pose().heading(),
                robot.getTeleOpHeadingOffset()
        );
        follower.manual(powers);

        if (gamepad1.rightBumperWasPressed())
            slowMode = !slowMode;

        boolean full = robot.transfer.isFull();
        if (full && !fullWasTrue) {
            reversing = true;
            reverseTimer.reset();
            gamepad1.rumble(500);
        }
        fullWasTrue = full;

        if (reversing && reverseTimer.milliseconds() >= REVERSE_DURATION_MS)
            reversing = false;

        if (reversing) {
            robot.transfer.on.schedule();
            robot.intake.reverse.schedule();
        }
        else if (gamepad1.left_trigger_pressed) {
            robot.transfer.on.schedule();
            robot.intake.on.schedule();
        }
        else {
            robot.transfer.off.schedule();
            robot.intake.off.schedule();
        }

        if (gamepad1.rightTriggerWasPressed())
            robot.shoot().schedule();

//        if (gamepad1.rightBumperWasPressed()) {
//            if (descoreDeployed) {
//                robot.descore.up.schedule();
//                descoreDeployed = false;
//            }
//            else {
//                robot.descore.down.schedule();
//                descoreDeployed = true;
//            }
//        }

        if (gamepad1.b) {
            robot.turret.setTurretServoPositionDegrees(0);
            telemetry.addData("turret angle degrees", 0);
            telemetry.addData("turret servo position", Turret.degreesToServo(0));
        }
        if (gamepad1.x) {
            robot.turret.setTurretServoPositionDegrees(360);
            telemetry.addData("turret angle degrees", 360);
            telemetry.addData("turret servo position", Turret.degreesToServo(360));
        }
        if (gamepad1.a) {
            robot.turret.setTurretServoPositionDegrees(180);
            telemetry.addData("turret angle degrees", 180);
            telemetry.addData("turret servo position", Turret.degreesToServo(180));
        }

        if (gamepad1.dpadLeftWasPressed()) {
            hoodServoPos -= 0.01;
            robot.turret.setHoodPosition(hoodServoPos);
        }
        if (gamepad1.dpadRightWasPressed()) {
            hoodServoPos += 0.01;
            robot.turret.setHoodPosition(hoodServoPos);
        }
//        if (gamepad1.dpadLeftWasPressed()) {
//            descoreServoPos -= 0.01;
//            robot.descore.setPosition(descoreServoPos);
//        }
//        if (gamepad1.dpadRightWasPressed()) {
//            descoreServoPos += 0.01;
//            robot.descore.setPosition(descoreServoPos);
//        }


        if (gamepad1.dpadDownWasPressed()) {
            shooterVelo -= 20;
        }
        if (gamepad1.dpadUpWasPressed()) {
            shooterVelo += 20;
        }
        shooter.setVelocity(shooterVelo);

        // Re-send PIDF only when Panels changes p or f
        if (p != lastP || f != lastF) {
            shooter.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, 0.0, 0.0, f));
            lastP = p;
            lastF = f;
        }

        telemetry.addData("calculated pollen velocity", robot.getFlywheelSpeed());
        telemetry.addData("pollen count", Transfer.getPollenCount());
        telemetry.addData("targetShooterVelo", shooterVelo);
        telemetry.addData("actual velo", shooter.getVelocity());
        telemetry.addData("hoodServo Position", hoodServoPos);
        telemetry.addData("p", p);
        telemetry.addData("f", f);
        //telemetry.addData("tipped", robot.limelight.isTipped());
        //telemetry.addData("turret servo positions", Turret.degreesToServo(servoTargetPos));
        //telemetry.addData("pose", follower.pose());
        //telemetry.addData("turret field pose", robot.turretFieldPose);
        //telemetry.addData("descore servo pos", descoreServoPos);
        panelsTelemetry.addData("targetShooterVelocity", shooterVelo);
        panelsTelemetry.addData("actual velo", shooter.getVelocity());
        panelsTelemetry.update();
        telemetry.update();
    }
}