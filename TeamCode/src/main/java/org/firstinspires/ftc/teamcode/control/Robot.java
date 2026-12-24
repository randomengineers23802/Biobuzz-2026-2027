package org.firstinspires.ftc.teamcode.control;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.ConflictBehavior;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Descore;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Lights;
import org.firstinspires.ftc.teamcode.subsystems.Limelight;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

public class Robot {
    private Follower follower;
    public Intake intake;
    public Transfer transfer;
    public Stopper stopper;
    public Shooter shooter;
    public Turret turret;
    public Descore descore;
    public Lights lights;
    public Limelight limelight;
    private double teleOpHeadingOffset;
    private static Pose leftHive;
    private static Pose rightHive;
    private static Pose localize;
    private Alliance alliance;
    private double flywheelSpeed;
    private static final double SCORE_HEIGHT = 43.83; //54in - 10.17in
    private static final double TURRET_OFFSET = 2.904; //inches behind drivetrain center
    private static final double SCORE_ANGLE = Math.toRadians(-33);
    private static final double HOOD_MIN_ANGLE = Math.toRadians(90 - 28); // ball exit angle of 62 degrees, more forward shot, hood raised highest for shot 6ft away
    private static final double HOOD_MAX_ANGLE = Math.toRadians(90 - 7); // ball exit angle of 83 degrees, almost vertical shot from close, hood lowered for shot 1ft away

    private double lastCommandedDeg = Turret.TURRET_START_DEGREES;

    private double headingAimPower = 0;
    private double targetHeadingRad = 0;
    private final ElapsedTime aimTimer = new ElapsedTime();
    private double lastHeadingError = 0;
    private final PIDFCoefficients aimPIDF = new PIDFCoefficients(0.5, 0.0, 0.1, 0.02);
    public double readableHoodAngle;
    public Pose turretFieldPose;

    public Robot(HardwareMap hardwareMap, Follower follower, boolean limelightActivated) {
        this.follower = follower;
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        transfer.updatePollenState();
        stopper = new Stopper(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        descore = new Descore(hardwareMap);
        lights = new Lights(hardwareMap);
        limelight = new Limelight(hardwareMap, limelightActivated);
    }

    public void update() {
        //updateTurretAndShooter();
        //updateHybridShooter(0);
        shooter.updatePF();
        updateHybridShooterNoSOTM(0);
        transfer.updatePollenState();
        lights.update();
    }

    private void updateTurretAndShooter() {
        Pose currentPose = follower.pose();
        Pose target = getHiveTargetPose(currentPose);
        Pose offset = turretPoseOffset(currentPose);
        turretFieldPose = new Pose(currentPose.x() + offset.x(), currentPose.y() + offset.y());

        Vector2D robotToHiveVector = robotToHiveVector(turretFieldPose, target);
        double g = 32.174 * 12;
        double x = robotToHiveVector.magnitude();
        double y = SCORE_HEIGHT;
        double a = SCORE_ANGLE;
        if (x < 1) return; // too close to hive

        // Initial launch components
        double hoodAngle = Range.clip(Math.atan(2 * y / x - Math.tan(a)), HOOD_MIN_ANGLE, HOOD_MAX_ANGLE);
        double denom = 2 * Math.pow(Math.cos(hoodAngle), 2) * (x * Math.tan(hoodAngle) - y);
        if (denom <= 0) return;
        flywheelSpeed = Math.sqrt(g * x * x / denom);

        Vector2D robotVelocity = follower.velocity().toVector2D();
        double coordinateTheta = robotVelocity.theta() - robotToHiveVector.theta();
        double parallelComponent = -Math.cos(coordinateTheta) * robotVelocity.magnitude();
        double perpendicularComponent = Math.sin(coordinateTheta) * robotVelocity.magnitude();

        double vz = flywheelSpeed * Math.sin(hoodAngle);
        double time = x / (flywheelSpeed * Math.cos(hoodAngle));
        double ivr = x / time + parallelComponent;
        double nvr = Math.sqrt(ivr * ivr + perpendicularComponent * perpendicularComponent);
        double ndr = nvr * time;

        // Recalculate launch components using velocity
        hoodAngle = Range.clip(Math.atan(vz / nvr), HOOD_MIN_ANGLE, HOOD_MAX_ANGLE);
        denom = 2 * Math.pow(Math.cos(hoodAngle), 2) * (ndr * Math.tan(hoodAngle) - y);
        if (denom <= 0) return;
        flywheelSpeed = Math.sqrt(g * ndr * ndr / denom);

        double turretVelCompOffset = Math.atan2(perpendicularComponent, ivr);

        // Field-relative angle to the hive with the velocity lead applied
        double fieldTargetRad = robotToHiveVector.theta() - turretVelCompOffset;

        // Convert to robot-relative by removing the robot heading and turret zero offset
        double robotRelativeTargetRad = fieldTargetRad - currentPose.heading();

        double targetDeg = Math.toDegrees(robotRelativeTargetRad);
        double bestTargetDeg = lastCommandedDeg + Turret.wrap180(targetDeg - lastCommandedDeg);
        if (bestTargetDeg > Turret.TURRET_MAX_DEGREES)
            bestTargetDeg -= 360;
        else if (bestTargetDeg < Turret.TURRET_MIN_DEGREES)
            bestTargetDeg += 360;
        lastCommandedDeg = bestTargetDeg;

        shooter.setFlywheelVelocity(flywheelSpeed);
        turret.setTurretServoPositionDegrees(bestTargetDeg);
        turret.setHoodDegrees(Math.toDegrees(hoodAngle));
    }

    public void updateHybridShooter(double shooterTicksOffset) {
        Pose currentPose = follower.pose();
        Pose target = getHiveTargetPose(currentPose);
        Pose offset = turretPoseOffset(currentPose);
        turretFieldPose = new Pose(currentPose.x() + offset.x(), currentPose.y() + offset.y());

        Vector2D robotToHiveVector = robotToHiveVector(turretFieldPose, target);
        double g = 32.174 * 12;
        double x = robotToHiveVector.magnitude();
        double y = SCORE_HEIGHT;
        double a = SCORE_ANGLE;
        if (x < 1) {
            headingAimPower = 0;
            return; // too close to hive
        }

        // Initial launch components
        double hoodAngle = Range.clip(Math.atan(2 * y / x - Math.tan(a)), HOOD_MIN_ANGLE, HOOD_MAX_ANGLE);
        double denom = 2 * Math.pow(Math.cos(hoodAngle), 2) * (x * Math.tan(hoodAngle) - y);
        if (denom <= 0) {
            headingAimPower = 0;
            return;
        }
        flywheelSpeed = Math.sqrt(g * x * x / denom);

        Vector2D robotVelocity = follower.velocity().toVector2D();
        double coordinateTheta = robotVelocity.theta() - robotToHiveVector.theta();
        double parallelComponent = -Math.cos(coordinateTheta) * robotVelocity.magnitude();
        double perpendicularComponent = Math.sin(coordinateTheta) * robotVelocity.magnitude();

        double vz = flywheelSpeed * Math.sin(hoodAngle);
        double time = x / (flywheelSpeed * Math.cos(hoodAngle));
        double ivr = x / time + parallelComponent;
        double nvr = Math.sqrt(ivr * ivr + perpendicularComponent * perpendicularComponent);
        double ndr = nvr * time;

        // Recalculate launch components using velocity
        hoodAngle = Range.clip(Math.atan(vz / nvr), HOOD_MIN_ANGLE, HOOD_MAX_ANGLE);
        denom = 2 * Math.pow(Math.cos(hoodAngle), 2) * (ndr * Math.tan(hoodAngle) - y);
        if (denom <= 0) {
            headingAimPower = 0;
            return;
        }
        flywheelSpeed = Math.sqrt(g * ndr * ndr / denom);

        double turretVelCompOffset = Math.atan2(perpendicularComponent, ivr);

        // Field-relative angle to the hive with the velocity lead applied
        double fieldTargetRad = robotToHiveVector.theta() - turretVelCompOffset;

        double turretTargetRad = fieldTargetRad - currentPose.heading();
        double desiredDeg = Math.toDegrees(turretTargetRad);

        double reachableDeg = Turret.normalizeToTurretRange(desiredDeg);
        lastCommandedDeg = reachableDeg;

        targetHeadingRad = robotToHiveVector.theta() + Math.PI;
        headingAimPower = computeHeadingAimPower(targetHeadingRad - currentPose.heading());

        shooter.setFlywheelVelocity(flywheelSpeed, shooterTicksOffset);
        turret.setTurretServoPositionDegrees(reachableDeg);
        turret.setHoodDegrees(Math.toDegrees(hoodAngle));
        readableHoodAngle = Math.toDegrees(hoodAngle);
    }

    public void updateHybridShooterNoSOTM(double shooterTicksOffset) {
        Pose currentPose = follower.pose();
        Pose target = getHiveTargetPose(currentPose);
        Pose offset = turretPoseOffset(currentPose);
        turretFieldPose = new Pose(currentPose.x() + offset.x(), currentPose.y() + offset.y());

        Vector2D robotToHiveVector = robotToHiveVector(turretFieldPose, target);
        double g = 32.174 * 12; //inches/second^2
        double x = robotToHiveVector.magnitude(); //distance to hive
        double y = SCORE_HEIGHT; //height between hive and shooter
        double a = SCORE_ANGLE; //pollen shot entry angle
        if (x < 1) {
            headingAimPower = 0;
            return; // too close to hive
        }

        // Hood angle and flywheel speed
        double hoodAngle = Range.clip(Math.atan(2 * y / x - Math.tan(a)), HOOD_MIN_ANGLE, HOOD_MAX_ANGLE);
        double denom = 2 * Math.pow(Math.cos(hoodAngle), 2) * (x * Math.tan(hoodAngle) - y);
        if (denom <= 0) {
            headingAimPower = 0;
            return;
        }
        flywheelSpeed = Math.sqrt(g * x * x / denom);

        double fieldTargetRad = robotToHiveVector.theta(); //angle to the goal
        double turretTarget = Math.toDegrees(fieldTargetRad - currentPose.heading());
        double reachableDeg = Turret.normalizeToTurretRange(turretTarget);
        lastCommandedDeg = reachableDeg;

        targetHeadingRad = robotToHiveVector.theta() + Math.PI;
        headingAimPower = computeHeadingAimPower(targetHeadingRad - currentPose.heading());

        shooter.setFlywheelVelocity(flywheelSpeed, shooterTicksOffset); //disable when tuning
        turret.setTurretServoPositionDegrees(reachableDeg);
        turret.setHoodDegrees(Math.toDegrees(hoodAngle));
        readableHoodAngle = Math.toDegrees(hoodAngle);
    }

    private double computeHeadingAimPower(double error) {
        while (error > Math.PI) error -= 2 * Math.PI;
        while (error < -Math.PI) error += 2 * Math.PI;

        double dt = aimTimer.seconds();
        aimTimer.reset();

        double derivative = 0;
        if (dt > 0.001) {
            derivative = (error - lastHeadingError) / dt;
            lastHeadingError = error;
        }

        if (Math.abs(error) < Math.toRadians(1.0))
            return 0;

        double feedForward = Math.signum(error) * aimPIDF.f;
        return (error * aimPIDF.p) + (derivative * aimPIDF.d) + feedForward;
    }

    public double getFlywheelSpeed() {
        return flywheelSpeed;
    }

    public double getHeadingAimPower() {
        return headingAimPower;
    }

    public double getTargetHeading() {
        return targetHeadingRad;
    }

    public Command shoot() {
        return sequential(
                transfer.onShoot,
                stopper.open,
                waitMs(500),
                stopper.close,
                transfer.off
        )
                .requiring(stopper, transfer)
                .setConflictBehavior(ConflictBehavior.CANCEL)
                .setPriority(1);
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
        switch (alliance) {
            case BLUE:
                teleOpHeadingOffset = Math.toRadians(180);
                leftHive = new Pose(84, 59);
                rightHive = new Pose(84, 85);
                localize = new Pose(134, 135.44, Math.toRadians(270));
                limelight.device.pipelineSwitch(Limelight.BLUE_PIPELINE);
                break;
            case RED:
                teleOpHeadingOffset = Math.toRadians(0);
                leftHive = new Pose(60, 85);
                rightHive = new Pose(60, 59);
                localize = new Pose(10, 8.56, Math.toRadians(90));
                limelight.device.pipelineSwitch(Limelight.RED_PIPELINE);
                break;
        }
        Passthrough.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public double getTeleOpHeadingOffset() {
        return teleOpHeadingOffset;
    }
    public Pose getLocalizePose() {
        return localize;
    }

    private static Pose turretPoseOffset(Pose centerPose) {
        return new Pose(Math.cos(centerPose.heading() + Math.PI) * TURRET_OFFSET, Math.sin(centerPose.heading() + Math.PI) * TURRET_OFFSET);
    }

    private Pose getHiveTargetPose(Pose currentPose) {
        if (alliance == Alliance.BLUE && currentPose.y() >= 72)
            return rightHive;
        if (alliance == Alliance.BLUE && currentPose.y() < 72)
            return leftHive;
        if (alliance == Alliance.RED && currentPose.y() < 72)
            return rightHive;
        else
            return leftHive;
    }

    private static Vector2D robotToHiveVector(Pose currentPose, Pose target) {
        double dx = target.x() - currentPose.x();
        double dy = target.y() - currentPose.y();
        return Vector2D.cartesian(dx, dy);
    }
}