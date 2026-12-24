package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorImpl;
import com.qualcomm.robotcore.hardware.DcMotorImplEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

@Configurable
public class Shooter extends DcMotorImplEx {
    public static double p = 50;
    public static double f = 18.45;
    private static final String HUB_NAME = "Expansion Hub 1";
    private static final double NOMINAL_VOLTAGE = 12.38;
    private static final double VOLTAGE_READ_INTERVAL_MS = 250;
    private static final double F_EPSILON = 0.05;

    private static final double FLYWHEEL_MIN_SPEED = 1090;
    private static final double FLYWHEEL_MAX_SPEED = 1310;

    private final LynxModule hub;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double voltage = NOMINAL_VOLTAGE;
    private double lastP = Double.NaN;
    private double lastF = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        this(hardwareMap, (DcMotorImpl) hardwareMap.get(DcMotor.class, "shooter"));
    }

    private Shooter(HardwareMap hardwareMap, DcMotorImpl baseMotor) {
        super(baseMotor.getController(), baseMotor.getPortNumber());
        hub = hardwareMap.get(LynxModule.class, HUB_NAME);
        setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        readVoltage();
        applyPIDF();
    }

    private void readVoltage() {
        double v = hub.getInputVoltage(VoltageUnit.VOLTS);
        if (v > 1.0) voltage = v;
        voltageTimer.reset();
    }

    private void applyPIDF() {
        double compensatedF = f * (NOMINAL_VOLTAGE / voltage);
        if (p != lastP || Double.isNaN(lastF) || Math.abs(compensatedF - lastF) > F_EPSILON) {
            setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, 0.0, 0.0, compensatedF));
            lastP = p;
            lastF = compensatedF;
        }
    }

    public void updatePF() {
        if (voltageTimer.milliseconds() >= VOLTAGE_READ_INTERVAL_MS) {
            readVoltage();
        }
        applyPIDF();
    }

    public double getVoltage() {
        return voltage;
    }

    public void off() {
        setPower(0);
    }

    public void setFlywheelVelocity(double velocity) {
        setFlywheelVelocity(velocity, 0);
    }

    public void setFlywheelVelocity(double velocity, double ticksOffset) {
        setVelocity(getFlywheelTicksFromVelocity(velocity) + ticksOffset);
    }

    private static double getFlywheelTicksFromVelocity(double velocity) {
        return Range.clip((0.204933 * velocity * velocity) - (78.30975 * velocity) + 8578.31894, FLYWHEEL_MIN_SPEED, FLYWHEEL_MAX_SPEED);
    }
}