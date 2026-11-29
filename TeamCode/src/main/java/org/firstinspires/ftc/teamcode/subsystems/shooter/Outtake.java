package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.HardwareNames;


public class Outtake {

    private static final double TICKS_PER_REV = 28.0;

    // TODO: TUNE
    private static final double P = 10;
    private static final double I = 1;
    private static final double F = 11.7;

    // TODO: TUNE
    public static final double IDLE_RPM = 1000;

    // TODO: TUNE
    private static final double RPM_TOLERANCE = 50;

    // TODO: TUNE
    private static final double FEED_DROP_TOLERANCE = 200;

    private final DcMotorEx motor;
    private double targetRPM = 0;
    private boolean ready = false;

    public Outtake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, HardwareNames.OUTTAKE);
        motor.setDirection(DcMotor.Direction.REVERSE);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, I, 0, F));
        setTargetRPM(0); // never move during init
    }

    public void setTargetRPM(double rpm) {
        targetRPM = rpm;
        motor.setVelocity(rpm * TICKS_PER_REV / 60.0);
    }

    public void aimAt(double distance) {
        setTargetRPM(ShotTable.rpmFor(distance));
    }

    public void idle() {
        ready = false;
        setTargetRPM(IDLE_RPM);
    }

    public void stop() {
        ready = false;
        setTargetRPM(0);
    }

    public double getRPM() {
        return motor.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public boolean isAtSpeed() {
        return targetRPM > 0 && Math.abs(getRPM() - targetRPM) < RPM_TOLERANCE;
    }


    public boolean isReadyToFeed() {
        if (targetRPM <= 0) {
            ready = false;
            return false;
        }
        double error = targetRPM - getRPM();
        if (!ready && Math.abs(error) < RPM_TOLERANCE) {
            ready = true;
        } else if (ready && error > FEED_DROP_TOLERANCE) {
            ready = false;
        }
        return ready;
    }

    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel target RPM", "%.0f", targetRPM);
        telemetry.addData("Flywheel RPM", "%.0f", getRPM());
        telemetry.addData("Flywheel at speed", isAtSpeed());
        telemetry.addData("Flywheel ready to feed", ready);
    }
}