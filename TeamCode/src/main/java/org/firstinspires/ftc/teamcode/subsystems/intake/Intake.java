package org.firstinspires.ftc.teamcode.subsystems.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.HardwareNames;

public class Intake {
    // Collecting balls.
    private static final double INTAKE_POWER = 1;
    private static final double INTAKE_STAGE1_POWER = -0.2;

    //private static final double INTAKE_STAGE2_POWER = -0.5;

    // Pushing balls into the flywheel while shooting. TODO: TUNE
    private static final double FEED_INTAKE_POWER = 1.0;
    private static final double FEED_STAGE1_POWER = 1.0;

    //private static final double FEED_STAGE2_POWER = 1.0;

    // Stage power while shooting but the flywheel isn't at speed yet.
    // 0 = just stop; make it slightly negative (e.g. -0.2) if balls creep into the flywheel early.
    private static final double HOLD_STAGE_POWER = 0.1;

    private final DcMotor intake;
    private final DcMotor stage1;

    //private final DcMotor stage2;

    public Intake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, HardwareNames.INTAKE);
        stage1 = hardwareMap.get(DcMotor.class, HardwareNames.STAGE1);
        //stage2 = hardwareMap.get(DcMotor.class, HardwareNames.STAGE2);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stage1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        stage1.setDirection(DcMotorEx.Direction.REVERSE);
        //stage2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** Pulls balls in from the field. */
    public void collect() {
        intake.setPower(INTAKE_POWER);
        stage1.setPower(INTAKE_STAGE1_POWER);
        //stage2.setPower(INTAKE_STAGE2_POWER);
    }

    /** Pushes balls into the flywheel. */
    public void feed() {
        intake.setPower(FEED_INTAKE_POWER);
        stage1.setPower(FEED_STAGE1_POWER);
        //stage2.setPower(FEED_STAGE2_POWER);
    }

    /** Keeps balls staged without feeding them (e.g. while the flywheel spins up). */
    public void hold() {
        intake.setPower(0);
        stage1.setPower(HOLD_STAGE_POWER);
        //stage2.setPower(HOLD_STAGE_POWER);
    }

    /** Runs intake and stage backwards to clear a jam. */
    public void reverse() {
        intake.setPower(-INTAKE_POWER);
        stage1.setPower(-INTAKE_STAGE1_POWER);
        //stage2.setPower(-INTAKE_STAGE2_POWER);
    }

    public void stop() {
        intake.setPower(0);
        stage1.setPower(0);
        //stage2.setPower(0);
    }


    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Intake power", intake.getPower());
        telemetry.addData("Stage1 power", stage1.getPower());
        //telemetry.addData("Stage2 power", stage2.getPower());
    }
}
