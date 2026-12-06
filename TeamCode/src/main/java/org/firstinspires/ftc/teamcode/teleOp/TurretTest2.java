package org.firstinspires.ftc.teamcode.teleOp;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.turret.Turret;

@TeleOp(name = "Turret Tester 2")
public class TurretTest2 extends OpMode {
    private static final double MAX_RATE = Math.toRadians(90); // rad/s at full stick

    private Turret turret;
    private double targetAngle = 0; // rad, relative to robot front
    private double lastTime;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
    }

    @Override
    public void start() {
        lastTime = getRuntime();
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = now - lastTime;
        lastTime = now;

        // Stick right = clockwise (negative angle).
        targetAngle -= gamepad1.right_stick_x * MAX_RATE * dt;
        if (gamepad1.dpad_up) targetAngle = 0;

        Pose robot = Pose.zero();
        Pose target = new Pose(Math.cos(targetAngle), Math.sin(targetAngle), 0);
        turret.update(robot, target);

        double wrapped = Math.toDegrees(Math.atan2(Math.sin(targetAngle), Math.cos(targetAngle)));
        telemetry.addData("Target angle (deg)", "%.1f", wrapped);
        telemetry.addData("Turret angle (deg)", "%.1f", Math.toDegrees(turret.getTurretAngle()));
        turret.telemetry(telemetry);
        telemetry.update();
    }
}
