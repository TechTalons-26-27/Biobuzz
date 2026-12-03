package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** Low-y start: shoot preloads, then drive up the field. Coordinates are RED; blue is mirrored. */
public abstract class Auto1 extends BaseAuto {

    private Pose start, shootPose;
    private Pose point2, point2Control1, point2Control2, point2Control3;

    protected Auto1(Alliance alliance) {
        super(alliance);
    }

    @Autonomous(name = "auto1 Red", group = "Red")
    public static class Red extends Auto1 {
        public Red() { super(Alliance.RED); }
    }

    @Autonomous(name = "auto1 Blue", group = "Blue")
    public static class Blue extends Auto1 {
        public Blue() { super(Alliance.BLUE); }
    }

    @Override
    protected void buildPoses() {
        start = p(56.4617, 8, 90);
        shootPose = p(56.6925, 21.9192, 90);
        point2 = p(10.1436, 101.8499, 90.0475);
        point2Control1 = p(57.4527, 42.0008, 0);
        point2Control2 = p(12.2202, 25.0653, 0);
        point2Control3 = p(10.1297, 75.9331, 0);
    }

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return sequential(
                driveAndSpinUp(path1()),
                shoot(),
                drive(path2())
        );
    }

    private Path path1() {
        return line(start, shootPose).linear(start, shootPose);
    }

    private Path path2() {
        return curve(shootPose, point2Control1, point2Control2, point2Control3, point2).tangent();
    }
}
