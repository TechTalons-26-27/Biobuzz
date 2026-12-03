package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** High-y start: shoot, collect one set, shoot again, park. Coordinates are RED; blue is mirrored. */
public abstract class Auto2 extends BaseAuto {

    private Pose start, path1, point2, point2Control1, point2Control2;
    private Pose point3Start, point3, point4, point4Control1, point4Control2;
    private Pose point5, point5Control1, point5Control2;

    protected Auto2(Alliance alliance) {
        super(alliance);
    }

    @Autonomous(name = "auto2 Red", group = "Red")
    public static class Red extends Auto2 {
        public Red() { super(Alliance.RED); }
    }

    @Autonomous(name = "auto2 Blue", group = "Blue")
    public static class Blue extends Auto2 {
        public Blue() { super(Alliance.BLUE); }
    }

    @Override
    protected void buildPoses() {
        start = p(59.3028, 132.8351, -90);
        path1 = p(59.1798, 109.7708, -90);
        point2 = p(47.1011, 130.264, 88.4289);
        point2Control1 = p(56.8708, 99.9079, 0);
        point2Control2 = p(46.1337, 98.9124, 0);
        point3Start = p(47.1011, 130.264, 90);
        point3 = p(47.0014, 115.9687, 90);
        point4 = p(58.9848, 109.9407, -97.1106);
        point4Control1 = p(48.0135, 129.9461, 0);
        point4Control2 = p(61.4697, 128.7663, 0);
        point5 = p(8.9539, 107.4517, 179.4141);
        point5Control1 = p(54.1146, 84.7831, 0);
        point5Control2 = p(32.1978, 107.4382, 0);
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
                drive(path2()),
                // Intake keeps running through the path4 spin-up (unchanged from the old auto2).
                startIntake(),
                drive(path3()),
                driveAndSpinUp(path4()),
                stopIntake(),
                shoot(),
                drive(path5())
        );
    }

    private Path path1() {
        return line(start, path1).linear(start, path1);
    }

    private Path path2() {
        return curve(path1, point2Control1, point2Control2, point2).tangent();
    }

    private Path path3() {
        return line(point3Start, point3).linear(point3Start, point3);
    }

    private Path path4() {
        return curve(point3, point4Control1, point4Control2, point4).tangent();
    }

    private Path path5() {
        return curve(point4, point5Control1, point5Control2, point5).tangent();
    }
}
