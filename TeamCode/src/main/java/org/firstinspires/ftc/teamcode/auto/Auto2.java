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

    private Pose start, point1, point2, point2Control1, point2Control2, point3, point3Control1, point3Control2, point4;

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
        start = p(59.3028, 132.8351, 90);
        point1 = p(59.1798, 109.7708, -90);
//        point2 = p(47.1011, 130.264, 88.2326);
//        point2Control1 = p(59.283, 98.9989, 0);
//        point2Control2 = p(46.1337, 98.9124, 0);
//        point3 = p(59.18, 109.77, -89.468);
//        point3Control1 = p(46.13, 98.91, 0);
//        point3Control2 = p(59.28, 99, 0);
        point4 = p(9, 109.7708, 179.9991);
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
                drive(path4())
        );
    }

    public Path path1() {
        return line(start, point1).constant(point1);
    }

    public Path path2() {
        return curve(point1, point2Control1, point2Control2, point2).tangent();
    }

//    public Path path3() {
//        return curve(point2, point3Control1, point3Control2, point3).reverseTangent();
//    }

    public Path path4() {
        return line(point3, point4).tangent();
    }
}
