package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** Low-y start, three shooting cycles. Coordinates are RED; blue is mirrored. */
public abstract class Auto4 extends BaseAuto {

    private Pose start, path1;
    private Pose point2, point2Control1, point2Control2;
    private Pose point3;
    private Pose point4, point4Control1, point4Control2, point4Control3;
    private Pose point5, point5Control1, point5Control2;
    private Pose point6, point6Control1, point6Control2;
    private Pose point7, point7Control1, point7Control2;

    protected Auto4(Alliance alliance) {
        super(alliance);
    }

    @Autonomous(name = "auto4 Red", group = "Red")
    public static class Red extends Auto4 {
        public Red() { super(Alliance.RED); }
    }

    @Autonomous(name = "auto4 Blue", group = "Blue")
    public static class Blue extends Auto4 {
        public Blue() { super(Alliance.BLUE); }
    }

    @Override
    protected void buildPoses() {
        start = p(57.7048, 8, 90);
        path1 = p(57.989, 29.749, 90);
        point2 = p(11.5352, 46.7943, 176.8535);
        point2Control1 = p(58.3691, 41.3258, 0);
        point2Control2 = p(25.9217, 46.0331, 0);
        point3 = p(23.7808, 46.2145, 177.2896);
        point4 = p(58.7099, 114.6326, -89.3543);
        point4Control1 = p(0.9991, 55.2477, 0);
        point4Control2 = p(29.9503, 136.2063, 0);
        point4Control3 = p(58.9116, 135.6068, 0);
        point5 = p(47.5856, 131.0497, 90.6843);
        point5Control1 = p(58.1335, 103.9807, 0);
        point5Control2 = p(47.733, 110.0359, 0);
        point6 = p(56.2634, 117.0037, -94.7756);
        point6Control1 = p(47.2182, 110.3002, 0);
        point6Control2 = p(55.3352, 104.8637, 0);
        point7 = p(12.7256, 108.3619, -1.7134);
        point7Control1 = p(56.4659, 134.3462, 0);
        point7Control2 = p(24.954, 107.7201, 0);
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
                //flowerDown(),
                driveAndIntake(path3()),

                driveAndSpinUp(path4()),
                shoot(),

                driveAndIntake(path5()),

                driveAndSpinUp(path6()),
                shoot(),

                drive(path7())
        );
    }

    private Path path1() {
        return line(start, path1).linear(start, path1);
    }

    private Path path2() {
        return curve(path1, point2Control1, point2Control2, point2).tangent();
    }

    private Path path3() {
        return line(point2, point3).reverseTangent();
    }

    private Path path4() {
        return curve(point3, point4Control1, point4Control2, point4Control3, point4).tangent();
    }

    private Path path5() {
        return curve(point4, point5Control1, point5Control2, point5).tangent();
    }

    private Path path6() {
        return curve(point5, point6Control1, point6Control2, point6).reverseTangent();
    }

    private Path path7() {
        return curve(point6, point7Control1, point7Control2, point7).reverseTangent();
    }
}
