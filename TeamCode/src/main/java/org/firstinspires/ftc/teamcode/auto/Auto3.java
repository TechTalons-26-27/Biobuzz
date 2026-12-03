package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** Low-y start, four shooting cycles. Coordinates are RED; blue is mirrored. */
public abstract class Auto3 extends BaseAuto {

    private Pose start, path1;
    private Pose point2, point2Control1, point2Control2, point2Control3;
    private Pose point3, point4;
    private Pose point5, point5Control1, point5Control2, point5Control3, point5Control4;
    private Pose point6, point6Control1, point6Control2, point6Control3;
    private Pose point7, point8, point8Control1;
    private Pose point9, point9Control1, point9Control2, point9Control3;
    private Pose point10, point10Control1, point10Control2, point10Control3;
    private Pose point11, point11Control1, point11Control2, point11Control3;

    protected Auto3(Alliance alliance) {
        super(alliance);
    }

    @Autonomous(name = "auto3 Red", group = "Red")
    public static class Red extends Auto3 {
        public Red() { super(Alliance.RED); }
    }

    @Autonomous(name = "auto3 Blue", group = "Blue")
    public static class Blue extends Auto3 {
        public Blue() { super(Alliance.BLUE); }
    }

    @Override
    protected void buildPoses() {
        start = p(56, 8, 90);
        path1 = p(56.2308, 26.3051, 90);
        point2 = p(26.5946, 8.5987, 178.8806);
        point2Control1 = p(57.2178, 46.1517, 0);
        point2Control2 = p(21.146, 37.6126, 0);
        point2Control3 = p(43.3018, 7.8303, 0);
        point3 = p(6.2928, 8.602, 179.9908);
        point4 = p(27.221, 8.6664, -179.8236);
        point5 = p(56.2219, 123.0897, -69.5174);
        point5Control1 = p(57.3768, 4.7586, 0);
        point5Control2 = p(21.7635, 58.9902, 0);
        point5Control3 = p(20.062, 105.0914, 0);
        point5Control4 = p(62.9927, 107.3148, 0);
        point6 = p(30.7651, 125.4698, -118.0795);
        point6Control1 = p(55.9984, 134.1615, 0);
        point6Control2 = p(37.9192, 120.3148, 0);
        point6Control3 = p(26.0595, 116.9347, 0);
        point7 = p(36.8377, 129.3931, 32.8653);
        point8 = p(55.9217, 122.7757, 35.1741);
        point8Control1 = p(49.5367, 118.1746, 0);
        point9 = p(9.3695, 60.699, -93.2619);
        point9Control1 = p(55.7643, 107.5432, 0);
        point9Control2 = p(29.9878, 78.0767, 0);
        point9Control3 = p(9.9258, 75.7562, 0);
        point10 = p(56.3777, 26.5269, 87.6979);
        point10Control1 = p(7.0579, 46.1476, 0);
        point10Control2 = p(22.137, 15.6085, 0);
        point10Control3 = p(55.9886, 3.9812, 0);
        point11 = p(8.9144, 101.77, 88.9372);
        point11Control1 = p(55.7667, 54.5392, 0);
        point11Control2 = p(8.4502, 39.8401, 0);
        point11Control3 = p(8.3695, 73.2235, 0);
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
                driveAndIntake(path3(), path4()),

                driveAndSpinUp(path5()),
                shoot(),

                drive(path6()),
                driveAndIntake(path7()),

                driveAndSpinUp(path8()),
                shoot(),

                driveAndIntake(path9()),

                driveAndSpinUp(path10()),
                shoot(),

                drive(path11())
        );
    }

    private Path path1() {
        return line(start, path1).linear(start, path1);
    }

    private Path path2() {
        return curve(path1, point2Control1, point2Control2, point2Control3, point2).tangent();
    }

    private Path path3() {
        return line(point2, point3).tangent();
    }

    private Path path4() {
        return line(point3, point4).reverseTangent();
    }

    private Path path5() {
        return curve(point4, point5Control1, point5Control2, point5Control3, point5Control4, point5).reverseTangent();
    }

    private Path path6() {
        return curve(point5, point6Control1, point6Control2, point6Control3, point6).reverseTangent();
    }

    private Path path7() {
        return line(point6, point7).tangent();
    }

    private Path path8() {
        return curve(point7, point8Control1, point8).tangent();
    }

    private Path path9() {
        return curve(point8, point9Control1, point9Control2, point9Control3, point9).tangent();
    }

    private Path path10() {
        return curve(point9, point10Control1, point10Control2, point10Control3, point10).tangent();
    }

    private Path path11() {
        return curve(point10, point11Control1, point11Control2, point11Control3, point11).tangent();
    }
}
