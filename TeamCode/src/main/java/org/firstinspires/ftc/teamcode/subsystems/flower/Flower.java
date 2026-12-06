package org.firstinspires.ftc.teamcode.subsystems.flower;

//import com.qualcomm.robotcore.hardware.HardwareMap;
//import com.qualcomm.robotcore.hardware.Servo;

//import org.firstinspires.ftc.teamcode.util.HardwareNames;

//public class Flower {
//    // TODO: TUNE servo positions (0 to 1).
//    private static final double DOWN_POSITION = 0.0;
//    private static final double UP_POSITION = 1.0;

//    private final Servo servo;
//    private boolean isUp = false;

//    public Flower(HardwareMap hardwareMap) {
//        servo = hardwareMap.get(Servo.class, HardwareNames.FLOWER);
//        up();
//    }

//    public void up() {
//        servo.setPosition(UP_POSITION);
//        isUp = true;
//    }

//    public void down() {
//        servo.setPosition(DOWN_POSITION);
//        isUp = false;
//    }

//    /** Switch between up and down. */
//    public void toggle() {
//        if (isUp) down(); else up();
//    }

//    public boolean isUp() {
//        return isUp;
//    }
//}
