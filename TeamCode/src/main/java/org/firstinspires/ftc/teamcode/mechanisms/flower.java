package org.firstinspires.ftc.teamcode.mechanisms;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;
public class flower {
    private Servo leftServo, rightServo;

    public void init(HardwareMap hwMap){
        leftServo = hwMap.get(Servo.class, "leftServo");
        rightServo = hwMap.get(Servo.class, "rightServo");
    }

    public void flowerUp(){
        leftServo.setPosition(-1);
        rightServo.setPosition(1);
    }
    public void flowerDown(){
        leftServo.setPosition(1);
        rightServo.setPosition(-1);
    }
}
