package org.firstinspires.ftc.teamcode.components;

import android.view.contentcapture.DataShareWriteAdapter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.Constants;

public class FlowerIntake {
    public Servo flowerLeft;
    public Servo flowerRight;
    private HardwareMap hwm;
    public FlowerState state = FlowerState.UP;
    public enum FlowerState{
        BLOCK,
        FLOWER,
        UP

    }
    public FlowerIntake(HardwareMap hwm) {
        this.hwm = hwm;
        this.flowerLeft = hwm.get(Servo.class, "flowerLeft");
        this.flowerRight = hwm.get(Servo.class, "flowerRight");
    }

    public void update() {
        switch (state) {
            case BLOCK:
                flowerLeft.setPosition(Constants.Flower.LEFT_BLOCK);
                flowerRight.setPosition(1 - Constants.Flower.LEFT_BLOCK);
                break;
            case FLOWER:
                flowerLeft.setPosition(Constants.Flower.LEFT_FLOWER);
                flowerRight.setPosition(1 - Constants.Flower.LEFT_FLOWER);
                break;
            case UP:
                 flowerLeft.setPosition(Constants.Flower.LEFT_UP);
                 flowerRight.setPosition(1 - Constants.Flower.LEFT_UP);
        }
    }
}
