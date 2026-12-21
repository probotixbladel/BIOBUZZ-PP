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
                setPositionBufferd(Constants.Flower.LEFT_BLOCK);
                break;
            case FLOWER:
                setPositionBufferd(Constants.Flower.LEFT_FLOWER);
                break;
            case UP:
                 setPositionBufferd(Constants.Flower.LEFT_UP);
        }
    }

    public void setPositionBufferd(double newPosition) {
        if (flowerLeft.getPosition() != newPosition) {
            flowerLeft.setPosition(newPosition);
            flowerRight.setPosition(1 - newPosition);
        }
    }
}
