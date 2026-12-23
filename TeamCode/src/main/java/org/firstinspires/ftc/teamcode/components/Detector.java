package org.firstinspires.ftc.teamcode.components;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.util.Constants;


public class Detector {
    private DigitalChannel fish1;
    private DigitalChannel fish2;
    private DigitalChannel fish3;
    private DigitalChannel fish4;
    private DigitalChannel fish5;
    private ComponentShell comps;
    public boolean detecting1;
    public boolean detecting2;
    public boolean detecting3;
    public boolean detecting4;
    public boolean detecting5;
    public int ballNum;
    public Detector(HardwareMap hwm, ComponentShell cmps) {
        this.comps = cmps;
        fish1 = hwm.get(DigitalChannel.class, "fish1");
        fish1.setMode(DigitalChannel.Mode.INPUT);

        fish2 = hwm.get(DigitalChannel.class, "fish2");
        fish2.setMode(DigitalChannel.Mode.INPUT);

        fish3 = hwm.get(DigitalChannel.class, "fish3");
        fish3.setMode(DigitalChannel.Mode.INPUT);

        fish4 = hwm.get(DigitalChannel.class, "fish4");
        fish4.setMode(DigitalChannel.Mode.INPUT);

        fish5 = hwm.get(DigitalChannel.class, "fish5");
        fish5.setMode(DigitalChannel.Mode.INPUT);
    }

    public void update() {
        detecting1 = !fish4.getState();
        detecting2 = !fish3.getState();
        detecting3 = !fish2.getState();
        detecting4 = !fish1.getState();
        detecting5 = !fish5.getState();

        if (Constants.General.TELEMETRY) {
            comps.telemetryM.addData("fish 1: ", !fish4.getState());
            comps.telemetryM.addData("fish 2: ", !fish3.getState());
            comps.telemetryM.addData("fish 3: ", !fish2.getState());
            comps.telemetryM.addData("fish 4: ", !fish1.getState());
            comps.telemetryM.addData("fish 5: ", !fish5.getState());

            comps.telemetryM.addData("Detecting 1: ", detecting1);
            comps.telemetryM.addData("Detecting 2: ", detecting2);
            comps.telemetryM.addData("Detecting 3: ", detecting3);
            comps.telemetryM.addData("Detecting 4: ", detecting4);
            comps.telemetryM.addData("Detecting 5: ", detecting5);
        }

        ballNum = findBallNum();
    }

    private int findBallNum(){
        int ballNumTemp = 0;
        if(detecting1) ballNumTemp++;
        if(detecting2) ballNumTemp++;
        if(detecting3) ballNumTemp++;
        if(detecting4) ballNumTemp++;
        if(detecting5) ballNumTemp++;

        return ballNumTemp;
    }

    public boolean topBalls() {
        return detecting1 && detecting2;
    }
}
