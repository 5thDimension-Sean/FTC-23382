package org.firstinspires.ftc.teamcode.pedro.subsystem;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.pedro.ShooterLight;

/** Optional goBILDA 3118-0808-0002, configured as a Servo named rgb. */
public final class ShooterIndicator {
    private ServoImplEx light;
    private ShooterLight last;

    public void init(HardwareMap map) {
        init(map, ShooterLight.GREEN);
    }

    public void init(HardwareMap map, ShooterLight initial) {
        light = map.tryGet(ServoImplEx.class, "rgb");
        last = null;
        if (light != null) {
            light.setPwmRange(new PwmControl.PwmRange(600, 2400));
            show(initial);
        }
    }

    public void show(ShooterLight color) {
        if (light != null && last != color) light.setPosition(color.position);
        last = color;
    }

    public String status() {
        return light == null ? "rgb not configured" : last.name();
    }
}
