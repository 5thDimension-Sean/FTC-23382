import static org.firstinspires.ftc.teamcode.pedro.ShooterLight.*;

public class CheckShooterLight {
    public static void main(String[] args) {
        if (status(false) != GREEN || status(true) != RED) throw new AssertionError("Idle or shooting");
        if (inventory(-1) != OFF || inventory(0) != RED || inventory(1) != VIOLET
                || inventory(2) != ORANGE || inventory(3) != BLUE || inventory(4) != GREEN
                || inventory(5) != GREEN) throw new AssertionError("Inventory lights");
        if (Math.round(600 + 1800 * inventory(1).position) != 1880)
            throw new AssertionError("Violet PWM");
        System.out.println("Shooter light states passed");
    }
}
