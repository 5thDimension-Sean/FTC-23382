import static org.firstinspires.ftc.teamcode.pedro.ShooterLight.*;

public class CheckShooterLight {
    public static void main(String[] args) {
        if (status(false) != GREEN || status(true) != RED) throw new AssertionError("Idle or shooting");
        if (inventory(-1) != OFF || inventory(0) != RED || inventory(1) != ORANGE
                || inventory(2) != YELLOW || inventory(3) != BLUE || inventory(4) != GREEN
                || inventory(5) != GREEN) throw new AssertionError("Inventory lights");
        System.out.println("Shooter light states passed");
    }
}
