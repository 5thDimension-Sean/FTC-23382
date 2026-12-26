import static org.firstinspires.ftc.teamcode.pedro.ShooterLight.*;

public class CheckShooterLight {
    public static void main(String[] args) {
        if (status(false) != GREEN || status(true) != RED) throw new AssertionError("Idle or shooting");
        System.out.println("Shooter light states passed");
    }
}
