import org.firstinspires.ftc.teamcode.pedro.ShooterLight;
import static org.firstinspires.ftc.teamcode.pedro.ShooterLight.*;

public class CheckShooterLight {
    public static void main(String[] args) {
        for (double error : new double[]{Double.NaN, 0, -3, 3, 3.01, -6}) {
            if (status(false, false, error, false) != GREEN
                    || status(true, true, error, true) != RED)
                throw new AssertionError("Idle or shooting");
        }
        if (status(true, false, Double.NaN, true) != OFF
                || status(true, false, 3.01, true) != YELLOW
                || status(true, false, -6, false) != YELLOW
                || status(true, false, -3, true) != GREEN
                || status(true, false, 0, false) != OFF)
            throw new AssertionError("Aim or readiness");
        System.out.println("Shooter light states passed");
    }
}
