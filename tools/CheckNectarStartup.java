import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence;
import static org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage.*;

/** Replay the order of update and motor commands in RedNectarAuto.loop without hardware. */
public class CheckNectarStartup {
    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    private static void run(boolean rapid) {
        GardenTestSequence auto = rapid ? GardenTestSequence.rapidTwoTip(0, 1400)
                : new GardenTestSequence(0, true, 1400, true);
        int openings = 0, gardenSince = -1;
        for (int ms = 0; ms <= 5000; ms += 10) {
            long now = ms * 1_000_000L;
            boolean ready = ms >= 20;
            boolean wasOpen = auto.open();
            boolean garden = auto.stage() == FAR_SHOT;
            double target = garden ? 1434 : 1510;
            // The rapid first-ball target is 20 TPS below nominal. Let the wheel
            // briefly exceed it before entering the feed band.
            double speed = garden ? 1200 : ms < 100 ? 0 : ms < 300 ? 1400
                    : rapid && ms >= 400 ? target - 30 : target;
            auto.update(now, ready, ready, target, speed, true, true);
            // The very first PRELOAD command is issued on the WAIT_PINPOINT transition.
            double request = auto.shooting() || auto.stage() == CLEAR_SHOT ? target : auto.preSpinTps();
            double command = auto.wheelCommand(request, speed, now);
            check(Double.isFinite(command), "invalid wheel command");
            if (!ready) check(command == 0 && auto.stage() == WAIT_PINPOINT, "early spin");
            if (ms == 20) check(auto.stage() == PRELOAD && command > 0, "preload failed to start");
            if (ms < (rapid ? 400 : 300)) check(!auto.open(), "fed outside preload speed band");
            if (!wasOpen && auto.open()) {
                check(auto.stage() == PRELOAD, "reused preload readiness at low speed");
                openings++;
            }
            if (auto.stage() == CLEAR_SHOT) {
                check(auto.rapidTransfer() == rapid && !auto.open(), "preload clearance");
                if (rapid) check(auto.feedMs() == 1600 && auto.pulses() == 0, "rapid preload duration");
                else check(auto.pulses() == 4, "paired preload pulses");
            }
            if (garden && gardenSince < 0) gardenSince = ms;
            if (garden && ms - gardenSince >= 800) {
                check(auto.stage() == FAR_SHOT && openings == (rapid ? 1 : 4) && !auto.open(),
                        "incorrect preload sequence or garden requalification");
                check(auto.feedMs() == 0, "preload time carried into garden");
                return;
            }
        }
        throw new AssertionError("failed to reach garden shot in " + auto.stage());
    }

    public static void main(String[] args) {
        run(true);
        run(false);
        System.out.println("Nectar startup, rapid and paired preloads, and garden requalification passed");
    }
}
