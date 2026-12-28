import org.firstinspires.ftc.teamcode.pedro.GardenTestSequence;
import org.firstinspires.ftc.teamcode.pedro.NectarAim;
import static org.firstinspires.ftc.teamcode.pedro.GardenTestSequence.Stage.*;

import org.firstinspires.ftc.teamcode.pedro.NectarControl;

public class CheckGardenTest {
    static void require(boolean value) {
        if (!value) throw new AssertionError();
    }

    static void tick(GardenTestSequence s, long ms, double speed, boolean arrived) {
        s.update(ms * 1000000L, true, true, s.stage() == FAR_SHOT ? 1465 : s.stage() == FLOWER_SHOT ? 1455 : 1540, speed, arrived, arrived);
    }

    private static void checkTableRecovery() {
        for (int trial = 0; trial < 5; trial++) {
            GardenTestSequence s = new GardenTestSequence(0, false, 1400);
            int t = 0;
            while (s.stage() != FAR_SHOT && t < 5000) tick(s, t+=10, s.stage()==FAR_SHOT ? 1440 : 1420, true);
            require(s.stage() == FAR_SHOT);
            while (s.pulses() < 2 && t < 8000) tick(s, t+=10, 1440, true);
            require(s.pulses() == 2 && !s.open());
            long fault = (t+10)*1000000L;
            s.update(fault, trial == 4, false, 1465, 1200, false, true);
            require(s.recoveringPose() && s.stage() == FAR_SHOT && !s.open());
            require(s.reacquireTags(fault) == (trial != 4));
            require(s.reacquireTags(fault+350000000L));
            if (trial != 0 && trial != 4) {
                s.update(fault+2500000000L, trial != 1, trial != 2, 1465, 1440, false, trial != 3);
                require(s.stage() == STOPPED && !s.open());
                continue;
            }
            for (int dt = 100; dt < 300; dt += 10) {
                s.update(fault+dt*1000000L, true, true, 1465, 1400, false, true);
                require(!s.open() && s.pulses() == 2);
            }
            for (int dt = 300; dt <= 650; dt += 10)
                s.update(fault+dt*1000000L, true, true, 1465, 1440, false, true);
            require(s.stage() == FAR_CLEAR && s.pulses() == 4 && !s.open());
        }
        NectarAim a = new NectarAim();
        require(!a.canSample(true, -157, 0));
        require(!a.canSample(true, -157, 449000000L));
        require(a.canSample(true, -157, 450000000L));
        // At the recorded pose, the blue opening is about 30 degrees left of red.
        double red = Math.atan2(-29.96, 12.95), blue = Math.atan2(-29.96, 39.95);
        for (double offset : new double[]{-6.5, -2.75, 2.75, 6.5}) {
            double x = 14.70 - offset, y = -35.85;
            double tag = Math.atan2(y,x), d = Math.hypot(x,y);
            for (double bearing : new double[]{red, blue}) {
                double error = NectarAim.error(x,y,12.95,-29.96,
                        d*Math.cos(tag-bearing), d*Math.sin(tag-bearing));
                require(Math.abs(error-Math.toDegrees(red-bearing)) < .001);
            }
        }
        require(!a.settled(450000000L));
        for (double frame : new double[]{1,1,2}) a.observe(frame, -29, 500000000L);
        require(a.trim() == 0 && !a.settled(500000000L));
        a.observe(3, -29, 550000000L);
        require(a.trim() == -8 && !a.settled(700000000L));
        require(!a.canSample(true, -165, 600000000L));
        require(a.canSample(true, -165, 1050000000L));
        for (int n = 4; n <= 6; n++) a.observe(n, .4, 1050000000L+n);
        require(a.settled(1100000000L) && !a.settled(1400000000L));
        a.reset();
        for (int n = 1; n <= 6; n++) a.observe(n, 50, n);
        require(a.trim() == 0 && !a.settled(10));
        for (double offset : new double[]{-1.75, 1.75}) {
            a.reset(offset);
            require(a.trim() == offset);
            for (int n = 1; n <= 3; n++) a.observe(n, -5 - offset, n);
            require(a.trim() == -5 + offset);
            for (int n = 4; n <= 6; n++) a.observe(n, -offset, n);
            require(a.settled(6) && a.trim() == -5 + offset && a.residual() == 0);
        }
        a.reset();
        require(a.trim() == 0 && !a.settled(7));
        System.out.println("Table pose recovery, preserved pair count and bounded tag trim passed");
    }

    private static void checkInterruptedGarden() {
        double target = GardenTestSequence.gardenShotTps(32.68, 44.41, 122.06);
        require(target == 1445 && GardenTestSequence.gardenShotTps(68, 44, 122) == 0);
        for (int trial = 0; trial < 3; trial++) {
            GardenTestSequence s = new GardenTestSequence(0, false, 1400);
            int t = 0;
            while (s.stage() != FAR_SHOT && t < 5000) tick(s, t+=10, s.stage()==FAR_SHOT ? 1440 : 1420, true);
            require(s.stage() == FAR_SHOT);
            for (int ms = 10; ms <= 10000 && s.stage() == FAR_SHOT; ms += 10) {
                // First opening at 1440. Lose aim, then prohibit the logged 1500 TPS restart.
                boolean aligned = ms < 2350 || ms >= 2900;
                int speed = trial == 2 || ms < 2000 || (ms >= 2900 && (trial == 1 || ms < 7800))
                        ? 1500 : 1440;
                s.update((t+ms)*1000000L, true, aligned, target, speed, false, true);
                if (!aligned || speed == 1500) require(!s.open());
                if (ms == 8000 && trial == 0) require(s.pulses() == 3 && s.stage() == FAR_SHOT);
                if (ms == 8000 && trial == 2) require(s.stage() == STOPPED);
            }
            require(!s.open());
            if (trial == 0) require(s.stage() == FAR_CLEAR && s.pulses() == 4);
            else require(s.stage() == STOPPED);
        }
        System.out.println("Garden overspeed restart, interrupted pair finish and bounded deadlines passed");
    }

    private static void checkFlowerInterruption() {
        for (int trial = 0; trial < 4; trial++) {
            GardenTestSequence s = new GardenTestSequence(0, false, 1400);
            int t = 0;
            while (t < 20000 && s.stage() != FLOWER_SHOT) tick(s, t+=10, s.stage()==FAR_SHOT ? 1440 : 1420, true);
            require(s.stage() == FLOWER_SHOT);
            // 18:34 run: second pulse started 228 ms after the first, then lost aim 83 ms later.
            long first = (t+10)*1000000L;
            for (int dt : new int[]{0,600,704,828})
                s.update(first+dt*1000000L, true, true, 1455, 1440, false, true);
            require(s.open() && s.pulses() == 1);
            long lost = first+911000000L;
            s.update(lost, trial != 1, false, 1455, 1300, false, trial != 2);
            require(!s.open());
            if (trial == 1 || trial == 2) {
                require(s.stage() == STOPPED);
                continue;
            }
            require(s.stage() == FLOWER_SHOT && s.recoveringPose() && s.pulses() == 2);
            if (trial == 3) {
                s.update(lost+2500000000L, true, false, 1455, 1440, false, true);
                require(s.stage() == FLOWER_CLEAR && !s.open());
                continue;
            }
            int openings = 0;
            for (int dt = 10; dt <= 1500 && s.stage()!=EXIT_FLOWER; dt+=10) {
                boolean prior = s.open();
                s.update(lost+dt*1000000L, true, dt >= 200, 1455, 1440, false, true);
                if (dt < 800) require(!s.open());
                if (!prior && s.open()) openings++;
            }
            require(openings == 2 && s.pulses() == 4 && s.stage()==EXIT_FLOWER);
        }
        System.out.println("Flower pulse two interruption, remaining pair, lost pose and timeout passed");
    }

    private static void checkFlowerHold() {
        NectarAim aim = new NectarAim();
        require(!aim.flowerAim(0,false,true,true,-165,2,false));
        require(aim.flowerAim(1,true,false,true,-165,0,false));
        require(!aim.flowerAim(2,false,true,true,-165,1,false));
        require(aim.flowerAim(3,false,true,true,-165,1,true));
        require(aim.flowerAim(1500000001L,false,true,true,-165,3,false));
        require(!aim.flowerAim(1500000002L,false,true,true,-165,3,false));
        for (int fault=0; fault<4; fault++) {
            aim.reset();
            require(aim.flowerAim(10,true,false,true,-165,2,false));
            if (fault == 0) aim.reset();
            else require(!aim.flowerAim(20,false,fault!=1,fault!=2,fault==3?-163:-165,2,false));
            require(!aim.flowerAim(30,false,true,true,-165,2,false));
        }
        GardenTestSequence s = new GardenTestSequence(0,false,1400);
        int t = 0;
        while (t < 20000 && s.stage()!=FLOWER_SHOT) tick(s,t+=10,s.stage()==FAR_SHOT ? 1440 : 1420,true);
        require(s.stage()==FLOWER_SHOT);
        int openings = 0;
        for (int dt=0; dt<=1700 && s.stage()==FLOWER_SHOT; dt+=10) {
            long now = (t+dt)*1000000L;
            boolean wasOpen = s.open();
            // Camera disappears 80 ms into the second pulse, as in the 18:34 run.
            boolean visible = dt < 900;
            boolean aligned = aim.flowerAim(now,visible,!visible,true,-165.3,s.pulses(),wasOpen);
            s.update(now,true,aligned,1455,dt>=900 && dt<1300 ? 1300 : 1440,false,true);
            if (!wasOpen && s.open()) {
                openings++;
                if (openings==3) require(dt==1300);
            }
            require(!s.recoveringPose());
        }
        require(openings==4 && s.stage()==FLOWER_CLEAR && !s.open());
        System.out.println("Flower held aim, expiry, conflicts, motion and final pair passed");
    }

    private static void checkPedroEndpoints() {
        for (int trial = 0; trial < 6; trial++) {
            GardenTestSequence s = new GardenTestSequence(0,false,1400);
            int t = 0;
            while (t < 6000 && s.stage() != CROSS) tick(s,t+=10,s.stage()==FAR_SHOT ? 1440 : 1420,true);
            require(s.stage() == CROSS);
            long now = (t+2900)*1000000L;
            double miss = Math.hypot(45.053576-44,122.736951-122);
            double angle = Math.toDegrees(1.583810 - Math.PI/2);
            require(miss > 1.25 && s.nearGoal(miss,angle));
            require(!s.endpointDone(true,s.nearGoal(miss,angle)) && !s.correcting());
            if (trial == 0) {
                boolean done = s.endpointDone(false,s.nearGoal(miss,angle));
                s.update(now,true,true,0,0,done,s.nearGoal(miss,angle));
                require(s.stage()==FAR_SHOT && s.nearGoal(miss,angle) && !s.open());
                s.update(now+700000000L,true,false,1465,1440,false,true);
                require(!s.open());
                continue;
            }
            if (trial == 1 || trial == 2) {
                double error = trial == 1 ? 9 : 1;
                double turn = trial == 1 ? 0 : -25;
                s.update(now,true,true,0,0,s.endpointDone(false,s.nearGoal(error,turn)),s.nearGoal(error,turn));
                require(s.stage()==CROSS && s.correcting() && !s.open());
                require(!s.endpointDone(true,s.nearGoal(2.1,3)));
                require(!s.endpointDone(true,s.nearGoal(1.9,4.1)));
                boolean aligned = s.nearGoal(1.9,3);
                s.update(now+900000000L,true,true,0,0,s.endpointDone(true,aligned),aligned);
                require(s.stage()==FAR_SHOT && !s.correcting() && !s.open());
                continue;
            }
            require(!s.endpointDone(false,s.nearGoal(2.7,6)) && s.correcting());
            require(!s.endpointDone(true,s.nearGoal(2.3,5)));
            boolean success = trial == 3;
            double error = success ? 1.2 : 2.3;
            long end = now + 11000000000L;
            s.update(end,trial != 5,true,0,0,s.endpointDone(true,s.nearGoal(error,3)),s.nearGoal(error,3));
            require(s.stage()==(success ? FAR_SHOT : trial == 4 ? CROSS : STOPPED) && !s.open());
            if (success) require(!s.correcting());
        }
        System.out.println("18:42 crossing replay, Pedro correction, long recovery and fault limits passed");
    }

    private static void checkFinalPairSpeed() {
        for (boolean garden : new boolean[]{false,true}) {
            GardenTestSequence s = new GardenTestSequence(0,false,1400);
            int t=0;
            while (t<6500 && s.stage()!=(garden ? FAR_SHOT : PRELOAD)) tick(s,t+=10,s.stage()==FAR_SHOT ? 1440 : 1420,true);
            int target = garden ? 1465 : 1540;
            int floor = garden ? 1420 : 1400;
            require(s.wheelCommand(target,floor)==(garden ? 1440 : target));
            while (t<8500 && s.pulses()<2) tick(s,t+=10,floor,true);
            require(s.pulses()==2 && !s.open());
            for (int ball=3; ball<=4; ball++) {
                tick(s,t+=310,floor+40,true);
                require(!s.open() && s.wheelCommand(target,floor+40)==floor);
                require(s.wheelCommand(target,floor-20)==(garden ? 1440 : target));
                tick(s,t+=10,floor+20,true);
                require(s.open() && s.wheelCommand(target,floor+20)==floor);
                tick(s,t+=100,floor-20,true);
                require(!s.open() && s.pulses()==ball);
            }
            require(s.wheelCommand(target,floor-20)==floor);
        }
        System.out.println("Preload and garden last-pair speed limits and clearance passed");
    }

    private static void checkFlowerCompletion() {
        for (int trial=0; trial<4; trial++) {
            GardenTestSequence s = new GardenTestSequence(0,false,1400);
            int t=0;
            while (t<10000 && s.stage()!=FLOWER_IN) {
                s.crossingPosition(65,7,122);
                tick(s,t+=10,s.stage()==FAR_SHOT ? 1440 : 1420,true);
            }
            require(s.stage()==FLOWER_IN && s.loaderDown());
            double miss = Math.hypot(44.31257-44,126.67592-128);
            require(s.nearGoal(miss,-.30) && !s.nearGoal(2.51,0) && !s.nearGoal(miss,4.1));
            if (trial==0) {
                boolean done = false;
                for (int i=0; i<=120; i+=20)
                    done = s.settledFlower((t+800+i)*1000000L,miss,.02,.1);
                require(done);
                tick(s,t+=920,0,true);
                require(s.stage()==FLOWER_COLLECT);
                tick(s,t+=1500,0,true);
            } else {
                t+=2000;
                s.update(t*1000000L,trial!=2,true,0,0,trial==3,trial!=3);
                if (trial>=2) {
                    require(s.stage()==STOPPED && !s.open());
                    continue;
                }
                require(s.stage()==FLOWER_IN);
                tick(s,t+=100,0,true);
                require(s.stage()==FLOWER_COLLECT);
                tick(s,t+=1500,0,true);
            }
            require(s.stage()==FLOWER_BACK && s.intakeRunning() && s.loaderDown());
            s.update((t+=2000)*1000000L,true,true,0,0,false,s.nearGoal(.7,0));
            require(s.stage()==FLOWER_BACK);
            tick(s,t+=10,0,true);
            require(s.stage()==FLOWER_RETURN && s.intakeRunning());
            s.update((t+=2000)*1000000L,true,true,0,0,false,s.nearGoal(2.1,0));
            require(s.stage()==FLOWER_RETURN);
            tick(s,t+=10,0,true);
            require(s.stage()==FLOWER_FINISH && s.intakeRunning());
            tick(s,t+=1250,0,true);
            require(s.stage()==FLOWER_SHOT && !s.open());
            for (int i=0; i<2000 && s.stage()!=EXIT_FLOWER; i+=10)
                s.update((t+i)*1000000L,true,true,1455,1440,false,s.nearGoal(miss,-.3));
            require(s.pulses()==4 && s.stage()==EXIT_FLOWER);
        }
        System.out.println("18:47 flower contact, delayed backup, return, four pulses and invalid pose checks passed");
    }

    private static void checkTableSpeedWindows() {
        require(GardenTestSequence.flowerShotTps(37.41,44.19,127.06)==1454);
        require(GardenTestSequence.flowerShotTps(Double.NaN,44,128)==0);
        for (boolean flower : new boolean[]{false,true}) {
            GardenTestSequence s = new GardenTestSequence(0,false,1400);
            int t = 0;
            while (t < 16000 && s.stage() != (flower ? FLOWER_SHOT : FAR_SHOT))
                tick(s,t+=10,s.stage()==FAR_SHOT ? 1440 : 1420,true);
            require(s.stage()==(flower ? FLOWER_SHOT : FAR_SHOT));
            require(s.wheelCommand(0,1300)==0 && s.wheelCommand(1410,1300)==(flower?1440:1420));
            require(s.wheelCommand(1480,1300)==(flower?1460:1440));
            tick(s,t+=10,1300,true);
            for (int i=0; i<4; i++) {
                // Recorded 18:50 opening speeds, including the 1340 TPS second flower pulse.
                tick(s,t+=650,flower ? (i==1 ? 1340 : 1400) : 1400,true);
                require(!s.open() && s.pulses()==i);
                tick(s,t+=10,1480,true);
                require(!s.open());
                tick(s,t+=10,(flower?1440:1420)+20*(i%2),true);
                require(s.open());
                tick(s,t+=100,1220,true);
                require(!s.open() && s.pulses()==i+1);
            }
            require(s.stage()==(flower ? FLOWER_CLEAR : FAR_CLEAR));
        }
        System.out.println("18:50 garden and flower underspeed rejection on all four pulses passed");
    }

    private static void checkTimedFlower() {
        GardenTestSequence s = new GardenTestSequence(0,false,1400);
        int t = 0;
        while (t < 16000 && s.stage() != FLOWER_SHOT) {
            if (s.stage()==CROSS) {
                require(s.preSpinTps()==0);
                s.crossingPosition(65,7,122);
                require(s.preSpinTps()==1400);
            }
            if (s.stage()==FLOWER_COLLECT) require(s.preSpinTps()==1300);
            if (s.stage()==FLOWER_FINISH) require(s.preSpinTps()==1440);
            if (s.preSpinTps()>0) require(!s.open());
            tick(s,t+=10,s.stage()==FAR_SHOT ? 1440 : 1420,true);
        }
        require(s.stage()==FLOWER_SHOT && !s.open());
        tick(s,t+10,1400,true);
        for (int ball=0;ball<4;ball++) {
            tick(s,t+990,1420,true);
            require(!s.open() && s.feedFloor()==1440);
            tick(s,t+1000,1380,true);
            require(!s.open() && s.feedFloor()==1400 && s.wheelCommand(1453,1400)==1453);
            tick(s,t+1010,1480,true);
            require(!s.open());
            tick(s,t+1020,1400,true);
            require(s.open() && s.status().contains("timed speed fallback"));
            tick(s,t+=1120,1300,true);
            require(!s.open() && s.pulses()==ball+1);
        }
        require(s.stage()==FLOWER_CLEAR);
        System.out.println("Closed-gate spin-up and timed flower fallback on all four pulses passed");
    }

    private static void checkTwoTip() {
        for (int trial = 0; trial < 3; trial++) {
            GardenTestSequence s = new GardenTestSequence(0, false, 1400, true);
            int volleys = 0, pickups = 0;
            for (int t = 0; t < 29500 && s.stage() != STOPPED; t += 10) {
                GardenTestSequence.Stage before = s.stage();
                if (before == CROSS) s.crossingPosition(70, 7, 120);
                if (before == SQUARE_UP || before == LEFT_APPROACH) {
                    require(!s.nearGoal(.76, 0) && s.nearGoal(.74, 0));
                }
                if (before == FLOWER_IN || before == EXIT_FLOWER) require(s.loaderDown());
                if (before == LEFT_SHOT_RETURN || before == PARK) require(!s.loaderDown());
                if (before == EXIT_FLOWER && trial == 1) t = 20510;
                if (before == LEFT_APPROACH) {
                    require(!s.loaderDown());
                    s.leftPosition(74);
                    require(s.loaderDown());
                }
                if (before == LEFT_SHOT_RETURN && trial == 2) t = 27100;
                tick(s, t, before == FLOWER_SHOT || before == FAR_SHOT ? 1440 : 1420, true);
                if (before != s.stage() && s.stage() == FLOWER_IN) pickups++;
                if (before != s.stage() && s.stage() == FLOWER_CLEAR) {
                    require(s.pulses() == 4);
                    volleys++;
                }
            }
            require(s.stage() == STOPPED && s.reason().contains("complete"));
            require(pickups == (trial == 1 ? 1 : 2) && volleys == (trial == 0 ? 2 : 1));
        }
        System.out.println("Two flowers, late skip and late shot return passed");
    }

    private static void checkPinpointPreload() {
        for (boolean rapid : new boolean[]{false, true}) {
            GardenTestSequence s = rapid ? GardenTestSequence.rapidTwoTip(0, 1400)
                    : new GardenTestSequence(0, true, 1400, true);
            // Replay the Pinpoint fault at 3 s during an open blocker interval.
            int[][] samples = {{0,0}, {1605,1400}, {1714,1420}, {1847,1420}, {1951,1360},
                    {2483,1400}, {2593,1420}, {2700,1380}, {2945,1400}};
            for (int[] a : samples)
                s.update(a[0]*1_000_000L, true, true, rapid ? 1440 : 1420, a[1], false, true);
            require(s.open() && s.pulses() == (rapid ? 0 : 3));
            s.pausePreload(3_000_000_000L);
            s.pausePreload(3_010_000_000L);
            require(!s.open());
            if (rapid) require(s.stage() == PRELOAD && s.feedMs() == 511 && s.pulses() == 0);
            else require(s.stage() == CLEAR_SHOT && s.pulses() == 4);
            NectarControl c = new NectarControl();
            require(c.waitForPose(3_000_000_000L, false, true));
            require(c.waitForPose(3_050_000_000L, true, true));
            require(c.waitForPose(3_100_000_000L, true, true));
            require(!c.waitForPose(3_150_000_000L, true, true));
            s.resumeAfterBrake(150_000_000L);
            if (rapid) {
                s.update(3_150_000_000L, true, true, 1440, 1440, false, true);
                require(!s.open() && s.feedMs() == 511);
                s.update(3_300_000_000L, true, true, 1440, 1440, false, true);
                require(s.open() && s.feedMs() == 511);
                s.update(4_389_000_000L, true, true, 1440, 1440, false, true);
                require(s.stage() == CLEAR_SHOT && !s.open() && s.feedMs() == 1600);
                continue;
            }
            tick(s, 3320, 1400, false);
            require(s.stage() == CLEAR_SHOT && !s.open());
            tick(s, 3330, 1400, false);
            require(s.stage() == GARDEN && !s.open());
        }
        System.out.println("Pinpoint fault during paired and rapid preloads recovered");
    }

    public static void main(String[] args) {
        checkTwoTip();
        checkTimedFlower();
        NectarControl c = new NectarControl();
        require(c.feedforward(10)==10);
        c.sampleBattery(9);
        require(Math.abs(c.feedforward(10)-10.8)<1e-6);
        c.sampleBattery(Double.NaN);
        require(c.feedforward(10)==10);
        c.sampleBattery(14);
        require(Math.abs(c.feedforward(10)-9.2)<1e-6);
        require(c.waitForPose(0,false,true));
        require(c.waitForPose(10000000,true,false));
        require(c.waitForPose(20000000,true,true));
        require(c.waitForPose(70000000,true,true));
        require(!c.waitForPose(120000000,true,true) && !c.paused());
        require(c.waitForPose(140000000,false,true));
        require(c.waitForPose(2140000000L,true,true));
        require(c.waitForPose(2190000000L,true,true));
        require(!c.waitForPose(2240000000L,true,true) && !c.paused());
        GardenTestSequence recovery = new GardenTestSequence(0,false,1400);
        for (int t=0;t<18000 && recovery.stage()!=FLOWER_RETURN;t+=10)
            tick(recovery,t,recovery.stage()==FAR_SHOT ? 1440 : 1420,true);
        require(recovery.stage()==FLOWER_RETURN);
        NectarControl read = new NectarControl();
        long bad = 18840000000L;
        require(read.waitForPose(bad,false,false));
        for (int dt=10;dt<=110;dt+=10) {
            long now = bad+dt*1000000L;
            if (!read.waitForPose(now,true,true)) {
                boolean arrived = recovery.nearGoal(Math.hypot(.173,.594),.016);
                recovery.update(now,true,false,0,0,arrived,arrived);
            }
        }
        require(recovery.stage()==FLOWER_FINISH && recovery.intakeRunning());
        tick(recovery,20200,0,true);
        require(recovery.stage()==FLOWER_SHOT);
        GardenTestSequence late = new GardenTestSequence(0,false,1400);
        for (int t=0;t<20000 && late.stage()!=FLOWER_SHOT;t+=10)
            tick(late,t,late.stage()==FAR_SHOT ? 1440 : 1420,true);
        require(late.stage()==FLOWER_SHOT);
        tick(late,26500,0,true);
        require(late.stage()==FLOWER_CLEAR && !late.open());
        tick(late,26700,0,true);
        require(late.stage()==EXIT_FLOWER && !late.intakeRunning());
        System.out.println("Voltage bounds, Pinpoint pause and park reserve passed");

        checkTableSpeedWindows();
        checkFlowerCompletion();
        checkFinalPairSpeed();
        checkPedroEndpoints();
        checkFlowerHold();
        checkFlowerInterruption();
        checkInterruptedGarden();
        checkTableRecovery();
        // Recorded Dec 24 17:50 preload samples. Tests timing only, not ball flight.
        GardenTestSequence trace = new GardenTestSequence(0, true, 1400);
        int[][] readings = {{0,0},{1468,1380},{1551,1420},{1657,1460},{1765,1460},
                {1783,1440},{1893,1440},{2001,1380},{2120,1360},{2221,1400},
                {2240,1420},{2345,1440},{2460,1420},{2476,1420},{2587,1440}};
        for (int[] sample : readings) tick(trace, sample[0], sample[1], false);
        require(trace.stage() == CLEAR_SHOT && trace.pulses() == 4 && !trace.open());
        System.out.println("Recorded preload timing replay passed in 2.587 s");
        require(GardenTestSequence.gardenSpeed(23.5) == 1.0);
        require(GardenTestSequence.gardenSpeed(Double.NaN) == .22);
        for (int i = 0; i <= 22; i++) {
            double cap = GardenTestSequence.gardenSpeed(i);
            require(cap >= .22 && cap <= 1.0 && cap >= GardenTestSequence.gardenSpeed(i-1));
        }
        require(GardenTestSequence.gardenSpeed(12) == .22 && GardenTestSequence.gardenSpeed(22) == 1.0);
        for (int trial = 0; trial < 3; trial++) {
            GardenTestSequence pickup = new GardenTestSequence(0, false, 1400);
            int t = 0;
            for (; t <= 16000 && pickup.stage() != STOPPED && pickup.stage() != FLOWER_SHOT; t += 20) {
                boolean loaded = trial == 1 && pickup.stage() == FLOWER_FINISH;
                if (trial != 2) pickup.observe(t*1000000L, loaded ? 1.9 : .75, loaded ? 1.9 : .78,
                        loaded ? 1400 : 1960, loaded ? 1400 : 1960);
                tick(pickup,t,pickup.stage()==FAR_SHOT ? 1440 : 1420,true);
            }
            if (trial == 0) require(pickup.stage() == STOPPED && pickup.reason().contains("red loading zone"));
            else require(pickup.stage() == FLOWER_SHOT);
        }
        System.out.println("Garden taper and two-pass flower empty, loaded and missing samples passed");
        // At 1.993 s the second preload used to open at 1360 TPS.
        GardenTestSequence replay = new GardenTestSequence(0, true, 1400);
        tick(replay, 0, 0, false);
        tick(replay, 1754, 1460, false);
        require(!replay.open());
        tick(replay, 1760, 1400, false);
        require(replay.open());
        tick(replay, 1866, 1400, false);
        tick(replay, 1993, 1360, false);
        tick(replay, 2338, 1220, false);
        require(!replay.open() && replay.pulses() == 1);
        tick(replay, 2691, 1420, false);
        require(replay.open());
        tick(replay, 2791, 1320, false);
        require(!replay.open() && replay.pulses() == 2);
        tick(replay, 3091, 1420, false);
        require(replay.open());
        tick(replay, 3191, 1300, false);
        tick(replay, 3311, 1380, false);
        require(!replay.open() && replay.pulses() == 3);
        tick(replay, 3350, 1440, false);
        require(!replay.open() && replay.pulses() == 3);
        tick(replay, 3400, 1420, false);
        require(replay.open());
        tick(replay, 3500, 1280, false);
        require(!replay.open() && replay.pulses() == 4 && replay.stage() == CLEAR_SHOT);
        System.out.println("All four preload speed gates and on-time pulse closure passed");
        // Replay the failed run. Four pulses must start the drive, but a real
        // obstruction must still stop it instead of launching the crossing path.
        GardenTestSequence stalled = new GardenTestSequence(0, true, 1400);
        int ms = 0;
        while (ms < 4000 && stalled.stage() != GARDEN) {
            stalled.update(ms * 1000000L, true, true, 1550, 1420, false, false);
            ms += 10;
        }
        require(stalled.stage() == GARDEN && stalled.pulses() == 4 && !stalled.open());
        tick(stalled, ms + 4989, 0, false);
        require(stalled.stage() == GARDEN);
        tick(stalled, ms + 12000, 0, false);
        require(stalled.stage() == GARDEN);
        tick(stalled, ms + 12100, 0, true);
        require(stalled.stage() == COLLECT);
        stalled.resumeAfterBrake(2_000_000_000L);
        tick(stalled, ms + 14649, 0, false);
        require(stalled.stage() == COLLECT);
        tick(stalled, ms + 14650, 0, false);
        require(stalled.stage() == CROSS);
        GardenTestSequence fast = new GardenTestSequence(0, true, 1400);
        tick(fast, 0, 0, false);
        tick(fast, 450, 1399, false);
        require(!fast.open() && fast.status().equals("below feed speed"));
        tick(fast, 451, 1420, false);
        require(fast.open());
        tick(fast, 551, 1420, false);
        tick(fast, 671, 1420, false);
        tick(fast, 771, 1420, false);
        tick(fast, 1070, 1420, false);
        require(!fast.open());
        tick(fast, 1071, 1420, false);
        require(fast.open());
        tick(fast, 1171, 1420, false);
        require(!fast.open());
        GardenTestSequence slow = new GardenTestSequence(0, true, 1400);
        for (int t : new int[]{0, 451, 551, 671, 771}) tick(slow, t, 1420, false);
        tick(slow, 1071, 1399, false);
        require(!slow.open());
        tick(slow, 1072, 1420, false);
        require(slow.open());
        System.out.println("Red corner feed threshold and 300 ms pair pause passed");
        require(GardenTestSequence.farTps(31.85, 46.5, 122) == 1413);
        require(GardenTestSequence.farTps(36, 46.5, 122) > GardenTestSequence.farTps(31.85, 46.5, 122));
        require(GardenTestSequence.farTps(Double.NaN, 46.5, 122) == 0);
        require(GardenTestSequence.farTps(68, 46.5, 122) == 0);
        for (int scenario = 0; scenario < 6; scenario++) {
            GardenTestSequence g = scenario == 1
                    ? new GardenTestSequence(0, false, 1400) : new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
            int t = 0;
            while (t < 4000 && g.stage() != GARDEN) {
                tick(g, t, 1420, false);
                t += 20;
            }
            require(g.stage() == GARDEN);
            tick(g, t, 0, true);
            for (int pass = 0; pass < 2; pass++) {
                for (int i = 0; i <= 720; i += 80) {
                    if (scenario == 4 && i >= 560) continue;
                    g.observe((t+i)*1000000L, scenario == 2 ? 4 : 1, scenario == 5 ? Double.NaN : 1,
                            scenario == 3 ? 0 : 1400, 1400);
                }
                tick(g, t+750, 0, false);
                if (scenario != 0 || pass == 1) {
                    require(g.stage() == CROSS);
                    break;
                }
                require(g.stage() == BACK_UP);
                tick(g, t+1300, 0, true);
                require(g.stage() == REENTER);
                t += 2000;
                tick(g, t, 0, true);
                require(g.stage() == COLLECT);
            }
        }
        GardenTestSequence partial = new GardenTestSequence(0, true, 1400);
        int start = 0;
        while (partial.stage() != GARDEN && start < 4000) tick(partial, start+=10, 1420, false);
        tick(partial, start, 0, true);
        double[][] gardenLog = {{72,2.89,1.80,1340,1520},{134,1.79,1.55,1600,1500},
                {194,1.29,2.09,1660,1460},{256,2.13,1.68,1440,1540},{314,2.35,2.15,1400,1460},
                {373,2.80,1.73,1360,1560},{430,2.52,2.23,1440,1360},{491,2.68,1.90,1340,1480},
                {552,2.24,2.34,1460,1360}};
        for (double[] r : gardenLog) {
            int time = start + (int)r[0];
            partial.observe(time*1000000L, r[1], r[2], r[3], r[4]);
            tick(partial, time, 0, false);
            if (r[0] < 550) require(partial.stage() == COLLECT);
        }
        require(partial.stage() == BACK_UP);
        GardenTestSequence quick = new GardenTestSequence(0, true, 1400);
        int at = 0;
        while (quick.stage() != GARDEN && at < 4000) tick(quick, at+=10, 1420, false);
        tick(quick, at+=10, 0, true);
        for (int dt = 0; dt <= 220; dt += 55)
            quick.observe((at+dt)*1000000L, 1.25, 1.29, 1600, 1600);
        tick(quick, at+249, 0, false);
        require(quick.stage() == COLLECT);
        tick(quick, at+250, 0, false);
        require(quick.stage() == BACK_UP && quick.intakeRunning());
        tick(quick, at+800, 0, true);
        tick(quick, at+1300, 0, true);
        tick(quick, at+1600, 0, false);
        require(quick.stage() == CROSS && quick.intakeRunning());
        System.out.println("Single retry, log-only, heavy load, stalled, stale and invalid readings passed");
        for (int scenario = 0; scenario < 4; scenario++) {
            GardenTestSequence flower = new GardenTestSequence(0, false, 1400);
            int t = 0;
            for (; t < 8000 && flower.stage() != FAR_CLEAR; t += 10) {
                flower.crossingPosition(73.65, 7, 122);
                tick(flower, t, flower.stage()==FAR_SHOT ? 1440 : 1420, true);
                if (flower.stage() == FAR_SHOT) require(flower.loaderDown());
            }
            require(flower.stage() == FAR_CLEAR);
            tick(flower, t+240, 0, scenario != 0);
            if (scenario != 0) {
                require(flower.stage() == FLOWER_IN && flower.loaderDown() && !flower.open());
                tick(flower, t+540, 0, false);
                require(flower.loaderDown());
                if (scenario == 1) {
                    tick(flower, t+3240, 0, false);
                    require(flower.stage() == FLOWER_IN && flower.loaderDown() && !flower.open());
                    continue;
                }
                if (scenario == 2) flower.update((t+800)*1000000L, true, true, 0, 0, true, false);
                if (scenario == 3) {
                    flower.update((t+850)*1000000L, true, true, 0, 0, false, true);
                    require(flower.stage() == FLOWER_IN && flower.loaderDown());
                    tick(flower, t+1000, 0, true);
                    tick(flower, t+1200, 0, false);
                }
            }
            require(flower.stage() == STOPPED && flower.loaderDown() && !flower.open());
        }
        System.out.println("Mid-cross deployment, approach drift, delayed arrival, miss and pickup drift passed");
        for (int step : new int[]{1, 20, 37}) {
            GardenTestSequence s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
            s.update(0, false, false, 1570, 0, false, false);
            require(s.stage() == WAIT_PINPOINT);
            int opens = 0, t = 0;
            for (; t < 4000 && s.stage() != GARDEN; t += step) {
                boolean previous = s.open();
                tick(s, t, t < 500 ? 1200 : s.pulses() == 2 && t < 1700 ? 1380 : 1420, false);
                if (!previous && s.open()) {
                    opens++;
                    require(t >= 500 && (opens < 3 || t >= 1700));
                }
            }
            require(s.stage() == GARDEN && opens == 4 && !s.open() && s.pulses() == 4);
            tick(s, t, 0, true);
            tick(s, t+549, 0, false);
            require(s.stage() == COLLECT);
            s.crossingPosition(73.65, 7, 122);
            require(!s.loaderDown());
            tick(s, t+550, 0, false);
            require(s.stage() == CROSS && s.intakeRunning());
            s.crossingPosition(Double.NaN, 7, 122);
            s.crossingPosition(63.27, 7, 122);
            require(!s.loaderDown());
            s.crossingPosition(64.5, 7, 122);
            require(s.loaderDown());
            s.crossingPosition(64.4, 7, 122);
            require(s.loaderDown());
            tick(s, t+2500, 0, false);
            require(s.stage() == CROSS && s.intakeRunning());
            tick(s, t+4000, 0, true);
            require(s.stage() == FAR_SHOT && !s.open() && s.pulses() == 0);
            s.update((t+4500)*1000000L, true, false, 1413, 1413, false, false);
            require(!s.open());
            int farOpens = 0, lastClose = -1000;
            for (int dt = 0; dt < 4000; dt += step) {
                boolean previous = s.open();
                double wheel = dt < 800 ? 1500 : dt < 1400 ? 1360 : 1440;
                s.update((t+5000+dt)*1000000L, true, true, 1465, wheel, false, s.stage() != FLOWER_IN);
                require(s.loaderDown());
                if (previous && !s.open()) lastClose = dt;
                if (!previous && s.open()) {
                    farOpens++;
                    require(dt >= 1400 && dt-lastClose >= (farOpens == 3 ? 300 : 120));
                }
            }
            require(farOpens == 4 && s.pulses() == 4);
            require(s.stage() == FLOWER_IN && s.loaderDown() && !s.open() && s.intakeRunning());
            long push = (t+8500)*1000000L;
            require(s.flowerSpeed(push,5.41,1.22,.58)==.20);
            require(s.flowerSpeed(push,4.51,.30,0)==.35);
            require(s.flowerSpeed(push,2,.76,0)==.20);
            require(s.flowerSpeed(push,2,.30,4.1)==.20);
            require(s.flowerSpeed(push,Double.NaN,0,0)==.20);
            require(s.flowerSpeed(push,4.5,.30,0)==.50);
            require(s.flowerSpeed(push+10000000L,3.92,.69,.07)==.50);
            require(s.flowerSpeed(push+20000000L,3,.76,0)==.20);
            require(s.flowerSpeed(push+100000000L,.5,.2,0)==.20);
            require(s.flowerSpeed(push+349000000L,.77,.2,0)==.50);
            require(s.flowerSpeed(push+350000000L,.77,.2,0)==.20);
            require(s.flowerSpeed(push+360000000L,1.1,.2,0)==.20);
            long end = (t+9000)*1000000L;
            require(!s.settledFlower(end-200000000L, .28, 3, 0));
            require(!s.settledFlower(end-180000000L, .28, 0, 5));
            require(!s.settledFlower(end-150000000L, 2.01, 0, 0));
            require(!s.settledFlower(end-120000000L, .94, .01, .1));
            require(!s.settledFlower(end-60000000L, .94, .01, .1));
            tick(s, t+9000, 0, s.settledFlower(end, .94, .01, .1));
            require(s.stage() == FLOWER_COLLECT && s.loaderDown());
            require(!s.open());
            tick(s, t+9849, 1420, true);
            require(s.stage() == FLOWER_COLLECT && !s.open());
            tick(s, t+9850, 1420, true);
            require(s.stage() == FLOWER_BACK && !s.open() && s.loaderDown());
            require(s.flowerSpeed((t+10700)*1000000L,2,0,0)==.20);
            tick(s, t+11000, 1420, true);
            require(s.stage() == FLOWER_RETURN && !s.open() && s.loaderDown());
            long retry = (t+11100)*1000000L;
            require(s.flowerSpeed(retry,5,.21,0)==.30);
            require(s.flowerSpeed(retry,4,.76,0)==.20);
            require(s.flowerSpeed(retry,4,.21,4.1)==.20);
            require(s.flowerSpeed(retry,4,.21,0)==.40);
            require(s.flowerSpeed(retry+299000000L,1.13,.21,0)==.40);
            require(s.flowerSpeed(retry+299000000L,.5,.21,0)==.20);
            require(s.flowerSpeed(retry+300000000L,1.13,.21,0)==.20);
            require(s.flowerSpeed(retry+310000000L,2,.21,0)==.20);
            require(s.flowerSpeed(retry+320000000L,4.2,.21,0)==.20);
            tick(s, t+11500, 1420, true);
            require(s.stage() == FLOWER_FINISH && !s.open());
            tick(s, t+12399, 1420, true);
            require(s.stage() == FLOWER_FINISH && !s.open());
            tick(s, t+12400, 1420, true);
            require(s.stage() == FLOWER_SHOT && !s.open() && s.pulses() == 0);
            double flowerTps = GardenTestSequence.flowerShotTps(38.25, 44, 128);
            require(flowerTps >= 1400);
            int flowerOpens = 0, closedAt = 0;
            for (int dt = 0; dt < 4000 && s.stage()!=EXIT_FLOWER; dt += step) {
                boolean previous = s.open();
                double measured = s.pulses() == 2 && dt < 1900 ? 1380 : 1440;
                s.update((t+12400+dt)*1000000L, true, dt >= 150, flowerTps, measured, false, true);
                require(s.loaderDown());
                if (previous && !s.open()) closedAt = dt;
                if (!previous && s.open()) {
                    flowerOpens++;
                    require(dt >= 750);
                    if (flowerOpens == 3) require(dt >= 1900 && dt-closedAt >= 300);
                    else if (flowerOpens > 1) require(dt-closedAt >= 120);
                }
            }
            require(flowerOpens == 4 && s.pulses() == 4);
            require(s.loaderDown() && !s.open() && s.stage()==EXIT_FLOWER && !s.intakeRunning());
            tick(s,t+18500,0,false);
            require(s.stage()==EXIT_FLOWER && s.loaderDown());
            tick(s,t+18600,0,true);
            require(s.stage()==PARK && !s.loaderDown() && !s.open() && !s.intakeRunning());
            tick(s,t+23000,0,false);
            require(s.stage()==PARK);
            tick(s,t+23100,0,true);
            require(s.stage()==STOPPED && s.reason().contains("red loading zone"));
        }
        GardenTestSequence s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
        s.update(3100000000L, false, false, 1570, 0, false, false);
        require(s.stage() == WAIT_PINPOINT && !s.open());
        tick(s, 4000, 0, false);
        require(s.stage() == PRELOAD);
        s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
        tick(s, 0, 0, false);
        tick(s, 8100, 0, false);
        require(s.stage() == STOPPED && !s.open());
        s = new GardenTestSequence(0, GardenTestSequence.DEFAULT_RETRY_ENABLED, 1400);
        tick(s, 0, 0, false);
        tick(s, 200, 1420, false);
        require(s.open());
        s.update(250000000L, false, false, 1570, 1420, false, false);
        require(s.stage() == PRELOAD && !s.open() && s.pulses() == 1);
        s.resumeAfterBrake(300_000_000L);
        tick(s, 550, 0, false);
        require(s.stage() == PRELOAD && !s.open());
        tick(s, 700, 1420, false);
        require(s.open() && s.pulses() == 1);
        checkPinpointPreload();
        System.out.println("Paired preloads, paired garden and paired flower, flower back-up and return, recovery, garden dwell, crossing, far aim, final stop and faults passed");
    }
}
