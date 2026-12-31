package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.pedro.subsystem.HiveTarget;

import static java.lang.Math.*;

/** Run on the TeamCode debug classpath. Geometric and timing estimates, no hardware. */
public final class CheckHiveDownRoute {
    private static void check(boolean ok, String message) {
        if (!ok) throw new AssertionError(message);
    }

    private static void samePose(Pose a, Pose b) {
        check(hypot(a.x()-b.x(),a.y()-b.y()) < 1e-5
                && abs(IEEEremainder(a.heading()-b.heading(),2*PI)) < 1e-5, a+" vs "+b);
    }

    private static void checkShot(Pose shot) {
        Pose pivot = Constants.turretPivot(shot), cell = Constants.hiveCellTarget(false,false);
        double dx = cell.x()-pivot.x(), dy = cell.y()-pivot.y(), range = hypot(dx,dy);
        double angle = toDegrees(IEEEremainder(atan2(dy,dx)-pivot.heading(),2*PI));
        double target = HiveDownVolley.targetTps(range,shot.x(),shot.y());
        System.out.printf("Shot %s range %.3f in, %.0f TPS, bearing %.2f deg, trimmed %.2f deg%n",
                shot,range,target,angle,angle+HiveDownVolley.TABLE_TRIM_DEG);
        check(abs(angle) < 1.5 && abs(angle+HiveDownVolley.TABLE_TRIM_DEG) < 2.5,"off center");
        check(target == 1420,"unexpected projected speed");
    }

    // Rest-to-rest trapezoid using the project's 50 in/s² and 180 deg/s limits.
    // Approximate Pedro's caps as fractions of the directional free speed.
    private static double seconds(Path path, double cap, boolean straight) {
        double length = path.curve.length();
        double yaw = abs(IEEEremainder(path.endPose().heading()-path.get(0).heading(),2*PI));
        double vmax = cap * (straight ? 80.4866 : 66.2776);
        if (yaw > 0) vmax = min(vmax, length*PI/yaw);
        double peak = min(vmax, sqrt(length*50));
        return length/peak + peak/50;
    }

    // Exercise the actual tag, aim and gate logic. Model 20 ms loops, 25 Hz frames,
    // 1.04 s spin-up and a 180 ms wheel dip after each opening. No aim corrections.
    private static double volley(double approach, double uprightAt) {
        HiveDownVolley feed = new HiveDownVolley();
        NectarAim aim = new NectarAim();
        aim.reset(HiveDownVolley.TABLE_TRIM_DEG);
        HiveTarget tags = new HiveTarget();
        int lastOpen = -1000;
        boolean confirmed = false;
        long stoppedAt = -1;
        double target = HiveDownVolley.targetTps(42.02,58.36,131.91);
        for (int ms=0; ms<12000; ms+=20) {
            long now = ms*1_000_000L;
            double t = ms*.001;
            if (t < approach) {
                aim.canSample(true,-2.17,now);
                continue;
            }
            if (stoppedAt < 0) stoppedAt = now;
            if (Red1TipHiveDown.hiveWaitExpired(now-stoppedAt,confirmed)) {
                check(feed.attempts()==0 && !feed.open(),"feed before timeout");
                return Double.POSITIVE_INFINITY;
            }
            int frame = 1+ms/40;
            boolean up = t >= uprightAt;
            tags.update(false,false,up ? HiveTarget.Row.SCORING_TABLE : HiveTarget.Row.UNKNOWN,frame,now);
            confirmed |= tags.confirmed();
            if (aim.canSampleRapid(true,tags.confirmed(),-2.17,now))
                aim.observe(frame,-HiveDownVolley.TABLE_TRIM_DEG,now);
            double speed = target*min(1,t/1.04) - (ms-lastOpen < 180 ? 100 : 0);
            boolean open = feed.open();
            feed.update(tags.confirmed() && aim.settled(now),target,speed,now);
            if (!open && feed.open()) {
                check(up && speed >= FlywheelReadiness.minimum(target),"early feed");
                lastOpen = ms;
            }
            if (feed.complete()) return t-approach;
        }
        throw new AssertionError("volley timeout");
    }

    private static double checkClearance(Path path, int i) {
        double wall = Double.POSITIVE_INFINITY;
        for (int j=0; j<=1000; j++) {
            Pose p = path.get(j/1000.0);
            double c = cos(p.heading()), s = sin(p.heading());
            double cx = p.x()+2.97*c, cy = p.y()+2.97*s;
            double w = 10.785*abs(c)+6.72*abs(s), h = 10.785*abs(s)+6.72*abs(c);
            wall = min(wall,min(min(cx-w,141.5-cx-w),min(cy-h,141.5-cy-h)));
            check(cy-h > 91.4,"Hive clearance on leg "+i);
            // Project both rectangles on the two field and two robot axes.
            double dx = 46.75-cx, dy = 139.6-cy;
            if (i!=3 && i!=4) check(abs(dx)>w+3.35 || abs(dy)>h+1.9
                    || abs(dx*c+dy*s)>10.785+3.35*abs(c)+1.9*abs(s)
                    || abs(dy*c-dx*s)>6.72+3.35*abs(s)+1.9*abs(c),
                    "top flower bounding box on leg "+(i+1)+" at "+p);
        }
        check(wall>0,"wall clearance on leg "+i);
        return wall;
    }

    private static void checkVariations(AutoPaths red, Pose clear, Pose first) {
        int count = 0;
        for (double lateral : new double[]{-1.4,-.65,0,.65,1.4}) {
            for (double shortBy : new double[]{-1,0,1.08,3.85,4.5,5}) {
                Pose departure = new Pose(clear.x()+lateral,clear.y()-shortBy,PI/2);
                Path returning = red.hiveDownReturn(departure);
                samePose(first,returning.endPose());
                checkClearance(returning,5);
                count++;
            }
        }
        for (int i=0; i<16; i++) {
            double a = i*PI/8;
            Pose p = new Pose(first.x()+.5*cos(a),first.y()+.5*sin(a),first.heading());
            checkClearance(red.hiveDownPark(p),6);
            Pose pivot = Constants.turretPivot(p), cell = Constants.hiveCellTarget(false,false);
            double range = hypot(cell.x()-pivot.x(),cell.y()-pivot.y());
            check(HiveDownVolley.targetTps(range,p.x(),p.y()) == 1420,"speed changed near shot");
        }
        System.out.printf("%d flower returns and 16 park departures passed%n",count);
    }

    public static void main(String[] args) {
        AutoPaths red = AutoPaths.RED;
        Path[] legs = red.hiveDown1Tip();
        Pose start = legs[0].get(0), first = legs[0].endPose(), contact = legs[3].endPose();
        samePose(first,new Pose(start.x(),start.y()-1.5,3*PI/2));
        Pose clear = new Pose(contact.x(),contact.y()-8,PI/2);
        Path back = Paths.line(contact,clear).constant(PI/2);
        Path second = red.hiveDownReturn(clear);
        samePose(first,second.endPose());
        checkShot(first);
        checkShot(second.endPose());
        checkVariations(red,clear,first);
        Path[] paths = {legs[0],legs[1],legs[2],legs[3],back,second,red.hiveDownPark(second.endPose())};
        double[] caps = {.20,.35,.35,.35,.40,.35,.65};
        double total = 0, drive = 0;
        for (int i=0; i<paths.length; i++) {
            Path path = paths[i];
            if (i>0) samePose(paths[i-1].endPose(),path.get(0));
            double wall = checkClearance(path,i);
            double time = seconds(path,caps[i],i==0 || i==3 || i==4);
            System.out.printf("Leg %d: %.2f in, %.2f s motion, %.2f in wall clearance%n",
                    i+1,path.curve.length(),time,wall);
            total += path.curve.length();
            drive += time;
        }
        System.out.printf("Nominal %.2f in, %.2f s driving before settling and mechanisms%n",total,drive);
        double settle = 6*.08 + .07;
        double mechanisms = .25 + .38 + .40 + .18;
        double cameraWindow = .50;
        double secondFeed = volley(seconds(second,.35,false)+.08,0);
        long limit = 8_000_000_000L;
        check(!Red1TipHiveDown.hiveWaitExpired(limit-1,false),"early timeout");
        check(Red1TipHiveDown.hiveWaitExpired(limit,false),"missing direct park at deadline");
        check(Red1TipHiveDown.hiveWaitExpired(limit+1,false),"missed timeout after a slow loop");
        check(!Red1TipHiveDown.hiveWaitExpired(limit+1,true),"confirmed Hive interrupted by countdown");
        check(Double.isFinite(volley(.44,8.32)),"late valid confirmation must allow all four attempts");
        check(Double.isInfinite(volley(.44,8.42)),"one frame before deadline must trigger direct park");
        check(Double.isInfinite(volley(.44,Double.POSITIVE_INFINITY)),"missing tags must trigger direct park");
        double direct = seconds(legs[0],.20,true)+.08+Red1TipHiveDown.HIVE_WAIT_NS*1e-9
                +seconds(red.hiveDownPark(first),.65,false)+.08;
        System.out.printf("Hive stays down, estimate %.2f s from START to park%n",direct);
        for (double up : new double[]{0,1.5,3,5}) {
            double firstFeed = volley(seconds(legs[0],.20,true)+.08,up);
            double elapsed = drive+settle+mechanisms+cameraWindow+firstFeed+secondFeed;
            System.out.printf("Hive up at %.1f s, estimate %.2f s to park without retry%n",up,elapsed);
        }
    }
}
