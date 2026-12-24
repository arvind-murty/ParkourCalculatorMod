package de.legoshi.parkourcalc.core.routesearch;

import java.io.PrintWriter;
import java.lang.reflect.Field;
import java.util.*;

/** Times upstream's PlanRelax on synthetic jump chains; writes the same problems for the Clarabel side. */
public final class RelaxBench {
    static final double[] FINE = {3.0, 1.0, 0.3, 0.1, 0.03, 0.01, 0.001};
    static Field first, last;

    static final class Prob { int n; double[] mag, fric; List<double[]> rows = new ArrayList<>(); }

    static Prob make(Random r, int cycles, double gap) {
        Prob p = new Prob();
        p.n = 12 * cycles;
        p.mag = new double[p.n]; p.fric = new double[p.n];
        for (int t = 0; t < p.n; t++) {
            boolean jump = t % 12 == 0;
            p.mag[t] = jump ? 0.1274 + 0.2 : 0.02548;
            p.fric[t] = jump ? 0.546 : 0.91;
        }
        double z = 0;
        for (int c = 1; c <= cycles; c++) {
            double x = gap * c;
            z += r.nextDouble() * 1.6 - 0.8;
            int t = 12 * c;
            p.rows.add(new double[]{t, 0, 0, x - 0.8}); p.rows.add(new double[]{t, 0, 1, x + 0.8});
            p.rows.add(new double[]{t, 1, 0, z - 0.8}); p.rows.add(new double[]{t, 1, 1, z + 0.8});
            if (r.nextBoolean()) for (int k = 4; k < 8; k++) p.rows.add(new double[]{t - k, 1, 0, z - 0.6});
        }
        return p;
    }

    static double[] solve(PlanRelax q, Prob p) throws Exception {
        q.begin(p.n);
        for (int t = 0; t < p.n; t++) {
            q.carryX[t] = q.carryZ[t] = t == 0 ? 0.0 : p.fric[t - 1];
            q.pushX[t] = q.pushZ[t] = 1.0;
            q.radius[t] = p.mag[t]; q.nearX[t] = p.mag[t]; q.nearZ[t] = 0.0;
        }
        Arrays.fill(q.freeX, 0, p.n + 1, 0.0); Arrays.fill(q.freeZ, 0, p.n + 1, 0.0);
        q.afresh();
        for (double[] row : p.rows) q.row(PlanRelax.side((int) row[0], row[1] == 0, row[2] == 1), row[2] == 1 ? row[3] : -row[3], 1e-4);
        double best = Double.MAX_VALUE;
        for (int pass = 0; pass < 16; pass++) {               // PlanRelax.settle with fixed rows
            first.setDouble(q, pass < 7 ? FINE[pass] : 1e-3); last.setDouble(q, pass < 7 ? FINE[pass] : 1e-5);
            q.solve(Double.MAX_VALUE, 1e-6, p.n);
            double cost = q.upper;
            double loose = Math.max(1e-6, 0.01 * q.upper);
            boolean settled = q.upper - q.lower <= 10 * loose || pass >= 7 && cost >= 0.99 * best;
            best = Math.min(best, cost);
            if (settled || pass >= 2 && q.lower > 0.09) break;
        }
        return new double[]{Math.sqrt(Math.max(0, best)), q.lower};
    }

    public static void main(String[] a) throws Exception {
        first = PlanRelax.class.getDeclaredField("holdFirst"); last = PlanRelax.class.getDeclaredField("holdLast");
        first.setAccessible(true); last.setAccessible(true);
        Random r = new Random(7);
        List<Prob> all = new ArrayList<>();
        for (int c : new int[]{2, 4, 8}) for (int i = 0; i < 200; i++) all.add(make(r, c, 2.2 + 2.4 * r.nextDouble()));
        try (PrintWriter w = new PrintWriter(a[0])) {
            w.println(all.size());
            for (Prob p : all) {
                w.println(p.n + " " + p.rows.size());
                for (int t = 0; t < p.n; t++) w.println(p.mag[t] + " " + p.fric[t]);
                for (double[] x : p.rows) w.println((int) x[0] + " " + (int) x[1] + " " + (int) x[2] + " " + x[3]);
            }
        }
        PlanRelax q = new PlanRelax(110);
        for (int warm = 0; warm < 40; warm++) for (Prob p : all) solve(q, p);
        try (PrintWriter w = new PrintWriter(a[1])) {
            for (Prob p : all) {
                double[] out = null; long[] t = new long[15];
                long rounds = q.rounds;
                for (int k = 0; k < t.length; k++) { long s = System.nanoTime(); out = solve(q, p); t[k] = System.nanoTime() - s; }
                Arrays.sort(t);
                w.println(p.n + " " + t[7] / 1e6 + " " + out[0] + " " + out[1] + " " + (q.rounds - rounds) / t.length);
            }
        }
    }
}
