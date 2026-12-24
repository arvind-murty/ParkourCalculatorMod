package de.legoshi.parkourcalc.core.routesearch;

import de.legoshi.parkourcalc.core.fastsim.*;
import java.util.*;

/** Random real paths on the exact model in random stone/slab scenes: does upstream's flood keep each one? */
public final class OracleBench {
    public static void main(String[] a) {
        int scenes = Integer.parseInt(a[0]), each = Integer.parseInt(a[1]);
        BlockKind stone = BlockKind.of("minecraft:stone", 0, 0.6F, new double[]{0, 0, 0, 1, 1, 1});
        BlockKind slab = BlockKind.of("minecraft:stone_slab", 0, 0.6F, new double[]{0, 0, 0, 1, 0.5, 1});
        Map<String, Integer> tally = new TreeMap<>(), wall = new TreeMap<>(), miss = new TreeMap<>();
        int shown = 0;
        for (int s = 0; s < scenes; s++) {
            Random r = new Random(1000 + s);
            FastWorld w = new FastWorld(-12, -4, -12, 12, 20, 12);
            for (int k = 0; k < 45; k++) {
                int x = r.nextInt(17) - 8, z = r.nextInt(17) - 8, y = 4 + r.nextInt(4);
                w.set(x, y, z, r.nextInt(3) == 0 ? slab : stone);
                if (r.nextInt(5) == 0) for (int u = 1; u < 4; u++) w.set(x, y + u, z, stone);
            }
            PathOracleMaker maker = new PathOracleMaker(w);
            for (int i = 0; i < each; i++) {
                PathOracleMaker.Path p = null;
                for (int k = 0; k < 400 && p == null; k++) p = maker.make(r);
                if (p == null) continue;
                PathOracleCheck.Answer out = new PathOracleCheck(p, false).run();
                boolean hits = false;
                for (FastPlayer q : p.states) hits |= q.collidedHorizontally;
                String v = out.verdict == null ? "KEPT" : out.verdict.name();
                tally.merge(v, 1, Integer::sum);
                if (v.equals("RELAXED_MISS")) { String b = (hits ? "wall " : "clean ") + (out.miss < 0.01 ? "<0.01" : out.miss < 0.15 ? "<0.15" : ">=0.15"); miss.merge(b, 1, Integer::sum); }
                if (hits) wall.merge(v, 1, Integer::sum);
                if ((v.equals("NOT_LISTED") || v.equals("BOUND_WRONG")) && shown++ < 14)
                    System.out.println(v + (hits ? " wall" : " clean") + " scene " + s + " path " + i + " ticks " + p.ticks() + " first " + out.firstPossible + " | " + out.cause + " | " + out.events);
            }
        }
        System.out.println("all " + tally + "\nwith a wall hit " + wall + "\nrelaxed misses " + miss);
    }
}
