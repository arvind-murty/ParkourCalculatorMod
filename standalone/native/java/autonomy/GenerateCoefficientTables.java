package de.legoshi.parkourcalc.autonomy;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.google.gson.JsonPrimitive;
import java.io.BufferedReader;
import java.io.File;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.math.BigDecimal;
import java.math.BigInteger;
import java.math.MathContext;
import java.math.RoundingMode;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.security.MessageDigest;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.TreeMap;

public final class GenerateCoefficientTables {
    private static final String CPP_OUTPUT = "standalone/native/cpp/src/coefficient_tables.inc";
    private static final String PYTHON_TABLES = "standalone/src/parkour_solver/physics/_coefficient_tables.py";
    private static final double LEGACY_FORWARD = (double) (float) 0.98;
    private static final double LEGACY_FORWARD_TOLERANCE = 1e-7;
    private static final String[] SOURCES = {
        "standalone/native/java/autonomy/CompileRunTicksPhysics.java",
        "forge-core/src/main/java/de/legoshi/parkourcalc/forge/core/replay/FixedMovementCompiler.java",
        "forge-core/src/main/java/de/legoshi/parkourcalc/forge/core/replay/ReplayInputState.java",
        "forge-core/src/main/java/de/legoshi/parkourcalc/forge/core/sim/PlayerSprintMachine.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/replay/ReplayRows.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/anglesolver/solver/ExactJumpModel.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/anglesolver/solver/JumpLinearModel.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/anglesolver/solver/JumpPhysicsInputs.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/anglesolver/solver/Constants.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/anglesolver/solver/McSineTable.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/anglesolver/Slipperiness.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/sim/StartResumeState.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/ui/InputRow.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/ui/MovementEffect.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/save/SaveIO.java",
        "core/src/main/java/de/legoshi/parkourcalc/core/save/SaveFile.java",
    };

    private static final Comparator<List<Object>> KEY_ORDER = new Comparator<List<Object>>() {
        @Override
        public int compare(List<Object> a, List<Object> b) {
            for (int i = 0; i < a.size(); i++) {
                Object x = a.get(i), y = b.get(i);
                int order = x instanceof Boolean ? Boolean.compare((Boolean) x, (Boolean) y)
                        : Long.compare((Long) x, (Long) y);
                if (order != 0) return order;
            }
            return 0;
        }
    };

    private final Process bridge;
    private final Writer requests;
    private final BufferedReader replies;

    private GenerateCoefficientTables() throws Exception {
        bridge = new ProcessBuilder(new File(System.getProperty("java.home"), "bin/java").getAbsolutePath(),
                "-cp", System.getProperty("java.class.path"), CompileRunTicksPhysics.class.getName())
                .redirectError(ProcessBuilder.Redirect.INHERIT).start();
        requests = new OutputStreamWriter(bridge.getOutputStream(), StandardCharsets.UTF_8);
        replies = new BufferedReader(new InputStreamReader(bridge.getInputStream(), StandardCharsets.UTF_8));
    }

    public static void main(String[] args) throws Exception {
        boolean check = false;
        File output = new File(CPP_OUTPUT);
        for (int i = 0; i < args.length; i++) {
            if ("--check".equals(args[i])) check = true;
            else if ("--output".equals(args[i]) && i + 1 < args.length) output = new File(args[++i]);
            else throw new IllegalArgumentException("Usage: [--check] [--output PATH]");
        }
        GenerateCoefficientTables generator = new GenerateCoefficientTables();
        String text;
        try {
            text = generator.renderCpp();
        } finally {
            generator.close();
        }
        if (!check) {
            Files.write(output.toPath(), text.getBytes(StandardCharsets.UTF_8));
            System.out.println("Wrote " + output.getAbsolutePath());
            return;
        }
        boolean stale = false;
        if (!output.exists() || !text.equals(new String(Files.readAllBytes(output.toPath()), StandardCharsets.UTF_8))) {
            System.err.println(output.getAbsolutePath() + " is stale; regenerate it with :core:generateCoefficientTables");
            stale = true;
        }
        File tables = new File(PYTHON_TABLES);
        if (!tables.exists() || !recordedSources(tables).equals(currentSources())) {
            System.err.println(tables.getAbsolutePath() + " lists stale SOURCES digests; regenerate it with"
                    + " tools/generate_coefficient_tables.py");
            stale = true;
        }
        if (stale) System.exit(1);
        System.out.println("Coefficient tables match the Java bridge");
    }

    private void close() throws Exception {
        requests.close();
        bridge.waitFor();
    }

    private JsonObject compile(JsonObject request) throws Exception {
        requests.write(request.toString() + "\n");
        requests.flush();
        String line = replies.readLine();
        if (line == null) throw new IllegalStateException("Coefficient compiler failed");
        JsonObject result = new JsonParser().parse(line).getAsJsonObject();
        if (result.has("error")) throw new IllegalArgumentException(result.get("error").getAsString());
        return result;
    }

    private static JsonArray booleans(boolean... values) {
        JsonArray array = new JsonArray();
        for (boolean value : values) array.add(new JsonPrimitive(value));
        return array;
    }

    private static Object python(JsonElement element) {
        if (element.isJsonNull()) return null;
        JsonPrimitive primitive = element.getAsJsonPrimitive();
        if (primitive.isBoolean()) return primitive.getAsBoolean();
        if (primitive.isString()) return primitive.getAsString();
        String text = primitive.getAsString();
        if (text.contains(".") || text.contains("e") || text.contains("E")) return Double.parseDouble(text);
        return new BigInteger(text);
    }

    private static Object last(JsonObject object, String key, int index) {
        return python(object.getAsJsonArray(key).get(index));
    }

    private static boolean bool(Object value) {
        if (!(value instanceof Boolean)) throw new IllegalStateException("Expected a boolean, got " + value);
        return (Boolean) value;
    }

    private Map<String, Object> sharedLabels;

    private Map<List<Object>, List<Object>> sharedRows() throws Exception {
        Map<List<Object>, List<Object>> rows = new LinkedHashMap<>();
        for (boolean[] state : product(7)) {
            boolean force45 = state[0], ground = state[1], jump = state[2], sneak = state[3],
                    previousSprint = state[4], previousWall = state[5], fires = state[6];
            if (fires && !(ground && jump)) continue;
            boolean blocked = ground && jump && !fires;
            JsonObject inputs = new JsonObject();
            inputs.addProperty("sprint", true);
            inputs.addProperty("force45", force45);
            inputs.addProperty("incomingSprint", previousSprint);
            JsonObject vertical = new JsonObject();
            vertical.addProperty("profile", "minecraft-1.8.9");
            vertical.addProperty("onGround", blocked || ground);
            vertical.addProperty("previousHorizontalCollision", previousWall && !blocked);
            JsonArray contacts = new JsonArray();
            if (blocked && previousWall) {
                JsonObject contact = new JsonObject();
                contact.addProperty("axis", 0);
                contact.addProperty("state", 1);
                contacts.add(contact);
            }
            JsonObject request = new JsonObject();
            request.add("grounded", blocked ? booleans(true, ground) : booleans(ground));
            request.add("jump", blocked ? booleans(true, jump) : booleans(jump));
            request.add("inputs", inputs);
            request.addProperty("sharedMovement", true);
            request.add("contacts", contacts);
            request.add("sneak", blocked ? booleans(!previousSprint, sneak) : booleans(sneak));
            request.add("vertical", vertical);
            JsonObject result = compile(request);
            JsonObject movement = result.getAsJsonObject("movement");
            JsonObject verticalResult = result.getAsJsonObject("vertical");
            int last = blocked ? 1 : 0;
            if (bool(last(movement, "airSprinting", last)) != previousSprint
                    || bool(last(movement, "horizontalCollision", last)) != previousWall
                    || (last(verticalResult, "jumpVelocity", last) != null) != fires)
                throw new IllegalStateException("Probe did not reach its intended input state");
            List<Object> key = Arrays.<Object>asList(ground, force45 && !(ground && jump), sneak,
                    bool(last(movement, "sprinting", last)), previousSprint, fires);
            List<Object> row = Arrays.asList(last(result, "magnitude", last), last(result, "friction", last),
                    last(result, "base", last), last(movement, "moveForward", last),
                    last(movement, "moveStrafe", last), last(verticalResult, "jumpVelocity", last));
            if (rows.containsKey(key) && !literal(rows.get(key)).equals(literal(row)))
                throw new IllegalStateException("Shared row " + key + " differs between probes");
            rows.put(key, row);
            Map<String, Object> label = new TreeMap<>();
            label.put("model", python(result.get("model")));
            label.put("profile", python(movement.get("profile")));
            label.put("compiler", python(movement.get("compiler")));
            if (sharedLabels != null && !sharedLabels.equals(label))
                throw new IllegalStateException("Shared probes disagree on model labels");
            sharedLabels = label;
        }
        return rows;
    }

    private Object legacyModel;

    private Map<List<Object>, List<Object>> legacyRows() throws Exception {
        Map<List<Object>, List<Object>> rows = new LinkedHashMap<>();
        long low = Float.floatToIntBits((float) (LEGACY_FORWARD - LEGACY_FORWARD_TOLERANCE));
        long high = Float.floatToIntBits((float) (LEGACY_FORWARD + LEGACY_FORWARD_TOLERANCE));
        for (long bits = low; bits <= high; bits++) {
            double forward = Float.intBitsToFloat((int) bits);
            for (boolean[] state : product(5)) {
                boolean ground = state[0], jump = state[1], sprint = state[2], previousSprint = state[3],
                        force45 = state[4];
                JsonObject inputs = new JsonObject();
                inputs.addProperty("forward", forward);
                inputs.addProperty("strafe", 0.0);
                inputs.addProperty("sprint", sprint);
                inputs.addProperty("incomingSprint", previousSprint);
                inputs.addProperty("force45", force45);
                JsonObject request = new JsonObject();
                request.add("grounded", booleans(ground));
                request.add("jump", booleans(jump));
                request.add("inputs", inputs);
                JsonObject result = compile(request);
                rows.put(Arrays.<Object>asList(bits, ground, jump, sprint, previousSprint, force45),
                        Arrays.asList(last(result, "magnitude", 0), last(result, "friction", 0),
                                last(result, "base", 0)));
                Object model = python(result.get("model"));
                if (legacyModel != null && !legacyModel.equals(model))
                    throw new IllegalStateException("Legacy probes disagree on the model label");
                legacyModel = model;
            }
        }
        return rows;
    }

    private static List<boolean[]> product(int repeat) {
        List<boolean[]> states = new ArrayList<>();
        for (int mask = 0; mask < 1 << repeat; mask++) {
            boolean[] state = new boolean[repeat];
            for (int i = 0; i < repeat; i++) state[i] = (mask >> (repeat - 1 - i) & 1) == 1;
            states.add(state);
        }
        return states;
    }

    private String renderCpp() throws Exception {
        Map<List<Object>, List<Object>> shared = sharedRows();
        Map<List<Object>, List<Object>> legacy = legacyRows();
        List<String> lines = new ArrayList<>();
        lines.add("// Generated by tools/generate_coefficient_tables.py from the Java bridge; do not edit.");
        lines.add("// Rows equal parkour_solver/physics/_coefficient_tables.py, which lists their Java sources.");
        lines.add("");
        for (Map.Entry<String, Object> label : sharedLabels.entrySet())
            lines.add("constexpr const char* kShared" + title(label.getKey()) + "Label = "
                    + jsonString((String) label.getValue()) + ";");
        lines.add("// (grounded, authoredDiagonal, sneak, sprinting, previousSprint, jumpFires):");
        lines.add("//     (magnitude, friction, base, moveForward, moveStrafe, jumpVelocity)");
        lines.add("const SharedRow kSharedRows[] = {");
        for (List<Object> key : sorted(shared)) {
            List<Object> row = shared.get(key);
            lines.add("    {{" + cppLiterals(key) + "}, {" + cppLiterals(row.subList(0, 5)) + "}, "
                    + cppLiteral(row.get(5)) + "},");
        }
        lines.add("};");
        lines.add("");
        lines.add("constexpr const char* kLegacyModel = " + jsonString((String) legacyModel) + ";");
        lines.add("constexpr double kLegacyForward = " + cppLiteral(LEGACY_FORWARD) + ";");
        lines.add("constexpr double kLegacyForwardTolerance = " + cppLiteral(LEGACY_FORWARD_TOLERANCE) + ";");
        lines.add("// (forward float32 bits, grounded, jump, sprint, previousSprint, force45): (magnitude, friction, base)");
        lines.add("const LegacyRow kLegacyRows[] = {");
        for (List<Object> key : sorted(legacy))
            lines.add("    {" + String.format("0x%08x", (Long) key.get(0)) + ", {" + cppLiterals(key.subList(1, 6))
                    + "}, {" + cppLiterals(legacy.get(key)) + "}},");
        lines.add("};");
        lines.add("");
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < lines.size(); i++) text.append(i == 0 ? "" : "\n").append(lines.get(i));
        return text.toString();
    }

    private static List<List<Object>> sorted(Map<List<Object>, List<Object>> rows) {
        List<List<Object>> keys = new ArrayList<>(rows.keySet());
        keys.sort(KEY_ORDER);
        return keys;
    }

    private static String title(String word) {
        return word.substring(0, 1).toUpperCase() + word.substring(1).toLowerCase();
    }

    private static String cppLiterals(List<Object> values) {
        StringBuilder text = new StringBuilder();
        for (Object value : values) text.append(text.length() == 0 ? "" : ", ").append(cppLiteral(value));
        return text.toString();
    }

    private static String cppLiteral(Object value) {
        if (value == null) return "std::nullopt";
        if (value instanceof Boolean) return (Boolean) value ? "true" : "false";
        if (!(value instanceof Double)) throw new IllegalStateException("Unsupported generated value " + value);
        return literal(value);
    }

    private static String literal(Object value) {
        if (value instanceof Double) {
            double x = (Double) value;
            if (Double.isNaN(x) || Double.isInfinite(x))
                throw new IllegalStateException("Generated coefficients must be finite");
            return floatRepr(x);
        }
        if (value instanceof List) {
            List<?> items = (List<?>) value;
            StringBuilder text = new StringBuilder("(");
            for (int i = 0; i < items.size(); i++) text.append(i == 0 ? "" : ", ").append(literal(items.get(i)));
            return text.append(items.size() == 1 ? ",)" : ")").toString();
        }
        if (value == null) return "None";
        if (value instanceof Boolean) return (Boolean) value ? "True" : "False";
        if (value instanceof BigInteger || value instanceof Long) return value.toString();
        if (value instanceof String) return "'" + value + "'";
        throw new IllegalStateException("Unsupported generated value " + value);
    }

    static String floatRepr(double x) {
        if (x == 0) return Double.doubleToRawLongBits(x) < 0 ? "-0.0" : "0.0";
        String sign = x < 0 ? "-" : "";
        double magnitude = StrictMath.abs(x);
        BigDecimal exact = new BigDecimal(magnitude);
        BigDecimal best = null;
        for (int precision = 1; best == null; precision++) {
            BigDecimal down = exact.round(new MathContext(precision, RoundingMode.DOWN));
            BigDecimal up = exact.round(new MathContext(precision, RoundingMode.UP));
            boolean downRounds = down.doubleValue() == magnitude, upRounds = up.doubleValue() == magnitude;
            if (downRounds && upRounds) {
                int closer = exact.subtract(down).compareTo(up.subtract(exact));
                best = closer < 0 ? down : closer > 0 ? up : down.unscaledValue().testBit(0) ? up : down;
            } else if (downRounds) {
                best = down;
            } else if (upRounds) {
                best = up;
            }
        }
        best = best.stripTrailingZeros();
        String digits = best.unscaledValue().toString();
        int decimalPoint = digits.length() - best.scale();
        StringBuilder text = new StringBuilder(sign);
        if (decimalPoint <= -4 || decimalPoint > 16) {
            int exponent = decimalPoint - 1;
            text.append(digits.charAt(0));
            if (digits.length() > 1) text.append('.').append(digits, 1, digits.length());
            text.append('e').append(exponent < 0 ? '-' : '+');
            String magnitudeDigits = Integer.toString(Math.abs(exponent));
            if (magnitudeDigits.length() < 2) text.append('0');
            return text.append(magnitudeDigits).toString();
        }
        if (decimalPoint <= 0) {
            text.append("0.");
            for (int i = 0; i < -decimalPoint; i++) text.append('0');
            return text.append(digits).toString();
        }
        if (decimalPoint >= digits.length()) {
            text.append(digits);
            for (int i = digits.length(); i < decimalPoint; i++) text.append('0');
            return text.append(".0").toString();
        }
        return text.append(digits, 0, decimalPoint).append('.').append(digits, decimalPoint, digits.length()).toString();
    }

    private static String jsonString(String value) {
        StringBuilder text = new StringBuilder("\"");
        for (char c : value.toCharArray()) {
            if (c == '"') text.append("\\\"");
            else if (c == '\\') text.append("\\\\");
            else if (c == '\n') text.append("\\n");
            else if (c == '\r') text.append("\\r");
            else if (c == '\t') text.append("\\t");
            else if (c == '\b') text.append("\\b");
            else if (c == '\f') text.append("\\f");
            else if (c < 0x20 || c > 0x7e) text.append(String.format("\\u%04x", (int) c));
            else text.append(c);
        }
        return text.append('"').toString();
    }

    private static List<String> currentSources() throws Exception {
        List<String> rows = new ArrayList<>();
        for (String path : SOURCES) {
            byte[] digest = MessageDigest.getInstance("SHA-256").digest(Files.readAllBytes(new File(path).toPath()));
            StringBuilder hex = new StringBuilder();
            for (byte b : digest) hex.append(String.format("%02x", b & 0xff));
            rows.add(path + " " + hex);
        }
        return rows;
    }

    private static List<String> recordedSources(File tables) throws Exception {
        List<String> rows = new ArrayList<>();
        boolean inside = false;
        for (String line : Files.readAllLines(tables.toPath(), StandardCharsets.UTF_8)) {
            if (line.equals("SOURCES = {")) inside = true;
            else if (inside && line.equals("}")) break;
            else if (inside) rows.add(line.trim().replaceAll("^'([^']*)': '([0-9a-f]*)',$", "$1 $2"));
        }
        return rows;
    }
}
