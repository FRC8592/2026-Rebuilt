package frc.utils.generator;

import static org.junit.jupiter.api.Assertions.*;

import com.typesafe.config.ConfigFactory;

import frc.utils.stormconfig.ConfigProject;
import frc.utils.stormconfig.ConfigSchema.ConfigSchemaException;

import java.util.Map;

import org.junit.jupiter.api.Test;

class ConfigGeneratorTest {

    /** Generated source for config.conf plus one robot file. */
    private static String generate(String base, String robot) {
        Map<String, String> files = Map.of(
                "config.conf", base + "\nstormconfig.robots { \"aa\" = \"robot.conf\" }",
                "robot.conf", robot);
        return ConfigGenerator.generate(new ConfigProject(name -> ConfigFactory.parseString(files.get(name))), "Constants");
    }

    @Test
    void valuesBecomeTypedFieldsInNestedClasses() {
        String src = generate("""
                TURRET {
                  ENABLED = true
                  CAN_ID = 12
                  OFFSET = "286 deg"
                  HOME = { _type = Pose2d, x = 1.0, y = 2.0 }
                  STEPS = [1.0, 2.0]
                }
                """, "");
        assertTrue(src.contains("public static final class TURRET {"), src);
        assertTrue(src.contains("C.require(\"TURRET\", \"Constants.TURRET\");"), src);
        assertTrue(src.contains("public static final boolean ENABLED = C.get(\"TURRET.ENABLED\");"), src);
        assertTrue(src.contains("public static final int CAN_ID = C.get(\"TURRET.CAN_ID\");"), src);
        assertTrue(src.contains("public static final Angle OFFSET = C.get(\"TURRET.OFFSET\");"), src);
        assertTrue(src.contains("public static final Pose2d HOME = C.get(\"TURRET.HOME\");"), src);
        assertTrue(src.contains("public static final List<Double> STEPS = C.get(\"TURRET.STEPS\");"), src);
        assertTrue(src.contains("import edu.wpi.first.units.measure.Angle;"), src);
        assertTrue(src.contains("import edu.wpi.first.math.geometry.Pose2d;"), src);
    }

    @Test
    void commentsBecomeJavadocAndPlainFieldsSitTogether() {
        String src = generate("""
                S {
                  # Degrees per motor rotation
                  A = 1.0
                  B = 2.0
                  C = 3.0
                }
                """, "");
        assertTrue(src.contains("\t\t/**\n\t\t * Degrees per motor rotation\n\t\t */\n\t\tpublic static final double A"), src);
        // B follows A's blank line; C follows B directly
        assertTrue(src.contains("double B = C.get(\"S.B\");\n\t\tpublic static final double C"), src);
        assertFalse(src.contains("config.conf:"), "no file:line = value comments: " + src);
    }

    @Test
    void robotOnlyValuesAreGroupedLastUnderOneComment() {
        String src = generate("S.SHARED = 1.0", "S.ROBOT_A = 2.0\nS.ROBOT_B = 3.0");
        int shared = src.indexOf("double SHARED");
        int note = src.indexOf("// Robot-specific");
        int robotA = src.indexOf("double ROBOT_A");
        assertTrue(shared >= 0 && shared < note && note < robotA, src);
        assertEquals(note, src.lastIndexOf("// Robot-specific"), "one note for the section: " + src);
    }

    @Test
    void listOfObjectsBecomesRecords() {
        String src = generate("""
                VISION.CAMERAS = [
                  { name = "left", offset = { _type = Transform3d, x = 0.0, y = 0.3, z = 0.5 } }
                ]
                """, "");
        assertTrue(src.contains("public record CAMERA(String name, Transform3d offset) {}"), src);
        assertTrue(src.contains("public static final List<CAMERA> CAMERAS = C.getList(\"VISION.CAMERAS\""), src);
    }

    @Test
    void tunablesBecomeAccessorMethodsWithAHolderAndOnTune() {
        String src = generate("""
                TURRET {
                  P = "40 V"
                  D = 0.8
                  _tunables = ["P", "D"]
                }
                """, "");
        assertTrue(src.contains("public static Voltage P() {\n\t\t\treturn TUNABLE.P.get();"), src);
        assertTrue(src.contains("public static double D() {"), src);
        assertTrue(src.contains("public static final Tunable<Voltage> P = C.tunable(\"TURRET.P\");"), src);
        assertTrue(src.contains("public static final Tunable<Double> D = C.tunable(\"TURRET.D\");"), src);
        assertTrue(src.contains("public static void onTune(Runnable callback) {"), src);
        // No field, so a bare TURRET.P can't compile
        assertFalse(src.contains("public static final Voltage P"), src);
    }

    @Test
    void keyThatClashesWithGeneratedNamesIsAnError() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> generate("T {\n  P = 1.0\n  onTune = 2.0\n  _tunables = [\"P\"]\n}", ""));
        assertTrue(e.getMessage().contains("can't be called onTune"), e.getMessage());
    }

    @Test
    void configErrorsStopGeneration() {
        ConfigSchemaException e = assertThrows(ConfigSchemaException.class,
                () -> generate("S.D = 1.0", "S.D = 5"));
        assertTrue(e.getMessage().contains("write 5.0"), e.getMessage());
    }
}
