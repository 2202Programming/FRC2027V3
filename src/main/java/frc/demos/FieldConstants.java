package frc.demos;

import static org.wpilib.units.Units.Meters;

import java.util.List;

import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.units.measure.Distance;

public class FieldConstants {

  // The Field info use WPILIB data
  public class TheField {
    public static Field field = Fields.DEFAULT_FIELD.loadField(); // should track current year
    public static List<FieldTag> fieldLayout = field.tags;

  }

  public static class Vision {
    // The standard deviations of our vision estimated poses, which affect
    // correction rate(Fake values. Experiment and determine estimation noise
    // on an actual robot.)
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4, 4, 8);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1);
  }

  final static Distance fieldLength = Meters.of(TheField.field.getFieldLength());
  final static Distance fieldWidth = Meters.of(TheField.field.getFieldLength());

  public static Distance getFieldLength() {
    return fieldLength;
  }

  public static Distance getFieldWidth() {
    return fieldWidth;
  }

}
