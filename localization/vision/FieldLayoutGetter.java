package first.lib.NinjasLib.localization.vision;

import org.wpilib.fields.Field;

import java.util.List;
import java.util.Optional;

/**
 * Supplies the AprilTag field layout used for vision pose estimation, with the ability to exclude
 * specific tag IDs. Implementations typically wrap {@code Field.loadField(Fields.FRC_...)} for a given
 * game field, optionally filtered down by {@link VisionCameraIO#ignoreTag(int)}.
 * <p>
 * 2027 note: WPILib replaced {@code AprilTagFieldLayout} with {@link Field} (and {@code AprilTag} with
 * {@link org.wpilib.fields.FieldTag}).
 */
@FunctionalInterface
public interface FieldLayoutGetter {
    /**
     * Gets the field layout to use for tag localization.
     *
     * @param ignoredTags tag IDs that should be excluded from the returned layout
     * @return the field layout, or {@link Optional#empty()} if one is not currently available
     */
    Optional<Field> getFieldLayout(List<Integer> ignoredTags);
}
