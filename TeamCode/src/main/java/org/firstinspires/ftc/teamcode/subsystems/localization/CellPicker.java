package org.firstinspires.ftc.teamcode.subsystems.localization;

import org.firstinspires.ftc.teamcode.lib.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.lib.geometry.Translation2d;
import org.firstinspires.ftc.teamcode.lib.pathing.Alliance;

public final class CellPicker {
    private CellPicker() {}

    /* view field with red hive on left side, audience close
    * coords assigned by cartesian plane */
    public enum Side { NEAREST, AUDIENCE, FAR }
    public static final Translation2d RED_AUDIENCE =
            new Translation2d(17.2, -12.75);
    public static final Translation2d RED_FAR =
            new Translation2d(17.2, 12.75);
    public static final Translation2d BLUE_AUDIENCE =
            new Translation2d(-17.2, -12.75);
    public static final Translation2d BLUE_FAR =
            new Translation2d(-17.2, 12.75);


    public static Translation2d select(Alliance alliance, Side side, Pose2d robot) {
        boolean red = alliance == Alliance.RED;
        Translation2d audience = red ? RED_AUDIENCE : BLUE_AUDIENCE;
        Translation2d far = red ? RED_FAR : BLUE_FAR;

        Translation2d chosen;
        switch (side) {
            case AUDIENCE:
                chosen = audience;
                break;
            case FAR:
                chosen = far;
                break;
            case NEAREST:
            default:
                chosen = robot.getTranslation().getDistance(audience)
                        <= robot.getTranslation().getDistance(far) ? audience : far;
                break;
        }
        return chosen;
    }
}