package org.firstinspires.ftc.teamcode.constants;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Shooting while driving (ShotSolver). A ball leaves the turret carrying the robot's own
 * velocity, so while moving it would land downstream of where it was aimed. ShotSolver
 * instead aims at a "virtual target": the CELL shifted back by the turret's velocity x the
 * ball's flight time. Turret bearing, distance and the ShotTable lookup (RPM, hood) all
 * use that virtual target. Standing still it is the CELL itself, so this changes nothing
 * for stationary shots.
 *
 * Assumes steady velocity over the flight; hard acceleration while shooting will miss.
 * Tune after the stationary shot table is right.
 */
@Configurable
public class ShootOnMoveConstants {
    // Off: always aim at the CELL itself (old behaviour).
    public static boolean ENABLED = true;

    // Ball flight time, seconds = FLIGHT_TIME_BASE_S + FLIGHT_TIME_PER_IN x distance (in).
    // CALIBRATE: film shots in slow motion at a near and a far distance, count frames from
    // leaving the shooter to reaching the CELL, and fit the line. Then fine-tune by
    // strafing past the HIVE at a steady speed while shooting: balls land behind the
    // direction of travel -> raise; ahead of it -> lower.
    public static double FLIGHT_TIME_BASE_S = 0.25;
    public static double FLIGHT_TIME_PER_IN = 0.004;

    // Never shift the target by more than this, inches (guards against odometry velocity
    // spikes, e.g. right after a pose reset).
    public static double MAX_SHIFT_IN = 30;
}
