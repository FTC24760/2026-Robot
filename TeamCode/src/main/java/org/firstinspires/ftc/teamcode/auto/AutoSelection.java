package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.constants.AutoConstants;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.CellSide;
import org.firstinspires.ftc.teamcode.utils.HiveSide;

/**
 * What the drive team chose on the init menu. Static, so the choices survive from one
 * match to the next while the Robot Controller app keeps running; they reset when the
 * app restarts or new code is deployed.
 */
public final class AutoSelection {
    private AutoSelection() {
    }

    /** Our slot, as agreed with the alliance partner before the match. */
    public enum Slot {
        /** Partner runs no auto, or only parks: we have the whole HIVE (start A). */
        SOLO,
        /**
         * Partner shoots too. Each robot takes care of its own zone only: we shoot only our
         * own CELL (start A: Zone A, start B: Zone B), collect only our side's sources, hold
         * fire while our CELL is down, and never drive into the partner's zone. Start picked
         * by hand: the stronger robot at A (its CELL is up at the start, so it shoots first),
         * the weaker at B (waits until its camera sees its CELL up).
         */
        PAIR;

        public Slot next() {
            Slot[] all = values();
            return all[(ordinal() + 1) % all.length];
        }
    }

    public static StartPreset preset = StartPreset.A;
    public static Slot slot = Slot.SOLO;
    public static int cycles = AutoConstants.DEFAULT_CYCLES;
    /** SOLO only: which route, by what the partner agreed to do in AUTO (init menu X). */
    public enum SoloRoute {
        /** The existing SOLO: nearest unused source before each shot, GARDEN per GARDEN_ENABLED. */
        STANDARD,
        /**
         * The partner keeps its pre-loads and does not shoot. Fixed order, GARDEN included:
         * pre-loads, GARDEN, back FLOWER, wall FLOWER (PARTNER_STAYS_SOURCES).
         */
        PARTNER_STAYS,
        /**
         * The partner parks and leaves its 4 pre-loads for us (PILE_*). Fixed order, GARDEN
         * included: pre-loads, GARDEN, back FLOWER, partner POLLEN, wall FLOWER (PILE_SOURCES).
         */
        PARTNER_PILE;

        /** The next route on the init menu; PARTNER_PILE is skipped while the GARDEN is off. */
        public SoloRoute next() {
            SoloRoute[] all = values();
            SoloRoute n = all[(ordinal() + 1) % all.length];
            return n.available() ? n : n.next();
        }

        /**
         * PARTNER_PILE needs the same floor intake as the GARDEN, so it is only offered while
         * GARDEN_ENABLED is on.
         */
        public boolean available() {
            return this != PARTNER_PILE || AutoConstants.GARDEN_ENABLED;
        }
    }

    public static SoloRoute soloRoute = SoloRoute.STANDARD;

    /**
     * The SOLO route in use, or null in PAIR. PARTNER_PILE picked earlier falls back to
     * PARTNER_STAYS if the GARDEN has been turned off since (e.g. from Panels).
     */
    public static SoloRoute route() {
        if (slot != Slot.SOLO) {
            return null;
        }
        return soloRoute.available() ? soloRoute : SoloRoute.PARTNER_STAYS;
    }

    /** True when the partner-pile route runs. */
    public static boolean pileRoute() {
        return route() == SoloRoute.PARTNER_PILE;
    }

    /**
     * True on the SOLO routes for a partner that does not shoot (PARTNER_STAYS, PARTNER_PILE):
     * fixed source order (GARDEN only while GARDEN_ENABLED), camera check on.
     */
    public static boolean partnerIdleRoute() {
        SoloRoute r = route();
        return r == SoloRoute.PARTNER_STAYS || r == SoloRoute.PARTNER_PILE;
    }

    /**
     * Routes that read the camera for the check-only rules (CAMERA_CHECK): the partner-idle
     * SOLO routes and PAIR (after the partner's pre-loads, which are assumed to tip).
     */
    public static boolean cameraCheckRoute() {
        return partnerIdleRoute() || pair() || AutoConstants.CAMERA_CHECK_ALL_ROUTES;
    }

    /** The fixed source list of a partner-idle route, or null. */
    public static AutoConstants.CycleSource[] idleRouteSources() {
        SoloRoute r = route();
        if (r == SoloRoute.PARTNER_PILE) {
            return AutoConstants.PILE_SOURCES;
        }
        if (r == SoloRoute.PARTNER_STAYS) {
            return AutoConstants.GARDEN_ENABLED ? AutoConstants.PARTNER_STAYS_SOURCES
                    : AutoConstants.PARTNER_STAYS_NO_GARDEN_SOURCES;
        }
        return null;
    }

    /** Park at PARK_Y_ALT instead of PARK_Y. */
    public static boolean parkAlt = false;

    /** The park Y picked on the init menu. */
    public static double parkY() {
        return parkAlt ? AutoConstants.PARK_Y_ALT : AutoConstants.PARK_Y;
    }

    /** The start that goes with the slot: SOLO at A; PAIR either (the driver picks it). */
    public static StartPreset presetForSlot() {
        return slot == Slot.SOLO ? StartPreset.A : preset;
    }

    /** PAIR: the partner shoots into the same HIVE, and we keep to our own zone. */
    public static boolean pair() {
        return slot == Slot.PAIR;
    }

    /**
     * The CELL nearest this start, which a robot in a pair shoots into: preset A (audience
     * wall) the AUDIENCE CELL, B (far wall) the FAR CELL.
     */
    public static CellSide ownSide(Alliance alliance) {
        return CellSide.of(alliance, preset == StartPreset.A ? HiveSide.AUDIENCE : HiveSide.FAR);
    }
}
