package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel shooter on a REV HD Hex motor, fed by a kicker on a REV Smart Robot Servo.
 *
 * Hardware configuration names:
 *   "shooter" - Motor. Type: match your HD Hex (e.g. "REV Robotics UltraPlanetary HD Hex Motor").
 *               Plug the motor's ENCODER cable into the encoder port with the SAME number as its
 *               motor port, or velocity control won't work (set USE_VELOCITY = false to run on
 *               plain power instead).
 *   "kicker"  - Servo port. Type: "Servo". The Smart Robot Servo must be in its default
 *               (angular) mode, not continuous mode.
 *
 * Kicker: kick() swings the servo to KICKER_KICK, then update() returns it to KICKER_REST after
 * KICK_TIME_SEC. Call update() every loop. Servo positions run 0.0-1.0 across the servo's
 * ~270 degree range, so 0.1 is roughly 27 degrees.
 *
 * Speeds are MOTOR-SHAFT RPM. The HD Hex encoder counts 28 ticks per motor revolution no matter
 * which gearbox is on it. Bare HD Hex free speed is about 6000 RPM, so targets above roughly
 * 5000 RPM can't be held under load. With a gearbox, wheel RPM = motor RPM / gearbox ratio.
 */
public class Shooter {

    // ---------------- Tune these for YOUR robot ----------------

    /** Motor-shaft speed to spin up to. Start here and tune with the D-pad in TeleOp. */
    public static double TARGET_RPM = 2250;
    /** Within this many RPM of target counts as "ready to shoot". */
    public static double READY_TOLERANCE_RPM = 50;
    /** Smallest / largest target the D-pad can set. */
    public static double MIN_RPM = 800, MAX_RPM = 3000;
    /** true = hold a speed with the encoder (recommended). false = plain power, no encoder needed. */
    public static boolean USE_VELOCITY = true;
    /** Power used when USE_VELOCITY is false. */
    public static double OPEN_LOOP_POWER = 0.8;
    /** Flip this if the flywheel spins the wrong way. */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    /** HD Hex encoder ticks per motor-shaft revolution. Don't change. */
    public static final double TICKS_PER_MOTOR_REV = 28.0;

    /** Kicker servo position when out of the way (game piece can drop in front of it). */
    public static double KICKER_REST = 0.5;
    /** Kicker servo position that pushes the game piece into the flywheel. */
    public static double KICKER_KICK = 20.0;
    /** Seconds to hold the kick before swinging back. Long enough for the servo to get there. */
    public static double KICK_TIME_SEC = 1.5;
//    public static double KICK_TIME_SEC = 0.35;
    /** true = kick() does nothing unless the flywheel is up to speed (avoids jams). */
    public static boolean KICK_ONLY_WHEN_READY = false;

    // -----------------------------------------------------------

    private final DcMotorEx motor;
    private final Servo kicker;
    private final ElapsedTime kickTimer = new ElapsedTime();
    private boolean on = false;
    private boolean kicking = false;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "shooter");
        motor.setDirection(DIRECTION);
        // FLOAT lets the flywheel coast down instead of slamming to a stop.
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(USE_VELOCITY ? DcMotor.RunMode.RUN_USING_ENCODER
                                   : DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        kicker = hardwareMap.get(Servo.class, "kicker");
        kicker.setPosition(KICKER_REST); // note: the servo moves here, at INIT
    }

    // ---------------- Kicker ----------------

    /** Push one game piece into the flywheel. Returns false if the kick was skipped. */
    public boolean kick() {
        if (kicking) return false;
        if (KICK_ONLY_WHEN_READY && !isReady()) return false;
        kicker.setPosition(KICKER_KICK);
        kickTimer.reset();
        kicking = true;
        return true;
    }

    public boolean isKicking() { return kicking; }

    /** Call every loop: brings the kicker back after a kick. */
    public void update() {
        if (kicking && kickTimer.seconds() >= KICK_TIME_SEC) {
            kicker.setPosition(KICKER_REST);
            kicking = false;
        }
    }

    // ---------------- Flywheel ----------------

    public void on()  { on = true;  apply(); }
    public void off() {
        on = false;
        apply();
        kicker.setPosition(KICKER_REST);
        kicking = false;
    }
    public void toggle() { if (on) off(); else on(); }
    public boolean isOn() { return on; }

    /** Nudge the target speed (e.g. +100 / -100 from the D-pad). */
    public void adjustTarget(double deltaRpm) {
        TARGET_RPM = Range.clip(TARGET_RPM + deltaRpm, MIN_RPM, MAX_RPM);
        apply();
    }

    public double getTargetRpm() { return TARGET_RPM; }

    /** Measured motor-shaft speed. Reads 0 if the encoder cable isn't plugged in. */
    public double getRpm() {
        return motor.getVelocity() * 60.0 / TICKS_PER_MOTOR_REV;
    }

    /** True when the flywheel is on and close enough to the target speed to shoot. */
    public boolean isReady() {
        if (!on) return false;
        if (!USE_VELOCITY) return true; // no encoder feedback to check
        return Math.abs(getRpm() - TARGET_RPM) < READY_TOLERANCE_RPM;
    }

    private void apply() {
        if (!on) {
            motor.setPower(0);
        } else if (USE_VELOCITY) {
            motor.setVelocity(TARGET_RPM * TICKS_PER_MOTOR_REV / 60.0); // ticks per second
        } else {
            motor.setPower(OPEN_LOOP_POWER);
        }
    }
}
