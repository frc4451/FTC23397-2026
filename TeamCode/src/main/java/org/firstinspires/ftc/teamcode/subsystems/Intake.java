package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Roller intake on a REV Core Hex motor (about 125 RPM, plenty of torque, no extra gearbox needed).
 *
 * Hardware configuration name: "intake"
 *   Motor type: "REV Robotics Core Hex Motor"
 */
public class Intake {

    // ---------------- Tune these for YOUR robot ----------------

    /** Power when pulling game pieces in. */
    public static double IN_POWER = 1.0;
    /** Power when spitting out (unjamming). Slower is usually easier to control. */
    public static double OUT_POWER = 0.6;
    /** Flip this if "in" spins the rollers the wrong way. */
    public static DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.FORWARD;

    // -----------------------------------------------------------

    private final DcMotor motor;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, "intake");
        motor.setDirection(DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void in()   { motor.setPower(IN_POWER); }
    public void out()  { motor.setPower(-OUT_POWER); }
    public void stop() { motor.setPower(0); }

    /** Convenience for TeleOp: in wins over out, neither = stop. */
    public void run(boolean in, boolean out) {
        if (in) in();
        else if (out) out();
        else stop();
    }
}
