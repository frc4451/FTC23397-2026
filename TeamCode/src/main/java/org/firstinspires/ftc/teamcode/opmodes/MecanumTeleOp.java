package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

/**
 * Driver-controlled mecanum TeleOp.
 *
 * gamepad1:
 *   Left stick      - drive (forward/back) and strafe (left/right)
 *   Right stick X   - turn
 *   Right bumper    - hold for slow/precision mode
 *   A               - toggle field-centric / robot-centric
 *   Back / Share    - reset heading (point robot away from driver first)
 *
 * Mechanisms (gamepad1 by default; change `operator` below to gamepad2 for a second driver):
 *   Right trigger   - intake IN (hold)
 *   Left trigger    - intake OUT / unjam (hold)
 *   Y               - shooter on/off (controller buzzes when it reaches speed)
 *   Left bumper     - kick one game piece into the shooter (only when shooter is READY)
 *   D-pad up/down   - shooter target speed +/- 100 RPM
 */
@TeleOp(name = "Mecanum TeleOp", group = "Competition")
public class MecanumTeleOp extends LinearOpMode {

    private static final double NORMAL_POWER = 1.0;
    private static final double SLOW_POWER   = 0.35;
    private static final double DEADBAND     = 0.05;

    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        boolean lastY = false, lastUp = false, lastDown = false, wasReady = false, lastKick = false;
        boolean fieldCentric = true;
        boolean lastA = false;

        telemetry.addLine("Ready. Point robot away from the driver, then press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // Sticks: pushing up gives negative Y, so invert it
            double forward = deadband(-gamepad1.left_stick_y);
            double strafe  = deadband(gamepad1.left_stick_x);
            double turn    = deadband(gamepad1.right_stick_x);

            // Square inputs (keeping sign) for finer control at low speed
            forward = Math.copySign(forward * forward, forward);
            strafe  = Math.copySign(strafe * strafe, strafe);
            turn    = Math.copySign(turn * turn, turn);

            // Toggle field-centric on the A button's rising edge
            if (gamepad1.a && !lastA) fieldCentric = !fieldCentric;
            lastA = gamepad1.a;

            if (gamepad1.back) drive.resetHeading();

            // ---- Mechanisms ----
            Gamepad operator = gamepad2; // change to gamepad2 for a second driver

            if (operator.y && !lastY) shooter.toggle();
            lastY = operator.y;
            if (operator.dpad_up && !lastUp) shooter.adjustTarget(100);
            lastUp = operator.dpad_up;
            if (operator.dpad_down && !lastDown) shooter.adjustTarget(-100);
            lastDown = operator.dpad_down;

            if (operator.right_bumper && !lastKick) shooter.kick();
            lastKick = operator.right_bumper;
            shooter.update(); // returns the kicker after a kick

            boolean ready = shooter.isReady();
            if (ready && !wasReady) operator.rumble(200); // buzz once when up to speed
            wasReady = ready;

            intake.run(operator.right_trigger > 0.5, operator.left_trigger > 0.5);

            drive.setMaxPower(gamepad1.right_bumper ? SLOW_POWER : NORMAL_POWER);

            if (fieldCentric) {
                drive.driveFieldCentric(forward, strafe, turn);
            } else {
                drive.drive(forward, strafe, turn);
            }

            telemetry.addData("Mode", fieldCentric ? "FIELD-centric (A to switch)" : "ROBOT-centric (A to switch)");
            telemetry.addData("Speed", gamepad1.right_bumper ? "SLOW" : "normal");
            telemetry.addData("Heading (deg)", "%.1f", drive.getHeadingDegrees());
            telemetry.addData("Encoders", drive.wheelPositions());
            telemetry.addData("Shooter", "%s  %.0f / %.0f RPM%s",
                    shooter.isOn() ? "ON" : "off", shooter.getRpm(), shooter.getTargetRpm(),
                    ready ? "  READY" : "");
            telemetry.addData("Kicker", shooter.isKicking() ? "KICK" : "rest");
            telemetry.update();
        }
        drive.stop();
        shooter.off();
        intake.stop();
    }

    private static double deadband(double v) {
        return Math.abs(v) < DEADBAND ? 0.0 : v;
    }
}
