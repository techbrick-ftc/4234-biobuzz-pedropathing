package org.firstinspires.ftc.teamcode.TeleOPs;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.SubSystems.SubTurret;

// Class description: Test OpMode that aims the turret using the gamepad1 left joystick.
@TeleOp(name = "Turret Rotater Test")
public class TurretRotaterTest extends LinearOpMode {

    // Joystick magnitude below this holds the last turret angle
    private static final double STICK_DEADZONE = 0.2;

    @Override
    public void runOpMode() {

        SubTurret turret = new SubTurret(hardwareMap);

        double targetAngle = 0;
        turret.setTargetAngle(targetAngle);

        waitForStart();


        while (opModeIsActive()) {

            double stickX = gamepad1.left_stick_x;
            double stickY = -gamepad1.left_stick_y;

            // Full left = +max, up = 0, full right = -max (left is positive, matching SubTurret's CCW convention)
            if (Math.hypot(stickX, stickY) > STICK_DEADZONE) {
                double stickAngle = Math.atan2(-stickX, stickY);

                // Stick pulled downward is past the turret's range, so SubTurret clamps it to the nearest limit
                targetAngle = stickAngle;
                turret.setTargetAngle(targetAngle);
            }

            telemetry.addData("Stick X", "%.2f", stickX);
            telemetry.addData("Stick Y", "%.2f", stickY);
            telemetry.addData("Turret Target (deg)", "%.1f", turret.getTurretTargetAngle(AngleUnit.DEGREES));
            telemetry.update();
        }
    }
}
