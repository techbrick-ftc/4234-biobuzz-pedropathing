package org.firstinspires.ftc.teamcode.TeleOPs;

// Throat servos disabled: this whole OpMode only drives the throat, so it is commented out and does not appear on the Driver Station.
// Uncomment it together with SubTurret's throat code to restore it.

// import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
// import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
// import org.firstinspires.ftc.teamcode.SubSystems.SubTurret;
//
// // Class description: Test OpMode that steps the throat servo position with the gamepad1 DPAD.
// @TeleOp(name = "Turret Tester")
// public class TurretTester extends LinearOpMode {
//
//     // Step sizes and the starting position
//     static final double FINE_STEP      = 0.01;
//     static final double COARSE_STEP    = 0.1;
//     static final double START_POSITION = 0.5;
//
//     // Full servo range
//     static final double MIN_POSITION = 0.0;
//     static final double MAX_POSITION = 1.0;
//
//     @Override
//     public void runOpMode() {
//
//         SubTurret turret = new SubTurret(hardwareMap);
//
//         double throatPosition = START_POSITION;
//
//         telemetry.addData("Status", "Initialized");
//         telemetry.update();
//
//         waitForStart();
//
//
//         while (opModeIsActive()) {
//
//             // DPAD steps the position once per press
//             double step = 0;
//             if (gamepad1.dpadUpWasPressed())    step += FINE_STEP;
//             if (gamepad1.dpadDownWasPressed())  step -= FINE_STEP;
//             if (gamepad1.dpadRightWasPressed()) step += COARSE_STEP;
//             if (gamepad1.dpadLeftWasPressed())  step -= COARSE_STEP;
//
//             // Round to 2 decimals so repeated steps don't drift, then keep it inside the servo range
//             if (step != 0) {
//                 throatPosition = Math.round((throatPosition + step) * 100.0) / 100.0;
//                 throatPosition = Math.max(MIN_POSITION, Math.min(MAX_POSITION, throatPosition));
//             }
//
//             // A returns the throat to the starting position
//             if (gamepad1.aWasPressed()) {
//                 throatPosition = START_POSITION;
//             }
//
//             // Both throat servos get the same position (one servo command per loop)
//             turret.throatPos(throatPosition);
//
//             boolean atLimit = throatPosition <= MIN_POSITION || throatPosition >= MAX_POSITION;
//
//
//             // Telemetry
//
//                 // Gamepad 1 Controls
//                 telemetry.addLine("Gamepad 1 Controls -----------------------------");
//                 telemetry.addData("Fine Step", "[DPAD_U] +%.2f, [DPAD_D] -%.2f", FINE_STEP, FINE_STEP);
//                 telemetry.addData("Coarse Step", "[DPAD_R] +%.1f, [DPAD_L] -%.1f", COARSE_STEP, COARSE_STEP);
//                 telemetry.addData("Reset", "[A] back to %.2f", START_POSITION);
//                 telemetry.addLine();
//
//                 // Information
//                 telemetry.addLine("Info -----------------------------");
//                 telemetry.addData("Throat Position (L and R)", "%.2f", throatPosition);
//                 telemetry.addData("Limit", atLimit ? "AT LIMIT (0 to 1)" : "OK");
//
//                 telemetry.update();
//         }
//     }
// }

// Developed by Team 4234
