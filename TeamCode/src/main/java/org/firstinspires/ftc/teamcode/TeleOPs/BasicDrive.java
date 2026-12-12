package org.firstinspires.ftc.teamcode.TeleOPs;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.SubDrivetrain;

@TeleOp(name = "Basic Drive")
public class BasicDrive extends LinearOpMode {

    // Define constants
    final double DRIVE_POWER = 1.0;

    // Declare drivetrain subsystem
    SubDrivetrain drive = null;

    @Override
    public void runOpMode() throws InterruptedException {

        // Initialize drivetrain subsystem
        drive = new SubDrivetrain(hardwareMap, 0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;


        while (opModeIsActive()) {

            // Joystick inputs
            double xP = gamepad1.left_stick_x;
            double yP = -gamepad1.left_stick_y;
            double rP = gamepad1.right_stick_x;

            // Robot-centric drive
            drive.drive(xP, yP, rP, DRIVE_POWER, false);

            // Telemetry
            telemetry.addLine("Gamepad 1 Controls -----------------------------");
            telemetry.addData("Left Stick", "Drive / Strafe");
            telemetry.addData("Right Stick X", "Turn");
            telemetry.update();
        }
    }
}

// Developed by Team 4234
