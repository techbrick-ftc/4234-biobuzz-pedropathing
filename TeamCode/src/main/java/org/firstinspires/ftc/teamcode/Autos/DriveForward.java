package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SubSystems.SubDrivetrain;

@Autonomous(name = "Drive Forward")
public class DriveForward extends LinearOpMode {

    // Define constants
    final double DRIVE_POWER      = 0.3;
    final double DRIVE_TIME_S     = 1.0;
    final double FORWARD_MOVEMENT = 1.0;

    // Declare drivetrain subsystem
    SubDrivetrain drive = null;

    @Override
    public void runOpMode() throws InterruptedException {

        // Initialize drivetrain (motors are set to BRAKE in SubDrivetrain)
        drive = new SubDrivetrain(hardwareMap, 0);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;


        // Drive forward (robot centric) for DRIVE_TIME_S; called every loop so heading lock keeps the robot straight
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < DRIVE_TIME_S) {
            drive.drive(0, FORWARD_MOVEMENT, 0, DRIVE_POWER, false);

            telemetry.addData("Status", "Driving forward");
            telemetry.addData("Time (s)", "%.2f", timer.seconds());
            telemetry.update();
        }

        // Brake and stop (zero power with BRAKE zero power behavior)
        drive.stop();

        telemetry.addData("Status", "Stopped");
        telemetry.update();
    }
}

// Developed by Team 4234
