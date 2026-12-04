package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

// Class description: Intake and transfer systems.
public class SubIntake {

    private final DcMotorEx intake;

    public SubIntake(HardwareMap hardwareMap) {
        // Motor Definitions
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        // Directions
        intake.setDirection(DcMotorSimple.Direction.REVERSE); // TODO: Assign direction once attached

        // 0PB
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(double pow) {
        intake.setPower(pow);
    }
}
