package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

// Class description: Intake and transfer systems.
public class SubIntake {

    private final DcMotorEx intake;
    private final DcMotorEx lifter;

    public SubIntake(HardwareMap hardwareMap) {
        // Motor Definitions
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        lifter = hardwareMap.get(DcMotorEx.class, "lifter");

        // Directions
        intake.setDirection(DcMotorSimple.Direction.REVERSE); // TODO: Assign direction once attached
        lifter.setDirection(DcMotorSimple.Direction.REVERSE);

        // 0PB
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lifter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(double pow) {
        intake.setPower(pow);
    }

    public void fire() {
        lifter.setPower(.8);
    }

    public void stopFire() {
        lifter.setPower(0);
    }


}
