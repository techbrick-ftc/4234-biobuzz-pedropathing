package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDevice;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Class description: Code and math for turret control and autnonmous aiming.
public class SubTurret {

    private final CRServo turretRotation;
    private final DcMotorEx flyWheel;
    private AnalogInput turretRotationAnalog;
    private DcMotor turretRotationDigitalSensor; // NOT A MOTOR

    // Turret Info
    public static final double TURRET_GEAR_RATIO = 2.75;
    public static final double TURRET_TICKS_PER_RADIAN = 14;
    public static final double DEFAULT_TURRET_POWER = 0.8;
    public static final int TARGET_TOLERANCE_TICKS = 10;

    // Flywheel Info
    final double FLYWHEEL_RPM = 6000;
    final double TURRET_ANGLE = 70;
    final double FLYWHEEL_EFFICIENCY = 0.85;

    public static boolean isBlueTeam = SubData.isBlueTeam;

    private int turretTargetAngle = 0;
    private double turretPower = DEFAULT_TURRET_POWER;
    private double distanceToTarget = 0;

    public SubTurret(HardwareMap hardwareMap) {
        isBlueTeam = SubData.recallTeam();

        // Motor Definitions
        turretRotation = hardwareMap.get(CRServo.class, "turret");
        flyWheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        turretRotationAnalog = hardwareMap.get(AnalogInput.class, "rot");

        // Directions
        turretRotation.setDirection(DcMotorSimple.Direction.FORWARD);
        flyWheel.setDirection(DcMotorSimple.Direction.FORWARD);

        // Zero Power Behavior
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Run Modes
        turretRotation.setPower(0);
        turretRotation.setPower(turretPower);

        flyWheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


        // Initialize turret aiming (analog absolute encoder for initialization, digital for positioning)
        double offsetRot = getAbsoluteRotation();


    }

    public void setTargetAngle(double targetAngleInRadians, double offset) {
        double ticksPerRad = TURRET_GEAR_RATIO * TURRET_TICKS_PER_RADIAN;
        double currentTurretRotation = turretRotationDigitalSensor.getCurrentPosition() - offset;
        double currentAngleInRadians = turretRotationD.getCurrentPosition() / ticksPerRad;
        double deltaAngle = AngleUnit.normalizeRadians(targetAngleInRadians - currentAngleInRadians);
        double unwrappedTargetAngle = currentAngleInRadians + deltaAngle;

        turretTargetAngle = (int) Math.round(unwrappedTargetAngle * ticksPerRad);
        turretRotation.setturretTargetAngle);
        turretRotation.setPower(turretPower);
    }

    public void setTargetRPM(double targetRPM) {
        flyWheel.setPower(targetRPM / FLYWHEEL_RPM);
    }

    public void setTargetAngle(double targetAngle, AngleUnit unit) {
        setTargetAngle(unit.toRadians(targetAngle, offsetRot));
    }

    public void setTurretPower(double power) {
        this.turretPower = power;
        turretRotation.setPower(power);
    }

    public void Set(double robotX, double robotY, double robotR, double targetX, double targetY) {

        double dX = targetX - robotX;
        double dY = targetY - robotY;

        // Turret Calculations
        distanceToTarget = Math.hypot(dX, dY);
        double targetAngleRelativeToField = Math.atan2(dY, dX);
        double targetAngleRelativeToRobot = AngleUnit.normalizeRadians(targetAngleRelativeToField - robotR);

        // Flywheel Calculations
        double flywheelTargetRPM = (Math.sqrt((32.2 * Math.pow(targetX - robotX, 2)) / (2.0 * Math.pow(Math.cos(Math.toRadians(TURRET_ANGLE)), 2) * ((targetX - robotX) * Math.tan(Math.toRadians(TURRET_ANGLE)) - (targetY - robotY)))) / (2.0 * Math.PI * (2.0 / 12.0))) * 60.0;
        setTargetAngle(targetAngleRelativeToRobot);
        setTurretPower(flywheelTargetRPM / FLYWHEEL_RPM);

    }

    public double getAbsoluteRotation() {
        return ((turretRotationAnalog.getVoltage() + 1.65) * 180);
    }

}

// TODO: Turret ratio is 2.75:1 as per GoBilda website. Motor encoder is mounted to smaller gear at a 1:1 ratio. Need to add this gear ratio to the code.