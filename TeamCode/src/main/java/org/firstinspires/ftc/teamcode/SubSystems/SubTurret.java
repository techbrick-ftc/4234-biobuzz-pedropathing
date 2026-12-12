package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Class description: Code and math for turret control and autonomous aiming.
public class SubTurret {

    private final Servo turretRotation;
    private final DcMotorEx flyWheel;
    private final Servo throatL;
    private final Servo throatR;

    // Turret Info
    public static final double TURRET_GEAR_RATIO = 2.75;
    public static final double MAX_TURRET_ANGLE_RAD = Math.PI / 2.0;
    // goBILDA 5-turn servo: 5 rotations across position 0..1
    public static final double SERVO_RANGE_RAD = 10.0 * Math.PI;

    // Flywheel Info
    final double FLYWHEEL_RPM = 6000;
    final double TURRET_ANGLE = 70;
    final double FLYWHEEL_EFFICIENCY = 0.85;

    // Throat Management
    final double THROAT_CONTRACTED_POSITION = 0.4;
    final double THROAT_EXPANDED_POSITION = 0.8;

    public static boolean isBlueTeam = SubData.isBlueTeam;

    private double turretTargetAngle = 0;
    private double distanceToTarget = 0;

    public SubTurret(HardwareMap hardwareMap) {
        isBlueTeam = SubData.recallTeam();

        // Motor Definitions
        turretRotation = hardwareMap.get(Servo.class, "turret");
        flyWheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        throatL = hardwareMap.get(Servo.class, "throatL");
        throatR = hardwareMap.get(Servo.class, "throatR");

        // Directions
        turretRotation.setDirection(Servo.Direction.FORWARD);
        flyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
        throatL.setDirection(Servo.Direction.REVERSE);
        throatR.setDirection(Servo.Direction.FORWARD);

        // Zero Power Behavior
        flyWheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

    }

    public void setTargetAngle(double targetAngleInRadians) {

        // Clamp target turret angle to +/- 90 degrees (+/- pi/2 radians)
        double clampedAngle = Math.max(-MAX_TURRET_ANGLE_RAD, Math.min(MAX_TURRET_ANGLE_RAD, targetAngleInRadians));
        turretTargetAngle = clampedAngle;

        // Apply 1:2.75 gear reduction ratio to convert turret angle to servo angle
        double servoAngleInRadians = clampedAngle * TURRET_GEAR_RATIO;

        // Map servo angle to servo position [0, 1] (-SERVO_RANGE_RAD / 2 = 0, +SERVO_RANGE_RAD / 2 = 1)
        double servoPosition = (servoAngleInRadians / SERVO_RANGE_RAD) + 0.5;
        turretRotation.setPosition(Math.max(0.0, Math.min(1.0, servoPosition)));

    }

    public void setTargetRPM(double targetRPM) {
        flyWheel.setPower(targetRPM / FLYWHEEL_RPM);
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
        setTargetRPM(flywheelTargetRPM);

    }

    public double getTurretTargetAngle(AngleUnit angleUnit) {
        return angleUnit.fromRadians(turretTargetAngle);
    }

    public void Contract() {

        throatR.setPosition(THROAT_CONTRACTED_POSITION);
        throatL.setPosition(THROAT_CONTRACTED_POSITION);

    }

    public void Expand() {

        throatR.setPosition(THROAT_EXPANDED_POSITION);
        throatL.setPosition(THROAT_EXPANDED_POSITION);

    }

}
