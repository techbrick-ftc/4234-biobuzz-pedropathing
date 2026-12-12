package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDevice;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Class description: Code and math for turret control and autnonmous aiming.
public class SubTurret {

    private final Servo turretRotation;
    private final DcMotorEx flyWheel;
    private final Servo throatL;
    private final Servo throatR;

    // Turret Info
    public static final double TURRET_GEAR_RATIO = 2.75;

    // Flywheel Info
    final double FLYWHEEL_RPM = 6000;
    final double TURRET_ANGLE = 70;
    final double FLYWHEEL_EFFICIENCY = 0.85;

    // Throat Management
    final double THROAT_CONTRACTED_POSITION = 0.4;
    final double THROAT_EXPANDED_POSITION = 0.8;

    public static boolean isBlueTeam = SubData.isBlueTeam;

    private int turretTargetAngle = 0;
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

        // -pi = 0, pi = 1
        turretRotation.setPosition((targetAngleInRadians / (2 * Math.PI)) + 0.5);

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

// TODO: Turret ratio is 2.75:1 as per GoBilda website. Motor encoder is mounted to smaller gear at a 1:1 ratio. Need to add this gear ratio to the code.