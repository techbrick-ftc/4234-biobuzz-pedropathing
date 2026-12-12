package org.firstinspires.ftc.teamcode.SubSystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Class description: Code and math for turret control and autonomous aiming.
public class SubTurret {

    private final Servo turretRotation;
    private final DcMotorEx flyWheel;
    // Throat servos disabled: never initialized or commanded (uncomment all throat code to restore)
    // private final Servo throatL;
    // private final Servo throatR;

    // Turret Info
    public static final double TURRET_GEAR_RATIO = 2.75;
    public static final double MAX_TURRET_ANGLE_RAD = Math.PI / 2.0;
    // goBILDA 5-turn servo: 5 rotations across its full 500-2500 us pulse range (position 0..1)
    public static final double SERVO_RANGE_RAD = 10.0 * Math.PI;
    public static final double SERVO_PWM_MIN_US = 500;
    public static final double SERVO_PWM_MAX_US = 2500;

    // Flywheel Info
    final double FLYWHEEL_RPM = 6000;
    final double TURRET_ANGLE = 70;             // launch angle (degrees)
    final double FLYWHEEL_EFFICIENCY = 0.85;    // ball exit speed / wheel surface speed
    final double FLYWHEEL_RADIUS_FT = 2.0 / 12.0;
    final double GRAVITY_FT_PER_S2 = 32.2;

    // Shot geometry (inches above the floor)
    public static final double TARGET_HEIGHT_IN  = 34.0; // TODO: Measure
    public static final double SHOOTER_HEIGHT_IN = 0.0;  // TODO: Measure (ball launch point)

    // Throat Management (disabled) //TODO: update as needed
    // final double THROAT_CONTRACTED_POSITION = 0.24;
    // final double THROAT_EXPANDED_POSITION = 0.55;

    // This allows for accomodation of gear slippage during the match.
    // double throatContractedOTF = THROAT_CONTRACTED_POSITION;
    // double throatExpandedOTF = THROAT_EXPANDED_POSITION;

    public static boolean isBlueTeam = SubData.isBlueTeam;

    private double turretTargetAngle = 0;
    private double distanceToTarget = 0;
    private double flywheelTargetRPM = 0;

    public SubTurret(HardwareMap hardwareMap) {
        isBlueTeam = SubData.recallTeam();

        // Motor Definitions
        turretRotation = hardwareMap.get(Servo.class, "turret");
        flyWheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        // throatL = hardwareMap.get(Servo.class, "throatL");
        // throatR = hardwareMap.get(Servo.class, "throatR");

        // Directions
        turretRotation.setDirection(Servo.Direction.FORWARD);
        flyWheel.setDirection(DcMotorSimple.Direction.FORWARD);
        // throatL.setDirection(Servo.Direction.REVERSE);
        // throatR.setDirection(Servo.Direction.REVERSE);

        // Use the goBILDA servo's full pulse range so SERVO_RANGE_RAD maps correctly (SDK default is 600-2400 us)
        if (turretRotation instanceof ServoImplEx) {
            ((ServoImplEx) turretRotation).setPwmRange(new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US));
        }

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
        flywheelTargetRPM = targetRPM;
        flyWheel.setPower(Math.max(0.0, Math.min(1.0, targetRPM / FLYWHEEL_RPM)));
    }

    // Flywheel RPM needed to land a shot at the target from a horizontal distance (inches), or NaN if the shot is impossible
    public double computeFlywheelRPM(double distanceInches) {
        double launchAngle = Math.toRadians(TURRET_ANGLE);
        double distanceFt  = distanceInches / 12.0;
        double heightFt    = (TARGET_HEIGHT_IN - SHOOTER_HEIGHT_IN) / 12.0;

        double denominator = 2.0 * Math.pow(Math.cos(launchAngle), 2) * (distanceFt * Math.tan(launchAngle) - heightFt);
        if (distanceFt <= 0 || denominator <= 0) {
            return Double.NaN;
        }

        // Ball launch speed (ft/s), then wheel surface speed accounting for efficiency, then wheel RPM
        double launchVelocity = Math.sqrt((GRAVITY_FT_PER_S2 * distanceFt * distanceFt) / denominator);
        double wheelVelocity  = launchVelocity / FLYWHEEL_EFFICIENCY;

        return (wheelVelocity / (2.0 * Math.PI * FLYWHEEL_RADIUS_FT)) * 60.0;
    }

    // Sets the flywheel for a horizontal distance (inches) to the target; keeps the current speed if the shot is impossible
    public void setFlywheelFromDistance(double distanceInches) {
        double rpm = computeFlywheelRPM(distanceInches);

        if (!Double.isNaN(rpm)) {
            setTargetRPM(rpm);
        }
    }

    public void Set(double robotX, double robotY, double robotR, double targetX, double targetY) {

        double dX = targetX - robotX;
        double dY = targetY - robotY;

        // Turret Calculations
        distanceToTarget = Math.hypot(dX, dY);
        double targetAngleRelativeToField = Math.atan2(dY, dX);
        double targetAngleRelativeToRobot = AngleUnit.normalizeRadians(targetAngleRelativeToField - robotR);

        setTargetAngle(targetAngleRelativeToRobot);
        setFlywheelFromDistance(distanceToTarget);

    }

    public double getTurretTargetAngle(AngleUnit angleUnit) {
        return angleUnit.fromRadians(turretTargetAngle);
    }

    public double getFlywheelTargetRPM() {
        return flywheelTargetRPM;
    }

    // Throat servo methods (disabled)
    // public void ContractStatic() {
    //
    //     throatR.setPosition(THROAT_CONTRACTED_POSITION);
    //     throatL.setPosition(THROAT_CONTRACTED_POSITION);
    //
    // }
    //
    // public void ExpandStatic() {
    //
    //     throatR.setPosition(THROAT_EXPANDED_POSITION);
    //     throatL.setPosition(THROAT_EXPANDED_POSITION);
    //
    // }
    //
    // public void ContractDynamic() {
    //
    //     throatR.setPosition(throatContractedOTF);
    //     throatL.setPosition(throatExpandedOTF);
    //
    // }
    //
    // public void ExtendDynamic() {
    //
    //     throatR.setPosition(throatExpandedOTF);
    //     throatL.setPosition(throatExpandedOTF);
    //
    // }
    //
    // public void throatPos(double position) {
    //
    //     throatR.setPosition(position);
    //     throatL.setPosition(position);
    //
    // }
    //
    // public void incThroatPos(double increment) {
    //
    //     throatContractedOTF += increment;
    //     throatExpandedOTF += increment;
    //
    // }

}
