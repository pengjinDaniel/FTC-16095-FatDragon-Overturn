package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Config
public class ShooterConstants {
    public static String leftShooterName = "leftShooterMotor";
    public static String rightShooterName = "rightShooterMotor";

    public static DcMotorSimple.Direction leftShooterDirection =
            DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction rightShooterDirection =
            DcMotorSimple.Direction.FORWARD;

    public static double idlePower = 0.55;
    public static double maxPower = 1;
    public static double targetVelocity = 1700.0;
    public static String pitchServoName = "pitchServo";
    public static double pitchMinPosition = 0.2;
    public static double pitchMaxPosition = 1.0;
    public static double pitchStartPosition = 0.5;
    public static double pitchSettleTimeSeconds = 0.2;
    public static double pitchChangeResetThreshold = 0.005;
    public static double[][] nearShotPoints = {
            {57.7, 1590, 0.56},
            {75.0, 1610, 0.46},
            {95.8, 1640, 0.41},
            {113.5, 1650, 0.36},
            {121.3, 1670, 0.3}
    };

    public static double[][] farShotPoints = {
            {130.9, 1740, 0.33},
            {152.1, 1760, 0.26},
            {163.0, 1770, 0.24},
            {183.4, 1790, 0.22},
            {215.7, 1910, 0.2}
    };
    public static boolean velocityControlCalibrated = true;
    public static double kP = 0.004;
    public static double kI = 0.08; // 0.04
    public static double kD = 0.0;
    public static double kF = 0.00044908; //42408
    public static double readyEnterTolerance = 0.02;
    public static double readyExitTolerance = 0.025;
    public static double readyStableTimeSeconds = 0.05;
    public static double targetChangeResetThreshold = 30.0;

    private ShooterConstants() {
    }
}
