package org.firstinspires.ftc.teamcode.biobuzz.navigation;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class SwyftTwoWheelOdometry {

    // SWYFT Linear Odometry Module Hardware Specs
    public static final double WHEEL_DIAMETER_MM = 38.0;
    public static final double WHEEL_DIAMETER_IN = WHEEL_DIAMETER_MM / 25.4; // ~1.49606 inches
    public static final double TICKS_PER_REV = 4096.0;
    public static final double INCHES_PER_TICK = (Math.PI * WHEEL_DIAMETER_IN) / TICKS_PER_REV;

    // Robot-Specific Pod Offsets from Center of Rotation (in inches)
    // Adjust signs based on your robot's coordinate frame (Standard FTC: +X forward, +Y left)
    private final double forwardPodLateralOffset; // Y-offset of the forward-tracking pod
    private final double strafePodForwardOffset;  // X-offset of the lateral-tracking pod

    // Direction multipliers (set to -1.0 if an encoder counts backwards when moving +X or +Y)
    private double forwardMultiplier = 1.0;
    private double strafeMultiplier = 1.0;

    private final DcMotorEx forwardEncoder;
    private final DcMotorEx strafeEncoder;
    private final IMU imu;

    // Robot Pose (Field-Centric)
    private double x = 0.0;
    private double y = 0.0;
    private double headingRad = 0.0;

    // Previous Sensor Readings
    private int lastForwardTicks = 0;
    private int lastStrafeTicks = 0;
    private double lastHeadingRad = 0.0;

    public SwyftTwoWheelOdometry(HardwareMap hardwareMap,
                                 String forwardEncoderName,
                                 String strafeEncoderName,
                                 String imuName,
                                 double forwardPodLateralOffsetInches,
                                 double strafePodForwardOffsetInches) {

        this.forwardEncoder = hardwareMap.get(DcMotorEx.class, forwardEncoderName);
        this.strafeEncoder = hardwareMap.get(DcMotorEx.class, strafeEncoderName);
        this.imu = hardwareMap.get(IMU.class, imuName);

        this.forwardPodLateralOffset = forwardPodLateralOffsetInches;
        this.strafePodForwardOffset = strafePodForwardOffsetInches;

        resetEncoders();
    }

    public void setEncoderDirections(boolean reverseForward, boolean reverseStrafe) {
        this.forwardMultiplier = reverseForward ? -1.0 : 1.0;
        this.strafeMultiplier = reverseStrafe ? -1.0 : 1.0;
    }

    public void resetEncoders() {
        lastForwardTicks = forwardEncoder.getCurrentPosition();
        lastStrafeTicks = strafeEncoder.getCurrentPosition();
        lastHeadingRad = getRawImuHeading();
    }

    public void setPose(double startX, double startY, double startHeadingRad) {
        this.x = startX;
        this.y = startY;
        this.headingRad = startHeadingRad;
        resetEncoders();
    }

    public void update() {
        // 1. Read current sensors
        int currentForwardTicks = forwardEncoder.getCurrentPosition();
        int currentStrafeTicks = strafeEncoder.getCurrentPosition();
        double currentHeadingRad = getRawImuHeading();

        // 2. Calculate deltas
        double deltaForwardInches = (currentForwardTicks - lastForwardTicks) * INCHES_PER_TICK * forwardMultiplier;
        double deltaStrafeInches = (currentStrafeTicks - lastStrafeTicks) * INCHES_PER_TICK * strafeMultiplier;
        double deltaTheta = angleWrap(currentHeadingRad - lastHeadingRad);

        // 3. Subtract rotational component caused by pod offsets from robot center
        // Standard FTC coordinate frame: +X is forward, +Y is left, +Theta is counter-clockwise
        double robotDeltaX = deltaForwardInches - (forwardPodLateralOffset * deltaTheta);
        double robotDeltaY = deltaStrafeInches - (strafePodForwardOffset * deltaTheta);

        // 4. Transform robot-centric deltas into field-centric coordinates using midpoint heading
        double avgHeading = headingRad + (deltaTheta / 2.0);
        double cos = Math.cos(avgHeading);
        double sin = Math.sin(avgHeading);

        x += (robotDeltaX * cos) - (robotDeltaY * sin);
        y += (robotDeltaX * sin) + (robotDeltaY * cos);
        headingRad = angleWrap(headingRad + deltaTheta);

        // 5. Store current values for next loop
        lastForwardTicks = currentForwardTicks;
        lastStrafeTicks = currentStrafeTicks;
        lastHeadingRad = currentHeadingRad;
    }

    private double getRawImuHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    private double angleWrap(double radians) {
        while (radians > Math.PI) radians -= 2.0 * Math.PI;
        while (radians < -Math.PI) radians += 2.0 * Math.PI;
        return radians;
    }

    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeadingRadians() { return headingRad; }
    public double getHeadingDegrees() { return Math.toDegrees(headingRad); }
}

