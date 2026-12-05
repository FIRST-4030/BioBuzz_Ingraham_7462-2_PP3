package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class BiobuzzShooter {
    // TODO SHOULD HAVE ONLY 1 SHOOTER CLASS
    // TODO THIS CLASS COULD OVERRIDE SHOOTER CLASS AND ADD SERVOS

    DcMotorEx nectarMotor;
    DcMotorEx pollenMotor;

    Servo nectarServo;
    Servo pollenServo;

    private static final double GEAR_RATIO = 1;
    private static final double TICKS_REV = 28;
    private static final double errorMargin = 0.02;

    private double Kvelo = -0.000252; // power multiplier for rotations per second
    private double Kp = -0.00244; // FeedBack term is Kp (proportional term)
    private double veloPower = 0;
    private double veloError;

    public double targetVelocity = 0;
    public double SHOOTER_CLOSE_SPEED = -1400;
    public double SHOOTER_FAR_SPEED = -1800;

    private boolean reachedReadyToShoot = false;
    public boolean manualReadyToShoot = false;

    public BiobuzzShooter(HardwareMap hardwareMap, Limelight limelight) {

        nectarMotor = (DcMotorEx) hardwareMap.get(DcMotor.class, "nectarShooter");
        nectarMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectarMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // WITH OUT!
        nectarMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        nectarServo = hardwareMap.get(Servo.class, "nectarServo");

        pollenMotor = (DcMotorEx) hardwareMap.get(DcMotor.class, "pollenShooter");
        pollenMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollenMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);  // WITH OUT!
        pollenMotor.setDirection(DcMotor.Direction.FORWARD);

        pollenServo = hardwareMap.get(Servo.class, "pollenServo");
    }

    public void overridePower() {
        double currentVelocity = getVelocity();
        veloError = targetVelocity - currentVelocity;
        // CONTROLLER:  feedfoward = Kvelo + feedback = Kpos
        veloPower = veloError * Kp;
        double setPower = targetVelocity * Kvelo + veloPower;
        nectarMotor.setPower(setPower);
        pollenMotor.setPower(setPower);
    }

    public void setShooterServos(boolean open) {
        if (open) {
            nectarServo.setPosition(0.4);
            pollenServo.setPosition(0.55);
        } else {
            nectarServo.setPosition(0.95);
            pollenServo.setPosition(0.05);
        }
    }

    public void setPower(double power) {
        pollenMotor.setPower(power);
        nectarMotor.setPower(power);
    }

    public void resetTargetVelocity() {
        targetVelocity = 0;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public void setTargetVelocity(double velocity) {
        this.targetVelocity = velocity;
    }

    public double getPower() {
        return nectarMotor.getPower();
    }

    public double getVelocity() {
        return (nectarMotor.getVelocity() / TICKS_REV) * 60 * GEAR_RATIO;
    }

    public boolean atSpeed() {
        return  ((1 - errorMargin) * targetVelocity) > this.getVelocity() &&
                this.getVelocity() > (1 + errorMargin) * targetVelocity;
    }

    public double[] getSpeedMargin() {
        return new double[] {((1 - errorMargin) * targetVelocity), (1 + errorMargin) * targetVelocity};
    }

    public int getTicks() {
        return nectarMotor.getCurrentPosition();
    }
}
