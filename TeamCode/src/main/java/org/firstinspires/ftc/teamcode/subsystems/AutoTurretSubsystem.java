package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;


public class AutoTurretSubsystem {
    private DcMotor turret;

    private double kP = 0.0001;
    private double kD = 0.00;
    private double goalX = 0;
    private double lastError = 0;
    private double angleTolerance = 0.2;
    private final double MAX_POWER = 0.7;
    private double power = 0;
    private final ElapsedTime timer = new ElapsedTime();

    //private int[] cellTagIds = {38, 39, 40, 41};

    public void init(HardwareMap hardwareMap){
        turret = hardwareMap.get(DcMotor.class, "turret");
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

    }

    public void setkP(double newKP){
        kP=newKP;
    }

    public double getkP(){
        return kP;
    }

    public void setkD(double newKD){
        kD=newKD;
    }

    public double getkD(){
        return kD;
    }
    public void resetTimer(){
        timer.reset();
    }

    public void update(LLResultTypes.FiducialResult curID){
        double deltaTime = timer.seconds();
        timer.reset();

        if (curID == null){
            turret.setPower(0);
            lastError = 0;
            return;

        }

        //double error = goalX - curID.ftcPose.bearing;
        double error = goalX - (-curID.getTargetXDegrees()); // tx is positive right; FTC bearing is positive left
        double pTerm = error = kP;

        double dTerm = 0;
        if (deltaTime > 0){
            dTerm = ((error-lastError)/deltaTime) * kD;
        }

        if (Math.abs(error)< angleTolerance){
            power = 0;
        }
        else {
            power = Range.clip(pTerm + dTerm, -MAX_POWER, MAX_POWER);
        }

        turret.setPower(power);
        lastError=error;

    }


}
