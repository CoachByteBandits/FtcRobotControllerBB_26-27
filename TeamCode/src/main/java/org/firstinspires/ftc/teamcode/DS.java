
package org.firstinspires.ftc;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;



@Config
@TeleOp
public class DS extends OpMode {

    DcMotorEx shooter;

    Telemetry dashboardTelemetry;


    public static int ARM_HOME = 0;
    public static int ARM_EXTENDED = 1800;

    public static double ARM_POWER = 0.7;
    public static double CLIMB_POWER = 1.0;
    public static double HOLD_POWER = 0.2;

    int climbHoldPosition = 0;


    static final double TICKS_PER_REV = 28.0;//This is the motor ticks, not after counting the 19.2.1 gearbox in which it will be 537.6
    static final double MOTOR_TORQUE_CONSTANT = 0.0157;

    boolean armExtended = false;

    boolean climbing = false;
    boolean holding = false;


    @Override
    public void init() {

        shooter = hardwareMap.get(DcMotorEx.class,"armMotor");


        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        dashboardTelemetry = FtcDashboard.getInstance().getTelemetry();

        shooter.setPower(1);


        telemetry.addLine("Robot Ready");
        telemetry.update();
    }


    @Override
    public void loop() {





        double armCurrent = armMotor.getCurrent(CurrentUnit.AMPS);
        double climbCurrent = climbMotor.getCurrent(CurrentUnit.AMPS);

        double armRPM = (armMotor.getVelocity() / TICKS_PER_REV) * 60;
        double climbRPM = (climbMotor.getVelocity() / TICKS_PER_REV) * 60;

        double armTorque = armCurrent * MOTOR_TORQUE_CONSTANT;
        double climbTorque = climbCurrent * MOTOR_TORQUE_CONSTANT;


        dashboardTelemetry.addData("D-RPM for Climber Motor", climbRPM);

        dashboardTelemetry.addData("D-RPM for Arm Motor", armRPM);

        dashboardTelemetry.addData("D-Estimates Torque for armMotor", "%.3f", armTorque);

        dashboardTelemetry.addData("D-Estimated Torque for climbMotor", "%.3f", climbTorque);

        telemetry.addData("climb RPM", "%.1f", climbRPM);
        telemetry.addData("Climber Torque", "%.5f", climbTorque);
        telemetry.addData("Arm Torque", "%.5f", armTorque);
        telemetry.addData("Arm Current", "%.3f", armCurrent);


        telemetry.addData("Arm Position", shooter.getCurrentPosition());

        telemetry.addData("Arm Target", shooter.getTargetPosition());

        telemetry.addData("Arm Extended", armExtended);



        telemetry.addData("Climbing", climbing);

        telemetry.addData("Holding", holding);

        telemetry.addData("Arm Current Position", armMotor.getCurrentPosition());
        telemetry.addData("Climb Current Position", climbMotor.getCurrentPosition());

        dashboardTelemetry.update();

        telemetry.update();
    }
}