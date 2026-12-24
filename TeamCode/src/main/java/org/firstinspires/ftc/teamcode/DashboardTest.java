
package org.firstinspires.ftc.teamcode;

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
public class DashboardTest extends OpMode {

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





        telemetry.addLine("Robot Ready");
        telemetry.update();
    }


    @Override
    public void loop() {


        double shooterCurrent = shooter.getCurrent(CurrentUnit.AMPS);

        double shooterRPM = (shooter.getVelocity() / TICKS_PER_REV) * 60;

        double climbTorque = shooterCurrent * MOTOR_TORQUE_CONSTANT;


        dashboardTelemetry.addData("D-RPM for Climber Motor", shooterRPM);



        dashboardTelemetry.update();

        telemetry.update();
    }
}