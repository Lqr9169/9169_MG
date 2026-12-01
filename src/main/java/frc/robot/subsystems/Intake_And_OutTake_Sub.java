package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;

public class Intake_And_OutTake_Sub extends SubsystemBase{
    public static SparkMax Manipulator_SPK;
    double velo;
    SlewRateLimiter rampa;
    public Intake_And_OutTake_Sub(){
        Manipulator_SPK = new SparkMax(Constants.Intake_Motor, MotorType.kBrushless);
        rampa = new SlewRateLimiter(3);
    }

    public void coleta(double velo){
        this.velo = velo;
        Manipulator_SPK.set(velo);

    }

    public void Metodoverica(){
        Manipulator_SPK.set(0.15);
    }

    

}
