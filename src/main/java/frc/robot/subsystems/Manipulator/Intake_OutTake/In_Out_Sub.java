package frc.robot.subsystems.Manipulator.Intake_OutTake;


import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;


public class In_Out_Sub extends SubsystemBase{

    public final SparkMax Manipulator_SPK;

    private RelativeEncoder encoder;

    public double volts;

    public In_Out_Sub(){

        Manipulator_SPK = new SparkMax(In_Out_Constants.Intake_Motor, MotorType.kBrushless);

        encoder = Manipulator_SPK.getEncoder();
    }

    public void In_Out_VOID(double velo_In_Out){

        Manipulator_SPK.set(velo_In_Out);
    }

    public void Metodoverica(){

        Manipulator_SPK.set(In_Out_Constants.Speed_Intake2);
    }

    @Override
    public void periodic() {
        
        double In_Out_position = encoder.getPosition();
        volts = Manipulator_SPK.getOutputCurrent();

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber("Robot/In_Out/Position", In_Out_position);
        Logger.recordOutput("Robot/In_Out/Position", In_Out_position);
        SmartDashboard.putNumber("Robot/In_Out/Volts", volts);
        Logger.recordOutput("Robot/In_Out/Volts", volts);
    }
}
