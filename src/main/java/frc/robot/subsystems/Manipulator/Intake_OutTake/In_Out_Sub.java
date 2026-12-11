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

    /** Corrente do motor do rolo, em ampères. Sobe quando a peça entra e trava o rolo. */
    public double corrente;

    public In_Out_Sub(){

        Manipulator_SPK = new SparkMax(In_Out_Constants.Intake_Motor, MotorType.kBrushless);

        encoder = Manipulator_SPK.getEncoder();
    }

    public void In_Out_VOID(double velo_In_Out){

        Manipulator_SPK.set(velo_In_Out);
    }

    public void Metodoverica(){

        Manipulator_SPK.stopMotor();
    }

    @Override
    public void periodic() {
        
        double In_Out_position = encoder.getPosition();
        corrente = Manipulator_SPK.getOutputCurrent();

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber("Robot/In_Out/Position", In_Out_position);
        Logger.recordOutput("Robot/In_Out/Position", In_Out_position);
        SmartDashboard.putNumber("Robot/In_Out/Corrente", corrente);
        Logger.recordOutput("Robot/In_Out/Corrente", corrente);
    }
}
