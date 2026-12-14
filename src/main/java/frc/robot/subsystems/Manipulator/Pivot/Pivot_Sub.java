package frc.robot.subsystems.Manipulator.Pivot;


import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.RobotContainer;


public class Pivot_Sub extends SubsystemBase{

    public final SparkMax Pivot1;
    public final SparkMax Pivot2;

    public RelativeEncoder Pivot_encoderA, Pivot_encoderB;
    public double Angle_A, Angle_B;

    public double alvoRot = 0.0, alvoInc = 0.0;
    public double rotAtual, incAtual;
    
    private PIDController pidRot, pidInc;
    private double Kp1 = 0.0015, Kp2 = 0.0015;

    private SlewRateLimiter rampA, rampB;

    private double speed = 0.5;

    public Pivot_Sub() {
    
        Pivot1 = new SparkMax(PivotConstants.Inc_Up, MotorType.kBrushless);
        Pivot2 = new SparkMax(PivotConstants.Inc_Down, MotorType.kBrushless);

        Pivot_encoderA = Pivot1.getEncoder();
        Pivot_encoderB = Pivot2.getEncoder();

        rampA = new SlewRateLimiter(3);
        rampB = new SlewRateLimiter(3);
    }

    public void setRotacao(double graus) {

        speed = 0.5;
        Kp1 = 0.0015;
        Kp2 = 0.0015;
        alvoRot = graus;
    }
    public void setInclinacao(double graus) {

        speed = 0.2;
        Kp1 = 0.0025;
        Kp2 = 0.0025;
        alvoInc = graus;
    }

    @Override
    public void periodic() {

        pidRot = new PIDController(Kp1, 0.0, 0);
        pidInc = new PIDController(Kp2, 0.0, 0);

        //Motor 1
            double Pivot_position1 = Pivot_encoderA.getPosition();
        
            Angle_A = 
                (Pivot_position1/PivotConstants.PivotGearBoxA) * 360;


        //Motor 2
            double Pivot_position2 = Pivot_encoderB.getPosition();

            Angle_B = 
                (Pivot_position2/PivotConstants.PivotGearBoxB) * 360;


        rotAtual = (Angle_A + Angle_B) / 2.0;
        incAtual = (Angle_B - Angle_A) / 2.0;

        if (RobotContainer.joystick.getLeftTriggerAxis() > 0.05 && RobotContainer.joystick.leftBumper().getAsBoolean() == false) {

            alvoInc = alvoInc + 1;
        }

        else if (RobotContainer.joystick.getRightTriggerAxis() > 0.05 && RobotContainer.joystick.leftBumper().getAsBoolean() == false) {

           alvoInc = alvoInc - 1;
        }

        double outputRot = pidRot.calculate(rotAtual, alvoRot);
        double outputInc = pidInc.calculate(incAtual, alvoInc);

        double outputA = outputRot - outputInc;
        double outputB = outputRot + outputInc;

        outputA = MathUtil.clamp(outputA, -speed, speed);
        outputB = MathUtil.clamp(outputB, -speed, speed);

        outputA = rampA.calculate(outputA);
        outputB = rampB.calculate(outputB);

        Pivot1.set(outputA);
        Pivot2.set(outputB);
        

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber(
            "Robot/Pivot/EncoderA", Pivot_position1
        );
        Logger.recordOutput("Robot/Pivot/EncoderA", Pivot_position1);

        SmartDashboard.putNumber(
            "Robot/Pivot/EncoderB", Pivot_position2
        );
        Logger.recordOutput("Robot/Pivot/EncoderB", Pivot_position2);

        SmartDashboard.putNumber(
            "Robot/Pivot/Angle_A", Angle_A
        );
        Logger.recordOutput("Robot/Pivot/Angle_A", Angle_A);

        SmartDashboard.putNumber(
            "Robot/Pivot/Angle_B", Angle_B
        );
        Logger.recordOutput("Robot/Pivot/Angle_B", Angle_B);

        SmartDashboard.putNumber(
            "Robot/Pivot/RotacaoAtual", rotAtual
        );
        Logger.recordOutput("Robot/Pivot/RotacaoAtual", rotAtual);

        SmartDashboard.putNumber(
            "Robot/Pivot/InclinacaoAtual", incAtual
        );
        Logger.recordOutput("Robot/Pivot/InclinacaoAtual", incAtual);

        SmartDashboard.putNumber(
            "Robot/Pivot/OutputRotacao", outputRot
        );
        Logger.recordOutput("Robot/Pivot/OutputRotacao", outputRot);

        SmartDashboard.putNumber(
            "Robot/Pivot/OutputInclinacao", outputInc
        );
        Logger.recordOutput("Robot/Pivot/OutputInclinacao", outputInc);

        SmartDashboard.putNumber(
            "Robot/Pivot/OutputA", outputA
        );
        Logger.recordOutput("Robot/Pivot/OutputA", outputA);

        SmartDashboard.putNumber(
            "Robot/Pivot/OutputB", outputB
        );
        Logger.recordOutput("Robot/Pivot/OutputB", outputB);
    }
}
