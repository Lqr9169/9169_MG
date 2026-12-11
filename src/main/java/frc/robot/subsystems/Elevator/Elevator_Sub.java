package frc.robot.subsystems.Elevator;


import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;


public class Elevator_Sub extends SubsystemBase{

    public final SparkMax Elevator_SPKE;
    public final SparkMax Elevator_SPKD;

    private RelativeEncoder Elevator_encoder; 

    private PIDController pid;

    private double setpoint = Constants.Elev_Default;

    private SlewRateLimiter ramp;

    public static DigitalInput LimitSwitch;

    public Elevator_Sub(){

        Elevator_SPKE = new SparkMax(ElevatorConstants.Elev_ME, MotorType.kBrushless);
        Elevator_SPKD = new SparkMax(ElevatorConstants.Elev_MD, MotorType.kBrushless);

        Elevator_encoder = Elevator_SPKE.getEncoder();

        pid = new PIDController(0.039, 0, 0);

        ramp = new SlewRateLimiter(3);

        LimitSwitch = new DigitalInput(1);
    }

    /** Leitura do encoder do elevador em rotações do motor (negativo = subindo). */
    public double getPosicao() {
        return Elevator_encoder.getPosition();
    }

    public void getSetpoint(double setpoint){

        this.setpoint = setpoint;
    }

    @Override
    public void periodic() {

        boolean signal = LimitSwitch.get();

        if (signal == false) {

            Elevator_encoder.setPosition(0);
            setpoint = Constants.Elev_Default;
        }

        double Elevator_position = Elevator_encoder.getPosition();

        double output = pid.calculate(Elevator_position, setpoint);
        output = MathUtil.clamp(output, -0.7, 0.7);
        output = ramp.calculate(output);
        
        Elevator_SPKE.set(output);

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putBoolean("Robot/Elevator/LimitSwitch", signal);
        Logger.recordOutput("Robot/Elevator/LimitSwitch", signal);
        SmartDashboard.putNumber("Robot/Elevator/Position", Elevator_position);
        Logger.recordOutput("Robot/Elevator/Position", Elevator_position);
    }
}
