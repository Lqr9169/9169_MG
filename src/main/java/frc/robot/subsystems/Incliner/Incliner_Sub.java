package frc.robot.subsystems.Incliner;


import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DutyCycleEncoder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import org.littletonrobotics.junction.Logger;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;


public class Incliner_Sub extends SubsystemBase{

    public final SparkMax Angle_SPKE;
    public final SparkMax Angle_SPKD;

    public static DutyCycleEncoder encoder;

    private PIDController pid;

    private double setpoint = Constants.Ang_Default;
    public double Angle;

    private SlewRateLimiter ramp;
    
    public Incliner_Sub(){

        Angle_SPKE = new SparkMax(InclinerConstants.Ang_ME, MotorType.kBrushless);
        Angle_SPKD = new SparkMax(InclinerConstants.Ang_MD, MotorType.kBrushless);

        encoder = new DutyCycleEncoder(0, 1.0, 0.729);
        encoder.setInverted(true);

        pid = new PIDController(0.023, 0, 0);
        pid.enableContinuousInput(0, 360);

        ramp = new SlewRateLimiter(4);
    }

    public void getSetpoint(double setpoint){
        this.setpoint = setpoint;
        
    }

    @Override
    public void periodic() {

        Angle = encoder.get() * 360;

        double output = pid.calculate(Angle, setpoint);
        output = MathUtil.clamp(output, -1, 1);
        output = ramp.calculate(output);

        Angle_SPKE.set(output);

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber("Robot/Incliner/Angle", Angle);
        Logger.recordOutput("Robot/Incliner/Angle", Angle);
    }
}
