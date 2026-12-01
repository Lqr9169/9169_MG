package frc.robot.subsystems;

import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkLowLevel.MotorType;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.RobotContainer;

public class Elevator_Sub extends SubsystemBase{
public static SparkMax Elevator_SPKE;
public static SparkMax Elevator_SPKD;
PIDController pid;
double setpoint = Constants.Elev_Default;
SlewRateLimiter ramp;
public static DigitalInput fim_De_Curso;
    public Elevator_Sub(){
        Elevator_SPKE = new SparkMax(Constants.Elev_ME, MotorType.kBrushless);
        Elevator_SPKD = new SparkMax(Constants.Elev_MD, MotorType.kBrushless);
        pid = new PIDController(0.039, 0, 0);
        ramp = new SlewRateLimiter(3);
        fim_De_Curso = new DigitalInput(1);
        
    }

    public void getSetpoint(double setpoint){
        this.setpoint = setpoint;
    }

    @Override
    public void periodic() {

        /*if (RobotContainer.joystick.start().getAsBoolean() && RobotContainer.joystick.leftBumper().getAsBoolean() == true) {

            setpoint = setpoint + 1;
        }

        else if (RobotContainer.joystick.back().getAsBoolean() && RobotContainer.joystick.leftBumper().getAsBoolean() == true) {

           setpoint = setpoint - 1;
        }*/

        if (fim_De_Curso.get() == false) {
            Elevator_SPKE.getEncoder().setPosition(0);
            setpoint = Constants.Elev_Default;
        }

        double encoder = Elevator_SPKE.getEncoder().getPosition();
        pid.setSetpoint(setpoint);
        double calculoPID = pid.calculate(encoder);
        double calculoRamp = ramp.calculate(calculoPID);
        double position = MathUtil.clamp(calculoRamp, -0.8, 0.8);
        Elevator_SPKE.set(position);
    }
    
}
