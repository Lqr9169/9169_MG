package frc.robot.commands;


import edu.wpi.first.units.measure.MutResistance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Pivo_Sub;



public class Rotation_CMD extends Command {

  private final Pivo_Sub MRsub;
  double setpoint;
  double erro;

  public Rotation_CMD(Pivo_Sub MRsub, double angulo) {
    setpoint = angulo;
    this.MRsub = MRsub;

    addRequirements(MRsub);
  }

  @Override
  public void initialize() {
    MRsub.setRotacao(setpoint);
  }

  @Override
  public void execute() {
      
    erro = setpoint - MRsub.rotAtual;
    
    //if (MRsub.rotAtual <= 35.0) {
    //    
    //  MRsub.setInclinacao(0.0);
    //}
  }

  @Override
  public void end(boolean interrupted) {
    
  }

  @Override
  public boolean isFinished() {

    return Math.abs(erro) < 5;
  }
}
