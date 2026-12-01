package frc.robot.commands;


import edu.wpi.first.units.measure.MutResistance;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Pivo_Sub;


public class Incline_CMD extends Command {

  private final Pivo_Sub MRsub;
  double setpoint;
  double erro;

  public Incline_CMD(Pivo_Sub MRsub, double graus) {
    setpoint = graus;
    this.MRsub = MRsub;

    addRequirements(MRsub);
  }

  @Override
  public void initialize() {
    MRsub.setInclinacao(setpoint);
  }

  @Override
  public void execute() {
      
    erro = setpoint - MRsub.incAtual;
    
    //if (MRsub.incAtual >= 140.0) {
    //    
    //  MRsub.setRotacao(180.0);
    //}
    
  }

  @Override
  public void end(boolean interrupted) {
    
  }

  @Override
  public boolean isFinished() {

    return Math.abs(erro) <= 3;
  }
}
