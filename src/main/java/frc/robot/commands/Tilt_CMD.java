package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class Tilt_CMD extends Command {

  private final Pivot_Sub PivotSub;

  private double setpoint;
  private double erro;

  public Tilt_CMD(Pivot_Sub PivotSub, double graus) {

    this.PivotSub = PivotSub;

    setpoint = graus;
  
    addRequirements(PivotSub);
  }

  @Override
  public void initialize() {
    
    PivotSub.setInclinacao(setpoint);
  }

  @Override
  public void execute() {
      
    erro = setpoint - PivotSub.incAtual; 
  }

  @Override
  public void end(boolean interrupted) {}

  @Override
  public boolean isFinished() {

    return Math.abs(erro) <= 3;
  }
}
