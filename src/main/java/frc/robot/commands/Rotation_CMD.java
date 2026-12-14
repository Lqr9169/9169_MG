package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class Rotation_CMD extends Command {

  private final Pivot_Sub PivotSub;

  private double setpoint;

  public Rotation_CMD(Pivot_Sub PivotSub, double angulo) {

    this.PivotSub = PivotSub;

    setpoint = angulo;
    
    addRequirements(PivotSub);
  }

  @Override
  public void initialize() {

    PivotSub.setRotacao(setpoint);
  }

  @Override
  public void end(boolean interrupted) {
    
  }

  @Override
  public boolean isFinished() {

    return PivotSub.rotacaoNoObjetivo();
  }
}
