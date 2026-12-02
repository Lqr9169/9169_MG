package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Incliner.Incliner_Sub;


public class Angle_CMD extends Command {

  private final Incliner_Sub InclinerSub;

  private double graus;
  private double erro;

  public Angle_CMD(Incliner_Sub InclinerSub, double graus) {

    this.InclinerSub = InclinerSub;

    this.graus = graus;

    addRequirements(InclinerSub);
  }

  @Override
  public void initialize() {

    InclinerSub.getSetpoint(graus);
  }

  @Override
  public void execute() {

    erro = graus - InclinerSub.Angle;
  }

  @Override
  public void end(boolean interrupted) {

    System.out.println("Incliner");
  }

  @Override
  public boolean isFinished() {
    
    return Math.abs(erro) < 2.0;
  }
}
