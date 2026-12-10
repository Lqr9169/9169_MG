package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Incliner.Incliner_Sub;


public class Angle_CMD extends Command {

  private final Incliner_Sub InclinerSub;

  private double graus;

  public Angle_CMD(Incliner_Sub InclinerSub, double graus) {

    this.InclinerSub = InclinerSub;

    this.graus = graus;

    addRequirements(InclinerSub);
  }

  @Override
  public void initialize() {

    InclinerSub.setObjetivo(graus);
  }

  @Override
  public void end(boolean interrupted) {

    System.out.println("Incliner");
  }

  @Override
  public boolean isFinished() {

    // O subsistema compara com o objetivo já limitado (ex.: pedir 90 vira 80) e só dá
    // "chegou" com o Through Bore funcionando.
    return InclinerSub.noObjetivo();
  }
}
