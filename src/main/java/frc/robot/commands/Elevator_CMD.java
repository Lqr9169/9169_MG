package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator_Sub;


/** Leva o elevador a uma altura em cm (0 = embaixo, positivo = sobe) e termina ao chegar. */
public class Elevator_CMD extends Command {

  private final Elevator_Sub ElevatorSub;

  private double alturaCm;

  public Elevator_CMD(Elevator_Sub ElevatorSub, double alturaCm) {

    this.ElevatorSub = ElevatorSub;

    this.alturaCm = alturaCm;

    addRequirements(ElevatorSub);
  }

  @Override
  public void initialize() {

    ElevatorSub.setAlturaCm(alturaCm);
  }

  @Override
  public void end(boolean interrupted) {

    System.out.println("Elevator");
  }

  @Override
  public boolean isFinished() {
    
    return ElevatorSub.noObjetivo();
  }
}
