package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator_Sub;


public class Elevator_CMD extends Command {

  private final Elevator_Sub ElevatorSub;

  private double setpoint;

  public Elevator_CMD(Elevator_Sub ElevatorSub, double setpoint) {

    this.ElevatorSub = ElevatorSub;

    this.setpoint = setpoint;

    addRequirements(ElevatorSub);
  }

  @Override
  public void initialize() {

    ElevatorSub.setObjetivo(setpoint);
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
