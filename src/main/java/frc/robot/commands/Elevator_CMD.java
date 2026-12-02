package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator_Sub;


public class Elevator_CMD extends Command {

  private final Elevator_Sub ElevatorSub;

  private double setpoint;
  private double erro;

  public Elevator_CMD(Elevator_Sub ElevatorSub, double setpoint) {

    this.ElevatorSub = ElevatorSub;

    this.setpoint = setpoint;

    addRequirements(ElevatorSub);
  }

  @Override
  public void initialize() {

    ElevatorSub.getSetpoint(setpoint);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    erro = setpoint - ElevatorSub.Elevator_SPKE.getEncoder().getPosition();
  }

  @Override
  public void end(boolean interrupted) {

    System.out.println("Elevator");
  }

  @Override
  public boolean isFinished() {
    
    return Math.abs(erro) <= 0.5;
  }
}
