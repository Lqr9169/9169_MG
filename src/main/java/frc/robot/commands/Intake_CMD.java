package frc.robot.commands;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;


public class Intake_CMD extends Command {

  private final In_Out_Sub In_Out_Sub;

  private double velo_In;

  private Timer time;
  
  public Intake_CMD(In_Out_Sub In_Out_Sub, double velo_In) {

    this.In_Out_Sub = In_Out_Sub;

    this.velo_In = velo_In;

    time = new Timer();
    
    addRequirements(In_Out_Sub);
  }

  @Override
  public void initialize() {

    time.stop();
    time.reset();

    In_Out_Sub.In_Out_VOID(velo_In);

    time.start();
  }

  @Override
  public void execute() {}
    
  @Override
  public void end(boolean interrupted) {

    In_Out_Sub.Metodoverica();

    time.stop();
  }

  @Override
  public boolean isFinished() {
    return In_Out_Sub.corrente >= 26 && time.get() > 0.1;
  }
}
