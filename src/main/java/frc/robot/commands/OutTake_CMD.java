package frc.robot.commands;


import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;


/** Liga o rolo ao contrário (em volts) por 0,2 s: a peça sai e deixa de ser "tem peça". */
public class OutTake_CMD extends Command {

  private final In_Out_Sub In_Out_Sub;

  private final double volts;

  private Timer time;
  
  public OutTake_CMD(In_Out_Sub In_Out_Sub, double volts) {

    this.In_Out_Sub = In_Out_Sub;

    this.volts = volts;

    time = new Timer();

    addRequirements(In_Out_Sub);
  }

  @Override
  public void initialize() {

    time.stop();
    time.reset();

    In_Out_Sub.soltar(volts);

    time.start();
  }

  @Override
  public void execute() {}
    
  @Override
  public void end(boolean interrupted) {

    In_Out_Sub.parar();

    time.stop();
  }

  @Override
  public boolean isFinished() {

    return time.get() > 0.2;
  }
}
