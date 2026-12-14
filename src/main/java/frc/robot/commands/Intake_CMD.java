package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;


/**
 * Liga o rolo (em volts) até a peça entrar. Quem detecta a peça é o In_Out_Sub
 * (corrente alta por um tempo seguido, depois do pico da partida).
 */
public class Intake_CMD extends Command {

  private final In_Out_Sub In_Out_Sub;

  private final double volts;
  
  public Intake_CMD(In_Out_Sub In_Out_Sub, double volts) {

    this.In_Out_Sub = In_Out_Sub;

    this.volts = volts;
    
    addRequirements(In_Out_Sub);
  }

  @Override
  public void initialize() {

    In_Out_Sub.puxar(volts);
  }

  @Override
  public void execute() {}
    
  @Override
  public void end(boolean interrupted) {

    // Com a peça, não desliga: o rolo já está segurando e o comando padrão continua.
    if (!In_Out_Sub.pegouPeca()) {
      In_Out_Sub.parar();
    }
  }

  @Override
  public boolean isFinished() {
    return In_Out_Sub.pegouPeca();
  }
}
