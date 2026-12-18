package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class sequential_OutTake extends SequentialCommandGroup{

    /** Tempo mínimo soltando a peça, mesmo com um toque rápido no RB (o valor antigo). */
    public static final double TEMPO_MIN_SOLTAR_S = 0.2;

    /**
     * RB fora da sequência (EQUIPE 18/12): solta a peça enquanto o RB estiver apertado (no
     * mínimo {@link #TEMPO_MIN_SOLTAR_S}). Antes o RB só funcionava dentro desta sequência, então
     * depois do B voltar com o cubo era preciso escolher uma posição antes de disparar.
     *
     * <p>Só dispara se o intake estiver livre (só com o comando de segurar). Dentro da sequência
     * ou da coleta o intake está ocupado e o RB continua sendo da sequência; o disparo avulso não
     * pede o intake nessa hora, então não cancela nada.
     */
    public static void ligarDisparoAvulso(Trigger rb, In_Out_Sub intake, double volts) {
        Command disparo = Commands.startEnd(() -> intake.soltar(volts), intake::parar, intake)
            .raceWith(Commands.waitSeconds(TEMPO_MIN_SOLTAR_S).andThen(Commands.waitUntil(() -> !rb.getAsBoolean())))
            .withName("DisparoRB");
        rb.onTrue(Commands.runOnce(() -> {
            Command atual = intake.getCurrentCommand();
            if (atual == null || atual == intake.getDefaultCommand()) {
                CommandScheduler.getInstance().schedule(disparo);
            }
        }).withName("DisparoRB?"));
    }
    
    public sequential_OutTake(Pivot_Sub PivotSub, double setpointMA, double setpointMR, In_Out_Sub In_Out_Sub, double velo, Incliner_Sub InclinerSub, double InclinerSet, Elevator_Sub ElevatorSub, double ElevatorSet){
        Trigger rb = RobotContainer.joystick.rightBumper();
        addCommands(
            new ParallelCommandGroup(
                new Angle_CMD(InclinerSub, InclinerSet),
                new Rotation_CMD(PivotSub, setpointMR).withTimeout(1),
                new Elevator_CMD(ElevatorSub, ElevatorSet)
                ),

            
                new Tilt_CMD(PivotSub, setpointMA).withTimeout(1),
                   
            
            
            // 1º RB: solta a peça ENQUANTO o RB estiver apertado (no mínimo 0,2 s). Antes eram só
            // 0,2 s; quando a peça não saía, o piloto apertava o Start, que também usa o intake e
            // CANCELAVA esta sequência inteira (o 2º RB não fechava mais; logs de 14/12).
            new WaitUntilCommand(rb),
            Commands.startEnd(() -> In_Out_Sub.soltar(velo), In_Out_Sub::parar, In_Out_Sub)
                .raceWith(Commands.waitSeconds(TEMPO_MIN_SOLTAR_S).andThen(Commands.waitUntil(() -> !rb.getAsBoolean()))),
            // 2º RB: um aperto NOVO (o RB já foi solto acima) fecha o robô.
            new WaitUntilCommand(rb),
            new Elevator_CMD(ElevatorSub, Constants.Elev_Default),
            new ParallelCommandGroup(
                new Angle_CMD(InclinerSub, Constants.Ang_Default),
                new Tilt_CMD(PivotSub, Constants.Inc_Default).withTimeout(1)
                ),
            new Rotation_CMD(PivotSub, Constants.Rot0)  
        );
    }
}
