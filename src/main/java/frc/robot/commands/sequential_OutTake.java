package frc.robot.commands;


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
    
    public sequential_OutTake(Pivot_Sub PivotSub, double setpointMA, double setpointMR, In_Out_Sub In_Out_Sub, double velo, Incliner_Sub InclinerSub, double InclinerSet, Elevator_Sub ElevatorSub, double ElevatorSet){
        Trigger rb = RobotContainer.joystick.button(Constants.Right_Bumper);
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
