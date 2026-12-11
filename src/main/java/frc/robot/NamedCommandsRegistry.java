package frc.robot;

import com.pathplanner.lib.auto.NamedCommands;

import frc.robot.commands.Intake_CMD;
import frc.robot.commands.sequential_Intake;
import frc.robot.commands.sequential_outTake_Auto;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;

public class NamedCommandsRegistry {
    
    public final Pivot_Sub PivotSub;
    public final In_Out_Sub In_Out_Sub;
    public final Elevator_Sub ElevatorSub;
    public final Incliner_Sub InclinerSub;

    public NamedCommandsRegistry
    (
        Pivot_Sub PivotSub, 
        In_Out_Sub In_Out_Sub, 
        Elevator_Sub ElevatorSub,
        Incliner_Sub InclinerSub
    ) 
    {

        this.PivotSub = PivotSub;
        this.In_Out_Sub = In_Out_Sub;
        this.ElevatorSub = ElevatorSub;
        this.InclinerSub = InclinerSub;
    }

    public void registerAllAutoCommands() {

        this.Points_Out();
        this.Collects_and_Holds();
    }

    private void Points_Out() {

        NamedCommands.registerCommand("pontuaT",
            new sequential_outTake_Auto(
                PivotSub, Constants.Inc_Default, Constants.Rot0,
                In_Out_Sub, In_Out_Constants.Tensao_OuttakeT,
                InclinerSub, Constants.Ang_Tower2,
                ElevatorSub, Constants.Elev_Default
            )
        );

        NamedCommands.registerCommand("pontuaM",
            new sequential_outTake_Auto(
                PivotSub, Constants.Inc_Mat2, Constants.Rot180,
                In_Out_Sub, In_Out_Constants.Tensao_Outtake,
                InclinerSub, Constants.Ang_Mat2,
                ElevatorSub, Constants.Elev_Default
            )
        );
    }

    private void Collects_and_Holds() {

        // Até a peça com tempo limite (sem botão no autônomo), depois volta ao transporte.
        NamedCommands.registerCommand("coleta",
            sequential_Intake.coletaAutonomo(
                PivotSub, Constants.Inc_Intake, Constants.Rot180,
                In_Out_Sub, In_Out_Constants.Tensao_Intake,
                InclinerSub, Constants.Ang_Intake,
                ElevatorSub, Constants.Elev_Default
            )
        );

        NamedCommands.registerCommand("segura",
            new Intake_CMD(
                In_Out_Sub, 
                In_Out_Constants.Tensao_Hold
            ).withTimeout(0.5)
        );
    }
}
