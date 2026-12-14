package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;
import frc.robot.Constants;


public class Absolute0 extends SequentialCommandGroup{

    public Absolute0(Elevator_Sub ElevatorSub, Incliner_Sub InclinerSub, Pivot_Sub PivotSub, In_Out_Sub In_Out_Sub) {
    
        addCommands(
            new ParallelCommandGroup(
                new Elevator_CMD(ElevatorSub, Constants.Elev_Default),
                new Rotation_CMD(PivotSub, Constants.Rot0),
                // Reset: esquece a peça e para o rolo.
                new InstantCommand(In_Out_Sub::limparPeca, In_Out_Sub)
            ),
            new ParallelCommandGroup(
                new Angle_CMD(InclinerSub, Constants.Ang_Default),
                new Tilt_CMD(PivotSub, Constants.Inc_Default)
            )   
        );
    }
}
