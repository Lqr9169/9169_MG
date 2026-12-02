package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Constants;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class sequential_Intake extends SequentialCommandGroup{
    
    public sequential_Intake(Pivot_Sub PivotSub, double setpointMA, double setpointMR, In_Out_Sub In_Out_Sub, double velo_In, Incliner_Sub InclinerSub, double InclinerSet, Elevator_Sub Elevator, double SetElevator){
        addCommands(
            new Elevator_CMD(Elevator, SetElevator),
            new ParallelCommandGroup(
                new Rotation_CMD(PivotSub, setpointMR).withTimeout(0.5),
                new Angle_CMD(InclinerSub, InclinerSet)
            ),
            new ParallelDeadlineGroup(
                new Intake_CMD(In_Out_Sub, velo_In),
                new Tilt_CMD(PivotSub, setpointMA)
            ),
            new Tilt_CMD(PivotSub, setpointMA).withTimeout(0.5),
            new Intake_CMD(In_Out_Sub, velo_In),
            new WaitCommand(0.2),
            new ParallelCommandGroup(
                new Angle_CMD(InclinerSub, Constants.Ang_Default),
                new Tilt_CMD(PivotSub, Constants.Inc_Default).withTimeout(0.5)
            ),
            new Rotation_CMD(PivotSub, Constants.Rot0).withTimeout(0.5) 
        );
    }  
}
