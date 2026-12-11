package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.Constants;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class sequential_outTake_Auto extends SequentialCommandGroup{
    
    public sequential_outTake_Auto(Pivot_Sub PivotSub, double setpointMA, double setpointMR, In_Out_Sub In_Out_Sub, double velo_Out, Incliner_Sub Incliner, double InclinerSet, Elevator_Sub ElevatorSub, double ElevatorSet){
        addCommands(
            new ParallelCommandGroup(
                new Angle_CMD(Incliner, InclinerSet).withTimeout(1),
                new Rotation_CMD(PivotSub, setpointMR)).withTimeout(0.5),
            new Tilt_CMD(PivotSub, setpointMA).withTimeout(0.5),
            // 1,0 s: com o perfil do elevador em 40 rot/s, ir até a Matriz 3 leva ~0,8 s (0,5 cortava)
            new Elevator_CMD(ElevatorSub, ElevatorSet).withTimeout(1.0),
            new OutTake_CMD(In_Out_Sub, velo_Out).withTimeout(0.5),
            new Elevator_CMD(ElevatorSub, Constants.Elev_Default).withTimeout(1.0),
            new ParallelCommandGroup(
                new Angle_CMD(Incliner, Constants.Ang_Default).withTimeout(1),
                new Tilt_CMD(PivotSub, Constants.Inc_Default).withTimeout(0.5)
            )      
        );    
    }
}
