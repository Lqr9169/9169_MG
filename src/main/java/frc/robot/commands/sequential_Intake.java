package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.Constants;
import frc.robot.subsystems.Angle_Sub;
import frc.robot.subsystems.Elevator_Sub;
import frc.robot.subsystems.Intake_And_OutTake_Sub;
import frc.robot.subsystems.Pivo_Sub;

public class sequential_Intake extends SequentialCommandGroup{
    
    public sequential_Intake(Pivo_Sub manipuloSub, double setpointMA, double setpointMR, Intake_And_OutTake_Sub ManipuloSub, double velo, Angle_Sub elevAng, double elevangSet, Elevator_Sub elev, double SetElev){
        addCommands(
            new Elevator_CMD(elev, SetElev),
            new ParallelCommandGroup(
                new Rotation_CMD(manipuloSub, setpointMR).withTimeout(0.5),
                new Angle_CMD(elevAng, elevangSet)
            ),
            new ParallelDeadlineGroup(
                new Intake_CMD(ManipuloSub, velo),
                new Incline_CMD(manipuloSub, setpointMA)
            ),
            new Incline_CMD(manipuloSub, setpointMA).withTimeout(0.5),
            new Intake_CMD(ManipuloSub, velo),
            new WaitCommand(0.2),
            new ParallelCommandGroup(
                new Angle_CMD(elevAng, Constants.Ang_Default),
                new Incline_CMD(manipuloSub, Constants.Inc_Default).withTimeout(0.5)
            ),
            new Rotation_CMD(manipuloSub, Constants.Rot0).withTimeout(0.5)
            
        );
    }

    
}
