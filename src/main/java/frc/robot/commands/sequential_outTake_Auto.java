package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.ParallelDeadlineGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Angle_Sub;
import frc.robot.subsystems.Elevator_Sub;
import frc.robot.subsystems.Intake_And_OutTake_Sub;
import frc.robot.subsystems.Pivo_Sub;

public class sequential_outTake_Auto extends SequentialCommandGroup{
    
    public sequential_outTake_Auto(Pivo_Sub manipuloSub, double setpointMA, double setpointMR, Intake_And_OutTake_Sub ManipuloSub, double velo, Angle_Sub elevAng, double elevangSet, Elevator_Sub elevSub, double elevSet){
        addCommands(
            new ParallelCommandGroup(
                new Angle_CMD(elevAng, elevangSet).withTimeout(1),
                new Rotation_CMD(manipuloSub, setpointMR)).withTimeout(0.5),
            new Incline_CMD(manipuloSub, setpointMA).withTimeout(0.5),
            new Elevator_CMD(elevSub, elevSet).withTimeout(0.5),
            new OutTake_CMD(ManipuloSub, velo).withTimeout(0.5),
            new Elevator_CMD(elevSub, Constants.Elev_Default).withTimeout(0.5),
            new ParallelCommandGroup(
                new Angle_CMD(elevAng, Constants.Ang_Default).withTimeout(1),
                new Incline_CMD(manipuloSub, Constants.Inc_Default).withTimeout(0.5)
                )
            //new Rotation_CMD(manipuloSub, Constants.Rot180).withTimeout(0.5)
           
                
        );
        
        
    }

    
}
