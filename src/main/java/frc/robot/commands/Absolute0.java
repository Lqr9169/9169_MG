package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc.robot.subsystems.Angle_Sub;
import frc.robot.subsystems.Elevator_Sub;
import frc.robot.subsystems.Intake_And_OutTake_Sub;
import frc.robot.subsystems.Pivo_Sub;
import frc.robot.Constants;

public class Absolute0 extends SequentialCommandGroup{

    public Absolute0(Elevator_Sub elev, Angle_Sub elevang, Pivo_Sub ManipuloSub, Intake_And_OutTake_Sub manipulador){
    
        addCommands(
            new ParallelCommandGroup(
                new Elevator_CMD(elev, Constants.Elev_Default),
                new Rotation_CMD(ManipuloSub, Constants.Rot0),
                new OutTake_CMD(manipulador, 0)
            ),
            new ParallelCommandGroup(
                new Angle_CMD(elevang, Constants.Ang_Default),
                new Incline_CMD(ManipuloSub, Constants.Inc_Default)
            )
            
        );
}
}
