package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.Constants;
import frc.robot.RobotContainer;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class sequential_OutTake extends SequentialCommandGroup{
    
    public sequential_OutTake(Pivot_Sub PivotSub, double setpointMA, double setpointMR, In_Out_Sub In_Out_Sub, double velo, Incliner_Sub InclinerSub, double InclinerSet, Elevator_Sub ElevatorSub, double ElevatorSet){
        addCommands(
            new ParallelCommandGroup(
                new Angle_CMD(InclinerSub, InclinerSet),
                new Rotation_CMD(PivotSub, setpointMR).withTimeout(1)
                ),

            new ParallelCommandGroup(
                new Elevator_CMD(ElevatorSub, ElevatorSet),
                new Tilt_CMD(PivotSub, setpointMA).withTimeout(1)
                ),    
            
            
            new WaitUntilCommand(RobotContainer.joystick.button(Constants.Right_Bumper)),
            new OutTake_CMD(In_Out_Sub, velo),
            new WaitUntilCommand(RobotContainer.joystick.button(Constants.Right_Bumper)),
            new Elevator_CMD(ElevatorSub, Constants.Elev_Default),
            new ParallelCommandGroup(
                new Angle_CMD(InclinerSub, Constants.Ang_Default),
                new Tilt_CMD(PivotSub, Constants.Inc_Default).withTimeout(1)
                ),
            new Rotation_CMD(PivotSub, Constants.Rot0)  
        );
    }
}
