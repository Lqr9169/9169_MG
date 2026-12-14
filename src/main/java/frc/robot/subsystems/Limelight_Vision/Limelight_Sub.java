package frc.robot.subsystems.Limelight_Vision;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc.robot.LimelightHelpers;

public class Limelight_Sub extends SubsystemBase{
    private final NetworkTable tabela =
        NetworkTableInstance.getDefault().getTable("limelight-tras");
    private final NetworkTableEntry snapshot = tabela.getEntry("snapshot");

    public Command snapshotCommand() {
        return runOnce(() -> snapshot.setNumber(1))
            .andThen(new WaitCommand(0.1))
            .finallyDo(interrompido -> snapshot.setNumber(0))
            .ignoringDisable(true);
}
}
