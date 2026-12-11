package frc.robot.subsystems;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class limelight_Sub extends SubsystemBase{

    private final NetworkTable limelighTable =
        NetworkTableInstance.getDefault().getTable("limelight-tras");
        

    public void snapShot(){
        var snapshotEntry = limelighTable.getEntry("snapshot");

        double contador = snapshotEntry.getDouble(0);

        snapshotEntry.setDouble(contador + 1);
    }
    @Override
    public void periodic() {
        
    }
}
