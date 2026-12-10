package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import edu.wpi.first.util.datalog.StructArrayLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;

/**
 * Publica as poses das partes móveis (Robot/Componentes) para o modelo 3D do AdvantageScope.
 * Lê os mesmos sensores no robô real e na simulação, então o modelo anda nos dois casos:
 * - ao vivo (NetworkTables), para ver conectado ao robô ou ao simulador;
 * - no arquivo .wpilog, para ver depois da partida.
 */
public class ComponentesLogger {
    public static final String TOPICO = "Robot/Componentes";

    private final RobotContainer container;
    private final StructArrayPublisher<Pose3d> aoVivo = NetworkTableInstance.getDefault()
        .getStructArrayTopic(TOPICO, Pose3d.struct).publish();
    private final StructArrayLogEntry<Pose3d> noLog =
        StructArrayLogEntry.create(DataLogManager.getLog(), TOPICO, Pose3d.struct);

    public ComponentesLogger(RobotContainer container) {
        this.container = container;
    }

    public void periodic() {
        Pose3d[] poses = ModeloRobo.componentes(
            ModeloRobo.alturaDoEncoder(container.ElevatorSub.getPosicao()),
            container.InclinerSub.Angle,
            container.PivotSub.rotAtual,
            container.PivotSub.incAtual);
        aoVivo.set(poses);
        noLog.append(poses);
    }
}
