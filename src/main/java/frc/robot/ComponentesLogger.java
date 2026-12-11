package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructArrayPublisher;
import org.littletonrobotics.junction.Logger;

/**
 * Publica as poses das partes móveis (Robot/Componentes) para o modelo 3D do AdvantageScope.
 * Lê os mesmos sensores no robô real e na simulação, então o modelo anda nos dois casos:
 * - ao vivo (NetworkTables, tópico /Robot/Componentes), igual a antes: os layouts que já
 *   apontam para ele continuam funcionando;
 * - no log do AdvantageKit (RealOutputs/Robot/Componentes), para ver depois da partida.
 */
public class ComponentesLogger {
    public static final String TOPICO = "Robot/Componentes";

    private final RobotContainer container;
    private final StructArrayPublisher<Pose3d> aoVivo = NetworkTableInstance.getDefault()
        .getStructArrayTopic(TOPICO, Pose3d.struct).publish();

    public ComponentesLogger(RobotContainer container) {
        this.container = container;
    }

    public void periodic() {
        Pose3d[] poses = ModeloRobo.componentes(
            ModeloRobo.alturaDoEncoder(container.ElevatorSub.getPosicao()),
            container.InclinerSub.getAnguloGraus(),
            container.PivotSub.getRotacao(),
            container.PivotSub.getInclinacao());
        aoVivo.set(poses);
        Logger.recordOutput(TOPICO, poses);
    }
}
