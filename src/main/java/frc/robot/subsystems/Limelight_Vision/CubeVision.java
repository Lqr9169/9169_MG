package frc.robot.subsystems.Limelight_Vision;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.LimelightHelpers;
import frc.robot.LimelightHelpers.RawDetection;

/**
 * Lê as detecções do Neural Detector da Limelight, escolhe UM cubo como alvo
 * e o mantém entre quadros. Quem usa este subsistema só precisa de
 * hasTarget(), getTxDeg() e getTa().
 */
public class CubeVision extends SubsystemBase {
  // Nome da Limelight, igual ao configurado na câmera.
  private static final String LIMELIGHT_NAME = "limelight-tras";

  // Ao escolher um alvo novo, ignora cubos muito fora do eixo do robô.
  private static final double MAX_ABS_TX_DEG = 25.0;
  // Quanto o alvo pode se mover na imagem entre dois quadros e ainda ser o mesmo cubo.
  private static final double MATCH_GATE_DEG = 8.0;
  // Tempo sem ver o alvo antes de abandoná-lo e escolher outro.
  private static final double LOST_TIMEOUT_S = 0.3;

  private boolean hasTarget = false;
  private double targetTx = 0.0;
  private double targetTy = 0.0;
  private double targetTa = 0.0;
  private double lastSeenTime = 0.0;

  @Override
  public void periodic() {
    RawDetection[] detections = LimelightHelpers.getRawDetections(LIMELIGHT_NAME);
    if (detections == null) {
      detections = new RawDetection[0];
    }
    double now = Timer.getFPGATimestamp();

    // Com alvo: procura o mesmo cubo no quadro novo. Sem alvo: escolhe um.
    RawDetection match = hasTarget ? findSameTarget(detections) : pickNewTarget(detections);

    // Alvo sumiu por tempo demais: abandona e tenta escolher outro cubo.
    if (match == null && hasTarget && now - lastSeenTime > LOST_TIMEOUT_S) {
      hasTarget = false;
      match = pickNewTarget(detections);
    }

    if (match != null) {
      hasTarget = true;
      targetTx = match.txnc;
      targetTy = match.tync;
      targetTa = match.ta;
      lastSeenTime = now;
    }

    SmartDashboard.putBoolean("Cube/HasTarget", hasTarget);
    SmartDashboard.putNumber("Cube/Count", detections.length);
    SmartDashboard.putNumber("Cube/Tx", targetTx);
    SmartDashboard.putNumber("Cube/Ty", targetTy);
    SmartDashboard.putNumber("Cube/Ta", targetTa);
  }

  /** Persistência: a detecção mais próxima (na imagem) do alvo atual, dentro do limite. */
  private RawDetection findSameTarget(RawDetection[] detections) {
    RawDetection best = null;
    double bestDistance = MATCH_GATE_DEG;
    for (RawDetection d : detections) {
      double distance = Math.hypot(d.txnc - targetTx, d.tync - targetTy);
      if (distance < bestDistance) {
        bestDistance = distance;
        best = d;
      }
    }
    return best;
  }

  /** Escolha de alvo novo: entre os cubos à frente, o de maior 'ta' (maior = mais perto). */
  private RawDetection pickNewTarget(RawDetection[] detections) {
    RawDetection best = null;
    for (RawDetection d : detections) {
      if (Math.abs(d.txnc) > MAX_ABS_TX_DEG) {
        continue;
      }
      if (best == null || d.ta > best.ta) {
        best = d;
      }
    }
    return best;
  }

  public boolean hasTarget() {
    return hasTarget;
  }

  /** Ângulo horizontal do alvo em graus (positivo = cubo à direita da câmera). */
  public double getTxDeg() {
    return targetTx;
  }

  /** Tamanho do alvo na imagem, no mesmo formato publicado pela Limelight. */
  public double getTa() {
    return targetTa;
  }
}
