package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Limelight_Vision.CubeVision;

/**
 * Alinha o robô com o cubo escolhido pela CubeVision e avança até ele.
 * Fase TRACK: gira para zerar o tx e avança devagar enquanto estiver alinhado.
 * Fase FINAL_PUSH: quando o cubo está perto (ta >= TA_START_FINAL), avança reto
 * por um tempo fixo, sem depender da câmera (o cubo sai do campo de visão na reta final).
 *
 * Use com whileTrue(): soltar o botão para o robô.
 */
public class DriveToCube extends Command {
  private enum Phase {
    TRACK,
    FINAL_PUSH
  }

  // ---------------- Constantes: ajustar no robô ----------------
  private static final double KP_ROTATION = 4.0; // rad/s por rad de erro de tx
  private static final double MAX_ROTATION = 2.0; // rad/s
  private static final double APPROACH_SPEED = 0.8; // m/s para frente (comece baixo)
  private static final double ALIGN_LIMIT_DEG = 20.0; // acima disso, só gira, não avança
  private static final double TX_OFFSET_DEG = 0.0; // correção se a câmera estiver torta

  // Valor de 'ta' em que começa a reta final. Padrão desligado: preencha após o passo 3 dos testes.
  private static final double TA_START_FINAL = Double.MAX_VALUE;
  private static final double FINAL_SPEED = 0.6; // m/s
  private static final double FINAL_TIME_S = 0.5; // distância da reta final = FINAL_SPEED * FINAL_TIME_S
  // -------------------------------------------------------------

  private final CommandSwerveDrivetrain drivetrain;
  private final CubeVision vision;
  private final SwerveRequest.RobotCentric request =
      new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final Timer finalTimer = new Timer();
  private Phase phase = Phase.TRACK;

  public DriveToCube(CommandSwerveDrivetrain drivetrain, CubeVision vision) {
    this.drivetrain = drivetrain;
    this.vision = vision;
    addRequirements(drivetrain, vision);
  }

  @Override
  public void initialize() {
    phase = Phase.TRACK;
    finalTimer.stop();
    finalTimer.reset();
  }

  @Override
  public void execute() {
    if (phase == Phase.TRACK) {
      track();
    } else {
      finalPush();
    }
  }

  private void track() {
    if (!vision.hasTarget()) {
      return; // isFinished() encerra o comando
    }
    if (vision.getTa() >= TA_START_FINAL) {
      phase = Phase.FINAL_PUSH;
      finalTimer.restart();
      return;
    }

    double txDeg = vision.getTxDeg() - TX_OFFSET_DEG;
    // tx positivo = cubo à direita; rotação positiva do Swerve = anti-horário (esquerda). Por isso o sinal negativo.
    double rotation =
        MathUtil.clamp(-KP_ROTATION * Math.toRadians(txDeg), -MAX_ROTATION, MAX_ROTATION);
    // Avança mais quando está alinhado, nada quando muito desalinhado.
    double alignFactor = Math.max(0.0, 1.0 - Math.abs(txDeg) / ALIGN_LIMIT_DEG);

    drivetrain.setControl(
        request
            .withVelocityX(APPROACH_SPEED * alignFactor)
            .withVelocityY(0.0)
            .withRotationalRate(rotation));
  }

  private void finalPush() {
    drivetrain.setControl(
        request.withVelocityX(FINAL_SPEED).withVelocityY(0.0).withRotationalRate(0.0));
  }

  @Override
  public boolean isFinished() {
    if (phase == Phase.FINAL_PUSH) {
      return finalTimer.hasElapsed(FINAL_TIME_S);
    }
    return !vision.hasTarget(); // sem cubo visível: encerra e devolve o controle ao piloto
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.setControl(
        request.withVelocityX(0.0).withVelocityY(0.0).withRotationalRate(0.0));
  }
}