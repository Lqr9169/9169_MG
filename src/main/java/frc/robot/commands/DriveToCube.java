package frc.robot.commands;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Limelight_Vision.CubeVision;

/**
 * Procura o cubo, alinha o robô com ele e avança até ele.
 *
 * Fase SEARCH: se não há cubo visível ao iniciar, gira em torno do próprio eixo, em velocidade
 * controlada, até uma volta completa. Ao ver um cubo, passa para TRACK. Se completar a volta sem
 * ver nenhum, o comando termina.
 * Fase TRACK: gira para zerar o tx e avança devagar enquanto estiver alinhado.
 * Fase FINAL_PUSH: quando o cubo está perto (ta >= TA_START_FINAL), avança reto por um tempo fixo,
 * sem depender da câmera (o cubo sai do campo de visão na reta final).
 *
 * Use com whileTrue(): soltar o botão para o robô.
 */
public class DriveToCube extends Command {
  private enum Phase {
    SEARCH,
    TRACK,
    FINAL_PUSH
  }

  // ---------------- Constantes: ajustar no robô ----------------
  private static final double KP_ROTATION = 4.0; // rad/s por rad de erro de tx
  private static final double MAX_ROTATION = 2.0; // rad/s
  private static final double APPROACH_SPEED = 0.8; // m/s para frente (comece baixo)
  private static final double ALIGN_LIMIT_DEG = 20.0; // acima disso, só gira, não avança
  private static final double TX_OFFSET_DEG = 0.0; // correção se a câmera estiver torta

  // Busca: velocidade do giro. Se a câmera perder cubos que passam, diminua este valor.
  private static final double SEARCH_SPEED_RAD_S = 1.2; // ~69 graus/s: uma volta em ~5,2 s
  private static final double SEARCH_DIRECTION = 1.0; // +1 = anti-horário (esquerda), -1 = horário
  // Segurança: se o heading não acumular (odometria parada), encerra a busca por tempo.
  private static final double SEARCH_TIMEOUT_S = 2.0 * (2.0 * Math.PI / SEARCH_SPEED_RAD_S);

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
  private final Timer searchTimer = new Timer();
  private Phase phase = Phase.TRACK;

  // Estado da busca
  private double searchAccumulatedRad = 0.0; // quanto já girou (sempre positivo)
  private double lastHeadingRad = 0.0;
  private boolean searchFinished = false;

  public DriveToCube(CommandSwerveDrivetrain drivetrain, CubeVision vision) {
    this.drivetrain = drivetrain;
    this.vision = vision;
    addRequirements(drivetrain, vision);
  }

  @Override
  public void initialize() {
    finalTimer.stop();
    finalTimer.reset();
    searchFinished = false;
    searchAccumulatedRad = 0.0;
    lastHeadingRad = getHeadingRad();
    searchTimer.restart();

    // Já tem cubo visível: vai direto para a aproximação. Se não, começa a procurar.
    phase = vision.hasTarget() ? Phase.TRACK : Phase.SEARCH;
  }

  @Override
  public void execute() {
    switch (phase) {
      case SEARCH -> search();
      case TRACK -> track();
      case FINAL_PUSH -> finalPush();
    }
  }

  private void search() {
    // Achou um cubo: para de procurar e começa a aproximação neste mesmo ciclo.
    if (vision.hasTarget()) {
      phase = Phase.TRACK;
      track();
      return;
    }

    // Soma o quanto o robô girou desde o último ciclo (angleModulus evita o salto de -180 para 180).
    double heading = getHeadingRad();
    searchAccumulatedRad += Math.abs(MathUtil.angleModulus(heading - lastHeadingRad));
    lastHeadingRad = heading;

    // Uma volta completa (ou o tempo de segurança) sem achar nada: encerra a busca.
    if (searchAccumulatedRad >= 2.0 * Math.PI || searchTimer.hasElapsed(SEARCH_TIMEOUT_S)) {
      searchFinished = true;
      return;
    }

    drivetrain.setControl(
        request
            .withVelocityX(0.0)
            .withVelocityY(0.0)
            .withRotationalRate(SEARCH_DIRECTION * SEARCH_SPEED_RAD_S));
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

  /** Direção em que o robô aponta, em radianos, pela odometria do Swerve. */
  private double getHeadingRad() {
    return drivetrain.getState().Pose.getRotation().getRadians();
  }

  @Override
  public boolean isFinished() {
    return switch (phase) {
      case SEARCH -> searchFinished;
      case TRACK -> !vision.hasTarget(); // perdeu o cubo: encerra e devolve o controle ao piloto
      case FINAL_PUSH -> finalTimer.hasElapsed(FINAL_TIME_S);
    };
  }

  @Override
  public void end(boolean interrupted) {
    drivetrain.setControl(
        request.withVelocityX(0.0).withVelocityY(0.0).withRotationalRate(0.0));
  }
}