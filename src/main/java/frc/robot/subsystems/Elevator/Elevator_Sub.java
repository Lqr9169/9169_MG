package frc.robot.subsystems.Elevator;

import static frc.robot.subsystems.Elevator.ElevatorConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Elevador: sobe e desce o carro da torre.
 *
 * Posição e objetivo em rotações do motor, negativo = subindo (0 = embaixo, no fim de curso).
 * Subir = tensão negativa.
 *
 * Controle, a cada 20 ms:
 * 1. um perfil trapezoidal (ProfiledPIDController) leva o objetivo devagar até o pedido;
 * 2. o PID corrige o erro em relação a esse perfil, em volts;
 * 3. o feedforward soma o que já se sabe que vai precisar: atrito (KS), peso (KG, que diminui
 *    com a torre deitando) e a velocidade do perfil (KV).
 *
 * Proteções:
 * - fim de curso apertado (DIO 1) → zera o encoder e corta só a tensão que desce;
 * - passou do curso máximo de subida → corta só a tensão que sobe;
 * - robô desabilitado → o objetivo vira a posição atual (ao habilitar, fica parado);
 * - objetivo sempre dentro de [POSICAO_MAX_SUBIDA_ROT, POSICAO_MIN_ROT].
 */
public class Elevator_Sub extends SubsystemBase {

    private final ElevatorIO io;                         // hardware (SparkMax + fim de curso) ou nada no replay
    private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();   // leituras do ciclo, gravadas no log
    private final DoubleSupplier inclinacaoFisicaGraus;  // inclinação da torre: define quanto do peso o elevador sente

    /** PID com perfil trapezoidal: leva o objetivo aos poucos, sem pancada. */
    private final ProfiledPIDController pid = new ProfiledPIDController(KP, KI, KD,
        new TrapezoidProfile.Constraints(VELOCIDADE_MAX, ACELERACAO_MAX));

    /** Para onde o comando pediu para ir (já dentro dos limites). */
    private double objetivo = 0.0;
    /** Posição usada pelo controle neste ciclo. */
    private double posicao = 0.0;
    /** Verdadeiro enquanto o perfil precisa recomeçar da posição atual. */
    private boolean controleParado = true;
    /** Tensão manual (ignora o controle); nulo = controle normal. */
    private Double tensaoManual = null;
    /** Última parte de atrito calculada (para os testes e para o log). */
    private double tensaoAtrito = 0.0;

    /**
     * @param io                    hardware (ou nada, no replay)
     * @param inclinacaoFisicaGraus inclinação da torre a partir da vertical (0 = em pé), para o peso
     */
    public Elevator_Sub(ElevatorIO io, DoubleSupplier inclinacaoFisicaGraus) {
        this.io = io;
        this.inclinacaoFisicaGraus = inclinacaoFisicaGraus;
    }

    /** Pede uma posição (rotações do motor, negativo = sobe). Fora dos limites, fica no limite. */
    public void setObjetivo(double rot) {
        objetivo = MathUtil.clamp(rot, POSICAO_MAX_SUBIDA_ROT, POSICAO_MIN_ROT);
    }

    public double getObjetivo() { return objetivo; }

    /** Posição do encoder do elevador em rotações do motor (negativo = subindo). */
    public double getPosicao() { return posicao; }

    /** Velocidade do elevador em rotações do motor por segundo. */
    public double getVelocidade() { return inputs.velocidadeRotacoesPorSeg; }

    /** Chegou no objetivo (dentro da tolerância). */
    public boolean noObjetivo() {
        return Math.abs(objetivo - posicao) < TOLERANCIA_ROT;
    }

    /**
     * Não nulo: ignora o controle e aplica essa tensão (ainda com os cortes de fim de curso e topo).
     * Nulo: volta ao controle, recomeçando o perfil da posição atual.
     */
    public void setTensaoManual(Double volts) {
        if (volts == null && tensaoManual != null) controleParado = true;
        tensaoManual = volts;
    }

    /** Parte do atrito da última tensão calculada. */
    double getTensaoAtrito() { return tensaoAtrito; }

    @Override
    public void periodic() {
        // Lê o hardware e grava no log (no replay, as leituras vêm do log em vez do hardware).
        io.updateInputs(inputs);
        Logger.processInputs("Elevator", inputs);

        boolean fimDeCurso = inputs.fimDeCursoApertado;
        posicao = inputs.posicaoRotacoes;

        // Fim de curso: o elevador está no zero. Acerta o encoder e recomeça o perfil dali.
        if (fimDeCurso) {
            io.zerarEncoder();
            posicao = 0.0;
            pid.reset(0.0, 0.0);
        }

        // pidVolts = correção do erro; atrito, peso e velocidade = feedforward;
        // volts = a soma, limitada, que vai para os motores. Ficam 0 quando o controle está parado.
        double pidVolts = 0, atrito = 0, peso = 0, velocidadeVolts = 0, volts = 0;
        String estado;

        if (DriverStation.isDisabled()) {
            estado = "Desabilitado";
            objetivo = MathUtil.clamp(posicao, POSICAO_MAX_SUBIDA_ROT, POSICAO_MIN_ROT);
            controleParado = true;
        } else if (tensaoManual != null) {
            estado = "Manual";
            controleParado = true;   // ao voltar ao controle, o perfil recomeça daqui
            volts = MathUtil.clamp(tensaoManual, -TENSAO_MAX, TENSAO_MAX);
        } else {
            estado = "Controlando";
            if (controleParado) {
                // Recomeça o perfil de onde o elevador está, parado: sem tranco ao habilitar.
                if (!fimDeCurso) pid.reset(posicao, 0.0);
                controleParado = false;
            }
            pid.setGoal(objetivo);              // para onde o perfil vai
            pidVolts = pid.calculate(posicao);  // avança o perfil 20 ms e corrige o erro até ele
            double velocidadePerfil = pid.getSetpoint().velocity;
            double erro = objetivo - posicao;
            if (Math.abs(velocidadePerfil) > 1e-3) {
                atrito = KS * Math.signum(velocidadePerfil);   // andando: vence o atrito no sentido do perfil
            } else if (Math.abs(erro) > BANDA_MORTA_KS_ROT) {
                atrito = KS * Math.signum(erro);               // parado e longe: vence o atrito para sair
            }                                                  // parado e perto: 0, para não vibrar
            peso = tensaoPeso(inclinacaoFisicaGraus.getAsDouble());
            velocidadeVolts = KV * velocidadePerfil;
            volts = MathUtil.clamp(pidVolts + atrito + peso + velocidadeVolts, -TENSAO_MAX, TENSAO_MAX);
        }

        double pedida = volts;
        if (!DriverStation.isDisabled()) {
            // Fim de curso apertado: corta só o que desce (positivo). O objetivo não muda.
            if (fimDeCurso && volts > 0) { volts = 0; estado = "NoFimDeCurso"; }
            // Passou do curso máximo: corta só o que sobe (negativo).
            if (posicao <= POSICAO_MAX_SUBIDA_ROT && volts < 0) { volts = 0; estado = "NoTopo"; }
        }
        tensaoAtrito = atrito;

        io.setTensao(volts);

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        // LimitSwitch: true = solto (como sempre foi publicado).
        SmartDashboard.putBoolean("Robot/Elevator/LimitSwitch", !fimDeCurso);
        Logger.recordOutput("Robot/Elevator/LimitSwitch", !fimDeCurso);
        SmartDashboard.putNumber("Robot/Elevator/Position", posicao);
        Logger.recordOutput("Robot/Elevator/Position", posicao);
        Logger.recordOutput("Elevator/Objetivo", objetivo);
        Logger.recordOutput("Elevator/Perfil", pid.getSetpoint().position);
        Logger.recordOutput("Elevator/Posicao", posicao);
        Logger.recordOutput("Elevator/TensaoPID", pidVolts);
        Logger.recordOutput("Elevator/TensaoAtrito", atrito);
        Logger.recordOutput("Elevator/TensaoPeso", peso);
        Logger.recordOutput("Elevator/TensaoVelocidade", velocidadeVolts);
        Logger.recordOutput("Elevator/TensaoPedida", pedida);
        Logger.recordOutput("Elevator/Estado", estado);
        Logger.recordOutput("Elevator/FimDeCurso", fimDeCurso);
    }
}
