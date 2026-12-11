package frc.robot.subsystems.Manipulator.Pivot;

import static frc.robot.subsystems.Manipulator.Pivot.PivotConstants.*;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Pivô diferencial da garra: dois motores (A = SparkMax 17, B = SparkMax 18) movem dois eixos.
 *
 * Ângulos em graus da garra (os mesmos de Constants: Inc_*, Rot*):
 * - rotação   = (A + B) / 2  → os dois motores no mesmo sentido;
 * - inclinação = (B − A) / 2 → os dois em sentidos opostos.
 * A garra liga na posição 0 (rotação 0, inclinação 0). Se a leitura derivar, o botão
 * Pivo/ZerarAqui do dashboard zera tudo na posição atual (só com o robô desabilitado).
 *
 * Controle, a cada 20 ms, para cada eixo (com ganhos próprios):
 * 1. um perfil trapezoidal (ProfiledPIDController) leva o objetivo devagar até o pedido;
 * 2. o PID corrige o erro em relação a esse perfil, em volts (na inclinação também com D e com I,
 *    para segurar a garra quando a peça empurra; a integral só soma depois que o perfil chega);
 * 3. o feedforward soma atrito (kS), velocidade do perfil (kV) e, só na inclinação, o peso (kG, hoje 0).
 * Depois a mistura: A = rotação − inclinação, B = rotação + inclinação. Se algum passar de
 * TENSAO_MAX, os dois diminuem na mesma razão (a proporção entre os eixos não muda).
 *
 * Proteções:
 * - objetivos sempre dentro dos limites de cada eixo (também os gatilhos do controle);
 * - robô desabilitado → o objetivo vira a posição atual (ao habilitar, fica parado).
 */
public class Pivot_Sub extends SubsystemBase {

    private final PivotIO io;                            // hardware (SparkMax) ou nada no replay
    private final PivotIOInputsAutoLogged inputs = new PivotIOInputsAutoLogged();   // leituras do ciclo, gravadas no log
    private final DoubleSupplier anguloTorreFisicoGraus; // ângulo da torre a partir da vertical (0 = em pé), para o peso

    /** Perfil + PID de cada eixo, em volts. */
    private final ProfiledPIDController pidRot = new ProfiledPIDController(KP_ROT, 0, 0,
        new TrapezoidProfile.Constraints(VEL_MAX_ROT, ACEL_MAX_ROT));
    private final ProfiledPIDController pidInc = new ProfiledPIDController(KP_INC, KI_INC, KD_INC,
        new TrapezoidProfile.Constraints(VEL_MAX_INC, ACEL_MAX_INC));

    /** Para onde os comandos pediram para ir (já dentro dos limites). */
    private double objetivoRot = 0.0, objetivoInc = 0.0;
    /** Posição usada pelo controle neste ciclo. */
    private double rotacao = 0.0, inclinacao = 0.0;
    /** Verdadeiro enquanto os perfis precisam recomeçar da posição atual. */
    private boolean controleParado = true;
    /** Últimas partes calculadas (para os testes e para o log). */
    private double tensaoInc = 0.0, tensaoAtritoInc = 0.0, tensaoIntegralInc = 0.0;

    /**
     * @param io                     hardware (ou nada, no replay)
     * @param anguloTorreFisicoGraus ângulo da torre a partir da vertical (0 = em pé), para o peso da garra
     */
    public Pivot_Sub(PivotIO io, DoubleSupplier anguloTorreFisicoGraus) {
        this.io = io;
        this.anguloTorreFisicoGraus = anguloTorreFisicoGraus;
        // Integral da inclinação: só soma depois que o perfil chegou no objetivo (ver periodic),
        // com erro menor que IZONE_INC_GRAUS, e nunca passa de ±INTEGRAL_MAX_INC_VOLTS.
        // Os reset() do perfil (desabilitado, habilitar, zerarAqui) também zeram a soma.
        pidInc.setIZone(0);
        pidInc.setIntegratorRange(-INTEGRAL_MAX_INC_VOLTS, INTEGRAL_MAX_INC_VOLTS);
    }

    /** Pede uma rotação (graus da garra). Fora dos limites, fica no limite. */
    public void setRotacao(double graus) {
        objetivoRot = MathUtil.clamp(graus, ROT_MIN_GRAUS, ROT_MAX_GRAUS);
    }

    /** Pede uma inclinação (graus da garra). Fora dos limites, fica no limite. */
    public void setInclinacao(double graus) {
        objetivoInc = MathUtil.clamp(graus, INC_MIN_GRAUS, INC_MAX_GRAUS);
    }

    /** Soma ao objetivo de inclinação (os gatilhos do controle), sem passar dos limites. */
    public void ajustarInclinacao(double deltaGraus) {
        setInclinacao(objetivoInc + deltaGraus);
    }

    public double getRotacao() { return rotacao; }
    public double getInclinacao() { return inclinacao; }
    public double getObjetivoRotacao() { return objetivoRot; }
    public double getObjetivoInclinacao() { return objetivoInc; }

    /** Rotação chegou no objetivo (dentro da tolerância). */
    public boolean rotacaoNoObjetivo() {
        return Math.abs(objetivoRot - rotacao) < TOLERANCIA_ROT_GRAUS;
    }

    /** Inclinação chegou no objetivo (dentro da tolerância). */
    public boolean inclinacaoNoObjetivo() {
        return Math.abs(objetivoInc - inclinacao) < TOLERANCIA_INC_GRAUS;
    }

    /**
     * A posição atual vira o zero (rotação 0, inclinação 0). Só usar com a garra visivelmente
     * na posição 0: zera os encoders, os objetivos e recomeça os perfis parados.
     *
     * Só funciona com o robô DESABILITADO. Habilitado, não faz nada (só avisa no Driver Station):
     * zerar com o controle rodando mudaria o objetivo debaixo de um comando (Tilt_CMD,
     * Rotation_CMD) e o D veria um salto de erro, dando um tranco de até ±10 V nos motores.
     */
    public void zerarAqui() {
        if (DriverStation.isEnabled()) {
            DriverStation.reportWarning("Pivô: zere a garra com o robô desabilitado", false);
            return;
        }
        io.zerarEncoders();
        rotacao = 0.0;
        inclinacao = 0.0;
        objetivoRot = 0.0;
        objetivoInc = 0.0;
        pidRot.reset(0.0, 0.0);
        pidInc.reset(0.0, 0.0);
    }

    /**
     * Mistura as tensões dos eixos nos dois motores: {A, B} = {rot − inc, rot + inc}.
     * Se algum passar de {@code max}, os dois são reduzidos na mesma razão.
     */
    public static double[] misturar(double voltsRot, double voltsInc, double max) {
        double a = voltsRot - voltsInc;
        double b = voltsRot + voltsInc;
        double maior = Math.max(Math.abs(a), Math.abs(b));
        if (maior > max) {
            double escala = max / maior;
            a *= escala;
            b *= escala;
        }
        return new double[] {a, b};
    }

    /** Tensão de inclinação do último ciclo (antes da mistura). */
    double getTensaoInclinacao() { return tensaoInc; }

    /** Parte de atrito da tensão de inclinação do último ciclo. */
    double getTensaoAtritoInclinacao() { return tensaoAtritoInc; }

    /** Parte integral (I) da tensão de inclinação do último ciclo. */
    double getTensaoIntegralInclinacao() { return tensaoIntegralInc; }

    /** Posição do perfil de inclinação agora (para onde o controle está levando a garra neste ciclo). */
    double getPerfilInclinacao() { return pidInc.getSetpoint().position; }

    /** O perfil de inclinação já chegou no objetivo e parou (o movimento planejado acabou). */
    boolean perfilInclinacaoNoObjetivo() {
        TrapezoidProfile.State perfil = pidInc.getSetpoint();
        return Math.abs(perfil.position - objetivoInc) < 1e-3 && Math.abs(perfil.velocity) < 1e-3;
    }

    /**
     * Atrito (kS): andando, no sentido do perfil; parado e longe do objetivo, no sentido do erro
     * (para sair do lugar, por exemplo com a peça empurrando); parado e perto, 0 (para não vibrar).
     */
    static double atrito(double ks, double velocidadePerfil, double erro) {
        if (Math.abs(velocidadePerfil) > 1e-3) return ks * Math.signum(velocidadePerfil);
        if (Math.abs(erro) > BANDA_MORTA_KS_GRAUS) return ks * Math.signum(erro);
        return 0.0;
    }

    @Override
    public void periodic() {
        // Lê o hardware e grava no log (no replay, as leituras vêm do log em vez do hardware).
        io.updateInputs(inputs);
        Logger.processInputs("Pivot", inputs);

        double anguloA = grausDoMotor(inputs.posicaoRotacoes[0], PivotGearBoxA);
        double anguloB = grausDoMotor(inputs.posicaoRotacoes[1], PivotGearBoxB);
        rotacao = (anguloA + anguloB) / 2.0;
        inclinacao = (anguloB - anguloA) / 2.0;

        // Partes da tensão de cada eixo. Ficam 0 quando o controle está parado.
        double pidRotV = 0, atritoRot = 0, velRotV = 0, voltsRot = 0;
        double pidIncV = 0, integralInc = 0, atritoInc = 0, velIncV = 0, peso = 0, voltsInc = 0;
        double[] volts = {0.0, 0.0};
        String estado;

        if (DriverStation.isDisabled()) {
            estado = "Desabilitado";
            objetivoRot = MathUtil.clamp(rotacao, ROT_MIN_GRAUS, ROT_MAX_GRAUS);
            objetivoInc = MathUtil.clamp(inclinacao, INC_MIN_GRAUS, INC_MAX_GRAUS);
            pidRot.reset(rotacao, 0.0);
            pidInc.reset(inclinacao, 0.0);
            controleParado = true;
        } else {
            estado = "Controlando";
            if (controleParado) {
                // Recomeça os perfis de onde a garra está, parada: sem tranco ao habilitar.
                pidRot.reset(rotacao, 0.0);
                pidInc.reset(inclinacao, 0.0);
                controleParado = false;
            }

            // ---- rotação ----
            pidRot.setGoal(objetivoRot);
            pidRotV = pidRot.calculate(rotacao);   // avança o perfil 20 ms e corrige o erro até ele
            double velPerfilRot = pidRot.getSetpoint().velocity;
            atritoRot = atrito(KS_ROT, velPerfilRot, objetivoRot - rotacao);
            velRotV = KV_ROT * velPerfilRot;
            voltsRot = pidRotV + atritoRot + velRotV;

            // ---- inclinação ----
            pidInc.setGoal(objetivoInc);
            // Integral só depois que o perfil chegou: com o perfil andando, o atrito deixa a
            // garra sempre atrás dele do mesmo lado, e a integral somaria esse atraso o
            // movimento inteiro (chegaria no limite e passaria do objetivo no fim).
            // IZone 0 = qualquer erro diferente de 0 zera a soma (ver PIDController do WPILib).
            pidInc.setIZone(perfilInclinacaoNoObjetivo() ? IZONE_INC_GRAUS : 0);
            pidIncV = pidInc.calculate(inclinacao);   // P + I + D
            integralInc = KI_INC * pidInc.getAccumulatedError();   // parte do I (já dentro de pidIncV)
            double velPerfilInc = pidInc.getSetpoint().velocity;
            atritoInc = atrito(KS_INC, velPerfilInc, objetivoInc - inclinacao);
            velIncV = KV_INC * velPerfilInc;
            // Peso da garra: KG_INC × cos(ângulo da garra em relação ao chão).
            // A CONFIRMAR NO ROBÔ: como a inclinação da garra se soma ao ângulo da torre
            // (inclinação + torre ou inclinação − torre) e o sinal do termo. Com KG_INC = 0
            // (como está) o termo é sempre 0; só ligar depois de conferir os sinais.
            double anguloGarraChao = inclinacao + anguloTorreFisicoGraus.getAsDouble();
            peso = KG_INC * Math.cos(Math.toRadians(anguloGarraChao));
            voltsInc = pidIncV + atritoInc + velIncV + peso;

            volts = misturar(voltsRot, voltsInc, TENSAO_MAX);
        }
        tensaoInc = voltsInc;
        tensaoAtritoInc = atritoInc;
        tensaoIntegralInc = integralInc;

        io.setTensoes(volts[0], volts[1]);

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber("Robot/Pivot/RotacaoAtual", rotacao);
        Logger.recordOutput("Robot/Pivot/RotacaoAtual", rotacao);
        SmartDashboard.putNumber("Robot/Pivot/InclinacaoAtual", inclinacao);
        Logger.recordOutput("Robot/Pivot/InclinacaoAtual", inclinacao);

        Logger.recordOutput("Pivo/Rotacao/Objetivo", objetivoRot);
        Logger.recordOutput("Pivo/Rotacao/Perfil", pidRot.getSetpoint().position);
        Logger.recordOutput("Pivo/Rotacao/Posicao", rotacao);
        Logger.recordOutput("Pivo/Rotacao/TensaoPID", pidRotV);
        Logger.recordOutput("Pivo/Rotacao/TensaoAtrito", atritoRot);
        Logger.recordOutput("Pivo/Rotacao/TensaoVelocidade", velRotV);
        Logger.recordOutput("Pivo/Rotacao/Estado", estado);

        Logger.recordOutput("Pivo/Inclinacao/Objetivo", objetivoInc);
        Logger.recordOutput("Pivo/Inclinacao/Perfil", pidInc.getSetpoint().position);
        Logger.recordOutput("Pivo/Inclinacao/Posicao", inclinacao);
        Logger.recordOutput("Pivo/Inclinacao/TensaoPID", pidIncV);
        Logger.recordOutput("Pivo/Inclinacao/TensaoIntegral", integralInc);   // parte de TensaoPID
        Logger.recordOutput("Pivo/Inclinacao/TensaoAtrito", atritoInc);
        Logger.recordOutput("Pivo/Inclinacao/TensaoPeso", peso);
        Logger.recordOutput("Pivo/Inclinacao/TensaoVelocidade", velIncV);
        Logger.recordOutput("Pivo/Inclinacao/Estado", estado);

        Logger.recordOutput("Pivo/TensaoA", volts[0]);
        Logger.recordOutput("Pivo/TensaoB", volts[1]);
    }
}
