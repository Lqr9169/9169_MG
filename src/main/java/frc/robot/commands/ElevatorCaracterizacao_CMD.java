package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Mede o atrito (kS) e o peso (kG) do elevador. Rode habilitado, com a torre em pé.
 *
 * Sobe a tensão aos poucos até o carro começar a subir (anota a tensão), depois diminui aos
 * poucos até ele começar a descer (anota de novo). Subindo precisa de peso + atrito; descendo,
 * de peso - atrito. Então, com as tensões como "volts empurrando para cima":
 * kS = (subir - descer) / 2 e kG = (subir + descer) / 2.
 *
 * Resultados em Elevator/Caracterizacao/(KS, KG, SubirV, DescerV, Estado).
 */
public class ElevatorCaracterizacao_CMD extends Command {

    private static final double INCLINACAO_MAX_GRAUS = 10.0;   // acima disto o peso muda e a medida não vale
    private static final double RAMPA_V_POR_S = 0.25;
    private static final double VELOCIDADE_DETECCAO = 0.2;     // rot/s que contam como "começou a andar"
    private static final double TENSAO_ABORTA = 6.0;
    private static final double POSICAO_ABORTA = -20.0;        // rotações; perto do topo
    private static final double DT = 0.02;
    private static final String CHAVE = "Elevator/Caracterizacao/";

    private enum Fase { SUBINDO, DESCENDO, FIM }

    private final Elevator_Sub elevador;
    private final DoubleSupplier inclinacaoFisicaGraus;

    private Fase fase = Fase.FIM;
    private double empurrao = 0.0;   // volts empurrando para cima (positivo = sobe)
    private double subirV = 0.0;
    private double descerV = 0.0;
    private boolean terminou = false;

    public ElevatorCaracterizacao_CMD(Elevator_Sub elevador, DoubleSupplier inclinacaoFisicaGraus) {
        this.elevador = elevador;
        this.inclinacaoFisicaGraus = inclinacaoFisicaGraus;
        addRequirements(elevador);
    }

    /** {@code {kS, kG}} a partir das tensões medidas subindo e descendo (positivo = empurra para cima). */
    public static double[] calcular(double subirV, double descerV) {
        return new double[] {(subirV - descerV) / 2.0, (subirV + descerV) / 2.0};
    }

    @Override
    public void initialize() {
        empurrao = 0.0;
        subirV = 0.0;
        descerV = 0.0;
        terminou = false;
        limparResultados();
        if (Math.abs(inclinacaoFisicaGraus.getAsDouble()) > INCLINACAO_MAX_GRAUS) {
            fase = Fase.FIM;
            terminou = true;
            publicarEstado("Recusado: torre inclinada");
        } else {
            fase = Fase.SUBINDO;
            publicarEstado("Subindo");
        }
    }

    @Override
    public void execute() {
        if (terminou) return;
        double velocidade = elevador.getVelocidade();   // negativo = sobe

        if (Math.abs(empurrao) > TENSAO_ABORTA || elevador.getPosicao() < POSICAO_ABORTA) {
            terminou = true;
            publicarEstado("Abortado: limite de tensão ou de curso");
            return;
        }

        if (fase == Fase.SUBINDO) {
            if (velocidade < -VELOCIDADE_DETECCAO) {
                subirV = empurrao;
                fase = Fase.DESCENDO;
                publicarEstado("Descendo");
            } else {
                empurrao += RAMPA_V_POR_S * DT;
            }
        } else if (fase == Fase.DESCENDO) {
            if (velocidade > VELOCIDADE_DETECCAO) {
                descerV = empurrao;
                double[] r = calcular(subirV, descerV);
                SmartDashboard.putNumber(CHAVE + "KS", r[0]);
                SmartDashboard.putNumber(CHAVE + "KG", r[1]);
                SmartDashboard.putNumber(CHAVE + "SubirV", subirV);
                SmartDashboard.putNumber(CHAVE + "DescerV", descerV);
                Logger.recordOutput(CHAVE + "KS", r[0]);
                Logger.recordOutput(CHAVE + "KG", r[1]);
                Logger.recordOutput(CHAVE + "SubirV", subirV);
                Logger.recordOutput(CHAVE + "DescerV", descerV);
                terminou = true;
                publicarEstado("Concluído");
                return;
            } else {
                empurrao -= RAMPA_V_POR_S * DT;
            }
        }
        elevador.setTensaoManual(-empurrao);   // subir = tensão negativa
    }

    @Override
    public boolean isFinished() {
        return terminou;
    }

    @Override
    public void end(boolean interrupted) {
        // Sem isto, ao soltar o modo manual o controle iria sozinho até um objetivo antigo.
        // O carro fica onde está.
        elevador.setObjetivo(elevador.getPosicao());
        elevador.setTensaoManual(null);
        if (interrupted) publicarEstado("Interrompido");
    }

    /** Resultados velhos somem a cada rodada: NaN = "sem medida" (um 0 pareceria uma medida). */
    private void limparResultados() {
        for (String nome : new String[] {"KS", "KG", "SubirV", "DescerV"}) {
            SmartDashboard.putNumber(CHAVE + nome, Double.NaN);
            Logger.recordOutput(CHAVE + nome, Double.NaN);
        }
    }

    private void publicarEstado(String estado) {
        SmartDashboard.putString(CHAVE + "Estado", estado);
        Logger.recordOutput(CHAVE + "Estado", estado);
    }
}
