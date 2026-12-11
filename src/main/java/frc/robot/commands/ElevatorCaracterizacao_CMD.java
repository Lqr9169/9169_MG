package frc.robot.commands;

import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.Logger;

/**
 * Mede o atrito (kS) e o peso (kG) do elevador. Rode habilitado, com a torre em pé.
 *
 * 1. Posicionando: leva o carro até {@link #POSICAO_INICIO} pelo controle normal e espera ele
 *    parar. Precisa de espaço para descer: apoiado no fundo (visto no robô em 11/12) a fase de
 *    descer nunca acontecia.
 * 2. Subindo: sobe a tensão aos poucos, a partir de 0, até o carro subir {@link #DESLOCAMENTO_ROT}
 *    desde o ponto mais baixo da fase (anota a tensão).
 * 3. Descendo: diminui a tensão aos poucos até o carro descer {@link #DESLOCAMENTO_ROT} desde o
 *    ponto mais alto da fase (anota de novo). Conta do ponto mais alto porque, ao trocar de fase,
 *    o carro ainda sobe um pouco embalado.
 *
 * "Andou" é medido por deslocamento, não por velocidade: o encoder do NEO anda em passos de
 * ~0,024 rot, e um passo em 20 ms aparece como ~1,2 rot/s (enganou a versão anterior no robô).
 *
 * Subindo precisa de peso + atrito; descendo, de peso - atrito. Com as tensões como "volts
 * empurrando para cima": kS = (subir - descer) / 2 e kG = (subir + descer) / 2.
 *
 * Resultados em Elevator/Caracterizacao/(KS, KG, SubirV, DescerV, Estado).
 */
public class ElevatorCaracterizacao_CMD extends Command {

    /** Onde a medida começa (rotações; negativo = alto): longe do fundo e do topo. */
    public static final double POSICAO_INICIO = -5.0;
    private static final double INCLINACAO_MAX_GRAUS = 10.0;   // acima disto o peso muda e a medida não vale
    private static final double RAMPA_V_POR_S = 0.25;
    /** Quanto o carro precisa andar para ter certeza de que andou: ~12 passos do encoder, ~4 mm. */
    static final double DESLOCAMENTO_ROT = 0.3;
    /**
     * Até aqui (um passo do encoder e pouco) o carro ainda conta como parado. A tensão anotada é a do
     * último instante abaixo disto: a do começo do movimento, sem o atraso de esperar os
     * {@link #DESLOCAMENTO_ROT} (esse atraso inflava o kS em ~0,15 V na simulação).
     */
    static final double INICIO_MOVIMENTO_ROT = 0.03;
    /** Um passo do encoder do NEO (42 contagens por volta). */
    private static final double PASSO_ENCODER_ROT = 1.0 / 42.0;
    /**
     * Começou a andar e parou de novo por este tempo: era folga (corrente, engrenagens), não o
     * carro. Recomeça a contar dali.
     */
    private static final double TEMPO_FOLGA_S = 0.5;
    /**
     * Parado = no objetivo e sem andar mais que isto (rot) por {@link #TEMPO_PARADO_S}. Pela
     * posição, não pela velocidade: a velocidade sofre com os passos do encoder (e na simulação
     * da REV ela fica presa no último valor).
     */
    private static final double MOVIMENTO_PARADO_ROT = 0.05;
    private static final double TEMPO_PARADO_S = 0.5;
    /** Tempo máximo para chegar na posição inicial. */
    private static final double TEMPO_POSICIONAR_S = 5.0;
    private static final double TENSAO_ABORTA = 6.0;
    private static final double POSICAO_ABORTA = -20.0;        // rotações; perto do topo
    private static final double DT = 0.02;
    private static final String CHAVE = "Elevator/Caracterizacao/";

    private enum Fase { POSICIONANDO, SUBINDO, DESCENDO, FIM }

    private final Elevator_Sub elevador;
    private final DoubleSupplier inclinacaoFisicaGraus;

    private Fase fase = Fase.FIM;
    private double empurrao = 0.0;   // volts empurrando para cima (positivo = sobe)
    private double subirV = 0.0;
    private double descerV = 0.0;
    private double referencia = 0.0;  // ponto mais baixo (subindo) ou mais alto (descendo) da fase
    private double tensaoInicio = 0.0;       // empurrão no último instante "ainda parado"
    private double progressoMarca = 0.0;     // deslocamento da última vez que o carro avançou
    private double tempoSemProgresso = 0.0;
    private double tempoPosicionando = 0.0;
    private double tempoParado = 0.0;
    private double marcaParado = Double.NaN;   // posição de quando começou a contar "parado"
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
        tempoPosicionando = 0.0;
        tempoParado = 0.0;
        marcaParado = Double.NaN;
        terminou = false;
        limparResultados();
        if (Math.abs(inclinacaoFisicaGraus.getAsDouble()) > INCLINACAO_MAX_GRAUS) {
            fase = Fase.FIM;
            terminou = true;
            publicarEstado("Recusado: torre inclinada");
        } else {
            fase = Fase.POSICIONANDO;
            publicarEstado("Posicionando");
        }
    }

    @Override
    public void execute() {
        if (terminou) return;
        double posicao = elevador.getPosicao();   // negativo = alto

        if (Math.abs(empurrao) > TENSAO_ABORTA || posicao < POSICAO_ABORTA) {
            abortar("Abortado: limite de tensão ou de curso");
            return;
        }

        switch (fase) {
            case POSICIONANDO -> {
                // controle normal (perfil + feedforward) leva o carro até a posição inicial
                elevador.setTensaoManual(null);
                elevador.setObjetivo(POSICAO_INICIO);
                tempoPosicionando += DT;
                if (!elevador.noObjetivo() || !(Math.abs(posicao - marcaParado) <= MOVIMENTO_PARADO_ROT)) {
                    marcaParado = posicao;   // andou (ou ainda não chegou): recomeça a contar
                    tempoParado = 0.0;
                } else {
                    tempoParado += DT;
                }
                if (tempoParado >= TEMPO_PARADO_S) {
                    fase = Fase.SUBINDO;
                    empurrao = 0.0;
                    rearmar(posicao);
                    publicarEstado("Subindo");
                } else if (tempoPosicionando > TEMPO_POSICIONAR_S) {
                    abortar("Abortado: não chegou na posição inicial");
                }
                return;   // o controle normal está mandando
            }
            case SUBINDO -> {
                referencia = Math.max(referencia, posicao);   // ponto mais baixo (cai se 0 V não segura)
                if (andou(referencia - posicao, posicao)) {
                    subirV = tensaoInicio;
                    SmartDashboard.putNumber(CHAVE + "SubirV", subirV);   // já mostra a primeira medida
                    Logger.recordOutput(CHAVE + "SubirV", subirV);
                    fase = Fase.DESCENDO;
                    rearmar(posicao);
                    publicarEstado("Descendo");
                } else {
                    empurrao += RAMPA_V_POR_S * DT;
                }
            }
            case DESCENDO -> {
                referencia = Math.min(referencia, posicao);   // ponto mais alto (ainda sobe embalado)
                if (andou(posicao - referencia, posicao)) {
                    descerV = tensaoInicio;
                    publicarResultados();
                    terminou = true;
                    fase = Fase.FIM;
                    publicarEstado("Concluído");
                    return;
                }
                empurrao -= RAMPA_V_POR_S * DT;
            }
            case FIM -> { return; }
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
        // Vale também se ele parou no meio do "Posicionando" (perfil ainda andando).
        elevador.segurarAqui();
        if (interrupted) publicarEstado("Interrompido");
    }

    /** Começa a medir uma fase a partir desta posição. */
    private void rearmar(double posicao) {
        referencia = posicao;
        tensaoInicio = empurrao;
        progressoMarca = 0.0;
        tempoSemProgresso = 0.0;
    }

    /**
     * O carro andou de verdade nesta fase? {@code deslocamento} é quanto ele andou no sentido da
     * fase desde a referência. Guarda em {@link #tensaoInicio} o empurrão do começo do movimento.
     */
    private boolean andou(double deslocamento, double posicao) {
        if (deslocamento < INICIO_MOVIMENTO_ROT) {
            tensaoInicio = empurrao;          // ainda parado: o começo do movimento é daqui para frente
            progressoMarca = deslocamento;
            tempoSemProgresso = 0.0;
            return false;
        }
        if (deslocamento >= DESLOCAMENTO_ROT) return true;
        if (deslocamento - progressoMarca > PASSO_ENCODER_ROT) {
            progressoMarca = deslocamento;    // continua andando
            tempoSemProgresso = 0.0;
        } else {
            tempoSemProgresso += DT;
            if (tempoSemProgresso > TEMPO_FOLGA_S) rearmar(posicao);   // parou: era folga
        }
        return false;
    }

    private void abortar(String estado) {
        terminou = true;
        fase = Fase.FIM;
        publicarEstado(estado);
    }

    private void publicarResultados() {
        double[] r = calcular(subirV, descerV);
        String[] nomes = {"KS", "KG", "SubirV", "DescerV"};
        double[] valores = {r[0], r[1], subirV, descerV};
        for (int i = 0; i < nomes.length; i++) {
            SmartDashboard.putNumber(CHAVE + nomes[i], valores[i]);
            Logger.recordOutput(CHAVE + nomes[i], valores[i]);
        }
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
