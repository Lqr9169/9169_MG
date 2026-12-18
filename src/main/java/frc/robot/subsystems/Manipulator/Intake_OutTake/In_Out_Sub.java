package frc.robot.subsystems.Manipulator.Intake_OutTake;

import static frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants.*;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.Logger;


/**
 * Rolo da garra, controlado em volts.
 *
 * Estados (gravados em Intake/Estado):
 * - Puxando: rolo ligado para pegar a peça; a detecção da peça está contando;
 * - ComPeca: a peça entrou; o rolo segura com {@link In_Out_Constants#Tensao_Hold};
 * - Soltando: rolo ao contrário, a peça sai;
 * - Parado: rolo desligado.
 *
 * "Tem peça" é guardado à parte ({@link #temPeca()}): continua depois de desabilitar e habilitar,
 * e só acaba ao soltar ou no reset ({@link #limparPeca()}). Desabilitado, o motor não recebe tensão.
 */
public class In_Out_Sub extends SubsystemBase{

    private static final double DT = 0.02;   // um ciclo do robô, em segundos

    private final IntakeIO io;
    private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();   // leituras do ciclo, gravadas no log

    /** Corrente do motor do rolo, em ampères. Sobe quando a peça entra e trava o rolo. */
    public double corrente;

    private String estado = "Parado";
    private double tensaoPedida = 0;
    private boolean temPeca = false;
    /** Fica true no ciclo em que a detecção confirma a peça; volta a false ao puxar ou soltar de novo. */
    private boolean pegou = false;
    /** Tempo desde puxar(), em segundos (contado no periodic). */
    private double tempoPuxando = 0;
    /** Tempo seguido com corrente acima do limite, em segundos (contado no periodic). */
    private double tempoCorrenteAlta = 0;
    /** Último limite de corrente mandado à IO. Começa no normal, que o IntakeIOSpark já configura. */
    private int limiteEnviado = Constants.LIMITE_CORRENTE_SPARK;

    public In_Out_Sub(IntakeIO io){
        this.io = io;
    }

    /** Liga o rolo para pegar a peça e recomeça a contagem da detecção. */
    public void puxar(double volts) {
        estado = "Puxando";
        tensaoPedida = volts;
        pegou = false;
        tempoPuxando = 0;
        tempoCorrenteAlta = 0;
    }

    /** Liga o rolo ao contrário: a peça sai. */
    public void soltar(double volts) {
        estado = "Soltando";
        tensaoPedida = volts;
        temPeca = false;
        pegou = false;
    }

    /** Desliga o rolo. Não mexe em "tem peça": o comando padrão volta a segurar se tiver. */
    public void parar() {
        estado = "Parado";
        tensaoPedida = 0;
    }

    /** Rolo na tensão de segurar a peça. */
    private void segurar() {
        estado = "ComPeca";
        tensaoPedida = Tensao_Hold;
    }

    /** True a partir do ciclo em que a detecção confirmou a peça (desde o último puxar). */
    public boolean pegouPeca() {
        return pegou;
    }

    public boolean temPeca() {
        return temPeca;
    }

    /** Estado do rolo: Puxando, ComPeca, Soltando ou Parado (o mesmo de Intake/Estado). */
    public String getEstado() {
        return estado;
    }

    /** Só a simulação usa: o robô começa a partida já com o cubo. */
    public void preCarregar() {
        temPeca = true;
    }

    /** Esquece a peça e para o rolo (reset, Absolute0). */
    public void limparPeca() {
        temPeca = false;
        pegou = false;
        parar();
    }

    /**
     * Comando padrão do rolo: segura a peça se tiver, senão deixa parado. Só roda quando nenhum
     * outro comando usa o intake, então não briga com coletar ou soltar.
     */
    public Command comandoSegurar() {
        return run(() -> {
            if (temPeca) segurar();
            else if (!estado.equals("Parado")) parar();
        }).withName("IntakeSegurar");
    }

    @Override
    public void periodic() {
        // Lê o hardware e grava no log (no replay, as leituras vêm do log em vez do hardware).
        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
        corrente = inputs.correnteAmps;

        boolean desabilitado = DriverStation.isDisabled();

        // Detecção da peça: só puxando, e só depois do pico de corrente da partida.
        if (estado.equals("Puxando") && !desabilitado) {
            tempoPuxando += DT;
            if (tempoPuxando >= TEMPO_IGNORAR_PARTIDA_S - 1e-9) {
                tempoCorrenteAlta = corrente >= LIMITE_PECA_AMPS ? tempoCorrenteAlta + DT : 0;
                if (tempoCorrenteAlta >= TEMPO_PECA_S - 1e-9) {
                    temPeca = true;
                    pegou = true;
                    segurar();   // já para de empurrar com força; o comando padrão continua segurando
                }
            }
        }

        // Limite de corrente: baixo segurando a peça, normal no resto. Só manda quando muda
        // (configurar o SparkMax a cada ciclo ocuparia o CAN à toa).
        int limite = estado.equals("ComPeca") ? LIMITE_CORRENTE_SEGURAR_AMPS : Constants.LIMITE_CORRENTE_SPARK;
        if (limite != limiteEnviado) {
            io.setLimiteCorrente(limite);
            limiteEnviado = limite;
        }

        // Desabilitado, nada de tensão (a peça continua marcada).
        double volts = desabilitado ? 0 : tensaoPedida;
        io.setTensao(volts);

        // Elastic lê o SmartDashboard; o Logger grava o mesmo valor no log da partida.
        SmartDashboard.putNumber("Robot/In_Out/Position", inputs.posicaoRotacoes);
        Logger.recordOutput("Robot/In_Out/Position", inputs.posicaoRotacoes);
        SmartDashboard.putNumber("Robot/In_Out/Corrente", corrente);
        Logger.recordOutput("Robot/In_Out/Corrente", corrente);

        Logger.recordOutput("Intake/Estado", estado);
        Logger.recordOutput("Intake/TensaoPedida", volts);
        Logger.recordOutput("Intake/Corrente", corrente);
        Logger.recordOutput("Intake/TemPeca", temPeca);
        Logger.recordOutput("Intake/LimiteCorrente", limiteEnviado);
    }
}