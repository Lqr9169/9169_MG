package frc.robot.commands;


import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.FunctionalCommand;
import frc.robot.Constants;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


/**
 * Coleta (botão B e autônomo "coleta"), em duas partes:
 * - {@link #ateAPeca}: elevador → rotação + inclinador → rolo puxa + garra inclina, até a peça;
 * - {@link #voltarAoTransporte}: inclinador, garra e rotação na posição de transporte.
 */
public final class sequential_Intake {

    private sequential_Intake() {}

    /** Nome da volta ao transporte (aparece no log de comandos). */
    public static final String NOME_VOLTA = "VoltarAoTransporte";

    /**
     * A volta só mexe o inclinador com o carro do elevador abaixo disto (cm; era −3 rotações).
     * No robô (log 15-53-58), um toque rápido no B com o elevador no alto (−20) mandava o elevador
     * descer e, junto, a torre de 23 para 45: com o carro descendo rápido, a torre ficava 10° atrás
     * do perfil, passava 8–9° do objetivo e balançava (e, uma vez, levou a garra a oscilar).
     */
    public static final double ELEVADOR_BAIXO_CM = 3.8;
    /** Espera máxima pelo elevador antes de seguir a volta mesmo assim. */
    public static final double ESPERA_ELEVADOR_S = 1.5;

    /** ESTIMATIVA: no autônomo não há botão para soltar; sem peça em 3 s, desiste e volta. */
    public static final double TEMPO_LIMITE_AUTONOMO_S = 3.0;

    /**
     * Até a peça: termina sozinho quando o rolo pega a peça (o In_Out_Sub já passa a segurar).
     * Cancelado antes disso, o Intake_CMD para o rolo.
     */
    public static Command ateAPeca(Pivot_Sub PivotSub, double setpointMA, double setpointMR,
                                   In_Out_Sub In_Out_Sub, double velo_In,
                                   Incliner_Sub InclinerSub, double InclinerSet,
                                   Elevator_Sub Elevator, double SetElevator) {
        return Commands.sequence(
            // Tempo limite: com o elevador já perto de baixo (ex.: −0,24 indo para −1), o erro fica
            // pouco acima da tolerância (0,5) e o P (0,039) dá só ~3% de saída, que não move o
            // elevador. Sem o limite, o comando nunca terminava e o botão B não fazia nada
            // (visto no log de 11/12: 37 apertos de B, elevador parado em −0,24).
            new Elevator_CMD(Elevator, SetElevator).withTimeout(1.5),
            Commands.parallel(
                new Rotation_CMD(PivotSub, setpointMR).withTimeout(0.5),
                new Angle_CMD(InclinerSub, InclinerSet)
            ),
            Commands.deadline(
                new Intake_CMD(In_Out_Sub, velo_In),
                new Tilt_CMD(PivotSub, setpointMA)
            )
        ).withName("AteAPeca");
    }

    /**
     * Volta à posição de transporte (a do fim da sequência antiga), com os tempos limite de hoje.
     * Não usa o intake: o comando padrão dele segura a peça, se tiver, ou deixa o rolo parado.
     * Primeiro espera o carro do elevador descer (sem mandar nele: só lê a posição).
     */
    public static Command voltarAoTransporte(Pivot_Sub PivotSub, Incliner_Sub InclinerSub, Elevator_Sub Elevator) {
        return Commands.sequence(
            Commands.waitUntil(() -> Elevator.getAlturaCm() < ELEVADOR_BAIXO_CM).withTimeout(ESPERA_ELEVADOR_S),
            Commands.parallel(
                new Angle_CMD(InclinerSub, Constants.Ang_Default),
                new Tilt_CMD(PivotSub, Constants.Inc_Default).withTimeout(0.5)
            ),
            new Rotation_CMD(PivotSub, Constants.Rot0).withTimeout(0.5)
        ).withName(NOME_VOLTA);
    }

    /**
     * Botão B (whileTrue): até a peça enquanto apertado; ao terminar (pegou a peça) ou ao soltar o B
     * antes, agenda a volta como um comando próprio, que o botão não cancela.
     *
     * O finallyDo roda uma vez só por execução (no end(), terminando ou cancelado), então a volta
     * começa uma vez só. Ela não é agendada direto dentro do end(): ao soltar o B, o scheduler
     * cancela o comando fora do laço dele, e um schedule() ali entra na hora, ainda com a garra
     * presa ao comando que está terminando; logo depois o scheduler libera os requisitos do comando
     * que terminou e apaga junto os da volta (ela rodaria sem ser dona da garra e do inclinador, e
     * outro comando não a interromperia). Por isso o end() só agenda {@link #agendarVolta}, sem
     * requisitos, que no ciclo seguinte do scheduler agenda a volta, com tudo já liberado.
     */
    public static Command coletaTeleop(Pivot_Sub PivotSub, double setpointMA, double setpointMR,
                                       In_Out_Sub In_Out_Sub, double velo_In,
                                       Incliner_Sub InclinerSub, double InclinerSet,
                                       Elevator_Sub Elevator, double SetElevator) {
        return ateAPeca(PivotSub, setpointMA, setpointMR, In_Out_Sub, velo_In, InclinerSub, InclinerSet, Elevator, SetElevator)
            .finallyDo(() -> CommandScheduler.getInstance().schedule(agendarVolta(PivotSub, InclinerSub, Elevator)));
    }

    /**
     * Agenda a volta no execute() (dentro do laço do scheduler, que a põe na fila e a inicia no fim
     * do ciclo). Se outro comando já pegou a garra ou o inclinador (o piloto apertou outra
     * sequência e ela interrompeu a coleta), não volta: o comando novo manda.
     */
    private static Command agendarVolta(Pivot_Sub PivotSub, Incliner_Sub InclinerSub, Elevator_Sub Elevator) {
        return new FunctionalCommand(
            () -> {},
            () -> {
                CommandScheduler scheduler = CommandScheduler.getInstance();
                if (scheduler.requiring(PivotSub) == null && scheduler.requiring(InclinerSub) == null) {
                    scheduler.schedule(voltarAoTransporte(PivotSub, InclinerSub, Elevator));
                }
            },
            interrompido -> {},
            () -> true
        ).withName("AgendarVolta");
    }

    /** Autônomo "coleta": até a peça com tempo limite, depois a volta. */
    public static Command coletaAutonomo(Pivot_Sub PivotSub, double setpointMA, double setpointMR,
                                         In_Out_Sub In_Out_Sub, double velo_In,
                                         Incliner_Sub InclinerSub, double InclinerSet,
                                         Elevator_Sub Elevator, double SetElevator) {
        return ateAPeca(PivotSub, setpointMA, setpointMR, In_Out_Sub, velo_In, InclinerSub, InclinerSet, Elevator, SetElevator)
            .withTimeout(TEMPO_LIMITE_AUTONOMO_S)
            .andThen(voltarAoTransporte(PivotSub, InclinerSub, Elevator))
            .withName("Coleta");
    }
}
