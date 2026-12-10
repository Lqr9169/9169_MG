package frc.robot.simulation;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;

/** Ajudantes dos testes de simulação. */
final class SimTestUtil {
    private SimTestUtil() {}

    private static int proximoId = 1;

    /**
     * ID de CAN novo para cada SparkMax de teste. A REV mantém o dispositivo simulado depois do
     * close(), então reaproveitar um ID faz o SparkMax novo ler o encoder do antigo.
     */
    static int novoIdCan() {
        if (proximoId > 62) throw new IllegalStateException("acabaram os IDs de CAN para os testes");
        return proximoId++;
    }

    static void iniciarHal() {
        HAL.initialize(500, 0);
        habilitar(true);
    }

    static void habilitar(boolean habilitado) {
        DriverStationSim.setEnabled(habilitado);
        DriverStationSim.notifyNewData();
    }

    static void desabilitar() {
        habilitar(false);
    }

    /**
     * Chama {@code passo} a cada {@link SimConstants#DT} durante {@code segundos}, avançando o
     * relógio simulado como no robô (a REV só atualiza o que o código lê quando o tempo passa).
     */
    static void rodar(Runnable passo, double segundos) {
        int n = (int) Math.round(segundos / SimConstants.DT);
        for (int i = 0; i < n; i++) {
            passo.run();
            SimHooks.stepTiming(SimConstants.DT);
        }
    }
}
