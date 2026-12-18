package frc.robot;

import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.PowerDistribution.ModuleType;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Elevator.ElevatorConstants;
import frc.robot.subsystems.Incliner.InclinerConstants;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants;
import frc.robot.subsystems.Manipulator.Pivot.PivotConstants;
import org.littletonrobotics.junction.Logger;

/**
 * Grava no log do AdvantageKit tudo que o Relatorio de Energia precisa
 * (tools/relatorio-energia/index.html).
 *
 * Todas as entradas ficam sob "Energia/" (no arquivo: "/RealOutputs/Energia/...").
 * O AdvantageKit so escreve no arquivo quando o valor muda; por isso os valores sao
 * arredondados com r(): o ruido dos sensores nao gera registros novos.
 * Chame {@link #periodic()} no robotPeriodic (thread principal: o Logger nao aceita outras).
 */
public class EnergyLogger {

    private static final String P = "Energia/";

    private final PowerDistribution pdh;
    /** Lista de motores em JSON; gravada em todo ciclo, mas so vai para o arquivo uma vez (nao muda). */
    private final String mapa;

    private final List<MotorLog> motores = new ArrayList<>();
    private final List<BaseStatusSignal> sinaisTalon = new ArrayList<>();
    private final Set<String> comandosAtivos = new LinkedHashSet<>();
    private int ciclo = 0;

    /** Logo após o boot o PDH ainda não mandou a 1ª mensagem CAN e a leitura dá "CAN Receive has Timed Out". */
    private static final double ESPERA_PDH_S = 1.0;
    private final double inicio = Timer.getFPGATimestamp();

    public EnergyLogger(RobotContainer container) {
        CommandSwerveDrivetrain drivetrain = container.drivetrain;
        // O arquivo .wpilog agora e o do AdvantageKit (Robot.iniciarLogger). Antes aqui havia
        // DataLogManager.start(), que criava um SEGUNDO arquivo por partida no pendrive.
        pdh = new PowerDistribution(Constants.PDH_ID, ModuleType.kRev);

        // ---------------- Motores ----------------
        // SparkMax: limite esperado = o smartCurrentLimit (LIMITE_CORRENTE_SPARK) configurado em cada IOSpark.
        if (container.elevatorHardware != null) {
            adicionarSpark(container.elevatorHardware.lider(), ElevatorConstants.Elev_ME, "Elevador E", "Elevador", "elevador");
            adicionarSpark(container.elevatorHardware.seguidor(), ElevatorConstants.Elev_MD, "Elevador D", "Elevador", "elevador");
        }
        if (container.inclinerHardware != null) {
            adicionarSpark(container.inclinerHardware.lider(), InclinerConstants.Ang_ME, "Ângulo E", "Ângulo", "angulo");
            adicionarSpark(container.inclinerHardware.seguidor(), InclinerConstants.Ang_MD, "Ângulo D", "Ângulo", "angulo");
        }
        // Pivo e diferencial: cada motor tem saida propria, entao fica fora do alerta de par.
        if (container.pivotHardware != null) {
            adicionarSpark(container.pivotHardware.motorA(), PivotConstants.Inc_Up, "Pivô A", "Pivô", null);
            adicionarSpark(container.pivotHardware.motorB(), PivotConstants.Inc_Down, "Pivô B", "Pivô", null);
        }
        if (container.intakeHardware != null) {
            adicionarSpark(container.intakeHardware.motor(), In_Out_Constants.Intake_Motor, "Manipulador", "Manipulador", null);
        }

        // TalonFX do swerve: ordem dos modulos em TunerConstants = FE, FD, TE, TD.
        String[] modulos = {"FE", "FD", "TE", "TD"};
        for (int i = 0; i < modulos.length; i++) {
            var modulo = drivetrain.getModule(i);
            // Tracao: limite de corrente de ALIMENTACAO (40 A). Direcao: limite de ESTATOR (40 A).
            // Mesmos valores do TunerConstants (driveInitialConfigs / steerInitialConfigs).
            adicionarTalon(modulo.getDriveMotor(), "Tração " + modulos[i], "Tração swerve", 40, "supply");
            adicionarTalon(modulo.getSteerMotor(), "Direção " + modulos[i], "Direção swerve", 40, "estator");
        }
        // Temperatura muda devagar; o resto a 50 Hz para acompanhar o loop.
        List<BaseStatusSignal> temperaturas = new ArrayList<>();
        List<BaseStatusSignal> rapidos = new ArrayList<>();
        for (MotorLog m : motores) {
            if (m instanceof TalonLog t) {
                temperaturas.add(t.sTemp);
                rapidos.addAll(t.rapidos());
            }
        }
        BaseStatusSignal.setUpdateFrequencyForAll(50, rapidos);
        BaseStatusSignal.setUpdateFrequencyForAll(4, temperaturas);

        // Mapa: a pagina do relatorio le isto e nao precisa de configuracao.
        StringBuilder json = new StringBuilder("{\"pdhId\":" + Constants.PDH_ID + ",\"motores\":[");
        for (int i = 0; i < motores.size(); i++) {
            if (i > 0) json.append(',');
            json.append(motores.get(i).json());
        }
        json.append("]}");
        mapa = json.toString();

        // Comandos ativos (contexto dos alertas)
        CommandScheduler.getInstance().onCommandInitialize(c -> mudouComando(c, true));
        CommandScheduler.getInstance().onCommandFinish(c -> mudouComando(c, false));
        CommandScheduler.getInstance().onCommandInterrupt(c -> mudouComando(c, false));
    }

    public void periodic() {
        Logger.recordOutput(P + "Mapa", mapa);
        Logger.recordOutput(P + "Bateria/Tensao", r(RobotController.getBatteryVoltage(), 0.01));
        if (Timer.getFPGATimestamp() - inicio >= ESPERA_PDH_S) {
            Logger.recordOutput(P + "PDH/CorrenteTotal", r(pdh.getTotalCurrent(), 0.1));
            if (ciclo++ % 10 == 0) { // canais a 5 Hz: o array de 24 valores e o que mais pesa no arquivo
                double[] canais = pdh.getAllCurrents();
                for (int i = 0; i < canais.length; i++) canais[i] = r(canais[i], 0.1);
                Logger.recordOutput(P + "PDH/Canais", canais);
                Logger.recordOutput(P + "PDH/Temperatura", r(pdh.getTemperature(), 1));
            }
        }
        Logger.recordOutput(P + "Brownout", RobotController.isBrownedOut());
        Logger.recordOutput(P + "Modo", modoAtual());
        Logger.recordOutput(P + "Comandos", String.join(", ", comandosAtivos));

        BaseStatusSignal.refreshAll(sinaisTalon); // nao bloqueia
        for (MotorLog m : motores) {
            m.gravar();
        }
    }

    // ------------------------------------------------------------------------

    private static String modoAtual() {
        if (DriverStation.isDisabled()) return "Desabilitado";
        if (DriverStation.isAutonomous()) return "Autônomo";
        if (DriverStation.isTest()) return "Teste";
        return "Teleop";
    }

    private void mudouComando(Command c, boolean iniciou) {
        if (iniciou) {
            comandosAtivos.add(c.getName());
        } else {
            comandosAtivos.remove(c.getName());
        }
        // gravado em periodic(): o Logger guarda o estado de cada ciclo de 20 ms
    }

    private void adicionarSpark(SparkMax spark, int id, String nome, String mecanismo, String par) {
        motores.add(new SparkLog(spark, id, nome, mecanismo, par));
    }

    private void adicionarTalon(TalonFX talon, String nome, String mecanismo, double limite, String tipoLimite) {
        TalonLog t = new TalonLog(talon, nome, mecanismo, limite, tipoLimite);
        motores.add(t);
        sinaisTalon.addAll(t.rapidos());
        sinaisTalon.add(t.sTemp);
    }

    /** Arredonda para o passo dado: o ruido dos sensores nao gera registros novos no log. */
    static double r(double valor, double passo) {
        return Math.round(valor / passo) * passo;
    }

    private static String texto(String s) {
        return s == null ? "null" : "\"" + s.replace("\"", "'") + "\"";
    }

    // ------------------------------------------------------------------------

    private abstract static class MotorLog {
        final int id;
        final String nome, mecanismo;
        /** Prefixo das entradas deste motor: Energia/Motor/<id>/ */
        final String base;

        MotorLog(int id, String nome, String mecanismo) {
            this.id = id;
            this.nome = nome;
            this.mecanismo = mecanismo;
            this.base = P + "Motor/" + id + "/";
        }

        /** Grava os 5 valores comuns (unidades: A, V, -1..1, °C, RPM). */
        void gravarComuns(double corrente, double tensao, double saida, double temperatura, double velocidadeRpm) {
            Logger.recordOutput(base + "Corrente", r(corrente, 0.1));
            Logger.recordOutput(base + "Tensao", r(tensao, 0.05));
            Logger.recordOutput(base + "Saida", r(saida, 0.01));
            Logger.recordOutput(base + "Temperatura", r(temperatura, 1));
            Logger.recordOutput(base + "Velocidade", r(velocidadeRpm, 10));
        }

        abstract void gravar();

        abstract String json();
    }

    private static class SparkLog extends MotorLog {
        final SparkMax spark;
        final String par;
        final int limiteLido;
        final String idleLido;

        SparkLog(SparkMax spark, int id, String nome, String mecanismo, String par) {
            super(id, nome, mecanismo);
            this.spark = spark;
            this.par = par;
            // Le de volta o que esta REALMENTE no controlador (uma vez so, no inicio).
            this.limiteLido = spark.configAccessor.getSmartCurrentLimit();
            this.idleLido = spark.configAccessor.getIdleMode().name();
        }

        @Override
        void gravar() {
            gravarComuns(spark.getOutputCurrent(), spark.getBusVoltage(), spark.getAppliedOutput(),
                spark.getMotorTemperature(), spark.getEncoder().getVelocity());
        }

        @Override
        String json() {
            return "{\"id\":" + id + ",\"nome\":" + texto(nome) + ",\"mecanismo\":" + texto(mecanismo)
                + ",\"tipo\":\"SparkMax\",\"limite\":" + Constants.LIMITE_CORRENTE_SPARK
                + ",\"tipoLimite\":\"motor\",\"limiteLido\":" + limiteLido
                + ",\"idleLido\":" + texto(idleLido) + ",\"par\":" + texto(par) + "}";
        }
    }

    private static class TalonLog extends MotorLog {
        final StatusSignal<?> sSupply, sEstator, sTensao, sSaida, sVelocidade, sTemp;
        final double limite;
        final String tipoLimite;

        TalonLog(TalonFX talon, String nome, String mecanismo, double limite, String tipoLimite) {
            super(talon.getDeviceID(), nome, mecanismo);
            this.limite = limite;
            this.tipoLimite = tipoLimite;
            sSupply = talon.getSupplyCurrent();
            sEstator = talon.getStatorCurrent();
            sTensao = talon.getSupplyVoltage();
            sSaida = talon.getDutyCycle();
            sVelocidade = talon.getRotorVelocity();
            sTemp = talon.getDeviceTemp();
        }

        List<BaseStatusSignal> rapidos() {
            return List.of(sSupply, sEstator, sTensao, sSaida, sVelocidade);
        }

        @Override
        void gravar() {
            gravarComuns(sSupply.getValueAsDouble(), sTensao.getValueAsDouble(), sSaida.getValueAsDouble(),
                sTemp.getValueAsDouble(), sVelocidade.getValueAsDouble() * 60.0); // rps -> RPM
            Logger.recordOutput(base + "CorrenteEstator", r(sEstator.getValueAsDouble(), 0.1));
        }

        @Override
        String json() {
            return "{\"id\":" + id + ",\"nome\":" + texto(nome) + ",\"mecanismo\":" + texto(mecanismo)
                + ",\"tipo\":\"TalonFX\",\"limite\":" + limite + ",\"tipoLimite\":" + texto(tipoLimite)
                + ",\"limiteLido\":null,\"idleLido\":null,\"par\":null}";
        }
    }
}
