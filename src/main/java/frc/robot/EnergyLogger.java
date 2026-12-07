package frc.robot;

import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Set;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.util.datalog.BooleanLogEntry;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.util.datalog.DoubleArrayLogEntry;
import edu.wpi.first.util.datalog.DoubleLogEntry;
import edu.wpi.first.util.datalog.StringLogEntry;
import edu.wpi.first.wpilibj.DataLogManager;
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

/**
 * Grava no arquivo .wpilog tudo que o Relatorio de Energia precisa
 * (tools/relatorio-energia/index.html).
 *
 * Todas as entradas ficam sob "Energia/". Os valores so sao gravados quando mudam,
 * para o arquivo nao crescer a toa. Chame {@link #periodic()} no robotPeriodic.
 */
public class EnergyLogger {

    private static final String P = "Energia/";

    private final DataLog log;
    private final PowerDistribution pdh;

    private final DoubleLogEntry tensaoBateria;
    private final DoubleLogEntry correnteTotal;
    private final DoubleArrayLogEntry correnteCanais;
    private final DoubleLogEntry temperaturaPdh;
    private final BooleanLogEntry brownout;
    private final StringLogEntry modo;
    private final StringLogEntry comandos;

    private final List<MotorLog> motores = new ArrayList<>();
    private final List<BaseStatusSignal> sinaisTalon = new ArrayList<>();
    private final Set<String> comandosAtivos = new LinkedHashSet<>();
    private int ciclo = 0;

    /** Logo após o boot o PDH ainda não mandou a 1ª mensagem CAN e a leitura dá "CAN Receive has Timed Out". */
    private static final double ESPERA_PDH_S = 1.0;
    private final double inicio = Timer.getFPGATimestamp();

    public EnergyLogger(RobotContainer container) {
        CommandSwerveDrivetrain drivetrain = container.drivetrain;
        // NetworkTables fica fora do log: o SmartDashboard ja tem muita coisa e encheria o roboRIO.
        DataLogManager.logNetworkTables(false);
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());
        log = DataLogManager.getLog();

        pdh = new PowerDistribution(Constants.PDH_ID, ModuleType.kRev);

        tensaoBateria = new DoubleLogEntry(log, P + "Bateria/Tensao", "V");
        correnteTotal = new DoubleLogEntry(log, P + "PDH/CorrenteTotal", "A");
        correnteCanais = new DoubleArrayLogEntry(log, P + "PDH/Canais", "A");
        temperaturaPdh = new DoubleLogEntry(log, P + "PDH/Temperatura", "C");
        brownout = new BooleanLogEntry(log, P + "Brownout");
        modo = new StringLogEntry(log, P + "Modo");
        comandos = new StringLogEntry(log, P + "Comandos");

        // ---------------- Motores ----------------
        // SparkMax: limite esperado = o smartCurrentLimit do globalConfig em Robot.robotInit.
        adicionarSpark(container.ElevatorSub.Elevator_SPKE, ElevatorConstants.Elev_ME, "Elevador E", "Elevador", "elevador");
        adicionarSpark(container.ElevatorSub.Elevator_SPKD, ElevatorConstants.Elev_MD, "Elevador D", "Elevador", "elevador");
        adicionarSpark(container.InclinerSub.Angle_SPKE, InclinerConstants.Ang_ME, "Ângulo E", "Ângulo", "angulo");
        adicionarSpark(container.InclinerSub.Angle_SPKD, InclinerConstants.Ang_MD, "Ângulo D", "Ângulo", "angulo");
        // Pivo e diferencial: cada motor tem saida propria, entao fica fora do alerta de par.
        adicionarSpark(container.PivotSub.Pivot1, PivotConstants.Inc_Up, "Pivô A", "Pivô", null);
        adicionarSpark(container.PivotSub.Pivot2, PivotConstants.Inc_Down, "Pivô B", "Pivô", null);
        adicionarSpark(container.In_Out_Sub.Manipulator_SPK, In_Out_Constants.Intake_Motor, "Manipulador", "Manipulador", null);

        // TalonFX do swerve: ordem dos modulos em TunerConstants = FE, FD, TE, TD.
        String[] modulos = {"FE", "FD", "TE", "TD"};
        for (int i = 0; i < modulos.length; i++) {
            var modulo = drivetrain.getModule(i);
            // Tracao: limite de corrente de ALIMENTACAO (70 A). Direcao: limite de ESTATOR (60 A).
            adicionarTalon(modulo.getDriveMotor(), "Tração " + modulos[i], "Tração swerve", 70, "supply");
            adicionarTalon(modulo.getSteerMotor(), "Direção " + modulos[i], "Direção swerve", 60, "estator");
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
        new StringLogEntry(log, P + "Mapa", "json").append(json.toString());

        // Comandos ativos (contexto dos alertas)
        CommandScheduler.getInstance().onCommandInitialize(c -> mudouComando(c, true));
        CommandScheduler.getInstance().onCommandFinish(c -> mudouComando(c, false));
        CommandScheduler.getInstance().onCommandInterrupt(c -> mudouComando(c, false));
    }

    public void periodic() {
        tensaoBateria.update(r(RobotController.getBatteryVoltage(), 0.01));
        if (Timer.getFPGATimestamp() - inicio >= ESPERA_PDH_S) {
            correnteTotal.update(r(pdh.getTotalCurrent(), 0.1));
            if (ciclo++ % 10 == 0) { // canais a 5 Hz: o array de 24 valores e o que mais pesa no arquivo
                double[] canais = pdh.getAllCurrents();
                for (int i = 0; i < canais.length; i++) canais[i] = r(canais[i], 0.1);
                correnteCanais.update(canais);
                temperaturaPdh.update(r(pdh.getTemperature(), 1));
            }
        }
        brownout.update(RobotController.isBrownedOut());
        modo.update(modoAtual());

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
        comandos.append(String.join(", ", comandosAtivos));
    }

    private void adicionarSpark(SparkMax spark, int id, String nome, String mecanismo, String par) {
        motores.add(new SparkLog(log, spark, id, nome, mecanismo, par));
    }

    private void adicionarTalon(TalonFX talon, String nome, String mecanismo, double limite, String tipoLimite) {
        TalonLog t = new TalonLog(log, talon, nome, mecanismo, limite, tipoLimite);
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
        final DoubleLogEntry corrente, tensao, saida, temperatura, velocidade;

        MotorLog(DataLog log, int id, String nome, String mecanismo) {
            this.id = id;
            this.nome = nome;
            this.mecanismo = mecanismo;
            String base = P + "Motor/" + id + "/";
            corrente = new DoubleLogEntry(log, base + "Corrente", "A");
            tensao = new DoubleLogEntry(log, base + "Tensao", "V");
            saida = new DoubleLogEntry(log, base + "Saida");
            temperatura = new DoubleLogEntry(log, base + "Temperatura", "C");
            velocidade = new DoubleLogEntry(log, base + "Velocidade", "RPM");
        }

        abstract void gravar();

        abstract String json();
    }

    private static class SparkLog extends MotorLog {
        final SparkMax spark;
        final String par;
        final int limiteLido;
        final String idleLido;

        SparkLog(DataLog log, SparkMax spark, int id, String nome, String mecanismo, String par) {
            super(log, id, nome, mecanismo);
            this.spark = spark;
            this.par = par;
            // Le de volta o que esta REALMENTE no controlador (uma vez so, no inicio).
            this.limiteLido = spark.configAccessor.getSmartCurrentLimit();
            this.idleLido = spark.configAccessor.getIdleMode().name();
        }

        @Override
        void gravar() {
            corrente.update(r(spark.getOutputCurrent(), 0.1));
            tensao.update(r(spark.getBusVoltage(), 0.05));
            saida.update(r(spark.getAppliedOutput(), 0.01));
            temperatura.update(r(spark.getMotorTemperature(), 1));
            velocidade.update(r(spark.getEncoder().getVelocity(), 10));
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
        final DoubleLogEntry correnteEstator;
        final double limite;
        final String tipoLimite;

        TalonLog(DataLog log, TalonFX talon, String nome, String mecanismo, double limite, String tipoLimite) {
            super(log, talon.getDeviceID(), nome, mecanismo);
            this.limite = limite;
            this.tipoLimite = tipoLimite;
            sSupply = talon.getSupplyCurrent();
            sEstator = talon.getStatorCurrent();
            sTensao = talon.getSupplyVoltage();
            sSaida = talon.getDutyCycle();
            sVelocidade = talon.getRotorVelocity();
            sTemp = talon.getDeviceTemp();
            correnteEstator = new DoubleLogEntry(log, P + "Motor/" + id + "/CorrenteEstator", "A");
        }

        List<BaseStatusSignal> rapidos() {
            return List.of(sSupply, sEstator, sTensao, sSaida, sVelocidade);
        }

        @Override
        void gravar() {
            corrente.update(r(sSupply.getValueAsDouble(), 0.1));
            correnteEstator.update(r(sEstator.getValueAsDouble(), 0.1));
            tensao.update(r(sTensao.getValueAsDouble(), 0.05));
            saida.update(r(sSaida.getValueAsDouble(), 0.01));
            temperatura.update(r(sTemp.getValueAsDouble(), 1));
            velocidade.update(r(sVelocidade.getValueAsDouble() * 60.0, 10)); // rps -> RPM
        }

        @Override
        String json() {
            return "{\"id\":" + id + ",\"nome\":" + texto(nome) + ",\"mecanismo\":" + texto(mecanismo)
                + ",\"tipo\":\"TalonFX\",\"limite\":" + limite + ",\"tipoLimite\":" + texto(tipoLimite)
                + ",\"limiteLido\":null,\"idleLido\":null,\"par\":null}";
        }
    }
}
