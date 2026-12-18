package frc.robot;


import static edu.wpi.first.units.Units.*;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.commands.sequential_OutTake;
import frc.robot.commands.sequential_outTake_Auto;
import frc.robot.commands.Absolute0;
import frc.robot.commands.DriveToCube;
import frc.robot.commands.ElevatorCaracterizacao_CMD;
import frc.robot.commands.Intake_CMD;
import frc.robot.commands.OutTake_CMD;
import frc.robot.commands.sequential_Intake;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Elevator.ElevatorIO;
import frc.robot.subsystems.Elevator.ElevatorIOSpark;
import frc.robot.subsystems.Elevator.Elevator_Sub;
import frc.robot.subsystems.Incliner.InclinerConstants;
import frc.robot.subsystems.Incliner.InclinerIO;
import frc.robot.subsystems.Incliner.InclinerIOSpark;
import frc.robot.subsystems.Incliner.Incliner_Sub;
import frc.robot.subsystems.Limelight_Vision.CubeVision;
import frc.robot.subsystems.Limelight_Vision.Limelight_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Constants;
import frc.robot.subsystems.Manipulator.Intake_OutTake.In_Out_Sub;
import frc.robot.subsystems.Manipulator.Intake_OutTake.IntakeIO;
import frc.robot.subsystems.Manipulator.Intake_OutTake.IntakeIOSpark;
import frc.robot.subsystems.Manipulator.Pivot.PivotIO;
import frc.robot.subsystems.Manipulator.Pivot.PivotIOSpark;
import frc.robot.subsystems.Manipulator.Pivot.Pivot_Sub;


public class RobotContainer {

    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top
                                                                                        // speed
    private double MediumSpeed = 1.0 * MetersPerSecond.of(3.0).in(MetersPerSecond); // EQUIPE 18/12: era 2.5 (o +15%, 3.45, foi desfeito)
    private double LowSpeed = 1.0 * MetersPerSecond.of(1.5).in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(1.0).in(RadiansPerSecond); // EQUIPE 18/12: 1 volta/s, era 0.75 (o +15%, 1.15, foi desfeito)
                                                                                      // max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    // Sem deadband aqui: a zona morta é aplicada no stick (PilotagemSwerve.curva). Um deadband
    // de 10% da velocidade máxima (0,5 m/s) fazia o robô sair do zero já a 0,5 m/s, num tranco.
    private final SwerveRequest.FieldCentric fieldDrive = new SwerveRequest.FieldCentric()
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors

    private final SwerveRequest.RobotCentric robotDrive = new SwerveRequest.RobotCentric()
        .withDeadband(MaxSpeed * 0.1)
        .withRotationalDeadband(MaxAngularRate * 0.1)
        .withDriveRequestType(DriveRequestType.OpenLoopVoltage);        


    private final PilotagemSwerve pilotagem = new PilotagemSwerve();
    private double ultimoCiclo = Timer.getFPGATimestamp();

    public Rotation2d headingDesejado = new Rotation2d();

    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    //public static final CommandXboxController joystick = new CommandXboxController(0);
    public static final ControlePiloto joystick = new ControlePiloto(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    // Versão do AdvantageKit: aparece no Elastic no mesmo lugar (SmartDashboard/Autonomous)
    // e grava no log qual autônomo foi escolhido em cada partida.
    private final LoggedDashboardChooser<Command> autoChooser;


    private boolean robotCentricMode = false;
    private boolean autonomousMode = false;

    Trigger left_Bumper = joystick.leftBumper();

    // SUBSISTEMAS //
        public final Pivot_Sub PivotSub;
        /** SparkMax 17 e 18 do pivô (só EnergyLogger e simulação usam). Nulo no replay. */
        public final PivotIOSpark pivotHardware;
        public final In_Out_Sub In_Out_Sub;
        /** SparkMax 19 do rolo (só EnergyLogger e simulação usam). Nulo no replay. */
        public final IntakeIOSpark intakeHardware;
        public final Elevator_Sub ElevatorSub;
        public final CubeVision cubeVisionSub;
        /** SparkMax e fim de curso do elevador (só EnergyLogger e simulação usam). Nulo no replay. */
        public final ElevatorIOSpark elevatorHardware;
        public final Incliner_Sub InclinerSub;
        /** SparkMax e Through Bore do inclinador (só EnergyLogger e simulação usam). Nulo no replay. */
        public final InclinerIOSpark inclinerHardware;
        private final Limelight_Sub limelight_Sub;

    // NAMEDCOMMANDS //
        private final NamedCommandsRegistry namedCommandsRegistry;

    public RobotContainer() {
        
        // SUBSISTEMAS //
            // No replay não há hardware: as leituras do pivô vêm do log.
            pivotHardware = Constants.CURRENT_MODE == Constants.Mode.REPLAY ? null : new PivotIOSpark();
            PivotSub = new Pivot_Sub(
                pivotHardware != null ? pivotHardware : new PivotIO() {},
                this::inclinacaoFisicaGraus);   // só é lido no periodic, quando o inclinador já existe
            // No replay não há hardware: as leituras do intake vêm do log.
            intakeHardware = Constants.CURRENT_MODE == Constants.Mode.REPLAY ? null : new IntakeIOSpark();
            In_Out_Sub = new In_Out_Sub(intakeHardware != null ? intakeHardware : new IntakeIO() {});
            // Comando padrão do rolo: segura a peça se tiver, senão fica parado.
            In_Out_Sub.setDefaultCommand(In_Out_Sub.comandoSegurar());
            // No replay não há hardware: as leituras do elevador vêm do log.
            elevatorHardware = Constants.CURRENT_MODE == Constants.Mode.REPLAY ? null : new ElevatorIOSpark();
            ElevatorSub = new Elevator_Sub(
                elevatorHardware != null ? elevatorHardware : new ElevatorIO() {},
                this::inclinacaoFisicaGraus);   // só é lido no periodic, quando o inclinador já existe
            // No replay não há hardware: as leituras do inclinador vêm do log.
            inclinerHardware = Constants.CURRENT_MODE == Constants.Mode.REPLAY ? null : new InclinerIOSpark();
            InclinerSub = new Incliner_Sub(
                inclinerHardware != null ? inclinerHardware : new InclinerIO() {},
                () -> ModeloRobo.alturaDoEncoder(ElevatorSub.getPosicao()));
            limelight_Sub = new Limelight_Sub();
            cubeVisionSub = new CubeVision();

        // NAMEDCOMMANDS //
            namedCommandsRegistry = 
                new NamedCommandsRegistry(PivotSub, In_Out_Sub, ElevatorSub, InclinerSub);
            this.namedCommandsRegistry.registerAllAutoCommands();


        // Caracterização de kS e kG do elevador: botão no dashboard (habilitado, torre em pé)
        SmartDashboard.putData("Elevator/Caracterizar",
            new ElevatorCaracterizacao_CMD(ElevatorSub, this::inclinacaoFisicaGraus));

        // Zera rotação e inclinação da garra onde ela está (usar com a garra visivelmente no 0).
        SmartDashboard.putData("Pivo/ZerarAqui", Commands.runOnce(PivotSub::zerarAqui).ignoringDisable(true));

        autoChooser = new LoggedDashboardChooser<>("Autonomous", AutoBuilder.buildAutoChooser());

        configureBindings();

    }

    /** Inclinação da torre a partir da vertical (0 = em pé): o peso que o elevador sente depende dela. */
    private double inclinacaoFisicaGraus() {
        return InclinerConstants.anguloFisico(InclinerSub.getAnguloGraus());
    }

    private void configureBindings() {

        // PONTUAÇÃO NA MATRIZ //
        
            // PONTUA LEVEL 1 MATRIZ //
            joystick.a().onTrue(
                new sequential_OutTake(
                    PivotSub, Constants.Inc_Mat1, Constants.Rot0,
                    In_Out_Sub, In_Out_Constants.Tensao_Outtake,
                    InclinerSub, Constants.Ang_Mat1,
                    ElevatorSub, Constants.Elev_Mat1
                )
            );

            // PONTUA LEVEL 2 MATRIZ //
            joystick.x().onTrue(
                new sequential_OutTake(
                    PivotSub, Constants.Inc_Mat2,Constants.Rot0,
                    In_Out_Sub, In_Out_Constants.Tensao_Outtake,
                    InclinerSub,Constants.Ang_Mat2,
                    ElevatorSub, Constants.Elev_Mat2
                )
            );

            // PONTUA LEVEL 3 MATRIZ //
            joystick.y().onTrue(
                new sequential_OutTake(
                    PivotSub, Constants.Inc_Mat3, Constants.Rot180,   // EQUIPE 14/12: garra girada na Matriz 3
                    In_Out_Sub, In_Out_Constants.Tensao_Outtake,
                    InclinerSub, Constants.Ang_Mat3,
                    ElevatorSub, Constants.Elev_Mat3
                )
            );


        // PONTUAÇÃO NA TOWER //

            // PONTUA LEVEL 1 TOWER //
                joystick.a().and(left_Bumper).onTrue(
                    new sequential_OutTake(
                        PivotSub, Constants.Inc_Tower1, Constants.Rot0,
                        In_Out_Sub, In_Out_Constants.Tensao_OuttakeT,
                        InclinerSub, Constants.Ang_Tower1,
                        ElevatorSub, Constants.Elev_Tower1
                    )
                );
                
            // PONTUA LEVEL 2 TOWER //
                joystick.x().and(left_Bumper).onTrue(
                    new sequential_OutTake(
                        PivotSub, Constants.Inc_Tower2,Constants.Rot0,
                        In_Out_Sub, In_Out_Constants.Tensao_OuttakeT,
                        InclinerSub,Constants.Ang_Tower2,
                        ElevatorSub, Constants.Elev_Tower2
                    )
                );

            // PONTUA LEVEL 3 TOWER //
                joystick.y().and(left_Bumper).onTrue(
                    new sequential_OutTake(
                        PivotSub, Constants.Inc_Tower3 ,Constants.Rot0,
                        In_Out_Sub, In_Out_Constants.Tensao_OuttakeT,
                        InclinerSub, Constants.Ang_Tower3,
                        ElevatorSub, Constants.Elev_Tower3
                    )
                );
     
        // COLETA //
            // Enquanto apertado: vai até a peça. Com a peça, ou ao soltar o B antes, a garra e o
            // inclinador voltam à posição de transporte (a volta não depende mais do botão).
            joystick.b().whileTrue(
                sequential_Intake.coletaTeleop(
                    PivotSub, Constants.Inc_Intake, Constants.Rot0,
                    In_Out_Sub, In_Out_Constants.Tensao_Intake,
                    InclinerSub, Constants.Ang_Intake,
                    ElevatorSub, Constants.Elev_Default
                )
            );

        // BOTÃO PARA PONTUAR FORA DO SEQUENTIAL //
            joystick.start().onTrue(
                new OutTake_CMD(
                    In_Out_Sub, In_Out_Constants.Tensao_OuttakeT
                )
            );

        // RB FORA DA SEQUÊNCIA: dispara sempre (20%), sem precisar escolher uma posição antes //
            sequential_OutTake.ligarDisparoAvulso(joystick.rightBumper(), In_Out_Sub, In_Out_Constants.Tensao_Disparo_RB);

        // BOTÃO RESET //
            joystick.back().onTrue(
                new Absolute0(
                    ElevatorSub,
                    InclinerSub,
                    PivotSub,
                    In_Out_Sub
                )
            );


            //joystick.leftBumper().whileTrue(new DriveToCube(drivetrain, cubeVisionSub));


        // GIRAR A GARRA 180° (POV para a direita) //
            // Só muda o objetivo da rotação, SEM requisito no pivô (como os gatilhos): não cancela a
            // sequência que estiver rodando. Com requisito, no robô (14/12), o POV no meio da Matriz 3
            // cancelava a sequência e o RB (disparo) não fazia mais nada. Para voltar ao 0, Back.
            joystick.povRight().onTrue(Commands.runOnce(() -> PivotSub.setRotacao(Constants.Rot180)));

        // AJUSTE FINO DA INCLINAÇÃO DA GARRA (gatilhos, sem o bumper esquerdo) //
            // Gatilho esquerdo: +1° por ciclo; direito: −1° por ciclo (o esquerdo tem prioridade).
            // Sem requisito no pivô: só mexe no objetivo, não interrompe a sequência que estiver rodando.
            Trigger gatilhoEsquerdo = new Trigger(() -> joystick.getLeftTriggerAxis() > 0.05);
            Trigger gatilhoDireito = new Trigger(() -> joystick.getRightTriggerAxis() > 0.05);
            gatilhoEsquerdo.and(left_Bumper.negate()).whileTrue(
                Commands.run(() -> PivotSub.ajustarInclinacao(1)));
            gatilhoDireito.and(gatilhoEsquerdo.negate()).and(left_Bumper.negate()).whileTrue(
                Commands.run(() -> PivotSub.ajustarInclinacao(-1)));

        //////////////////////////////////////////////////////////////////////////
         
        drivetrain.setDefaultCommand(
                
            drivetrain.applyRequest(() -> 
                {
                    double agora = Timer.getFPGATimestamp();
                    double dt = agora - ultimoCiclo;
                    ultimoCiclo = agora;

                    if (autonomousMode) {
                        pilotagem.zerar();
                        return robotDrive
                            .withVelocityX(0)
                            .withVelocityY(0)
                            .withRotationalRate(0);
                    }

                    // robotCentricMode é o modo devagar (gatilho esquerdo + bumper esquerdo)
                    double velocidade = robotCentricMode ? LowSpeed : MediumSpeed;
                    pilotagem.setAlturaElevador(ModeloRobo.alturaDoEncoder(ElevatorSub.getPosicao()));
                    pilotagem.setTensaoBateria(RobotController.getBatteryVoltage(), dt);
                    Logger.recordOutput("Drive/FatorBateria", pilotagem.getFatorBateria());
                    double[] v = pilotagem.translacao(
                        PilotagemSwerve.curva(-joystick.getLeftY()) * velocidade,
                        PilotagemSwerve.curva(-joystick.getLeftX()) * velocidade,
                        dt);
                    double giroPedido = PilotagemSwerve.curva(-joystick.getRightX()) * MaxAngularRate;
                    double giro = pilotagem.giro(giroPedido, dt);

                    var estado = drivetrain.getState();
                    Rotation2d alvo = pilotagem.direcaoParaSegurar(
                        giroPedido != 0 || Math.abs(giro) > 1e-3,
                        estado.Pose.getRotation(),
                        estado.Speeds.omegaRadiansPerSecond);

                    if (alvo == null) {
                        return fieldDrive.withVelocityX(v[0])
                                .withVelocityY(v[1])
                                .withRotationalRate(giro);
                    }

                    // alvo e direção atual vêm os dois da pose do robô, então não precisa
                    // compensar a aliança vermelha aqui
                    headingDesejado = alvo;
                    return fieldDrive.withVelocityX(v[0])
                            .withVelocityY(v[1])
                            .withRotationalRate(pilotagem.correcaoDirecao(
                                alvo, estado.Pose.getRotation(), MaxAngularRate));
                }
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
                drivetrain.applyRequest(() -> idle).ignoringDisable(true));


   
        //desacelerador
        joystick.leftTrigger().and(left_Bumper).whileTrue(
            Commands.runOnce(() -> {
                robotCentricMode = !robotCentricMode;}));

        //velocidade normais        
        joystick.leftTrigger().and(left_Bumper).whileFalse(
            Commands.runOnce(() -> {
                robotCentricMode = !robotCentricMode;}));  
                
        // drivetrain.registerTelemetry(logger::telemeterize);
        drivetrain.registerTelemetry(state -> {
            logger.telemeterize(state);

            double yaw = drivetrain.getPigeon2()
                    .getYaw()
                    .getValueAsDouble();

            logger.telemeterizePigeonYaw(yaw);
        });
    }

    public void setAutonomousMode(boolean enabled){

        autonomousMode = enabled;
    }

    public Command getAutonomousCommand() {

        return autoChooser.get();
    }
}
