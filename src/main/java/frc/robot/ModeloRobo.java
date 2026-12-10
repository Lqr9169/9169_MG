package frc.robot;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

/**
 * Onde cada parte móvel do robô está, para o modelo 3D do AdvantageScope
 * (pasta advantagescope/Robot_9169).
 *
 * Como o robô é montado (medido no CAD, Assembly 1 de "Montagem do Tetris"):
 * - o inclinador fica no chassi e gira a TORRE do elevador inteira num eixo Y;
 * - o carro do elevador corre ao longo da torre;
 * - a garra (pivô diferencial) fica no topo do carro e inclina/gira ali.
 *
 * Referencial do robô (WPILib): X para a frente, Y para a esquerda, Z para cima,
 * origem no centro do chassi, no chão. A frente é o lado da bateria (+X do CAD) e o braço desce
 * para a frente — conferido pela equipe no AdvantageScope.
 *
 * Os números saem de tools/modelo-3d/separar_modelo.py; se o CAD mudar, rode o
 * script de novo e copie os valores impressos para cá e para o config.json.
 */
public final class ModeloRobo {
    private ModeloRobo() {}

    /** Eixo do inclinador (centro do eixo sextavado de 25"). */
    public static final Translation3d PIVO_INCLINADOR = new Translation3d(0.0, 0.0, 0.3189);
    /** Eixo de inclinação da garra com o carro embaixo e o braço na pose do CAD. */
    public static final Translation3d PIVO_GARRA = new Translation3d(-0.0914, 0.0, 0.8627);
    /**
     * Ângulo do encoder do inclinador na pose em que o CAD foi desenhado (torre em pé): o ângulo da
     * linha eixo→garra medido da horizontal da frente (encoder 0 = braço deitado para a frente).
     * Dá ≈ 99,5°: no CAD a garra está 9 cm atrás do eixo.
     */
    public static final double BRACO_ANGULO_CAD_GRAUS = Math.toDegrees(Math.atan2(
        PIVO_GARRA.getZ() - PIVO_INCLINADOR.getZ(), PIVO_GARRA.getX() - PIVO_INCLINADOR.getX()));
    /** Metros que o carro anda por rotação do motor do elevador (redução 9:1, coroa 18 dentes #25). */
    public static final double ELEVADOR_METROS_POR_ROTACAO = 18 * 0.00635 / 9;

    /** Se a garra aparecer girando/inclinando ao contrário no AdvantageScope, troque o sinal aqui. */
    public static final double SINAL_ROTACAO_GARRA = 1.0;
    public static final double SINAL_INCLINACAO_GARRA = 1.0;

    /** Altura do carro (m) a partir da leitura do encoder do elevador (negativo = subindo). */
    public static double alturaDoEncoder(double rotacoes) {
        return Math.max(0.0, -rotacoes * ELEVADOR_METROS_POR_ROTACAO);
    }

    /**
     * Poses na ordem dos arquivos do modelo:
     * [0] torre do elevador (model_0), [1] carro (model_1), [2] garra (model_2).
     *
     * @param alturaM         quanto o carro subiu na torre, em metros
     * @param anguloBracoGraus ângulo do encoder do inclinador (Incliner_Sub.Angle)
     * @param rotacaoGarraGraus rotação do pivô (Pivot_Sub.rotAtual)
     * @param inclinacaoGarraGraus inclinação do pivô (Pivot_Sub.incAtual)
     */
    public static Pose3d[] componentes(double alturaM, double anguloBracoGraus,
                                       double rotacaoGarraGraus, double inclinacaoGarraGraus) {
        // subir o ângulo do encoder levanta o braço = girar em -Y
        Rotation3d braco = new Rotation3d(0, Units.degreesToRadians(BRACO_ANGULO_CAD_GRAUS - anguloBracoGraus), 0);
        Translation3d subida = new Translation3d(0, 0, alturaM).rotateBy(braco);
        Translation3d carro = PIVO_INCLINADOR.plus(subida);
        Translation3d garra = PIVO_INCLINADOR.plus(PIVO_GARRA.minus(PIVO_INCLINADOR).rotateBy(braco)).plus(subida);

        Rotation3d giroGarra = new Rotation3d(0, 0, Units.degreesToRadians(SINAL_ROTACAO_GARRA * rotacaoGarraGraus))
            .rotateBy(new Rotation3d(0, Units.degreesToRadians(-SINAL_INCLINACAO_GARRA * inclinacaoGarraGraus), 0))
            .rotateBy(braco);

        return new Pose3d[] {
            new Pose3d(PIVO_INCLINADOR, braco),
            new Pose3d(carro, braco),
            new Pose3d(garra, giroGarra),
        };
    }
}
