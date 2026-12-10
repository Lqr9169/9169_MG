package frc.robot;

import static frc.robot.ModeloRobo.*;
import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import java.io.File;
import org.junit.jupiter.api.Test;

class ModeloRoboTest {
    private static final double TOL = 1e-6;

    private static void mesmaPosicao(Translation3d esperado, Translation3d real) {
        assertEquals(esperado.getX(), real.getX(), TOL, "x");
        assertEquals(esperado.getY(), real.getY(), TOL, "y");
        assertEquals(esperado.getZ(), real.getZ(), TOL, "z");
    }

    @Test
    void naPoseDoCadTudoFicaOndeOCadDesenhou() {
        Pose3d[] c = componentes(0, BRACO_ANGULO_CAD_GRAUS, 0, 0);
        assertEquals(3, c.length);
        mesmaPosicao(PIVO_INCLINADOR, c[0].getTranslation());
        mesmaPosicao(PIVO_INCLINADOR, c[1].getTranslation());
        mesmaPosicao(PIVO_GARRA, c[2].getTranslation());
        for (Pose3d p : c) assertEquals(0, p.getRotation().getAngle(), TOL);
    }

    @Test
    void noCadAGarraFicaUmPoucoAtrasDoEixoEOBracoPassaDaVertical() {
        // frente do robô = lado da bateria (+X do CAD); no CAD a torre está em pé, garra 9 cm atrás do eixo
        assertTrue(PIVO_GARRA.getX() < PIVO_INCLINADOR.getX(), "garra atrás do eixo: " + PIVO_GARRA);
        assertTrue(BRACO_ANGULO_CAD_GRAUS > 90, "braço passou da vertical para trás: " + BRACO_ANGULO_CAD_GRAUS);
    }

    @Test
    void carroSobeAoLongoDaTorre() {
        Pose3d[] c = componentes(0.30, BRACO_ANGULO_CAD_GRAUS, 0, 0);
        mesmaPosicao(PIVO_INCLINADOR.plus(new Translation3d(0, 0, 0.30)), c[1].getTranslation());
        mesmaPosicao(PIVO_GARRA.plus(new Translation3d(0, 0, 0.30)), c[2].getTranslation());
        mesmaPosicao(PIVO_INCLINADOR, c[0].getTranslation());   // a torre não sobe
    }

    @Test
    void baixarOBracoLevaAGarraParaFrente() {
        Pose3d alto = componentes(0, 80, 0, 0)[2];
        Pose3d baixo = componentes(0, 23, 0, 0)[2];
        assertTrue(baixo.getX() > alto.getX() + 0.3, "garra vai para frente: " + alto.getX() + " → " + baixo.getX());
        assertTrue(baixo.getZ() < alto.getZ() - 0.2, "e desce: " + alto.getZ() + " → " + baixo.getZ());
        double d = baixo.getTranslation().minus(PIVO_INCLINADOR).getNorm();
        assertEquals(PIVO_INCLINADOR.getDistance(PIVO_GARRA), d, TOL, "o braço não muda de tamanho");
        // ângulo da linha pivô→garra, medido da horizontal para a frente, é o ângulo do encoder
        assertEquals(23, Math.toDegrees(Math.atan2(baixo.getZ() - PIVO_INCLINADOR.getZ(),
            baixo.getX() - PIVO_INCLINADOR.getX())), 1e-6);
    }

    @Test
    void torreDeitadaFazOCarroAndarParaFrente() {
        double horizontal = BRACO_ANGULO_CAD_GRAUS - 90;   // torre deitada para a frente
        Pose3d[] c = componentes(0.2, horizontal, 0, 0);
        mesmaPosicao(PIVO_INCLINADOR.plus(new Translation3d(0.2, 0, 0)), c[1].getTranslation());
        assertEquals(Math.PI / 2, c[0].getRotation().getY(), TOL);
    }

    @Test
    void pivoDaGarraSoGiraAGarra() {
        Pose3d[] parado = componentes(0.1, 50, 0, 0);
        Pose3d[] girado = componentes(0.1, 50, 90, 30);
        mesmaPosicao(parado[2].getTranslation(), girado[2].getTranslation());
        assertEquals(parado[0], girado[0]);
        assertEquals(parado[1], girado[1]);
        Rotation3d diferenca = girado[2].getRotation().minus(parado[2].getRotation());
        assertTrue(diferenca.getAngle() > Units.degreesToRadians(80), "a garra girou: " + diferenca);
    }

    @Test
    void rotacaoDaGarraEhEmVoltaDaTorre() {
        // com o braço na pose do CAD a torre está em pé: girar a garra é girar em Z
        Pose3d g = componentes(0, BRACO_ANGULO_CAD_GRAUS, 90, 0)[2];
        assertEquals(Math.PI / 2, g.getRotation().getZ(), TOL);
        // inclinar a garra é girar em Y (o eixo da garra é paralelo ao do inclinador)
        Pose3d i = componentes(0, BRACO_ANGULO_CAD_GRAUS, 0, 30)[2];
        assertEquals(0, i.getRotation().getX(), TOL);
        assertEquals(Units.degreesToRadians(30), Math.abs(i.getRotation().getY()), TOL);
    }

    @Test
    void alturaVemDoEncoderDoElevador() {
        assertEquals(0, alturaDoEncoder(0), TOL);
        assertEquals(26.7 * 0.0127, alturaDoEncoder(-26.7), 1e-9);   // negativo = subindo
        assertEquals(0, alturaDoEncoder(0.5), TOL);                   // abaixo do fim de curso não existe
    }

    @Test
    void configDoAdvantageScopeUsaOsMesmosEixos() throws Exception {
        File pasta = new File("advantagescope/Robot_9169");
        JsonNode cfg = new ObjectMapper().readTree(new File(pasta, "config.json"));
        JsonNode comp = cfg.get("components");
        assertEquals(3, comp.size());
        Translation3d[] eixos = {PIVO_INCLINADOR, PIVO_INCLINADOR, PIVO_GARRA};
        for (int i = 0; i < 3; i++) {
            JsonNode z = comp.get(i).get("zeroedPosition");
            assertEquals(-eixos[i].getX(), z.get(0).asDouble(), 1e-9, "componente " + i + " x");
            assertEquals(-eixos[i].getY(), z.get(1).asDouble(), 1e-9, "componente " + i + " y");
            assertEquals(-eixos[i].getZ(), z.get(2).asDouble(), 1e-9, "componente " + i + " z");
            assertTrue(new File(pasta, "model_" + i + ".glb").isFile(), "falta model_" + i + ".glb");
        }
        assertTrue(new File(pasta, "model.glb").isFile(), "falta model.glb");
    }
}
