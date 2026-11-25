package org.firstinspires.ftc.teamcode.mechanisms;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

import dev.nextftc.control.filters.MedianFilter;
import dev.nextftc.control.util.InterpolatingMap;
import dev.nextftc.hardware.webcams.NextLimelight;
import dev.nextftc.robot.Mechanism;

/**
 * Mecanismo de visão baseado em {@link NextLimelight} (NextFTC) e {@link InterpolatingMap}.
 * Calcula a distância horizontal até a AprilTag por trigonometria (ty/tx) e interpola o RPM do lançador.
 */
@Config
public class Limelight implements Mechanism {

    // Parâmetros físicos calibrados no LimeLightAprilTag.java (ajustáveis no FTC Dashboard)
    public static double CAMERA_HEIGHT_METERS = 0.322;
    public static double TARGET_HEIGHT_METERS = 1.268;
    public static double CAMERA_ANGLE_DEGREES = 33;
    public static boolean COMPENSATE_TX_COSINE = true;
    public static boolean INVERT_TY = true;
    public static boolean INVERT_TX = true;

    public static int PIPELINE_APRILTAG = 0;
    public static int POLL_RATE_HZ = 100;

    public enum TagGroupMode {
        AUTO_HIGHEST,
        ONLY_GROUP_1,
        ONLY_GROUP_2
    }

    // Grupos da hive que balança: 30-33 (lado 1) e 34-37 (lado 2)
    public static TagGroupMode TAG_GROUP_MODE = TagGroupMode.AUTO_HIGHEST;
    public static String GROUP_1_TAG_IDS = "30,31,32,33";
    public static String GROUP_2_TAG_IDS = "34,35,36,37";

    // RPM de fallback quando não há alvo válido nem leitura recente na memória
    public static double DEFAULT_RPM = 1900.0;
    // Teto máximo base da tabela antes do ajuste fino
    public static double MAX_RPM = 2225.0;
    // Ajuste fino global extra aplicado sobre a tabela (0.0 = usa exatamente os pontos abaixo)
    public static double RPM_OFFSET = -80.0;
    // Tempo máximo (ms) mantendo a última distância válida caso a tag suma momentaneamente (<= 0 mantém indefinidamente)
    public static long TARGET_MEMORY_TIMEOUT_MS = 2500L;

    /**
     * Tabela distância (metros) -> RPM alvo do lançador usando interpolação linear do NextFTC.
     * Pontos medidos em quadra com offset específico por distância; fora de [firstKey, lastKey] trava nas pontas.
     */
    public static final InterpolatingMap<Double> RPM_TABLE = InterpolatingMap.linear();

    static {
        RPM_TABLE.put(1.40, 2050.0 - 100.0); // 2000 RPM
        RPM_TABLE.put(1.66, 2050.0 - 100.0); // 2000 RPM
        RPM_TABLE.put(1.87, 2125.0);
        RPM_TABLE.put(2.16, 2225.0 );
    }

    private final MedianFilter distanceFilter = new MedianFilter(7);
    private final Set<Integer> group1TagIds = new HashSet<>();
    private final Set<Integer> group2TagIds = new HashSet<>();
    private String lastGroup1Spec = null;
    private String lastGroup2Spec = null;
    private NextLimelight nextLimelight;

    private boolean visionEnabled = false;
    private boolean hasLiveTarget = false;
    private boolean usingMemoryFallback = false;

    private int lastTagId = -1;
    private int lastActiveGroup = 0;
    private int lastPipelineIndex = -1;
    private String lastPipelineType = "";
    private boolean lastRawValid = false;
    private String diagnosticStatus = "IDLE";
    private long lastPipelineSwitchAttemptMs = 0L;

    private double lastTxDeg = 0.0;
    private double lastTyDeg = 0.0;
    private double rawDistanceMeters = Double.NaN;
    private double filteredDistanceMeters = Double.NaN;
    private double lastValidDistanceMeters = Double.NaN;
    private double targetRpm = DEFAULT_RPM;
    private long lastSeenTimeMs = 0L;

    /**
     * Inicializa a Limelight usando {@link NextLimelight} sem quebrar se a câmera estiver desconectada.
     */
    public void initVision(HardwareMap hardwareMap) {
        resetMeasurementState();
        if (hardwareMap == null) {
            visionEnabled = false;
            nextLimelight = null;
            return;
        }

        List<Limelight3A> cameras = hardwareMap.getAll(Limelight3A.class);
        if (cameras == null || cameras.isEmpty()) {
            visionEnabled = false;
            nextLimelight = null;
            return;
        }

        Limelight3A device = cameras.get(0);
        nextLimelight = new NextLimelight(() -> device);
        nextLimelight.setPollRate(POLL_RATE_HZ);
        if (PIPELINE_APRILTAG >= 0) {
            nextLimelight.setPipeline(PIPELINE_APRILTAG);
        }
        nextLimelight.start();
        lastPipelineSwitchAttemptMs = System.currentTimeMillis();
        visionEnabled = true;
        diagnosticStatus = "INIT";
    }

    public void stopVision() {
        visionEnabled = false;
        if (nextLimelight != null) {
            try {
                nextLimelight.stop();
            } catch (Exception ignored) {
                // Evita exceção se o dispositivo USB já tiver sido desconectado
            }
        }
        resetMeasurementState();
    }

    public void resetMeasurementState() {
        distanceFilter.reset();
        hasLiveTarget = false;
        usingMemoryFallback = false;
        lastTagId = -1;
        lastActiveGroup = 0;
        lastPipelineIndex = -1;
        lastPipelineType = "";
        lastRawValid = false;
        diagnosticStatus = "RESET";
        lastTxDeg = 0.0;
        lastTyDeg = 0.0;
        rawDistanceMeters = Double.NaN;
        filteredDistanceMeters = Double.NaN;
        lastValidDistanceMeters = Double.NaN;
        targetRpm = applyRpmLimits(DEFAULT_RPM);
        lastSeenTimeMs = 0L;
    }

    @Override
    public void periodic() {
        if (!visionEnabled || nextLimelight == null) {
            diagnosticStatus = "NAO_INICIALIZADA";
            return;
        }

        long timeSinceUpdateMs = nextLimelight.getCamera().getTimeSinceLastUpdate();
        if (timeSinceUpdateMs > 1000L) {
            diagnosticStatus = "USB_SEM_RESPOSTA";
            handleLostTarget();
            return;
        }

        LLResult result;
        try {
            result = nextLimelight.getLatestResult();
        } catch (Exception e) {
            diagnosticStatus = "ERRO_LEITURA";
            handleLostTarget();
            return;
        }

        if (result == null) {
            diagnosticStatus = "RESULT_NULL";
            handleLostTarget();
            return;
        }

        lastPipelineIndex = result.getPipelineIndex();
        lastPipelineType = result.getPipelineType() != null ? result.getPipelineType() : "";
        lastRawValid = result.isValid();

        if (PIPELINE_APRILTAG >= 0 && lastPipelineIndex != PIPELINE_APRILTAG) {
            long now = System.currentTimeMillis();
            if (now - lastPipelineSwitchAttemptMs >= 1000L) {
                lastPipelineSwitchAttemptMs = now;
                nextLimelight.setPipeline(PIPELINE_APRILTAG);
            }
            diagnosticStatus = "TROCA_PIPE_" + lastPipelineIndex + "_PARA_" + PIPELINE_APRILTAG;
            handleLostTarget();
            return;
        }

        if (!lastRawValid) {
            diagnosticStatus = "SEM_ALVO_V0";
            handleLostTarget();
            return;
        }

        TargetAngles target = extractTargetAngles(result);
        if (target == null) {
            diagnosticStatus = "TAG_FILTRADA";
            handleLostTarget();
            return;
        }

        lastTagId = target.tagId;
        lastActiveGroup = target.group;
        lastTxDeg = target.txDeg;
        lastTyDeg = target.tyDeg;

        double computedDistance = calculateDistanceMeters(target.tyDeg, target.txDeg);
        if (Double.isNaN(computedDistance)) {
            diagnosticStatus = "ANGULO_FORA_FAIXA";
            handleLostTarget();
            return;
        }

        if (!hasLiveTarget) {
            distanceFilter.reset();
        }

        hasLiveTarget = true;
        usingMemoryFallback = false;
        diagnosticStatus = "OK";
        rawDistanceMeters = computedDistance;
        filteredDistanceMeters = distanceFilter.calculate(computedDistance);
        lastValidDistanceMeters = filteredDistanceMeters;
        lastSeenTimeMs = System.currentTimeMillis();
        targetRpm = interpolateRpm(filteredDistanceMeters);
    }

    private void handleLostTarget() {
        hasLiveTarget = false;
        lastActiveGroup = 0;
        rawDistanceMeters = Double.NaN;
        filteredDistanceMeters = Double.NaN;

        boolean canUseMemory = !Double.isNaN(lastValidDistanceMeters)
                && (TARGET_MEMORY_TIMEOUT_MS <= 0
                || (System.currentTimeMillis() - lastSeenTimeMs) <= TARGET_MEMORY_TIMEOUT_MS);

        if (canUseMemory) {
            usingMemoryFallback = true;
            targetRpm = interpolateRpm(lastValidDistanceMeters);
        } else {
            usingMemoryFallback = false;
            targetRpm = applyRpmLimits(DEFAULT_RPM);
        }
    }

    private void syncAllGroupsIfChanged() {
        lastGroup1Spec = parseTagGroupSpec(GROUP_1_TAG_IDS, lastGroup1Spec, group1TagIds);
        lastGroup2Spec = parseTagGroupSpec(GROUP_2_TAG_IDS, lastGroup2Spec, group2TagIds);
    }

    private String parseTagGroupSpec(String rawSpec, String previousSpec, Set<Integer> targetSet) {
        String spec = rawSpec != null ? rawSpec.trim() : "";
        if (spec.equals(previousSpec)) {
            return previousSpec;
        }
        targetSet.clear();
        if (spec.isEmpty()) {
            return spec;
        }
        for (String token : spec.split(",")) {
            String trimmed = token.trim();
            if (trimmed.isEmpty()) {
                continue;
            }
            try {
                targetSet.add(Integer.parseInt(trimmed));
            } catch (NumberFormatException ignored) {
                // Ignora tokens inválidos enquanto edita no Dashboard
            }
        }
        return spec;
    }

    private double getEffectiveTy(double rawTyDeg) {
        return INVERT_TY ? -rawTyDeg : rawTyDeg;
    }

    /**
     * Separa as tags da hive entre Grupo 1 (30-33) e Grupo 2 (34-37).
     * Se enxergar ambos ao mesmo tempo, escolhe o grupo mais alto (maior ty efetivo)
     * e ignora completamente as tags do lado abaixado.
     */
    private TargetAngles extractTargetAngles(LLResult result) {
        syncAllGroupsIfChanged();
        boolean noGroupFilter = group1TagIds.isEmpty() && group2TagIds.isEmpty();

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials != null && !fiducials.isEmpty()) {
            GroupSelection group1 = new GroupSelection();
            GroupSelection group2 = new GroupSelection();
            GroupSelection unfiltered = new GroupSelection();

            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int id = fiducial.getFiducialId();
                double effectiveTy = getEffectiveTy(fiducial.getTargetYDegrees());
                if (noGroupFilter) {
                    unfiltered.consider(fiducial, effectiveTy);
                } else if (group1TagIds.contains(id)) {
                    group1.consider(fiducial, effectiveTy);
                } else if (group2TagIds.contains(id)) {
                    group2.consider(fiducial, effectiveTy);
                }
            }

            if (noGroupFilter) {
                if (unfiltered.bestByArea == null) {
                    return null;
                }
                return new TargetAngles(
                        0,
                        unfiltered.bestByArea.getFiducialId(),
                        unfiltered.bestByArea.getTargetXDegrees(),
                        unfiltered.bestByArea.getTargetYDegrees()
                );
            }

            int chosenGroup = chooseActiveGroup(group1, group2);
            if (chosenGroup == 1 && group1.bestByArea != null) {
                return new TargetAngles(
                        1,
                        group1.bestByArea.getFiducialId(),
                        group1.bestByArea.getTargetXDegrees(),
                        group1.bestByArea.getTargetYDegrees()
                );
            }
            if (chosenGroup == 2 && group2.bestByArea != null) {
                return new TargetAngles(
                        2,
                        group2.bestByArea.getFiducialId(),
                        group2.bestByArea.getTargetXDegrees(),
                        group2.bestByArea.getTargetYDegrees()
                );
            }
            return null;
        }

        if (!noGroupFilter) {
            return null;
        }
        return new TargetAngles(0, -1, result.getTx(), result.getTy());
    }

    private int chooseActiveGroup(GroupSelection group1, GroupSelection group2) {
        boolean has1 = group1.bestByArea != null;
        boolean has2 = group2.bestByArea != null;

        if (TAG_GROUP_MODE == TagGroupMode.ONLY_GROUP_1) {
            return has1 ? 1 : 0;
        }
        if (TAG_GROUP_MODE == TagGroupMode.ONLY_GROUP_2) {
            return has2 ? 2 : 0;
        }
        if (has1 && has2) {
            return group1.maxEffectiveTy >= group2.maxEffectiveTy ? 1 : 2;
        }
        if (has1) {
            return 1;
        }
        return has2 ? 2 : 0;
    }

    /**
     * Distância horizontal por trigonometria (equivalente ao LimeLightAprilTag, com compensação opcional de tx).
     */
    public double calculateDistanceMeters(double tyDegrees, double txDegrees) {
        double effectiveTy = getEffectiveTy(tyDegrees);
        double effectiveTx = INVERT_TX ? -txDegrees : txDegrees;
        double totalAngleDegrees = CAMERA_ANGLE_DEGREES + effectiveTy;
        double cosTx = COMPENSATE_TX_COSINE ? Math.cos(Math.toRadians(effectiveTx)) : 1.0;

        if (totalAngleDegrees <= 1.0 || totalAngleDegrees >= 89.0 || cosTx <= 0.1) {
            return Double.NaN;
        }

        double heightDifference = TARGET_HEIGHT_METERS - CAMERA_HEIGHT_METERS;
        double forwardDistance = heightDifference / Math.tan(Math.toRadians(totalAngleDegrees));
        if (forwardDistance <= 0.0 || !Double.isFinite(forwardDistance)) {
            return Double.NaN;
        }

        return forwardDistance / cosTx;
    }

    /**
     * Consulta o {@link InterpolatingMap}, limita ao teto {@link #MAX_RPM} e aplica {@link #RPM_OFFSET}.
     */
    public double interpolateRpm(double distanceMeters) {
        if (RPM_TABLE.isEmpty() || Double.isNaN(distanceMeters)) {
            return applyRpmLimits(DEFAULT_RPM);
        }
        double clampedDistance = Math.max(
                RPM_TABLE.firstKey(),
                Math.min(RPM_TABLE.lastKey(), distanceMeters)
        );
        Double rpm = RPM_TABLE.get(clampedDistance);
        double target = rpm != null ? rpm : DEFAULT_RPM;
        return applyRpmLimits(target);
    }

    private double applyRpmLimits(double baseRpm) {
        double cappedBase = Math.min(MAX_RPM, baseRpm);
        return Math.max(0.0, cappedBase + RPM_OFFSET);
    }

    public boolean isVisionEnabled() {
        return visionEnabled;
    }

    public boolean isConnected() {
        return visionEnabled && nextLimelight != null && nextLimelight.isConnected();
    }

    public boolean hasLiveTarget() {
        return hasLiveTarget;
    }

    public boolean isUsingMemoryFallback() {
        return usingMemoryFallback;
    }

    public int getLastTagId() {
        return lastTagId;
    }

    public int getLastActiveGroup() {
        return lastActiveGroup;
    }

    public int getLastPipelineIndex() {
        return lastPipelineIndex;
    }

    public String getLastPipelineType() {
        return lastPipelineType;
    }

    public boolean isLastRawValid() {
        return lastRawValid;
    }

    public String getDiagnosticStatus() {
        return diagnosticStatus;
    }

    public double getLastTxDeg() {
        return lastTxDeg;
    }

    public double getLastTyDeg() {
        return lastTyDeg;
    }

    public double getRawDistanceMeters() {
        return rawDistanceMeters;
    }

    public double getDistanceMeters() {
        if (!Double.isNaN(filteredDistanceMeters)) {
            return filteredDistanceMeters;
        }
        if (usingMemoryFallback) {
            return lastValidDistanceMeters;
        }
        return Double.NaN;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    private static final class GroupSelection {
        LLResultTypes.FiducialResult bestByArea = null;
        double maxEffectiveTy = Double.NEGATIVE_INFINITY;

        void consider(LLResultTypes.FiducialResult fiducial, double effectiveTy) {
            if (effectiveTy > maxEffectiveTy) {
                maxEffectiveTy = effectiveTy;
            }
            if (bestByArea == null || fiducial.getTargetArea() > bestByArea.getTargetArea()) {
                bestByArea = fiducial;
            }
        }
    }

    private static final class TargetAngles {
        final int group;
        final int tagId;
        final double txDeg;
        final double tyDeg;

        TargetAngles(int group, int tagId, double txDeg, double tyDeg) {
            this.group = group;
            this.tagId = tagId;
            this.txDeg = txDeg;
            this.tyDeg = tyDeg;
        }
    }
}
