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

    public static int RED_PIPELINE_APRILTAG = 0;
    public static int BLUE_PIPELINE_APRILTAG = 3;
    public static int POLL_RATE_HZ = 100;

    public enum TagGroupMode {
        AUTO_HIGHEST,
        ONLY_GROUP_1,
        ONLY_GROUP_2
    }

    // Grupos da hive que balança: Red (30,33 / 34,37) ou Blue (38,41 / 42,45)
    public static TagGroupMode TAG_GROUP_MODE = TagGroupMode.AUTO_HIGHEST;
    public static boolean USE_BLUE_TAGS = false;
    public static String RED_GROUP_1_TAG_IDS = "30,33";
    public static String RED_GROUP_2_TAG_IDS = "34,37";

    public static String BLUE_GROUP_1_TAG_IDS = "38,41";
    public static String BLUE_GROUP_2_TAG_IDS = "42,45";

    // Histerese para evitar troca constante de tag/grupo quando áreas ou ângulos oscilam
    public static double TAG_SWITCH_AREA_RATIO = 1.25;
    public static double GROUP_SWITCH_HYSTERESIS_DEG = 1.5;

    // Filtro ágil apenas em frames inéditos da câmera: mediana curta contra picos + EMA para suavizar
    public static int MEDIAN_FILTER_SIZE = 3;
    public static double DISTANCE_EMA_ALPHA = 0.6;

    // RPM de fallback quando não há alvo válido nem leitura recente na memória
    public static double DEFAULT_RPM = 2000;
    // Teto máximo base da tabela antes do ajuste fino
    public static double MAX_RPM = 2500;
    // Ajuste fino global extra aplicado sobre a tabela (0.0 = usa exatamente os pontos abaixo)
    public static double RPM_OFFSET = 0.0;
    // Tempo máximo (ms) mantendo a última distância válida caso a tag suma momentaneamente (<= 0 mantém indefinidamente)
    public static long TARGET_MEMORY_TIMEOUT_MS = 2500L;

    /**
     * Tabela distância (metros) -> RPM alvo do lançador usando interpolação linear do NextFTC.
     * Pontos medidos em quadra com offset específico por distância; fora de [firstKey, lastKey] trava nas pontas.
     */
    public static final InterpolatingMap<Double> RPM_TABLE = InterpolatingMap.linear();

    static {
        RPM_TABLE.put(1.00, 2075.0);
        RPM_TABLE.put(1.25, 2075.0);
        RPM_TABLE.put(1.40, 2150.0);
        RPM_TABLE.put(1.60, 2150.0);
        RPM_TABLE.put(1.83, 2250.0);
        RPM_TABLE.put(2.00, 2325.0);
    }

    private int activeMedianWindow = Math.max(1, MEDIAN_FILTER_SIZE);
    private MedianFilter distanceFilter = new MedianFilter(activeMedianWindow);
    private final Set<Integer> group1TagIds = new HashSet<>();
    private final Set<Integer> group2TagIds = new HashSet<>();
    private final Set<Integer> liveVisibleTagIds = new HashSet<>();
    private final Set<Integer> seenTagIdsSinceReset = new HashSet<>();
    private String lastGroup1Spec = null;
    private String lastGroup2Spec = null;
    private NextLimelight nextLimelight;

    private boolean visionEnabled = false;
    private boolean hasLiveTarget = false;
    private boolean usingMemoryFallback = false;
    private int liveFramesCount = 0;
    private boolean awaitingFreshFrame = false;

    private int lastTagId = -1;
    private int lastActiveGroup = 0;
    private int lastRequestedPipeline = -1;
    private int lastPipelineIndex = -1;
    private String lastPipelineType = "";
    private boolean lastRawValid = false;
    private String diagnosticStatus = "IDLE";
    private long lastPipelineSwitchAttemptMs = 0L;

    private LLResult lastProcessedResult = null;
    private double lastFrameTimestamp = Double.NaN;
    private double lastTxDeg = 0.0;
    private double lastTyDeg = 0.0;
    private double rawDistanceMeters = Double.NaN;
    private double emaDistanceMeters = Double.NaN;
    private double filteredDistanceMeters = Double.NaN;
    private double lastValidDistanceMeters = Double.NaN;
    private double targetRpm = DEFAULT_RPM;
    private long lastSeenTimeMs = 0L;

    /**
     * Inicializa a Limelight usando {@link NextLimelight} sem quebrar se a câmera estiver desconectada.
     */
    public void initVision(HardwareMap hardwareMap) {
        resetMeasurementState();
        syncAllGroupsIfChanged();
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
        int desiredPipeline = getActivePipelineIndex();
        lastRequestedPipeline = desiredPipeline;
        if (desiredPipeline >= 0) {
            nextLimelight.setPipeline(desiredPipeline);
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

    private void resetDistanceFilterState() {
        syncFilterConfigIfChanged();
        distanceFilter.reset();
        emaDistanceMeters = Double.NaN;
        liveFramesCount = 0;
    }

    /**
     * Descarta leituras antigas feitas em movimento para exigir frames inéditos com o robô parado.
     */
    public void resetForFreshReading() {
        resetDistanceFilterState();
        liveVisibleTagIds.clear();
        seenTagIdsSinceReset.clear();
        awaitingFreshFrame = (lastProcessedResult != null);
    }

    private void syncFilterConfigIfChanged() {
        int desiredWindow = Math.max(1, MEDIAN_FILTER_SIZE);
        if (desiredWindow != activeMedianWindow) {
            activeMedianWindow = desiredWindow;
            distanceFilter = new MedianFilter(activeMedianWindow);
            emaDistanceMeters = Double.NaN;
        }
    }

    public void resetMeasurementState() {
        resetDistanceFilterState();
        liveVisibleTagIds.clear();
        seenTagIdsSinceReset.clear();
        awaitingFreshFrame = false;
        hasLiveTarget = false;
        usingMemoryFallback = false;
        lastTagId = -1;
        lastActiveGroup = 0;
        lastRequestedPipeline = -1;
        lastPipelineIndex = -1;
        lastPipelineType = "";
        lastRawValid = false;
        diagnosticStatus = "RESET";
        lastProcessedResult = null;
        lastFrameTimestamp = Double.NaN;
        lastTxDeg = 0.0;
        lastTyDeg = 0.0;
        rawDistanceMeters = Double.NaN;
        emaDistanceMeters = Double.NaN;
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
            lastProcessedResult = null;
            diagnosticStatus = "RESULT_NULL";
            handleLostTarget();
            return;
        }

        double frameTimestamp = result.getTimestamp();
        boolean hasValidTimestamp = Double.isFinite(frameTimestamp) && frameTimestamp > 0.0;
        boolean sameResultObject = (result == lastProcessedResult);
        boolean sameTimestamp = hasValidTimestamp
                && !Double.isNaN(lastFrameTimestamp)
                && Double.compare(frameTimestamp, lastFrameTimestamp) == 0;
        boolean isNewFrame = !sameResultObject && !sameTimestamp;

        lastProcessedResult = result;
        if (hasValidTimestamp) {
            lastFrameTimestamp = frameTimestamp;
        }

        if (isNewFrame) {
            awaitingFreshFrame = false;
        }

        lastPipelineIndex = result.getPipelineIndex();
        lastPipelineType = result.getPipelineType() != null ? result.getPipelineType() : "";
        lastRawValid = result.isValid();

        int desiredPipeline = getActivePipelineIndex();
        if (desiredPipeline != lastRequestedPipeline) {
            lastRequestedPipeline = desiredPipeline;
            lastPipelineSwitchAttemptMs = 0L;
        }
        if (desiredPipeline >= 0 && lastPipelineIndex != desiredPipeline) {
            long now = System.currentTimeMillis();
            if (now - lastPipelineSwitchAttemptMs >= 1000L) {
                lastPipelineSwitchAttemptMs = now;
                nextLimelight.setPipeline(desiredPipeline);
            }
            diagnosticStatus = "TROCA_PIPE_" + lastPipelineIndex + "_PARA_" + desiredPipeline;
            handleLostTarget();
            return;
        }

        if (!lastRawValid) {
            diagnosticStatus = "SEM_ALVO_V0";
            handleLostTarget();
            return;
        }

        syncAllGroupsIfChanged();

        if (!awaitingFreshFrame && isNewFrame) {
            updateVisibleTagHistory(result);
        }

        TargetAngles target = extractTargetAngles(result);
        if (target == null) {
            diagnosticStatus = "TAG_FILTRADA";
            handleLostTarget();
            return;
        }

        double computedDistance = calculateDistanceMeters(target.tyDeg, target.txDeg);
        if (Double.isNaN(computedDistance)) {
            diagnosticStatus = "ANGULO_FORA_FAIXA";
            handleLostTarget();
            return;
        }

        syncFilterConfigIfChanged();
        boolean targetChanged = !hasLiveTarget
                || target.group != lastActiveGroup
                || target.tagId != lastTagId;
        if (targetChanged) {
            resetDistanceFilterState();
        }

        lastTagId = target.tagId;
        lastActiveGroup = target.group;
        lastTxDeg = target.txDeg;
        lastTyDeg = target.tyDeg;

        hasLiveTarget = true;
        usingMemoryFallback = false;
        diagnosticStatus = "OK";
        rawDistanceMeters = computedDistance;

        if (targetChanged || isNewFrame) {
            awaitingFreshFrame = false;
        }

        if (!awaitingFreshFrame && (targetChanged || isNewFrame || Double.isNaN(filteredDistanceMeters))) {
            double medianDistance = distanceFilter.calculate(computedDistance);
            double alpha = Math.max(0.05, Math.min(1.0, DISTANCE_EMA_ALPHA));
            if (Double.isNaN(emaDistanceMeters)) {
                emaDistanceMeters = medianDistance;
            } else {
                emaDistanceMeters = alpha * medianDistance + (1.0 - alpha) * emaDistanceMeters;
            }
            filteredDistanceMeters = emaDistanceMeters;
            if (isNewFrame || liveFramesCount == 0) {
                liveFramesCount++;
            }
        }

        lastValidDistanceMeters = filteredDistanceMeters;
        lastSeenTimeMs = System.currentTimeMillis();
        targetRpm = interpolateRpm(filteredDistanceMeters);
    }

    private void updateVisibleTagHistory(LLResult result) {
        liveVisibleTagIds.clear();
        boolean noGroupFilter = group1TagIds.isEmpty() && group2TagIds.isEmpty();
        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials != null) {
            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int id = fiducial.getFiducialId();
                if (noGroupFilter || group1TagIds.contains(id) || group2TagIds.contains(id)) {
                    liveVisibleTagIds.add(id);
                }
            }
        }
        seenTagIdsSinceReset.addAll(liveVisibleTagIds);
    }

    private void handleLostTarget() {
        hasLiveTarget = false;
        liveFramesCount = 0;
        awaitingFreshFrame = false;
        liveVisibleTagIds.clear();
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

    public static int getActivePipelineIndex() {
        return USE_BLUE_TAGS ? BLUE_PIPELINE_APRILTAG : RED_PIPELINE_APRILTAG;
    }

    public static String getActiveGroup1TagIds() {
        return USE_BLUE_TAGS ? BLUE_GROUP_1_TAG_IDS : RED_GROUP_1_TAG_IDS;
    }

    public static String getActiveGroup2TagIds() {
        return USE_BLUE_TAGS ? BLUE_GROUP_2_TAG_IDS : RED_GROUP_2_TAG_IDS;
    }

    private void syncAllGroupsIfChanged() {
        lastGroup1Spec = parseTagGroupSpec(getActiveGroup1TagIds(), lastGroup1Spec, group1TagIds);
        lastGroup2Spec = parseTagGroupSpec(getActiveGroup2TagIds(), lastGroup2Spec, group2TagIds);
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
     * Separa as tags da hive entre Grupo 1 e Grupo 2.
     * Se enxergar ambos ao mesmo tempo, escolhe o grupo mais alto (maior ty efetivo)
     * e ignora completamente as tags do lado abaixado.
     */
    private TargetAngles extractTargetAngles(LLResult result) {
        syncAllGroupsIfChanged();
        boolean noGroupFilter = group1TagIds.isEmpty() && group2TagIds.isEmpty();
        int preferredTagId = (hasLiveTarget || usingMemoryFallback) ? lastTagId : -1;

        List<LLResultTypes.FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials != null && !fiducials.isEmpty()) {
            GroupSelection group1 = new GroupSelection();
            GroupSelection group2 = new GroupSelection();
            GroupSelection unfiltered = new GroupSelection();

            for (LLResultTypes.FiducialResult fiducial : fiducials) {
                int id = fiducial.getFiducialId();
                double effectiveTy = getEffectiveTy(fiducial.getTargetYDegrees());
                if (noGroupFilter) {
                    unfiltered.consider(fiducial, effectiveTy, preferredTagId);
                } else if (group1TagIds.contains(id)) {
                    group1.consider(fiducial, effectiveTy, preferredTagId);
                } else if (group2TagIds.contains(id)) {
                    group2.consider(fiducial, effectiveTy, preferredTagId);
                }
            }

            if (noGroupFilter) {
                LLResultTypes.FiducialResult chosen = unfiltered.selectTarget();
                if (chosen == null) {
                    return null;
                }
                return new TargetAngles(
                        0,
                        chosen.getFiducialId(),
                        chosen.getTargetXDegrees(),
                        chosen.getTargetYDegrees()
                );
            }

            int chosenGroup = chooseActiveGroup(group1, group2);
            if (chosenGroup == 1) {
                LLResultTypes.FiducialResult chosen = group1.selectTarget();
                if (chosen != null) {
                    return new TargetAngles(
                            1,
                            chosen.getFiducialId(),
                            chosen.getTargetXDegrees(),
                            chosen.getTargetYDegrees()
                    );
                }
            }
            if (chosenGroup == 2) {
                LLResultTypes.FiducialResult chosen = group2.selectTarget();
                if (chosen != null) {
                    return new TargetAngles(
                            2,
                            chosen.getFiducialId(),
                            chosen.getTargetXDegrees(),
                            chosen.getTargetYDegrees()
                    );
                }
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
            if (lastActiveGroup == 1 && group2.maxEffectiveTy <= group1.maxEffectiveTy + GROUP_SWITCH_HYSTERESIS_DEG) {
                return 1;
            }
            if (lastActiveGroup == 2 && group1.maxEffectiveTy <= group2.maxEffectiveTy + GROUP_SWITCH_HYSTERESIS_DEG) {
                return 2;
            }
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

    public boolean hasFreshTargetFrames(int minFrames) {
        return hasLiveTarget && liveFramesCount >= minFrames;
    }

    public boolean hasSeenAnyTagSinceReset(int... tagIds) {
        return containsAnyTag(seenTagIdsSinceReset, tagIds);
    }

    public boolean isCurrentlySeeingAnyTag(int... tagIds) {
        if (!hasLiveTarget || awaitingFreshFrame) {
            return false;
        }
        return containsAnyTag(liveVisibleTagIds, tagIds);
    }

    private static boolean containsAnyTag(Set<Integer> tagSet, int... tagIds) {
        for (int tagId : tagIds) {
            if (tagSet.contains(tagId)) {
                return true;
            }
        }
        return false;
    }

    public int getLiveFramesCount() {
        return liveFramesCount;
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
        LLResultTypes.FiducialResult preferredCandidate = null;
        double maxEffectiveTy = Double.NEGATIVE_INFINITY;

        void consider(LLResultTypes.FiducialResult fiducial, double effectiveTy, int preferredTagId) {
            if (effectiveTy > maxEffectiveTy) {
                maxEffectiveTy = effectiveTy;
            }
            if (fiducial.getFiducialId() == preferredTagId
                    && (preferredCandidate == null || fiducial.getTargetArea() > preferredCandidate.getTargetArea())) {
                preferredCandidate = fiducial;
            }
            if (bestByArea == null || fiducial.getTargetArea() > bestByArea.getTargetArea()) {
                bestByArea = fiducial;
            }
        }

        LLResultTypes.FiducialResult selectTarget() {
            if (preferredCandidate != null && bestByArea != null) {
                double switchThreshold = preferredCandidate.getTargetArea() * Math.max(1.0, TAG_SWITCH_AREA_RATIO);
                if (bestByArea.getTargetArea() <= switchThreshold) {
                    return preferredCandidate;
                }
            }
            return bestByArea;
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
