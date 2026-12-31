#ifndef MAINWINDOW_H
#define MAINWINDOW_H


#include <QMainWindow>
#include <QLabel>
#include <array>
#include <chrono>
#include <deque>
#include <cstdint>
#include <QCheckBox>
#include <vector>
#include <QPlainTextEdit>
#include "ai/yolo_inference_worker.h"
#include "core/hagie_state.h"
#include "vision/vision_3d_processor.h"
#include "vision/tassel_height_estimator.h"
#include "vision/height_reference_adapter.h"
#include "vision/rgb_camera_worker.h"
#include "vision/zed_svo_point_cloud_source.h"
#include "vision/simulated_rgb_frame_source.h"
#include "vision/video_rgb_frame_source.h"
#include "gui/video_rgb_controls.h"
#include "ai/tassel_detector.h"
#include "ai/tassel_counter.h"
#include "ai/tassel_verifier.h"
#include <QLineEdit>
#include <QDateTime>
#include <QDoubleSpinBox>
#include "machine_reference_widget.h"


class QStackedWidget;
class QTimer;
class STM32Worker;
#include "core/travel_distance_tracker.h"
#include "core/height_anticipation_controller.h"

class HeightTargetController;
class QFrame;
class QPushButton;
class QSpinBox;
class QDoubleSpinBox;
class QComboBox;
class VisionHeightSource;
class Vision3DWorker;
class HeightTrendWidget;


class MainWindow : public QMainWindow
{
    Q_OBJECT


public:

    explicit MainWindow(
        HagieState *hagieState,
        STM32Worker *stm32Worker,
        HeightTargetController *heightTargetController,
        VisionHeightSource *visionHeightSource,
        Vision3DProcessor *vision3DProcessor,
        Vision3DWorker *vision3DWorker,
        QWidget *parent = nullptr
    );


    ~MainWindow();


private:

    // ========================================================
    // ESTADO CENTRAL
    // ========================================================

    HagieState *state;

    STM32Worker *stm32Worker;

    VisionHeightSource *visionHeightSource;

    HeightTargetController *heightTargetController;

    Vision3DProcessor *vision3DProcessor;

    Vision3DWorker *vision3DWorker;

    HeightTrendWidget *heightTrendWidget = nullptr;

    MachineReferenceWidget *machineReferenceWidget =
    nullptr;

    std::array<double, HagieState::BODY_COUNT>
        simulatedEncoderHeightMm {};

    std::array<bool, HagieState::BODY_COUNT>
        simulatedEncoderInitialized {};

    /*
     * Estado interno del PID utilizado solamente
     * por la simulación de altura.
     *
     * No modifica el PID real de la STM32.
     */
    std::array<double, HagieState::BODY_COUNT>
        simulatedPidIntegral {};

    std::array<double, HagieState::BODY_COUNT>
        simulatedPidPreviousError {};

    std::array<bool, HagieState::BODY_COUNT>
        simulatedPidInitialized {};

    int trendSelectedBody = 0;




    // ========================================================
    // GUI GENERAL
    // ========================================================

    QStackedWidget *centralStack = nullptr;

    QTimer *dashboardTimer = nullptr;


    QLabel *systemStatusLabel = nullptr;

    QLabel *systemFaultsLabel = nullptr;

    QLabel *configSyncLabel = nullptr;


    // ========================================================
    // DASHBOARD
    // ========================================================

    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > heightLabels {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > targetLabels {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > modeLabels {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > valveLabels {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > faultLabels {};

        /*
     * ========================================================
     * RENDIMIENTO DE DESPANOJADO
     * ========================================================
     */

    QLabel *tasselDetectedLabel =
        nullptr;

    QLabel *tasselRemovedLabel =
        nullptr;

    QLabel *tasselRemainingLabel =
        nullptr;

    QLabel *tasselEfficiencyLabel =
        nullptr;

    // ========================================================
    // FALLAS
    // ========================================================

    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > bodyFaultDetailLabels {};

    std::array<
        QPushButton *,
        HagieState::BODY_COUNT
    > clearNoMovementButtons {};


    // ========================================================
    // PANEL DE TEST
    // ========================================================

    int testValveCommand = 300;


    std::array<
        QFrame *,
        HagieState::BODY_COUNT
    > testBodyFrames {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testFaultLabels {};


    /*
     * Altura REAL del cuerpo.
     *
     * Proviene del encoder STM32.
     */
    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testHeightLabels {};


    /*
     * ========================================================
     * VISIÓN 3D
     * ========================================================
     *
     * Altura detectada por cámaras / nube de puntos.
     */
    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testVisionHeightLabels {};


    /*
     * ========================================================
     * OBJETIVO CALCULADO DESDE VISIÓN 3D
     * ========================================================
     *
     * Resultado de:
     *
     * VisionHeightSource
     *          ↓
     * HeightTargetController
     *
     * Por ahora SOLO se muestra.
     *
     * NO se transmite automáticamente a STM32.
     */
    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testVisionTargetLabels {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testValveLabels {};


    std::array<
        QPushButton *,
        HagieState::BODY_COUNT
    > testUpButtons {};


    std::array<
        QPushButton *,
        HagieState::BODY_COUNT
    > testDownButtons {};


    // ========================================================
    // DIAGNÓSTICO DE ENCODERS
    // ========================================================

    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testEncoderStatusLabels {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testEncoderDeltaLabels {};


    /*
     * Última altura observada de cada encoder.
     */
    std::array<
        uint16_t,
        HagieState::BODY_COUNT
    > testPreviousHeight {};


    /*
     * Indica si ya tenemos una primera muestra válida.
     */
    std::array<
        bool,
        HagieState::BODY_COUNT
    > testEncoderInitialized {};


    /*
     * Momento del último movimiento observado.
     */
    std::array<
        std::chrono::steady_clock::time_point,
        HagieState::BODY_COUNT
    > testLastEncoderMovementTime {};


    /*
     * -1 = bajando
     *  0 = quieto
     * +1 = subiendo
     */
    std::array<
        int8_t,
        HagieState::BODY_COUNT
    > testEncoderDirection {};


    // ========================================================
    // CONFIGURACION VISION 3D - CAMARAS
    // ========================================================

    QComboBox *configVisionCameraCombo =
        nullptr;

    QCheckBox *configVisionCameraEnabled =
        nullptr;

    std::array<
        QCheckBox *,
        HagieState::BODY_COUNT
    > configVisionCameraBodyChecks {};


    QDoubleSpinBox *configVisionCameraPositionX =
        nullptr;

    QDoubleSpinBox *configVisionCameraPositionY =
        nullptr;

    QDoubleSpinBox *configVisionCameraPositionZ =
        nullptr;

    QDoubleSpinBox *configVisionCameraHeight =
        nullptr;

    QDoubleSpinBox *configVisionCameraRoll =
        nullptr;

    QDoubleSpinBox *configVisionCameraPitch =
        nullptr;

    QPushButton *configVisionDetectButton =
        nullptr;

    QLabel *configVisionCameraStatusLabel =
        nullptr;

    QLabel *configHagieImuLabel =
        nullptr;

    QLabel *configVisionCameraImuLabel =
        nullptr;

    QLabel *configVisionCameraMountingErrorLabel =
        nullptr;

    QLabel *communicationsStm32StatusLabel =
        nullptr;

    QLabel *communicationsStm32UptimeLabel =
        nullptr;

    QLabel *communicationsUartErrorsLabel =
        nullptr;

    QLabel *communicationsTxDroppedLabel =
        nullptr;

    QLabel *communicationsCanStatusLabel =
        nullptr;

    QLabel *communicationsAxiomaticModulesLabel =
        nullptr;

    QLabel *communicationsCanDroppedLabel =
        nullptr;

    QLabel *communicationsAx020800StatusLabel = nullptr;
    QLabel *communicationsAx020800RxLabel = nullptr;
    QLabel *communicationsAx020800TxLabel = nullptr;
    QLabel *communicationsAx020800ErrorsLabel = nullptr;

    QLabel *communicationsAx020800CurrentStatusLabel = nullptr;
    QLabel *communicationsAx020800Current1Label = nullptr;
    QLabel *communicationsAx020800Current2Label = nullptr;
    QLabel *communicationsAx020800CurrentStatusFF02Label = nullptr;
    QLabel *communicationsAx020800Current3Label = nullptr;
    QLabel *communicationsAx020800Current4Label = nullptr;
    QLabel *communicationsAx020800Current5Label = nullptr;
    QLabel *communicationsAx020800Current6Label = nullptr;
    QLabel *communicationsAx020800CurrentRxLabel = nullptr;

    QLabel *communicationsImuStatusLabel =
        nullptr;

    QLabel *communicationsVisionStatusLabel =
        nullptr;

    QComboBox *configVisionDetectedSerialCombo =
        nullptr;

    QPushButton *configVisionAssignDetectedButton =
        nullptr;

    std::array<
        uint32_t,
        Vision3DProcessor::CAMERA_COUNT
        > visionCameraSerialNumbers {};

    QSpinBox *configVisionCameraSerial =
        nullptr;

        // ========================================================
    // CONFIGURACION CAMARAS TRASERAS RGB
    // ========================================================

    QComboBox *configRearRgbCameraCombo =
        nullptr;

    QSpinBox *configRearRgbCameraSerial =
        nullptr;

    QLabel *configRearRgbCameraStatusLabel =
        nullptr;

    QPushButton *configRearRgbDetectButton =
        nullptr;

    QComboBox *configRearRgbDetectedSerialCombo =
        nullptr;

    QPushButton *configRearRgbAssignDetectedButton =
        nullptr;

    std::array<
        uint32_t,
        2
    > rearRgbCameraSerialNumbers {};

    std::size_t currentRearRgbCamera =
        0;


    /*
    * Seriales ZED detectados físicamente.
    *
    * Se actualizan mediante refreshZedCameraDetection()
    * y se utilizan desde la lógica de seguridad
    * sin consultar continuamente el SDK.
    */
    std::vector<uint32_t>
        detectedZedSerialNumbers;

        std::array<
    Vision3DProcessor::CameraConfig,
        Vision3DProcessor::CAMERA_COUNT
    > visionCameraConfigs {};

    /*
    * Cámara actualmente mostrada
    * en los widgets de configuración.
    */
    std::size_t currentVisionCamera =
        0;

    bool isBodyCoveredByActiveCamera(
        std::size_t body
    ) const;






    void loadVisionCameraIntoWidgets(
        std::size_t camera
    );

    void saveVisionCameraFromWidgets(
        std::size_t camera
    );

    void updateMachineCameraReference();


    // ========================================================
    // CONFIGURACIÓN POR CUERPO
    // ========================================================

    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configMinHeightSpin {};


    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configMaxHeightSpin {};


    std::array<
        QDoubleSpinBox *,
        HagieState::BODY_COUNT
    > configEncoderScaleSpin {};


    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configVisionOffsetSpin {};

    std::array<
    QDoubleSpinBox *,
    HagieState::BODY_COUNT
    > configVisionRegionMinX {};


    std::array<
        QDoubleSpinBox *,
        HagieState::BODY_COUNT
    > configVisionRegionMaxX {};


    std::array<
        QDoubleSpinBox *,
        HagieState::BODY_COUNT
    > configVisionRegionMinY {};


    std::array<
        QDoubleSpinBox *,
        HagieState::BODY_COUNT
    > configVisionRegionMaxY {};


    std::array<
        QDoubleSpinBox *,
        HagieState::BODY_COUNT
    > configVisionRegionMinZ {};


    std::array<
        QDoubleSpinBox *,
        HagieState::BODY_COUNT
    > configVisionRegionMaxZ {};


    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configVisionRegionMinPoints {};


    std::array<
        QComboBox *,
        HagieState::BODY_COUNT
    > configEncoderDirectionCombo {};


        // ========================================================
    // CALIBRACIÓN DE CUERPOS / ENCODERS
    // ========================================================

    QComboBox *configCalibrationBodyCombo =
        nullptr;

    QLabel *configCalibrationEncoderLabel =
        nullptr;

    QLabel *configCalibrationPositionLabel =
        nullptr;

    QLabel *configCalibrationCalculatedHeightLabel =
        nullptr;

    QLabel *configCalibrationLowerSensorLabel =
        nullptr;

    QLabel *configCalibrationUpperSensorLabel =
        nullptr;

    QLabel *configCalibrationStateLabel =
        nullptr;

    QLabel *configCalibrationMessageLabel =
         nullptr;

    QLabel *configCalibrationMinLabel =
        nullptr;

    QLabel *configCalibrationMaxLabel =
        nullptr;

    QPushButton *configCalibrationSetZeroButton =
        nullptr;

    QPushButton *configCalibrationSetMaxButton =
        nullptr;

    QSpinBox *configCalibrationRealHeightSpin =
        nullptr;

    QPushButton *configCalibrationAddPointButton =
        nullptr;

    QPushButton *configCalibrationClearButton =
        nullptr;

    QLabel *configCalibrationPointsLabel =
        nullptr;


   struct CalibrationPoint
    {
        int64_t encoderPosition = 0;
        int realHeightMm = 0;
    };

    struct BodyCalibration
    {
        bool referenced = false;

        bool calibrated = false;

        int64_t encoderZero = 0;

        int64_t encoderMaximum = 0;

        int realMinimumHeightMm = 0;

        int realMaximumHeightMm = 0;

        int currentRealHeightMm = 0;

        std::vector<CalibrationPoint> points;
    };


    std::array<
        BodyCalibration,
        HagieState::BODY_COUNT
    > bodyCalibration {};


    std::size_t currentCalibrationBody =
        0;

    bool interpolateCalibrationHeight(
        std::size_t body,
        int64_t encoderPosition,
        double &heightMm
    ) const;

    void updateEncoderCalibrationInWorker(
        std::size_t body
    );


    // ========================================================
    // CONFIGURACIÓN GLOBAL
    // ========================================================

    QSpinBox *configMoveThresholdSpin =
        nullptr;


    QDoubleSpinBox *configMinMovementSpin =
        nullptr;


    QSpinBox *configNoMovementTimeoutSpin =
        nullptr;


    QSpinBox *configTargetTimeoutSpin =
        nullptr;


    // ========================================================
    // HABILITACIÓN INDIVIDUAL DE CUERPOS
    // ========================================================

    std::array<
        QCheckBox *,
        HagieState::BODY_COUNT
    > configBodyEnabledCheck {};

        // ========================================================
    // GESTIÓN HIDRÁULICA
    // ========================================================

    QComboBox *configHydraulicModeCombo =
        nullptr;

    QSpinBox *configHydraulicHighThresholdSpin =
        nullptr;

    QSpinBox *configHydraulicMaxBodiesSpin =
        nullptr;

    QSpinBox *configHydraulicSecondaryPercentSpin =
        nullptr;

    QDoubleSpinBox *configHeightKpSpin = 
        nullptr;
    QDoubleSpinBox *configHeightKiSpin = nullptr;
    QDoubleSpinBox *configHeightKdSpin = nullptr;
    QDoubleSpinBox *configHeightDeadbandSpin = nullptr;
        std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configHeightUpCompensationSpin {};


    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configHeightDownCompensationSpin {};

    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configHeightUpMinimumCurrentSpin {};

    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > configHeightDownMinimumCurrentSpin {};

    QPlainTextEdit *logsTextEdit =
        nullptr;

    QPushButton *logsClearButton =
        nullptr;

    QPushButton *logsSaveButton =
        nullptr;

    QPushButton *logsPauseButton =
        nullptr;

    bool logsPaused =
        false;

    bool logStm32StateInitialized =
        false;

    bool logPreviousStm32Connected =
        false;

    bool logCanStateInitialized =
        false;

    bool logPreviousCanOk =
        false;

    bool logVisionStateInitialized =
    false;

    bool logPreviousVisionRunning =
        false;

    bool logAiStateInitialized =
        false;

    bool logPreviousAiRunning =
        false;

    QDateTime logLastAiSummaryTime;

    QDateTime logLastVisionSummaryTime;

    QString logPreviousAiSummary;

    QString logPreviousVisionSummary;


        /*
     * ========================================================
     * Parámetros generales de cámaras y procesamiento
     * ========================================================
     */

    QComboBox *configCameraFpsCombo =
        nullptr;

    QComboBox *configCameraResolutionCombo =
        nullptr;

    QSpinBox *configCameraTimeoutSpin =
        nullptr;

    QCheckBox *configCameraAutoReconnectCheck =
        nullptr;

    QSpinBox *configCameraReconnectIntervalSpin =
        nullptr;

    QSpinBox *configAiFrameIntervalSpin =
        nullptr;

    QSpinBox *configVisionDataTimeoutSpin =
        nullptr;

    QCheckBox *configVisionLossToleranceCheck = nullptr;
    QSpinBox *configVisionLossToleranceSpin = nullptr;


    // Configuracion de anticipacion por cuerpo.
    QDoubleSpinBox *configAnticipationSpin[6][6] = {};

    HeightAnticipationController::BodyConfiguration
        getAnticipationConfiguration(std::size_t body) const;

    // Filtrado temporal de altura 3D.
    bool loadingTemporalFilterConfig = false;

    void applyTemporalFilterConfiguration();

    QCheckBox *configFilter_median_enabled = nullptr;
    QCheckBox *configFilter_enabled = nullptr;
    QComboBox *configFilter_adaptive_enabled = nullptr;
    QDoubleSpinBox *configFilter_alpha = nullptr;
    QDoubleSpinBox *configFilter_threshold_small_mm = nullptr;
    QDoubleSpinBox *configFilter_threshold_medium_mm = nullptr;
    QDoubleSpinBox *configFilter_threshold_large_mm = nullptr;
    QDoubleSpinBox *configFilter_alpha_small = nullptr;
    QDoubleSpinBox *configFilter_alpha_medium = nullptr;
    QDoubleSpinBox *configFilter_alpha_large = nullptr;
    QDoubleSpinBox *configFilter_alpha_maximum = nullptr;


        /*
     * ========================================================
     * Verificación de panojas
     * ========================================================
     */

    QDoubleSpinBox *configTasselSpeedSpin =
        nullptr;
    QDoubleSpinBox *configSpeedPulsesPerMeterSpin = nullptr;
    QDoubleSpinBox *configSpeedCalibrationDistanceSpin = nullptr;


    QSpinBox *configTasselCameraDistanceSpin =
        nullptr;

    QDoubleSpinBox *configTasselTimingToleranceSpin =
        nullptr;

    QLabel *configTasselExpectedTimeLabel =
        nullptr;

    QLabel *configTasselVerificationWindowLabel =
        nullptr;

    /*
    * Fuente utilizada para obtener
    * las mediciones de visión 3D.
    *
    * SIMULACIÓN / CÁMARAS 3D
    */
    QComboBox *configVisionSourceCombo = nullptr;

    // Referencia de altura independiente de la fuente 3D.
    QComboBox *configHeightReferenceCombo = nullptr;

    QCheckBox *configTasselDetectionCheck = nullptr;

    bool tasselDetectionEnabled = false;

    QComboBox *configYoloFormatCombo =
        nullptr;

    QLineEdit *configYoloOnnxEdit = nullptr;
    QLineEdit *configYoloPythonEdit = nullptr;

    QLineEdit *configYoloEngineEdit =
        nullptr;

    QDoubleSpinBox *configYoloConfidenceSpin =
        nullptr;

    QDoubleSpinBox *configYoloNmsSpin =
        nullptr;


    // ========================================================
    // CONTROL AUTO DE PRUEBA
    // ========================================================

    QTimer *testAutoTimer =
        nullptr;


    std::array<
        QSpinBox *,
        HagieState::BODY_COUNT
    > testTargetHeightSpin {};


    std::array<
        QLabel *,
        HagieState::BODY_COUNT
    > testModeLabels {};


    std::array<
        QPushButton *,
        HagieState::BODY_COUNT
    > testManualButtons {};


    std::array<
        QPushButton *,
        HagieState::BODY_COUNT
    > testAutoButtons {};

    std::array<
        QPushButton *,
        HagieState::BODY_COUNT
    > testVisionAutoButtons {};


    std::array<
        bool,
        HagieState::BODY_COUNT
    > testAutoEnabled {};

    std::array<
        bool,
        HagieState::BODY_COUNT
    > testVisionAutoEnabled {};

    QPushButton *headlandButton = nullptr;

    bool headlandActive = false;

    std::array<bool, HagieState::BODY_COUNT>
        headlandSelected {};

    std::array<bool, HagieState::BODY_COUNT>
        headlandReached {};

    std::array<bool, HagieState::BODY_COUNT>
        headlandResumeVision {};

    std::array<bool, HagieState::BODY_COUNT>
        headlandResumeTest {};

    std::array<int, HagieState::BODY_COUNT>
        headlandResumeTestTarget {};

    std::array<int, HagieState::BODY_COUNT>
        headlandMaximum {};

    uint64_t headlandStartedMs = 0;
    uint64_t headlandResumeSinceMs = 0;

    void startHeadland();
    void finishHeadland();
    void updateHeadland();
    void updateHeadlandResume();
    void clearHeadlandState();
    void abortHeadland(const char *reason);

    bool headlandBodyReady(
        std::size_t body,
        const HagieState::BodyState &bs,
        uint64_t nowMs) const;

    void resetRealAnticipationHistory(std::size_t body);

    // Instante de inicio de perdida de vision por cuerpo.
    std::array<
        uint64_t,
        HagieState::BODY_COUNT
    > visionLossSinceMs {};

    std::array<
        uint64_t,
        HagieState::BODY_COUNT
    > spatialGapSinceMs {};


    struct VisionHeightSample
        {
            uint16_t height_mm = 0;
            uint64_t timestamp_ms = 0;
            bool valid = false;
        };

    std::array<
        std::deque<VisionHeightSample>,
        HagieState::BODY_COUNT
    > visionHeightHistory {};

    std::array<
        uint64_t,
        HagieState::BODY_COUNT
    > lastVisionHistoryTimestamp {};

    // ========================================================
    // CÁMARAS RGB
    // ========================================================

    RgbCameraWorker rgbCameraWorker;

    YoloInferenceWorker yoloInferenceWorker;

    std::array<
        std::uint64_t,
        RgbCameraWorker::CAMERA_COUNT
    > lastConsumedYoloTimestamp {};

    struct TasselHeightCameraFrame
    {
        tassel_height::FrameEstimate estimates {};

        std::vector<TasselDetector::Detection>
            detections;


        std::uint64_t timestamp_ms = 0;

        std::chrono::steady_clock::time_point
            receivedAt {};
    };

    std::array<
        TasselHeightCameraFrame,
        Vision3DProcessor::CAMERA_COUNT
    > tasselHeightFrames {};

    height_reference::Mode selectedHeightReferenceMode =
        height_reference::Mode::Foliage;


    height_reference::Mode
    activeHeightReferenceMode() const;

    VisionHeightSource::BodyVisionResult
    getSelectedHeightReference(
        std::size_t body,
        const VisionHeightSource::BodyVisionResult& foliage,
        std::uint64_t nowMs
    ) const;

    VisionHeightSource::BodyVisionResult
    getTasselReferenceForBody(
        std::size_t body,
        const VisionHeightSource::BodyVisionResult& foliage,
        std::uint64_t nowMs
    ) const;

    void applySelectedHeightReference(
        std::size_t body,
        HagieState::BodyState& bodyState,
        std::uint64_t nowMs
    ) const;


    VisionHeightSource::BodyVisionResult
    getTasselHeightReference(
        std::size_t body,
        std::size_t camera,
        std::uint64_t nowMs
    ) const;



    ZedSvoPointCloudSource::PlaybackControlPtr
        svoPlaybackControl;

    QString svoEditorInputFile;


    QWidget *cameraHeightPanel = nullptr;

    std::array<QPushButton*, 6>
        cameraBodyHeightLabels {};

    QLabel *cameraDiagnosticLabel = nullptr;

    QLabel *cameraPerformanceLabel = nullptr;

    struct DisplayPerformance
    {
        std::chrono::steady_clock::time_point start {};
        std::chrono::steady_clock::time_point lastFrame {};
        std::uint64_t lastTimestamp = 0;
        std::size_t frames = 0;
        double fps = 0.0;
    };

    std::array<DisplayPerformance,
        RgbCameraWorker::CAMERA_COUNT>
        cameraDisplayPerformance {};

    int performanceLastMode = -1;
    std::size_t performanceLastCamera = 999;


    std::size_t cameraDiagnosticBody = 4;

    QPushButton *cameraRegionButton = nullptr;
    QPushButton *cameraRegionBoxButton = nullptr;


    QLabel *mainCameraLabel =
        nullptr;

    std::size_t selectedRgbCamera =
        0;

    VideoRgbControls *videoRgbControls = nullptr;
    bool videoRgbActive = false;
    std::size_t videoCameraIndex = 0;
    std::shared_ptr<VideoRgbFrameSource::Cache> videoFrameCache;

    TasselDetector tasselDetector;
    TasselCounter tasselCounter;

    TasselVerifier tasselVerifier;
    // ========================================================
    // ACTUALIZACIÓN GUI
    // ========================================================

    // Anticipacion experimental, sin control hidraulico real.
    TravelDistanceTracker anticipationTravelTracker;

    HeightAnticipationController anticipationController;

    bool anticipationPlaybackInitialized = false;

    uint64_t anticipationPlaybackGeneration = 0;
    uint64_t anticipationLastFrame = 0;

    int anticipationLastCamera = -1;

    double anticipationLastSpeed = 0.0;
    double anticipationLastFps = 0.0;

    std::weak_ptr<void> anticipationPlaybackSource;

    // Modelo hidraulico virtual para anticipacion SVO2.
    struct AnticipationDelayedCommand
    {
        double time_s = 0.0;
        double target_mm = 0.0;
    };

    std::deque<AnticipationDelayedCommand>
        anticipationCommands;

    double anticipationEncoderMm = 0.0;
    double anticipationEncoderVelocity = 0.0;
    double anticipationTargetMm = 0.0;
    double anticipationAppliedTargetMm = 0.0;
    double anticipationSimulationTime = 0.0;

    struct AnticipationCropSample
    {
        double position_mm;
        double height_mm;
    };

    std::deque<AnticipationCropSample>
        anticipationCropHistory;

    double anticipationCropAtCutMm = 0.0;
    double anticipationTrackingErrorMm = 0.0;

    bool anticipationCropAtCutValid = false;

    bool anticipationTargetValid = false;
    bool anticipationInsufficient = false;

    void updateAnticipationPreview();

    // Anticipacion con camaras y encoders reales.
    struct RealAnticipationBody
    {
        TravelDistanceTracker realAnticipationTravelTracker;
        HeightAnticipationController realAnticipationController;

        bool realAnticipationInitialized = false;

        uint64_t realAnticipationLastCaptureMs = 0;
        uint64_t realAnticipationLastEncoderMs = 0;

        double realAnticipationEncoderMm = 0.0;
        double realAnticipationEncoderVelocity = 0.0;

        int realAnticipationLastCamera = -1;

        int realAnticipationLastSpeedSource = -1;

        uint64_t realAnticipationLastPulses = 0;
        uint64_t realAnticipationLastSpeedRxMs = 0;
        uint32_t realAnticipationLastUptimeMs = 0;

        double realAnticipationLastPulsesPerMeter = 0.0;
        double realAnticipationLastManualSpeed = 0.0;

        struct RealTravelSample
        {
            uint64_t timestamp_ms = 0;
            double distance_mm = 0.0;
        };

        std::deque<RealTravelSample>
            realAnticipationTravelHistory;

        HeightAnticipationController::Result
            realAnticipationResult {};


        uint64_t realAnticipationResultTimestampMs = 0;
    };

    std::array<RealAnticipationBody, 6>
        realAnticipationBodies {};

    void updateRealAnticipation();
    void updateRealAnticipationBody(std::size_t body);


    static constexpr bool V5_REAL_OUTPUT_ENABLED = true;


    bool getValidatedV5Target(
        std::size_t body,
        uint16_t& targetMm) const;

    bool getRealVisionControlTarget(
        std::size_t body,
        uint16_t& targetMm) const;

    void updateDashboard();

    void updateSystemStatus();

    void updateFaultPage();

    void updateTestPage();

    void addLogMessage(
        const QString& message
    );
    void updateCameraPage();

    bool cameraRecoveryInProgress = false;

    QPushButton *cameraRecoveryButton = nullptr;

    void recoverCameras();

    /*
    * Velocidad longitudinal de avance de la máquina.
    *
    * Actualmente proviene del valor configurado
    * manualmente en la GUI.
    *
    * Más adelante esta misma función utilizará
    * la velocidad real medida mediante la
    * rueda dentada + sensor inductivo.
    */
    double getForwardSpeedKmh() const;
    bool speedTelemetryFresh() const;
    void updateSpeedUi();
    void startSpeedCalibration();
    void finishSpeedCalibration();
    void cancelSpeedCalibration(const QString& reason);

    QComboBox *configSpeedSourceCombo = nullptr;
    QLabel *configCurrentSpeedLabel = nullptr;
    QLabel *dashboardSpeedValueLabel = nullptr;
    QLabel *dashboardSpeedSourceLabel = nullptr;

    QPushButton *dashboardStopButton = nullptr;

    QLabel *cameraOperationBodyLabel = nullptr;
    QLabel *cameraOperationTargetLabel = nullptr;

    QPushButton *cameraManualModeButton = nullptr;
    QPushButton *cameraAutoTestModeButton = nullptr;
    QPushButton *cameraAutoVisionModeButton = nullptr;
    QPushButton *cameraHeadlandButton = nullptr;

    QLabel *cameraSpeedValueLabel = nullptr;
    QLabel *cameraSpeedSourceLabel = nullptr;
    bool cameraInfoVisible = false;

    void refreshCameraOperationControls();
    void refreshTestOperationControls();
    bool bodyAutoReady(std::size_t body) const;
    QLabel *configSpeedCalibrationStatusLabel = nullptr;
    QPushButton *configSpeedCalibrationStartButton = nullptr;
    QPushButton *configSpeedCalibrationFinishButton = nullptr;
    bool speedCalibrationActive = false;
    uint64_t speedCalibrationStartPulses = 0;
    uint64_t speedCalibrationLastPulses = 0;
    uint32_t speedCalibrationLastUptime = 0;
    double speedCalibrationDistanceM = 0.0;

    VisionHeightSample getDelayedVisionSample(
        std::size_t body,
        uint64_t nowMs
    ) const;


    // ========================================================
    // CREACIÓN DE PÁGINAS
    // ========================================================

    QWidget *createDashboardPage();

    QWidget *createCamerasPage();

    QWidget *createFaultsPage();

    QWidget *createTestsPage();

    QWidget *createConfigurationPage();

    QWidget *createCommunicationsPage();

    QWidget *createLogsPage();



    // ========================================================
    // MENÚS / STATUS
    // ========================================================

    void createMenus();

    void createStatusBar();


    // ========================================================
    // CONFIGURACIÓN
    // ========================================================

    QString configurationFilePath() const;

    bool systemReadyForAuto() const;

    void saveConfiguration();

    void loadConfiguration();

    void applyVisionBodyRegions();

    void syncConfigurationToWorker();

    void updateTasselVerificationTiming();
    /*
    * Detecta las cámaras ZED conectadas,
    * compara sus seriales con la configuración
    * y actualiza la GUI.
    */
    void refreshZedCameraDetection();
};


#endif