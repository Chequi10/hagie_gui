#include <QStandardItemModel>
#include "../core/height_reference_mode.h"
#include "../core/headland_control.h"
#include <QCheckBox>
#include <QProcess>
#include <QMessageBox>
#include <QFileInfo>
#include <QDir>
#include <QFileDialog>
#include <QTimer>
#include <memory>

#include <QLineF>
#include <chrono>
#include "mainwindow.h"
#include "video_rgb_controls.h"
#include "rgbd_playback_dialog.h"

#include <algorithm>
#include <cmath>

#include <QAction>
#include <QApplication>
#include <QCoreApplication>
#include <QFrame>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QMenuBar>
#include <QPushButton>
#include <QStackedWidget>
#include <QStatusBar>
#include <QVBoxLayout>
#include <QWidget>
#include <QTimer>
#include <QPainter>
#include <QPen>
#include <QStandardPaths>
#include <QDir>
#include <QLineEdit>
#include <QFileInfo>
#include <QDialog>
#include <QTextBrowser>
#include <QDialogButtonBox>
#include "ai/tassel_detector.h"
#include "stm32/stm32_worker.h"
#include "core/height_target_controller.h"
#include <QStringList>
#include <QComboBox>
#include <QSpinBox>
#include <QDoubleSpinBox>
#include <QSettings>
#include <QScrollArea>
#include <iostream>
#include <QPlainTextEdit>
#include <QDateTime>
#include <QFileDialog>
#include <QSlider>
#include <QSignalBlocker>
#include "vision/zed_svo_point_cloud_source.h"
#include <QFile>
#include <QTextStream>
#include <QImage>
#include <QPixmap>
#include "vision/vision_height_source.h"
#include "vision/vision_3d_worker.h"

#include <memory>
#include <array>
#include <limits>

#include "vision/simulated_point_cloud_source.h"
#include "vision/zed_gmsl_point_cloud_source.h"
#include "vision/zed_gmsl_rgb_frame_source.h"
#include "vision/zed_gmsl_rgb_only_frame_source.h"
#include "height_trend_widget.h"
#include <QShortcut>
#include <QKeySequence>
#include <QPainter>
#include <QPainterPath>






MainWindow::MainWindow(
    HagieState *hagieState,
    STM32Worker *stm32Worker,
    HeightTargetController *heightTargetController,
    VisionHeightSource *visionHeightSource,
    Vision3DProcessor *vision3DProcessor,
    Vision3DWorker *vision3DWorker,
    QWidget *parent)
   : QMainWindow(parent),
    state(hagieState),
    stm32Worker(stm32Worker),
    visionHeightSource(visionHeightSource),
    heightTargetController(heightTargetController),
    vision3DProcessor(vision3DProcessor),
    vision3DWorker(vision3DWorker),
    yoloInferenceWorker(
    rgbCameraWorker,
    vision3DWorker
)
{
    setWindowTitle(
        "Hagie Control"
    );

    QShortcut *fullScreenShortcut =
    new QShortcut(
        QKeySequence(Qt::Key_F11),
        this
    );

    fullScreenShortcut->setContext(
        Qt::ApplicationShortcut
    );

    connect(
        fullScreenShortcut,
        &QShortcut::activated,
        this,
        [this]()
        {
            if (isFullScreen())
            {
                showNormal();
            }
            else
            {
                showFullScreen();
            }
        }
    );

    QShortcut *escapeShortcut =
        new QShortcut(
            QKeySequence(Qt::Key_Escape),
            this
        );

    escapeShortcut->setContext(
        Qt::ApplicationShortcut
    );

    connect(
        escapeShortcut,
        &QShortcut::activated,
        this,
        [this]()
        {
            if (isFullScreen())
            {
                showNormal();
            }
        }
    );

    

    resize(
        1280,
        720
    );


    /*
     * ========================================================
     * Widget central con múltiples páginas
     * ========================================================
     */
    centralStack =
        new QStackedWidget(this);

    auto addScrollablePage = [this](QWidget *page)
    {
        QScrollArea *scroll = new QScrollArea();
        scroll->setWidgetResizable(true);
        scroll->setFrameShape(QFrame::NoFrame);
        scroll->setWidget(page);
        centralStack->addWidget(scroll);
    };



    /*
     * Página 0
     */
    addScrollablePage(createDashboardPage());


    /*
     * Página 1
     */
    addScrollablePage(createCamerasPage());


    /*
     * Página 2
     */
    addScrollablePage(createFaultsPage());


    /*
     * Página 3
     */
    addScrollablePage(createTestsPage());





    /*
     * Ajuste de objetivo AUTO TEST desde Dashboard.
     * Solo modifica el QSpinBox existente.
     */
    auto adjustDashboardTarget = [this](int delta)
    {
        if (centralStack->currentIndex() != 0)
            return;

        const int body = trendSelectedBody;

        if (body < 0 ||
            body >= static_cast<int>(HagieState::BODY_COUNT))
            return;

        if (!testAutoEnabled[body])
            return;

        QSpinBox *spin = testTargetHeightSpin[body];

        if (spin == nullptr)
            return;

        const auto &cal = bodyCalibration[body];

        const int minimum = cal.realMinimumHeightMm;
        const int maximum = cal.realMaximumHeightMm;

        if (!cal.calibrated ||
            !cal.referenced ||
            maximum <= minimum ||
            minimum < 0 ||
            maximum > 65535)
            return;

        spin->setRange(minimum, maximum);

        spin->setValue(
            spin->value() + delta
        );
    };

    QShortcut *targetUpShortcut =
        new QShortcut(QKeySequence(Qt::Key_Up), this);

    targetUpShortcut->setContext(
        Qt::ApplicationShortcut
    );

    connect(
        targetUpShortcut,
        &QShortcut::activated,
        this,
        [this, adjustDashboardTarget]()
        {
            QComboBox *combo =
                findChild<QComboBox *>(
                    "dashboardTargetStepCombo"
                );

            if (combo == nullptr)
                return;

            adjustDashboardTarget(
                combo->currentData().toInt()
            );
        }
    );

    QShortcut *targetDownShortcut =
        new QShortcut(QKeySequence(Qt::Key_Down), this);

    targetDownShortcut->setContext(
        Qt::ApplicationShortcut
    );

    connect(
        targetDownShortcut,
        &QShortcut::activated,
        this,
        [this, adjustDashboardTarget]()
        {
            QComboBox *combo =
                findChild<QComboBox *>(
                    "dashboardTargetStepCombo"
                );

            if (combo == nullptr)
                return;

            adjustDashboardTarget(
                -combo->currentData().toInt()
            );
        }
    );




    /*
     * Página 4
     */
    addScrollablePage(createConfigurationPage());

    /*
    * Página 5
    * Comunicaciones
    */
    addScrollablePage(createCommunicationsPage());

    /*
    * Página 6
    * Logs
    */
    addScrollablePage(createLogsPage());


    setCentralWidget(
        centralStack
    );

    /*
    * ========================================================
    * CÁMARAS RGB SIMULADAS
    * ========================================================
    */
    for (std::size_t camera = 0;
        camera < RgbCameraWorker::CAMERA_COUNT;
        ++camera)
    {
        auto source =
            std::make_unique<
                SimulatedRgbFrameSource
            >(
                camera
            );

        rgbCameraWorker.setFrameSource(
            camera,
            std::move(source)
        );
    }

    rgbCameraWorker.start();


    /*
     * ========================================================
     * Callback de conexión STM32
     * ========================================================
     */
    if (this->stm32Worker != nullptr)
    {
        this->stm32Worker->setConnectionCallback(
            [this](bool connected)
            {
                /*
                 * El callback viene desde el hilo STM32.
                 *
                 * Pasamos la modificación de widgets
                 * al hilo principal de Qt.
                 */
                QTimer::singleShot(
                    0,
                    this,
                    [this, connected]()
                    {
                        /*
                         * ========================================
                         * STM32 DESCONECTADA
                         * ========================================
                         */
                        if (!connected)
                        {
                            for (
                                std::size_t body = 0;
                                body < HagieState::BODY_COUNT;
                                ++body
                            )
                            {
                                /*
                                 * Cancelar AUTO local.
                                 */
                                testAutoEnabled[body] =
                                    false;
                                testVisionAutoEnabled[body] =
                                    false;
                                visionLossSinceMs[body] = 0;
                                spatialGapSinceMs[body] = 0;

                                /*
                                 * Estado visual MANUAL.
                                 */
                                if (testModeLabels[body] != nullptr)
                                {
                                    testModeLabels[body]->setText(
                                        "Modo: MANUAL"
                                    );

                                    testModeLabels[body]->setStyleSheet(
                                        "font-weight: bold;"
                                    );
                                }


                                /*
                                 * Sin STM32 no permitimos
                                 * órdenes de movimiento.
                                 */
                                if (testDownButtons[body] != nullptr)
                                {
                                    testDownButtons[body]->setEnabled(
                                        false
                                    );
                                }


                                if (testUpButtons[body] != nullptr)
                                {
                                    testUpButtons[body]->setEnabled(
                                        false
                                    );
                                }


                                if (testAutoButtons[body] != nullptr)
                                {
                                    testAutoButtons[body]->setEnabled(
                                        false
                                    );
                                }


                                if (testManualButtons[body] != nullptr)
                                {
                                    testManualButtons[body]->setEnabled(
                                        false
                                    );
                                }
                            }


                            /*
                             * Estado compartido también seguro.
                             */
                            if (state != nullptr)
                            {
                                for (
                                    std::size_t body = 0;
                                    body < HagieState::BODY_COUNT;
                                    ++body
                                )
                                {
                                    state->setBodyAutoMode(
                                        body,
                                        false
                                    );

                                    state->setBodyValveCommand(
                                        body,
                                        0
                                    );
                                }
                            }


                            return;
                        }


                        /*
                         * ========================================
                         * STM32 RECONECTADA
                         * ========================================
                         *
                         * Nunca recuperar automáticamente
                         * el AUTO anterior.
                         */
                        for (
                            std::size_t body = 0;
                            body < HagieState::BODY_COUNT;
                            ++body
                        )
                        {
                            testAutoEnabled[body] =
                                false;

                            testVisionAutoEnabled[body] =
                                false;
                            visionLossSinceMs[body] = 0;
                            spatialGapSinceMs[body] = 0;


                            if (testModeLabels[body] != nullptr)
                            {
                                testModeLabels[body]->setText(
                                    "Modo: MANUAL"
                                );

                                testModeLabels[body]->setStyleSheet(
                                    "font-weight: bold;"
                                );
                            }


                            if (testAutoButtons[body] != nullptr)
                            {
                                testAutoButtons[body]->setEnabled(
                                    true
                                );
                            }


                            if (testManualButtons[body] != nullptr)
                            {
                                testManualButtons[body]->setEnabled(
                                    true
                                );
                            }
                        }


                        /*
                         * No reenviamos objetivos viejos.
                         *
                         * El STM32Worker ya envía STOP ALL
                         * inmediatamente al reconectar.
                         */
                    }
                );
            }
        );
    }


    /*
     * ========================================================
     * Configuración
     * ========================================================
     */
    loadConfiguration();

    /*
     * ========================================================
     * Escala inicial del Trend
     * ========================================================
     *
     * La configuración ya fue cargada desde el INI.
     * Inicializar la escala fija con los límites reales
     * del cuerpo actualmente seleccionado.
     */
    if (heightTrendWidget != nullptr &&
        trendSelectedBody >= 0 &&
        trendSelectedBody <
            static_cast<int>(HagieState::BODY_COUNT))
    {
        heightTrendWidget->setFixedRange(
            static_cast<double>(
                configMinHeightSpin[trendSelectedBody]->value()
            ),
            static_cast<double>(
                configMaxHeightSpin[trendSelectedBody]->value()
            )
        );
    }

    /*
    * ========================================================
    * DETECCIÓN INICIAL DE CÁMARAS ZED
    * ========================================================
    *
    * La GUI ya existe y la configuración ya fue cargada.
    * Ahora sí podemos comparar los seriales guardados
    * contra las cámaras detectadas físicamente.
    */
    refreshZedCameraDetection();

    syncConfigurationToWorker();


    /*
     * ========================================================
     * Menús / barra de estado
     * ========================================================
     */
    createMenus();

    createStatusBar();

    updateDashboard();

    updateFaultPage();


    /*
     * ========================================================
     * Timer de actualización GUI
     * ========================================================
     */
    dashboardTimer =
        new QTimer(this);


    connect(
        dashboardTimer,
        &QTimer::timeout,
        this,
        &MainWindow::updateDashboard
    );

    auto *cameraTimer = new QTimer(this);

    cameraTimer->setTimerType(Qt::PreciseTimer);

    connect(
        cameraTimer,
        &QTimer::timeout,
        this,
        &MainWindow::updateCameraPage
    );

    cameraTimer->start(33);


    dashboardTimer->start(
        100
    );
}

void MainWindow::updateTestPage()
{
    if (state == nullptr)
    {
        return;
    }


    constexpr int32_t
        ENCODER_MOVEMENT_THRESHOLD_MM =
            2;


    constexpr int64_t
        ENCODER_STILL_TIMEOUT_MS =
            300;


    auto now =
        std::chrono::steady_clock::now();


    /*
     * Estado de conexión real.
     */
    HagieState::SystemState system =
        state->getSystemState();


    bool stm32Connected =
        system.stm32_connected;


    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        HagieState::BodyState bodyState =
            state->getBodyState(
                body
            );

        uint64_t nowMs =
            static_cast<uint64_t>(
                std::chrono::duration_cast<
                    std::chrono::milliseconds>(
                        std::chrono::steady_clock::now()
                            .time_since_epoch()
                    ).count()
            );

        const uint64_t visionStaleTimeoutMs =
        static_cast<uint64_t>(
            configVisionDataTimeoutSpin != nullptr
                ? configVisionDataTimeoutSpin->value()
                : 1000
        );

        applySelectedHeightReference(body, bodyState, nowMs);

        bool visionFresh =
            bodyState.vision_valid &&
            bodyState.vision_timestamp_ms != 0 &&
            (nowMs - bodyState.vision_timestamp_ms) <=
                visionStaleTimeoutMs;
        /*
         * ====================================================
         * DIAGNÓSTICO DEL ENCODER
         * ====================================================
         */

        if (!testEncoderInitialized[body])
        {
            testPreviousHeight[body] =
                bodyState.height_mm;


            testEncoderInitialized[body] =
                true;


            testEncoderDirection[body] =
                0;


            testLastEncoderMovementTime[body] =
                now;


            testEncoderStatusLabels[body]
                ->setText(
                    "Encoder: QUIETO"
                );


            testEncoderStatusLabels[body]
                ->setStyleSheet(
                    "font-weight: bold;"
                    "color: gray;"
                );


            testEncoderDeltaLabels[body]
                ->setText(
                    "Cambio: 0 mm"
                );
        }
        else
        {
            int32_t delta =
                static_cast<int32_t>(
                    bodyState.height_mm
                )
                -
                static_cast<int32_t>(
                    testPreviousHeight[body]
                );


            if (
                delta >=
                ENCODER_MOVEMENT_THRESHOLD_MM
            )
            {
                testEncoderDirection[body] =
                    1;


                testLastEncoderMovementTime[body] =
                    now;


                testEncoderStatusLabels[body]
                    ->setText(
                        "Encoder: SUBIENDO"
                    );


                testEncoderStatusLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "color: green;"
                    );


                testEncoderDeltaLabels[body]
                    ->setText(
                        QString(
                            "Cambio: +%1 mm"
                        )
                            .arg(delta)
                    );


                testPreviousHeight[body] =
                    bodyState.height_mm;
            }
            else if (
                delta <=
                -ENCODER_MOVEMENT_THRESHOLD_MM
            )
            {
                testEncoderDirection[body] =
                    -1;


                testLastEncoderMovementTime[body] =
                    now;


                testEncoderStatusLabels[body]
                    ->setText(
                        "Encoder: BAJANDO"
                    );


                testEncoderStatusLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "color: green;"
                    );


                testEncoderDeltaLabels[body]
                    ->setText(
                        QString(
                            "Cambio: %1 mm"
                        )
                            .arg(delta)
                    );


                testPreviousHeight[body] =
                    bodyState.height_mm;
            }
            else
            {
                auto elapsed =
                    std::chrono::
                        duration_cast<
                            std::chrono::
                                milliseconds
                        >(
                            now -
                            testLastEncoderMovementTime[
                                body
                            ]
                        ).count();


                if (
                    elapsed >=
                    ENCODER_STILL_TIMEOUT_MS
                )
                {
                    testEncoderDirection[body] =
                        0;


                    testEncoderStatusLabels[body]
                        ->setText(
                            "Encoder: QUIETO"
                        );


                    testEncoderStatusLabels[body]
                        ->setStyleSheet(
                            "font-weight: bold;"
                            "color: gray;"
                        );


                    testEncoderDeltaLabels[body]
                        ->setText(
                            "Cambio: 0 mm"
                        );
                }
            }
        }


        /*
         * ====================================================
         * TELEMETRÍA
         * ====================================================
         */

        testHeightLabels[body]
            ->setText(
                QString(
                    "Altura encoder: %1 mm"
                )
                    .arg(
                        bodyState.height_mm
                    )
            );


        if (visionFresh)
        {
            testVisionHeightLabels[body]
                ->setText(
                    QString(
                        "Visión 3D: %1 mm"
                    )
                        .arg(
                            bodyState.vision_height_mm
                        )
                );


            if (heightTargetController != nullptr)
                {
                    HeightTargetController::BodyConfiguration
                        configuration =
                            heightTargetController
                                ->getBodyConfiguration(
                                    body
                                );

                    configuration.offset_mm =
                        configVisionOffsetSpin[body]
                            ->value();

                    heightTargetController
                        ->setBodyConfiguration(
                            body,
                            configuration
                        );

                    HeightTargetController::TargetResult
                        targetResult =
                            heightTargetController
                                ->calculateTarget(
                                    body,
                                    bodyState.vision_height_mm,
                                    bodyState.vision_valid
                                );

                if (targetResult.valid)
                {
                    testVisionTargetLabels[body]
                        ->setText(
                            QString(
                                "Objetivo 3D: %1 mm"
                            )
                                .arg(
                                    targetResult.target_mm
                                )
                        );
                }
                else
                {
                    testVisionTargetLabels[body]
                        ->setText(
                            "Objetivo 3D: NO VÁLIDO"
                        );
                }
            }
            else
            {
                testVisionTargetLabels[body]
                    ->setText(
                        "Objetivo 3D: ---"
                    );
            }
        }
        else
        {
            testVisionHeightLabels[body]
                ->setText(
                    "Visión 3D: NO VÁLIDA"
                );

            testVisionTargetLabels[body]
                ->setText(
                    "Objetivo 3D: NO VÁLIDO"
                );
        }


        testValveLabels[body]
            ->setText(
                QString(
                    "Válvula: %1"
                )
                    .arg(
                        bodyState.valve_command
                    )
            );


        /*
         * ====================================================
         * FALLAS
         * ====================================================
         */

        if (bodyState.faults == 0)
        {
            testFaultLabels[body]
                ->setText(
                    "Estado: OK"
                );


            testFaultLabels[body]
                ->setStyleSheet(
                    "font-weight: bold;"
                    "color: green;"
                );


            testBodyFrames[body]
                ->setStyleSheet(
                    ""
                );


            /*
             * Movimiento manual solamente si:
             *
             * - STM32 conectada
             * - cuerpo NO está AUTO
             */
            bool manualEnabled =
                stm32Connected &&
                !testAutoEnabled[body] &&
                !testVisionAutoEnabled[body];


            testUpButtons[body]
                ->setEnabled(
                    manualEnabled
                );


            testDownButtons[body]
                ->setEnabled(
                    manualEnabled
                );
        }
        else
        {
            QStringList faults;


            if (
                (bodyState.faults & 0x01U)
                != 0
            )
            {
                faults
                    << "ENCODER_TIMEOUT";
            }


            if (
                (bodyState.faults & 0x02U)
                != 0
            )
            {
                faults
                    << "ENCODER_RANGE";
            }


            if (
                (bodyState.faults & 0x04U)
                != 0
            )
            {
                faults
                    << "NO_MOVEMENT";
            }


            if (
                (bodyState.faults & 0x08U)
                != 0
            )
            {
                faults
                    << "MIN_LIMIT";
            }


            if (
                (bodyState.faults & 0x10U)
                != 0
            )
            {
                faults
                    << "MAX_LIMIT";
            }


            if (
                (bodyState.faults & 0x20U)
                != 0
            )
            {
                faults
                    << "TARGET_TIMEOUT";
            }


            if (
                (bodyState.faults & 0x40U)
                != 0
            )
            {
                faults
                    << "VALVE_ERROR";
            }


            testFaultLabels[body]
                ->setText(
                    "FALLA: "
                    + faults.join(
                        " | "
                    )
                );


            testFaultLabels[body]
                ->setStyleSheet(
                    "font-weight: bold;"
                    "color: red;"
                );


            testBodyFrames[body]
                ->setStyleSheet(
                    "QFrame {"
                    "border: 2px solid red;"
                    "}"
                );


            testUpButtons[body]
                ->setEnabled(
                    false
                );


            testDownButtons[body]
                ->setEnabled(
                    false
                );
        }


        /*
         * ====================================================
         * AUTO / MANUAL SEGÚN CONEXIÓN
         * ====================================================
         */

        if (!stm32Connected)
        {
            /*
             * Sin comunicación:
             * ninguna orden nueva.
             */
            testAutoButtons[body]
                ->setEnabled(
                    false
                );


            testManualButtons[body]
                ->setEnabled(
                    false
                );


            testAutoEnabled[body] =
                false;

            testVisionAutoEnabled[body] =
                false;
            visionLossSinceMs[body] = 0;
            spatialGapSinceMs[body] = 0;


            testModeLabels[body]
                ->setText(
                    "Modo: MANUAL"
                );


            testModeLabels[body]
                ->setStyleSheet(
                    "font-weight: bold;"
                );
        }
        else
        {
            testAutoButtons[body]
                ->setEnabled(
                    true
                );


            testManualButtons[body]
                ->setEnabled(
                    true
                );
        }
    }
}


MainWindow::~MainWindow()
{
    if (videoRgbControls) {
        videoRgbControls->stopVideo();
        videoRgbControls->onStarted = {};
        videoRgbControls->onFrame = {};
        videoRgbControls->onStopped = {};
        videoRgbControls->frameConsumed = {};
        videoRgbControls->detectorError = {};
        videoRgbControls->pythonPath = {};
    }
     yoloInferenceWorker.stop();
}


/*
 * ============================================================
 * MENÚS
 * ============================================================
 */

void MainWindow::createMenus()
{
    /*
     * ARCHIVO
     */
    QMenu *fileMenu =
        menuBar()->addMenu("Archivo");

    QAction *exitAction =
        fileMenu->addAction("Salir");

    connect(
        exitAction,
        &QAction::triggered,
        qApp,
        &QApplication::quit
    );


    /*
     * OPERACIÓN
     */
    QMenu *operationMenu =
        menuBar()->addMenu("Operación");

    QAction *dashboardAction =
        operationMenu->addAction(
            "Vista general"
        );

    QAction *cameraAction =
        operationMenu->addAction(
            "Cámaras"
        );

   


    connect(
        dashboardAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(0);
        }
    );

    connect(
        cameraAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(1);
        }
    );

   

    /*
    * CONFIGURACIÓN
    */
    QMenu *configMenu =
        menuBar()->addMenu(
            "Configuración"
        );

    QAction *configurationAction =
        configMenu->addAction(
            "Configuración general"
        );

    connect(
        configurationAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(4);
        }
    );
   

    /*
     * TEST
     */
    QMenu *testMenu =
        menuBar()->addMenu("Test");

    QAction *testPageAction =
        testMenu->addAction(
            "Panel de test"
        );

   

   

    connect(
        testPageAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(3);
        }
    );


    /*
     * DIAGNÓSTICO
     */
    QMenu *diagnosticMenu =
        menuBar()->addMenu(
            "Diagnóstico"
        );

    QAction *faultAction =
        diagnosticMenu->addAction(
            "Fallas"
        );

    QAction *communicationsAction =
        diagnosticMenu->addAction(
            "Comunicaciones"
        );

    QAction *logsAction =
        diagnosticMenu->addAction(
            "Logs"
        );

    connect(
        faultAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(2);
        }
    );

    connect(
        communicationsAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(
                5
            );
        }
    );

    connect(
        logsAction,
        &QAction::triggered,
        this,
        [this]()
        {
            centralStack->setCurrentIndex(
                6
            );
        }
    );


    /*
 * ========================================================
 * AYUDA
 * ========================================================
 */
QMenu *helpMenu =
    menuBar()->addMenu("Ayuda");


/*
 * Manual de uso
 */
QAction *manualAction =
    helpMenu->addAction(
        "Manual de uso"
    );


/*
 * Información del sistema
 */
QAction *systemInfoAction =
    helpMenu->addAction(
        "Información del sistema"
    );


helpMenu->addSeparator();


/*
 * Acerca de
 */
QAction *aboutAction =
    helpMenu->addAction(
        "Acerca de Hagie Control"
    );


/*
 * ========================================================
 * MANUAL DE USO
 * ========================================================
 */
connect(
    manualAction,
    &QAction::triggered,
    this,
    [this]()
    {
        QDialog dialog(this);

        dialog.setWindowTitle(
            "Manual de uso - Hagie Control"
        );

        dialog.resize(
            900,
            650
        );


        QVBoxLayout *layout =
            new QVBoxLayout(&dialog);


        QTextBrowser *text =
            new QTextBrowser();

        text->setOpenExternalLinks(
            true
        );

        text->setHtml(
            R"(
            <h1>Hagie Control</h1>

            <p>
            Sistema inteligente para el control automático de altura,
            detección de panojas y verificación de la efectividad
            del despanojado.
            </p>

            <hr>

            <h2>1. Vista general</h2>

            <p>
            La pantalla principal permite observar el
            estado de los seis cuerpos de la máquina.
            </p>

            <p>
            Para cada cuerpo se muestran:
            </p>

            <ul>
                <li><b>Altura:</b> posición medida por el encoder.</li>
                <li><b>Objetivo:</b> altura solicitada por el sistema.</li>
                <li><b>Modo:</b> MANUAL o automático.</li>
                <li><b>Válvula:</b> comando aplicado al actuador hidráulico.</li>
                <li><b>Falla:</b> estado de diagnóstico del cuerpo.</li>
            </ul>


            <h2>2. Cámaras</h2>

            <p>
            El sistema utiliza siete cámaras físicas.
            </p>

            <ul>
                <li>
                <b>Cámaras 1 a 5:</b>
                cámaras frontales 3D + RGB.
                Se utilizan para observar el cultivo,
                obtener información tridimensional y
                detectar panojas mediante inteligencia artificial.
                </li>

                <li>
                <b>Cámaras 6 y 7:</b>
                cámaras traseras RGB utilizadas para
                observar el resultado del trabajo realizado.
                </li>
            </ul>

            <p>
            Desde esta pantalla puede seleccionarse la
            cámara que se desea visualizar.
            </p>


            <h2>3. Fallas</h2>

            <p>
            La pantalla de fallas concentra las condiciones
            anormales detectadas por el sistema.
            </p>

            <p>
            Debe utilizarse para identificar rápidamente
            problemas de comunicación, sensores, actuadores
            o subsistemas de control.
            </p>


            <h2>4. Test</h2>

            <p>
            El panel de test permite verificar individualmente
            el funcionamiento de los cuerpos.
            </p>

            <p>
            Desde esta pantalla pueden realizarse pruebas de:
            </p>

            <ul>
                <li>Movimiento manual.</li>
                <li>Lectura de encoders.</li>
                <li>Accionamiento de válvulas.</li>
                <li>Control automático.</li>
                <li>Control automático utilizando visión 3D.</li>
            </ul>

            <p>
            Las funciones de movimiento quedan inhibidas
            cuando no existe comunicación válida con la STM32.
            </p>


            <h2>5. Configuración</h2>

            <p>
            Permite configurar los parámetros utilizados
            por el sistema de control.
            </p>

            <p>
            Entre ellos se encuentran:
            </p>

            <ul>
                <li>Límites de altura.</li>
                <li>Configuración de encoders.</li>
                <li>Parámetros de cada cuerpo.</li>
                <li>Configuración de visión.</li>
                <li>Selección de la fuente de visión 3D.</li>
            </ul>

            <p>
            Las fuentes disponibles son:
            </p>

            <ul>
                <li><b>SIMULACIÓN ALTURAS</b></li>
                <li><b>SIMULACIÓN CÁMARAS 3D</b></li>
                <li><b>CÁMARAS 3D REALES</b></li>
            </ul>


            <h2>6. Comunicaciones</h2>

            <p>
            Esta pantalla permite supervisar las
            comunicaciones entre los distintos módulos
            electrónicos del sistema.
            </p>

            <p>
            Incluye principalmente la comunicación con
            la STM32 y el sistema CAN utilizado para el
            accionamiento de las válvulas.
            </p>


            <h2>7. Logs</h2>

            <p>
            La pantalla de Logs registra cronológicamente
            eventos importantes ocurridos durante el
            funcionamiento de Hagie Control.
            </p>

            <p>
            Los registros permiten diagnosticar fallas
            y analizar el comportamiento del sistema.
            </p>


            <h2>8. Barra de estado</h2>

            <p>
            En la parte inferior de la pantalla se muestra
            permanentemente el estado general del sistema.
            </p>

            <ul>
                <li><b>STM32:</b> estado de comunicación con el controlador.</li>
                <li><b>CAN:</b> estado de la red de actuadores.</li>
                <li><b>IMU:</b> validez del sensor de orientación.</li>
                <li><b>VISIÓN:</b> estado del sistema de visión 3D.</li>
                <li><b>IA:</b> estado del sistema de detección.</li>
                <li><b>CONFIG STM32:</b> estado de sincronización de configuración.</li>
            </ul>


            <h2>9. Parada total</h2>

            <p>
            El botón rojo <b>PARADA TOTAL</b> cancela
            las órdenes de movimiento y ordena detener
            los actuadores.
            </p>

            <p>
            Debe utilizarse ante una situación anormal
            o cuando sea necesario detener inmediatamente
            el movimiento controlado por el sistema.
            </p>


            <hr>

            <p>
            <b>Hagie Control</b><br>
            Sistema de visión y control automático de altura.
            </p>
            )"
        );


        layout->addWidget(
            text
        );


        QDialogButtonBox *buttons =
            new QDialogButtonBox(
                QDialogButtonBox::Close
            );

        connect(
            buttons,
            &QDialogButtonBox::rejected,
            &dialog,
            &QDialog::reject
        );

        layout->addWidget(
            buttons
        );


        dialog.exec();
    }
);


/*
 * ========================================================
 * INFORMACIÓN DEL SISTEMA
 * ========================================================
 */
connect(
    systemInfoAction,
    &QAction::triggered,
    this,
    [this]()
    {
        QDialog dialog(this);

        dialog.setWindowTitle(
            "Información del sistema"
        );

        dialog.resize(
            650,
            450
        );


        QVBoxLayout *layout =
            new QVBoxLayout(&dialog);


        QTextBrowser *text =
            new QTextBrowser();

        text->setHtml(
            R"(
            <h2>Arquitectura de Hagie Control</h2>

            <p>
            El sistema está compuesto por varios
            subsistemas que trabajan en conjunto.
            </p>

            <ul>
                <li><b>Computadora NVIDIA Jetson:</b>
                    procesamiento principal.</li>

                <li><b>STM32:</b>
                    control en tiempo real, encoders
                    y comunicación con actuadores.</li>

                <li><b>CAN:</b>
                    comunicación con los módulos
                    de control de válvulas.</li>

                <li><b>Visión 3D:</b>
                    medición tridimensional del cultivo.</li>

                <li><b>IA:</b>
                    detección de panojas y verificación
                    de la efectividad del despanojado.</li>

                <li><b>IMU:</b>
                    compensación de la orientación
                    de la máquina.</li>

                <li><b>Encoders:</b>
                    medición de posición de los
                    seis cuerpos.</li>
            </ul>

            <p>
            La Jetson procesa la información de visión
            y genera los objetivos de altura.
            La STM32 ejecuta el control de los actuadores
            y supervisa las señales de campo.
            </p>
            )"
        );


        layout->addWidget(
            text
        );


        QDialogButtonBox *buttons =
            new QDialogButtonBox(
                QDialogButtonBox::Close
            );

        connect(
            buttons,
            &QDialogButtonBox::rejected,
            &dialog,
            &QDialog::reject
        );

        layout->addWidget(
            buttons
        );


        dialog.exec();
    }
);


/*
 * ========================================================
 * ACERCA DE HAGIE CONTROL
 * ========================================================
 */
connect(
    aboutAction,
    &QAction::triggered,
    this,
    [this]()
    {
        QDialog dialog(this);

        dialog.setWindowTitle(
            "Acerca de Hagie Control"
        );

        dialog.resize(
            500,
            300
        );


        QVBoxLayout *layout =
            new QVBoxLayout(&dialog);


        QTextBrowser *text =
            new QTextBrowser();

        text->setHtml(
            R"(
            <div align="center">

            <h1 style="margin-bottom: 4px;">
            Hagie Control
            </h1>

            <h3 style="margin: 4px;">
            Control inteligente y verificación de despanojado
            </h3>

            <p style="margin: 6px;">
            Control automático de altura mediante visión 3D
            y detección de panojas con inteligencia artificial.
            </p>

            
            <p style="margin: 4px;">
            <b>Plataforma:</b> NVIDIA Jetson + STM32
            </p>

            <p style="margin: 4px;">
            <b>Visión:</b> Cámaras 3D + RGB
            </p>

            <hr>

            <p style="margin: 6px;">
            <b>Desarrollado por:</b><br>
            Esp. Ing. Ezequiel Acerbo
            </p>

            <p style="margin: 4px;">
            <b>Correo:</b> acerboezequiel@live.com
            </p>

            </div>
            )"
        );


        layout->addWidget(
            text
        );


        QDialogButtonBox *buttons =
            new QDialogButtonBox(
                QDialogButtonBox::Close
            );

        connect(
            buttons,
            &QDialogButtonBox::rejected,
            &dialog,
            &QDialog::reject
        );

        layout->addWidget(
            buttons
        );


        dialog.exec();
    }
);
}


/*
 * ============================================================
 * VISTA GENERAL
 * ============================================================
 */

QWidget *MainWindow::createDashboardPage()
{
    QWidget *page =
        new QWidget();

    QVBoxLayout *mainLayout =
        new QVBoxLayout(page);
    
    mainLayout->setContentsMargins(
        8,
        8,
        8,
        8
    );

    mainLayout->setSpacing(4);


    QFrame *dashboardSpeedFrame = new QFrame();
    dashboardSpeedFrame->setObjectName("dashboardSpeedFrame");
    dashboardSpeedFrame->setFixedWidth(190);
    dashboardSpeedFrame->setFixedHeight(110);
    dashboardSpeedFrame->setStyleSheet(
        "QFrame#dashboardSpeedFrame {"
        "background-color: #f3f6f8; border: 2px solid #708090;"
        "border-radius: 8px; }"
    );
    QVBoxLayout *dashboardSpeedLayout = new QVBoxLayout(dashboardSpeedFrame);
    dashboardSpeedLayout->setContentsMargins(8, 2, 8, 2);
    dashboardSpeedLayout->setSpacing(2);
    dashboardSpeedValueLabel = new QLabel("---");
    dashboardSpeedValueLabel->setAlignment(Qt::AlignCenter);
    dashboardSpeedValueLabel->setStyleSheet(
        "font-size: 44px; font-weight: bold; color: #344454;"
    );
    dashboardSpeedSourceLabel = new QLabel("FUENTE: ---");
    dashboardSpeedSourceLabel->setAlignment(Qt::AlignCenter);
    dashboardSpeedSourceLabel->setStyleSheet(
        "font-size: 10px; font-weight: bold; color: #344454;"
    );
    QLabel *speedTitle = new QLabel("VELOCIDAD (km/h)");
    speedTitle->setAlignment(Qt::AlignCenter);
    speedTitle->setStyleSheet(
        "font-size: 12px; font-weight: bold; color: #344454;"
    );

    dashboardSpeedLayout->addWidget(speedTitle);
    dashboardSpeedLayout->addWidget(dashboardSpeedValueLabel);
    dashboardSpeedLayout->addWidget(dashboardSpeedSourceLabel);

    // Panel de 6 cuerpos.
    QGridLayout *bodyGrid =
        new QGridLayout();


    for (int body = 0;
         body < 6;
         ++body)
    {
        QFrame *frame =
            new QFrame();

        frame->setFrameShape(
            QFrame::StyledPanel
        );

        QGridLayout *layout =
            new QGridLayout(frame);
        layout->setContentsMargins(5, 3, 5, 3);
        layout->setHorizontalSpacing(8);
        layout->setVerticalSpacing(1);
        layout->setColumnStretch(0, 1);
        layout->setColumnStretch(1, 1);


        QLabel *bodyTitle =
            new QLabel(
                QString("CUERPO %1")
                    .arg(body + 1)
            );

        bodyTitle->setAlignment(
            Qt::AlignLeft | Qt::AlignVCenter
        );

        bodyTitle->setStyleSheet(
            "font-weight: bold;"
            "font-size: 16px;"
        );


        heightLabels[body] =
            new QLabel("Altura: --- mm");

        targetLabels[body] =
            new QLabel("Objetivo: --- mm");

        modeLabels[body] =
            new QLabel("Modo: MANUAL");

        valveLabels[body] =
            new QLabel("Válvula: 0");

        faultLabels[body] =
            new QLabel("Falla: OK");


        layout->addWidget(bodyTitle,          0, 0);
        layout->addWidget(faultLabels[body],  0, 1);

        layout->addWidget(heightLabels[body], 1, 0);
        layout->addWidget(modeLabels[body],   1, 1);

        layout->addWidget(targetLabels[body], 2, 0);
        layout->addWidget(valveLabels[body],  2, 1);


        bodyGrid->addWidget(
            frame,
            body / 3,
            body % 3
        );
    }


    mainLayout->addLayout(bodyGrid);

        /*
     * ========================================================
     * RENDIMIENTO DE DESPANOJADO
     * ========================================================
     */

    QFrame *tasselPerformanceFrame =
        new QFrame();

    tasselPerformanceFrame->setFrameShape(
        QFrame::StyledPanel
    );


    QVBoxLayout *tasselPerformanceLayout =
        new QVBoxLayout(
            tasselPerformanceFrame
        );
    tasselPerformanceLayout->setContentsMargins(5, 3, 5, 3);
    tasselPerformanceLayout->setSpacing(2);


    QLabel *tasselPerformanceTitle =
        new QLabel(
            "RENDIMIENTO DE DESPANOJADO"
        );

    tasselPerformanceTitle->setAlignment(
        Qt::AlignCenter
    );

    tasselPerformanceTitle->setStyleSheet(
        "font-size: 17px;"
        "font-weight: bold;"
    );

    tasselPerformanceLayout->addWidget(
        tasselPerformanceTitle
    );


    QHBoxLayout *tasselStatsLayout =
        new QHBoxLayout();


    tasselDetectedLabel =
        new QLabel(
            "Detectadas: 0"
        );

    tasselRemovedLabel =
        new QLabel(
            "Removidas: 0"
        );

    tasselRemainingLabel =
        new QLabel(
            "Presentes: 0"
        );

    tasselEfficiencyLabel =
        new QLabel(
            "Efectividad: -- %"
        );


    tasselDetectedLabel->setAlignment(
        Qt::AlignCenter
    );

    tasselRemovedLabel->setAlignment(
        Qt::AlignCenter
    );

    tasselRemainingLabel->setAlignment(
        Qt::AlignCenter
    );

    tasselEfficiencyLabel->setAlignment(
        Qt::AlignCenter
    );


        tasselDetectedLabel->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
        "color: #1565C0;"
    );

    tasselRemovedLabel->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
        "color: #2E7D32;"
    );

    tasselRemainingLabel->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
        "color: #C62828;"
    );

    tasselEfficiencyLabel->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
        "color: #616161;"
    );


    tasselStatsLayout->addWidget(
        tasselDetectedLabel
    );

    tasselStatsLayout->addWidget(
        tasselRemovedLabel
    );

    tasselStatsLayout->addWidget(
        tasselRemainingLabel
    );

    tasselStatsLayout->addWidget(
        tasselEfficiencyLabel
    );


    tasselPerformanceLayout->addLayout(
        tasselStatsLayout
    );


   mainLayout->addWidget(
        tasselPerformanceFrame
    );


    /*
    * ========================================================
    * TENDENCIA DE ALTURA
    * ========================================================
    */

    QHBoxLayout *trendControlsLayout =
        new QHBoxLayout();


    QLabel *trendBodyLabel =
        new QLabel("Cuerpo:");

    QComboBox *trendBodyCombo =
        new QComboBox();

    for (int body = 0;
        body < 6;
        ++body)
    {
        trendBodyCombo->addItem(
            QString("Cuerpo %1")
                .arg(body + 1)
        );
    }


    QLabel *trendTimeLabel =
        new QLabel("Ventana:");

    QComboBox *trendTimeCombo =
        new QComboBox();

    trendTimeCombo->addItem("15 s", 15.0);
    trendTimeCombo->addItem("1 min", 60.0);
    trendTimeCombo->addItem("5 min", 300.0);
    trendTimeCombo->addItem("15 min", 900.0);
    trendTimeCombo->addItem("30 min", 1800.0);


    QLabel *trendScaleLabel =
        new QLabel("Escala:");

    QComboBox *trendScaleCombo =
        new QComboBox();

    trendScaleCombo->addItem("FIJA");
    trendScaleCombo->addItem("AUTO");

    QLabel *trendStepLabel =
        new QLabel("Paso objetivo:");

    QComboBox *trendStepCombo =
        new QComboBox();

    trendStepCombo->setObjectName(
        "dashboardTargetStepCombo"
    );

    for (int step : {10, 20, 50, 100, 200, 500})
    {
        trendStepCombo->addItem(
            QString("%1 mm").arg(step),
            step
        );
    }


    trendControlsLayout->addStretch();

    trendControlsLayout->addWidget(
        trendBodyLabel
    );

    trendControlsLayout->addWidget(
        trendBodyCombo
    );

    trendControlsLayout->addSpacing(20);

    trendControlsLayout->addWidget(
        trendTimeLabel
    );

    trendControlsLayout->addWidget(
        trendTimeCombo
    );

    trendControlsLayout->addSpacing(20);

    trendControlsLayout->addWidget(
        trendScaleLabel
    );

    trendControlsLayout->addWidget(
        trendScaleCombo
    );

    trendControlsLayout->addSpacing(20);

    trendControlsLayout->addWidget(
        trendStepLabel
    );

    trendControlsLayout->addWidget(
        trendStepCombo
    );

    trendControlsLayout->addStretch();




    heightTrendWidget =
        new HeightTrendWidget();
    heightTrendWidget->setMinimumHeight(220);

    QHBoxLayout *anticipationCurvesLayout =
        new QHBoxLayout();

    anticipationCurvesLayout->setSpacing(3);

    const char *curveNames[] = {
        "P95 bruto",
        "Vision filtrada",
        "Cultivo en corte",
        "Objetivo V5",
        "Encoder",
        "SUBIR (mA)",
        "BAJAR (mA)",
        "Panojas"
    };

    const char *curveColors[] = {
        "#dc00dc",
        "#dc2828",
        "#009b46",
        "#00aac8",
        "#1e5adc",
        "#009b46",
        "#e68714",
        "#c05000"
    };

    for (int curve = 0; curve < 8; ++curve)
    {
        QCheckBox *check =
            new QCheckBox(curveNames[curve]);

        check->setChecked(true);

        check->setStyleSheet(
            QString("QCheckBox { color: %1; }")
                .arg(curveColors[curve]));

        connect(
            check,
            &QCheckBox::toggled,
            this,
            [this, curve](bool visible)
            {
                if (heightTrendWidget)
                {
                    heightTrendWidget
                        ->setAnticipationCurveVisible(
                            curve, visible);
                }
            });

        anticipationCurvesLayout->addWidget(check);
    }

    anticipationCurvesLayout->addStretch();

    heightTrendWidget->setAutoScale(
        trendScaleCombo->currentText() == "AUTO"
    );

    heightTrendWidget->setFixedRange(
        0.0,
        800.0
    );

    connect(
        trendTimeCombo,
        &QComboBox::currentIndexChanged,
        this,
        [this, trendTimeCombo](int)
        {
            if (heightTrendWidget == nullptr)
            {
                return;
            }

            heightTrendWidget->setVisibleWindowSeconds(
                trendTimeCombo->currentData()
                    .toDouble()
            );
        }
    );


    connect(
        trendScaleCombo,
        &QComboBox::currentIndexChanged,
        this,
        [this, trendScaleCombo](int)
        {
            if (heightTrendWidget == nullptr)
            {
                return;
            }

            const bool autoScale =
                trendScaleCombo->currentText() ==
                "AUTO";

            heightTrendWidget->setAutoScale(
                autoScale
            );
        }
    );


    connect(
        trendBodyCombo,
        &QComboBox::currentIndexChanged,
        this,
        [this](int index)
        {
            trendSelectedBody =
                index;

            if (heightTrendWidget != nullptr)
            {
                heightTrendWidget->setSelectedBody(
                    index
                );

                /*
                 * Escala FIJA específica del cuerpo.
                 *
                 * Utiliza los límites de altura guardados
                 * en la configuración del cuerpo seleccionado.
                 */
                QSettings settings(
                    configurationFilePath(),
                    QSettings::IniFormat
                );

                const QString group =
                    QString("Body%1")
                        .arg(index + 1);

                settings.beginGroup(group);

                const double minHeight =
                    settings.value(
                        "min_height_mm",
                        50
                    ).toDouble();

                const double maxHeight =
                    settings.value(
                        "max_height_mm",
                        700
                    ).toDouble();

                settings.endGroup();

                heightTrendWidget->setFixedRange(
                    minHeight,
                    maxHeight
                );
            }
        }
    );

    heightTrendWidget->setVisibleWindowSeconds(
        trendTimeCombo->currentData().toDouble()
    );

    QVBoxLayout *trendLeftLayout = new QVBoxLayout();
    trendLeftLayout->setSpacing(2);
    trendLeftLayout->addLayout(trendControlsLayout);
    trendLeftLayout->addLayout(anticipationCurvesLayout);
    trendLeftLayout->addWidget(heightTrendWidget, 1);

    QVBoxLayout *trendRightLayout = new QVBoxLayout();
    trendRightLayout->setSpacing(4);
    trendRightLayout->addWidget(dashboardSpeedFrame);

    QFrame *trackingFrame = new QFrame();
    trackingFrame->setFrameShape(QFrame::StyledPanel);
    trackingFrame->setFixedWidth(190);

    QGridLayout *trackingLayout = new QGridLayout(trackingFrame);
    trackingLayout->setContentsMargins(4, 3, 4, 3);
    trackingLayout->setHorizontalSpacing(4);
    trackingLayout->setVerticalSpacing(3);
    trackingLayout->setColumnStretch(0, 1);

    const QStringList trackingNames = {
        "Error instant.",
        "Error medio abs.",
        "Error RMS",
        "Maximo positivo",
        "Maximo negativo",
        "Dentro de +/-10 mm"
    };

    QVector<QLabel *> trackingValues;

    for (int i = 0; i < trackingNames.size(); ++i)
    {
        QLabel *nameLabel = new QLabel(trackingNames[i]);
        nameLabel->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);
        nameLabel->setStyleSheet("font-size: 12px;");

        QLabel *valueLabel = new QLabel(
            i == 5 ? "-- %" : "-- mm");
        valueLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
        valueLabel->setStyleSheet(
            "font-size: 15px; font-weight: bold;");

        trackingLayout->addWidget(nameLabel, i, 0);
        trackingLayout->addWidget(valueLabel, i, 1);
        trackingValues.append(valueLabel);
    }

    connect(
        heightTrendWidget,
        &HeightTrendWidget::trackingStatisticsChanged,
        this,
        [trackingValues](const QStringList &values)
        {
            if (values.size() != trackingValues.size())
                return;

            for (int i = 0; i < values.size(); ++i)
                trackingValues[i]->setText(values[i]);
        },
        Qt::QueuedConnection
    );

    trendRightLayout->addWidget(trackingFrame);
    trendRightLayout->addStretch();

    QHBoxLayout *trendSectionLayout = new QHBoxLayout();
    trendSectionLayout->setSpacing(6);
    trendSectionLayout->addLayout(trendLeftLayout, 1);
    trendSectionLayout->addLayout(trendRightLayout);

    mainLayout->addLayout(trendSectionLayout, 1);


    /*
     * Parada total.
     */
    QPushButton *stopButton =
        new QPushButton(
            "PARADA TOTAL CUERPOS"
        );

    dashboardStopButton = stopButton;

    stopButton->setMinimumHeight(70);

    stopButton->setStyleSheet(
        "font-size: 22px;"
        "font-weight: bold;"
        "background-color: red;"
        "color: white;"
    );

    headlandButton = new QPushButton("MODO CABECERA");
    headlandButton->setMinimumHeight(70);
    headlandButton->setStyleSheet(
        "font-size: 22px;"
        "font-weight: bold;"
        "background-color: #1565c0;"
        "color: white;"
    );

    QHBoxLayout *operationButtons = new QHBoxLayout();
    operationButtons->addWidget(stopButton, 1);
    operationButtons->addWidget(headlandButton, 1);

    mainLayout->addLayout(operationButtons);

    connect(
        headlandButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            if (headlandActive)
                finishHeadland();
            else
                startHeadland();
        }
    );

    connect(
        stopButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            clearHeadlandState();

            /*
            * Cancelar todos los modos AUTO locales.
            */
            for (std::size_t body = 0;
                body < HagieState::BODY_COUNT;
                ++body)
            {
                testAutoEnabled[body] =
                    false;

                testVisionAutoEnabled[body] =
                    false;
                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;

                if (state != nullptr)
                {
                    state->setBodyAutoMode(
                        body,
                        false
                    );
                }
            }


            /*
            * Orden real de parada a la STM32.
            */
            if (stm32Worker != nullptr)
            {
                {
                    clearHeadlandState();
                    stm32Worker->stopAllValves();
                }
                qInfo() << "PARADA TOTAL DASHBOARD -> stopAllValves()";
            }
        }
    );


    return page;
}


/*
 * ============================================================
 * CÁMARAS
 * ============================================================
 */

QWidget *MainWindow::createCamerasPage()
{
    QWidget *page =
        new QWidget();

    QVBoxLayout *layout =
        new QVBoxLayout(page);


    QHBoxLayout *operationLayout = new QHBoxLayout();
    operationLayout->setSpacing(3);

    QVBoxLayout *bodyInfoLayout = new QVBoxLayout();
    bodyInfoLayout->setSpacing(0);

    cameraOperationBodyLabel = new QLabel(
        QString("CUERPO %1").arg(cameraDiagnosticBody + 1));
    cameraOperationBodyLabel->setStyleSheet(
        "font-size: 16px; font-weight: bold;");

    cameraOperationTargetLabel = new QLabel("TEST: --- mm");
    cameraOperationTargetLabel->setStyleSheet(
        "font-size: 12px;");

    bodyInfoLayout->addWidget(cameraOperationBodyLabel);
    bodyInfoLayout->addWidget(cameraOperationTargetLabel);

    operationLayout->addLayout(bodyInfoLayout);

    cameraManualModeButton = new QPushButton("MANUAL");
    cameraAutoTestModeButton = new QPushButton("AUTO TEST");
    cameraAutoVisionModeButton = new QPushButton("AUTO VISION");

    for (auto *button : {
        cameraManualModeButton,
        cameraAutoTestModeButton,
        cameraAutoVisionModeButton})
    {
        button->setMinimumHeight(40);
        button->setEnabled(false);
        operationLayout->addWidget(button, 1);
    }

    cameraHeadlandButton = new QPushButton("CABECERA");
    cameraHeadlandButton->setMinimumHeight(40);
    cameraHeadlandButton->setStyleSheet(
        "font-size: 13px;"
        "font-weight: bold;"
        "background-color: #1565c0;"
        "color: white;"
    );

    operationLayout->addWidget(cameraHeadlandButton, 1);

    connect(cameraHeadlandButton, &QPushButton::clicked,
            this, [this]()
    {
        if (headlandButton)
            headlandButton->click();

        refreshCameraOperationControls();
    });

    QPushButton *cameraStopButton =
        new QPushButton("PARADA TOTAL");

    cameraStopButton->setMinimumHeight(44);
    cameraStopButton->setStyleSheet(
        "background-color: red;"
        "color: white;"
        "font-size: 15px;"
        "font-weight: bold;");

    operationLayout->addWidget(cameraStopButton, 1);

    QFrame *speedFrame = new QFrame();
    speedFrame->setFixedWidth(140);
    speedFrame->setMinimumHeight(50);
    speedFrame->setFrameShape(QFrame::StyledPanel);

    QVBoxLayout *speedLayout = new QVBoxLayout(speedFrame);
    speedLayout->setContentsMargins(3, 1, 3, 1);
    speedLayout->setSpacing(0);

    cameraSpeedValueLabel = new QLabel("--- km/h");
    cameraSpeedValueLabel->setAlignment(Qt::AlignCenter);
    cameraSpeedValueLabel->setStyleSheet(
        "font-size: 24px; font-weight: bold;");

    cameraSpeedSourceLabel = new QLabel("FUENTE: ---");
    cameraSpeedSourceLabel->setAlignment(Qt::AlignCenter);
    cameraSpeedSourceLabel->setStyleSheet(
        "font-size: 10px; font-weight: bold;");

    speedLayout->addWidget(cameraSpeedValueLabel);
    speedLayout->addWidget(cameraSpeedSourceLabel);

    QPushButton *cameraInfoButton =
        new QPushButton("DIAGNÓSTICO");

    cameraInfoButton->setCheckable(true);
    cameraInfoButton->setChecked(false);
    cameraInfoButton->setMinimumHeight(40);
    cameraInfoButton->setStyleSheet(
        "font-size: 12px; font-weight: bold;"
    );

    operationLayout->addWidget(cameraInfoButton);
    operationLayout->addWidget(speedFrame);

    layout->addLayout(operationLayout);

    connect(cameraManualModeButton, &QPushButton::clicked,
            this, [this]()
    {
        const auto body = cameraDiagnosticBody;

        if (body >= HagieState::BODY_COUNT || headlandActive)
            return;

        if (testManualButtons[body])
            testManualButtons[body]->click();

        refreshCameraOperationControls();
    });

    connect(cameraAutoTestModeButton, &QPushButton::clicked,
            this, [this]()
    {
        const auto body = cameraDiagnosticBody;

        if (!bodyAutoReady(body))
            return;

        auto *spin = testTargetHeightSpin[body];

        if (!spin)
            return;

        const auto &cal = bodyCalibration[body];

        if (spin->value() < cal.realMinimumHeightMm ||
            spin->value() > cal.realMaximumHeightMm)
            return;

        if (testAutoButtons[body])
            testAutoButtons[body]->click();

        refreshCameraOperationControls();
    });

    connect(cameraAutoVisionModeButton, &QPushButton::clicked,
            this, [this]()
    {
        const auto body = cameraDiagnosticBody;

        if (!bodyAutoReady(body))
            return;

        if (testVisionAutoButtons[body])
            testVisionAutoButtons[body]->click();

        refreshCameraOperationControls();
    });

    connect(cameraStopButton, &QPushButton::clicked,
            this, [this]()
    {
        if (dashboardStopButton)
            dashboardStopButton->click();

        refreshCameraOperationControls();
    });


    /*
     * Cámara predominante.
     *
     * Más adelante acá irá el widget
     * de video real.
     */
    mainCameraLabel =
        new QLabel(
            "CÁMARA PRINCIPAL\n\n"
            "VIDEO"
        );

    mainCameraLabel->setAlignment(
        Qt::AlignCenter
    );

    mainCameraLabel->setMinimumHeight(
        250
    );

    mainCameraLabel->setStyleSheet(
        "background-color: black;"
        "color: white;"
        "font-size: 28px;"
    );

    layout->addWidget(
        mainCameraLabel,
        1
    );


    /*
     * Miniaturas.
     */
    // Controles de reproduccion SVO2.
    // Alturas de cultivo.
    cameraHeightPanel = new QWidget(page);

    auto *heightLayout =
        new QHBoxLayout(cameraHeightPanel);

    heightLayout->setContentsMargins(0, 0, 0, 0);
    heightLayout->setSpacing(6);

    for (std::size_t body = 0; body < 6; ++body)
    {
        auto *label = new QPushButton(
            QString("CUERPO %1\n--- mm")
                .arg(body + 1));

        label->setCursor(Qt::PointingHandCursor);

        // Temporizador independiente para cada cuerpo.
        auto *holdTimer = new QTimer(label);
        holdTimer->setSingleShot(true);
        holdTimer->setInterval(250);

        connect(label, &QPushButton::pressed,
                this, [this, body, holdTimer]()
        {
            const bool alreadyVisible =
                cameraDiagnosticBody == body &&
                cameraRegionBoxButton &&
                cameraRegionBoxButton->isChecked();

            holdTimer->setProperty(
                "hideRegionOnTimeout", alreadyVisible);

            cameraDiagnosticBody = body;
            refreshCameraOperationControls();

            holdTimer->start();
        });

        connect(holdTimer, &QTimer::timeout,
                this, [this, body, label, holdTimer]()
        {
            if (!label->isDown() ||
                cameraDiagnosticBody != body)
                return;

            const bool visible =
                !holdTimer->property(
                    "hideRegionOnTimeout").toBool();

            if (cameraRegionButton)
                cameraRegionButton->setChecked(visible);

            if (cameraRegionBoxButton)
                cameraRegionBoxButton->setChecked(visible);
        });

        connect(label, &QPushButton::released,
                holdTimer, &QTimer::stop);

        label->setMinimumHeight(58);

        label->setStyleSheet(
            "background-color: #eeeeee;"
            "color: #777777;"
            "border: 1px solid #aaaaaa;"
            "border-radius: 4px;"
            "font-size: 17px;"
            "font-weight: bold;");

        cameraBodyHeightLabels[body] = label;

        heightLayout->addWidget(label, 1);
    }

    layout->addWidget(cameraHeightPanel);

    cameraDiagnosticLabel = new QLabel(
        "DIAGNOSTICO 3D - SIN DATOS");

    cameraDiagnosticLabel->setAlignment(Qt::AlignCenter);
    cameraDiagnosticLabel->setWordWrap(true);

    cameraDiagnosticLabel->setStyleSheet(
        "background-color: #eeeeee;"
        "color: #222222;"
        "border: 1px solid #aaaaaa;"
        "border-radius: 4px;"
        "padding: 6px;"
        "font-size: 14px;");

    layout->addWidget(cameraDiagnosticLabel);

    cameraPerformanceLabel = new QLabel(
        "RENDIMIENTO - SIN DATOS");

    cameraPerformanceLabel->setAlignment(
        Qt::AlignCenter);

    cameraPerformanceLabel->setWordWrap(true);

    cameraPerformanceLabel->setStyleSheet(
        "background-color: #e8eef5;"
        "color: #222222;"
        "border: 1px solid #a0afbf;"
        "border-radius: 4px;"
        "padding: 6px;"
        "font-size: 13px;");

    layout->addWidget(cameraPerformanceLabel);

    cameraDiagnosticLabel->hide();
    cameraPerformanceLabel->hide();

    connect(
        cameraInfoButton,
        &QPushButton::toggled,
        this,
        [this, cameraInfoButton](bool enabled)
        {
            cameraInfoVisible = enabled;

            cameraDiagnosticLabel->setVisible(enabled);
            cameraPerformanceLabel->setVisible(enabled);

            cameraInfoButton->setText(
                enabled ? "OCULTAR INFO" : "DIAGNÓSTICO");
        }
    );


    cameraRegionButton =
        new QPushButton("MOSTRAR PUNTOS");

    cameraRegionButton->setCheckable(true);
    cameraRegionButton->setChecked(false);

    cameraRegionBoxButton =
        new QPushButton("MOSTRAR CAJA 3D");

    cameraRegionBoxButton->setCheckable(true);
    cameraRegionBoxButton->setChecked(false);

    cameraRegionButton->setParent(page);
    cameraRegionBoxButton->setParent(page);

    cameraRegionButton->hide();
    cameraRegionBoxButton->hide();

    cameraRecoveryButton =
        new QPushButton("RECUPERAR CÁMARAS");

    cameraRecoveryButton->setMinimumHeight(36);

    cameraRecoveryButton->setStyleSheet(
        "background-color: #d97706;"
        "color: white;"
        "font-weight: bold;"
        "border-radius: 4px;"
        "padding: 6px;"
    );

    cameraRecoveryButton->setParent(page);
    cameraRecoveryButton->hide();

    connect(
        cameraRecoveryButton,
        &QPushButton::clicked,
        this,
        &MainWindow::recoverCameras
    );



    auto *svoPanel = new QWidget(page);
    auto *svoLayout = new QHBoxLayout(svoPanel);

    svoLayout->setContentsMargins(0, 0, 0, 0);

    auto *restartButton = new QPushButton("REINICIAR");
    auto *previousButton = new QPushButton("<");
    auto *playButton = new QPushButton("PAUSAR");
    auto *nextButton = new QPushButton(">");
    auto *slider = new QSlider(Qt::Horizontal);
    auto *frameLabel = new QLabel("0 / 0");

    slider->setRange(0, 0);

    svoLayout->addWidget(restartButton);
    svoLayout->addWidget(previousButton);
    svoLayout->addWidget(playButton);
    svoLayout->addWidget(nextButton);
    svoLayout->addWidget(slider, 1);
    svoLayout->addWidget(frameLabel);

    layout->addWidget(svoPanel);
    svoPanel->hide();

    auto requestFrame = [this](int action)
    {
        auto control = svoPlaybackControl;

        if (!control)
            return;

        std::lock_guard<std::mutex> lock(control->mutex);

        if (!control->ready || control->totalFrames == 0)
            return;

        control->paused = true;
        control->finished = false;

        auto frame = control->requestedFrame.value_or(
            control->currentFrame);

        if (action == 0)
            frame = 0;
        else if (action < 0 && frame > 0)
            --frame;
        else if (action > 0 &&
                 frame + 1 < control->totalFrames)
            ++frame;

        control->requestedFrame = frame;
    };

    connect(restartButton, &QPushButton::clicked,
            this, [requestFrame]() {
        requestFrame(0);
    });

    connect(previousButton, &QPushButton::clicked,
            this, [requestFrame]() {
        requestFrame(-1);
    });

    connect(nextButton, &QPushButton::clicked,
            this, [requestFrame]() {
        requestFrame(1);
    });

    connect(playButton, &QPushButton::clicked,
            this, [this]() {

        auto control = svoPlaybackControl;

        if (!control)
            return;

        std::lock_guard<std::mutex> lock(control->mutex);

        if (!control->ready)
            return;

        if (control->finished) {
            control->requestedFrame = 0;
            control->finished = false;
            control->paused = false;
        } else {
            control->paused = !control->paused;
        }
    });

    connect(slider, &QSlider::sliderPressed,
            this, [this]() {

        auto control = svoPlaybackControl;

        if (!control)
            return;

        std::lock_guard<std::mutex> lock(control->mutex);
        control->paused = true;
    });

    connect(slider, &QSlider::valueChanged,
            this, [this](int value) {

        auto control = svoPlaybackControl;

        if (!control)
            return;

        std::lock_guard<std::mutex> lock(control->mutex);

        if (!control->ready)
            return;

        control->paused = true;
        control->finished = false;
        control->requestedFrame =
            static_cast<std::size_t>(value);
    });

    auto *svoTimer = new QTimer(svoPanel);

    connect(svoTimer, &QTimer::timeout,
            this, [this, svoPanel, slider,
                   frameLabel, playButton]() {

        const bool svoMode =
            configVisionSourceCombo != nullptr &&
            configVisionSourceCombo->currentIndex() == 3;

        svoPanel->setVisible(svoMode);

        if (!svoMode)
            return;

        auto control = svoPlaybackControl;

        if (!control) {
            svoPanel->setEnabled(false);
            frameLabel->setText("SIN GRABACION");
            return;
        }

        std::lock_guard<std::mutex> lock(control->mutex);

        svoPanel->setEnabled(control->ready);

        if (!control->ready) {
            frameLabel->setText("SIN DATOS");
            return;
        }

        if (!slider->isSliderDown()) {
            const QSignalBlocker blocker(slider);

            slider->setRange(
                0,
                control->totalFrames > 0
                    ? int(control->totalFrames - 1)
                    : 0);

            slider->setValue(
                int(control->currentFrame));
        }

        playButton->setText(
            control->paused
                ? "REPRODUCIR"
                : "PAUSAR");

        const double fps =
            control->fps > 0 ? control->fps : 30.0;

        frameLabel->setText(
            QString("%1 / %2 | %3 s")
                .arg(qulonglong(control->currentFrame + 1))
                .arg(qulonglong(control->totalFrames))
                .arg(control->currentFrame / fps,
                     0, 'f', 2));
    });

    svoTimer->start(100);

    // Editor de grabaciones SVO2.
    auto *editorPanel = new QWidget(page);
    auto *editorLayout = new QHBoxLayout(editorPanel);

    editorLayout->setContentsMargins(0, 0, 0, 0);

    auto *markStart = new QPushButton("MARCAR INICIO");
    auto *markEnd = new QPushButton("MARCAR FIN");
    auto *clearMarks = new QPushButton("BORRAR MARCAS");
    auto *exportCut = new QPushButton("EXPORTAR SVO2");
    auto *cutLabel = new QLabel("Inicio: --- | Fin: ---");

    editorLayout->addWidget(markStart);
    editorLayout->addWidget(markEnd);
    editorLayout->addWidget(clearMarks);
    editorLayout->addWidget(cutLabel, 1);
    editorLayout->addWidget(exportCut);

    layout->addWidget(editorPanel);
    editorPanel->hide();

    struct SvoEditState
    {
        qint64 first = -1;
        qint64 last = -1;
        double fps = 30.0;
        bool exporting = false;

        ZedSvoPointCloudSource::PlaybackControlPtr control;
    };

    auto edit = std::make_shared<SvoEditState>();

    auto refreshEditor = [edit, cutLabel, exportCut,
                          markStart, markEnd, clearMarks]()
    {
        QString text = QString("Inicio: %1 | Fin: %2")
            .arg(edit->first >= 0
                ? QString::number(edit->first + 1)
                : QString("---"))
            .arg(edit->last >= 0
                ? QString::number(edit->last + 1)
                : QString("---"));

        const bool valid =
            edit->first >= 0 &&
            edit->last > edit->first;

        if (valid)
        {
            text += QString(" | %1 s")
                .arg(
                    double(edit->last - edit->first)
                    / edit->fps, 0, 'f', 2);
        }

        if (edit->exporting)
            text += " | EXPORTANDO...";

        cutLabel->setText(text);

        markStart->setEnabled(!edit->exporting);
        markEnd->setEnabled(!edit->exporting);
        clearMarks->setEnabled(!edit->exporting);

        exportCut->setEnabled(
            valid && !edit->exporting);
    };

    auto markFrame = [this, edit, refreshEditor](bool start)
    {
        auto control = svoPlaybackControl;

        if (!control || edit->exporting)
            return;

        {
            std::lock_guard<std::mutex> lock(control->mutex);

            if (!control->ready ||
                !control->paused ||
                control->requestedFrame.has_value())
                return;

            if (edit->control != control)
            {
                edit->control = control;
                edit->first = -1;
                edit->last = -1;
            }

            edit->fps =
                control->fps > 0 ? control->fps : 30.0;

            const auto frame =
                static_cast<qint64>(control->currentFrame);

            if (start)
                edit->first = frame;
            else
                edit->last = frame;
        }

        refreshEditor();
    };

    connect(markStart, &QPushButton::clicked,
            this, [markFrame]()
    {
        markFrame(true);
    });

    connect(markEnd, &QPushButton::clicked,
            this, [markFrame]()
    {
        markFrame(false);
    });

    connect(clearMarks, &QPushButton::clicked,
            this, [edit, refreshEditor]()
    {
        edit->first = -1;
        edit->last = -1;
        refreshEditor();
    });

    connect(exportCut, &QPushButton::clicked,
            this, [this, edit, refreshEditor]()
    {
        if (edit->exporting ||
            edit->first < 0 ||
            edit->last <= edit->first ||
            edit->control != svoPlaybackControl)
            return;

        const QString program =
            "/usr/local/zed/tools/ZED_SVO_Editor";

        if (!QFileInfo(program).isExecutable())
        {
            QMessageBox::warning(
                this, "Editor SVO2",
                "No se encontro ZED_SVO_Editor.");
            return;
        }

        const QString input =
            QFileInfo(svoEditorInputFile).absoluteFilePath();

        if (!QFileInfo(input).isFile())
            return;

        const QFileInfo original(input);

        QString output = QFileDialog::getSaveFileName(
            this,
            "Exportar recorte SVO2",
            original.absolutePath() + "/" +
                original.completeBaseName() +
                "_recorte.svo2",
            "Grabaciones ZED (*.svo2)",
            nullptr,
            QFileDialog::DontConfirmOverwrite);

        if (output.isEmpty())
            return;

        if (!output.endsWith(".svo2", Qt::CaseInsensitive))
            output += ".svo2";

        if (QFileInfo::exists(output) ||
            QFileInfo(output).isSymLink() ||
            QFileInfo(output).absoluteFilePath() == input)
        {
            QMessageBox::warning(
                this, "Editor SVO2",
                "El archivo ya existe. Elija otro nombre.");
            return;
        }

        auto *process = new QProcess(this);

        process->setProcessChannelMode(
            QProcess::MergedChannels);

        edit->exporting = true;
        refreshEditor();

        connect(
            process, &QProcess::errorOccurred,
            this,
            [this, process, edit, refreshEditor]
            (QProcess::ProcessError error)
        {
            if (error != QProcess::FailedToStart)
                return;

            edit->exporting = false;
            refreshEditor();

            QMessageBox::warning(
                this, "Editor SVO2",
                process->errorString());

            process->deleteLater();
        });

        connect(
            process,
            QOverload<int, QProcess::ExitStatus>::of(
                &QProcess::finished),
            this,
            [this, process, edit, refreshEditor, output]
            (int code, QProcess::ExitStatus status)
        {
            const QString details =
                QString::fromLocal8Bit(
                    process->readAll());

            edit->exporting = false;
            refreshEditor();

            if (status == QProcess::NormalExit &&
                code == 0 &&
                QFileInfo(output).isFile() &&
                QFileInfo(output).size() > 0)
            {
                addLogMessage(
                    "SVO2: recorte exportado: " + output);

                QMessageBox::information(
                    this, "Editor SVO2",
                    "Recorte exportado correctamente:\n"
                    + output);
            }
            else
            {
                QMessageBox::warning(
                    this, "Error de exportacion",
                    details.isEmpty()
                        ? QString("No se pudo exportar.")
                        : details);
            }

            process->deleteLater();
        });

        process->start(
            program,
            QStringList()
                << "-cut"
                << input
                << "-s"
                << QString::number(edit->first)
                << "-e"
                << QString::number(edit->last)
                << output);
    });

    auto *editorTimer = new QTimer(editorPanel);

    connect(editorTimer, &QTimer::timeout,
            this, [this, edit, editorPanel,
                   refreshEditor, markStart, markEnd]()
    {
        const bool svoMode =
            configVisionSourceCombo != nullptr &&
            configVisionSourceCombo->currentIndex() == 3;

        editorPanel->setVisible(svoMode);

        auto control = svoPlaybackControl;

        if (edit->control != control)
        {
            edit->control = control;
            edit->first = -1;
            edit->last = -1;
        }

        bool ready = false;
        bool paused = false;

        if (control)
        {
            std::lock_guard<std::mutex> lock(control->mutex);

            ready = control->ready;
            paused = control->paused &&
                     !control->requestedFrame.has_value();
        }

        editorPanel->setEnabled(ready);
        refreshEditor();

        markStart->setEnabled(
            ready && paused && !edit->exporting);

        markEnd->setEnabled(
            ready && paused && !edit->exporting);
    });

    editorTimer->start(100);


    QHBoxLayout *cameraSelector =
        new QHBoxLayout();


    constexpr int PHYSICAL_CAMERA_COUNT =
        7;

    for (int camera = 0;
        camera < PHYSICAL_CAMERA_COUNT;
        ++camera)
    {
        QString cameraText;

        if (camera < 5)
        {
            cameraText =
                QString("Cámara %1\nFRONTAL 3D + RGB")
                    .arg(camera + 1);
        }
        else
        {
            cameraText =
                QString("Cámara %1\nTRASERA RGB")
                    .arg(camera + 1);
        }

        QPushButton *button =
            new QPushButton(
                cameraText
            );

        button->setMinimumHeight(
            60
        );

        connect(
            button,
            &QPushButton::clicked,
            this,
            [this, camera]()
            {
                selectedRgbCamera =
                    static_cast<std::size_t>(
                        camera
                    );

                if (mainCameraLabel != nullptr)
                {
                    mainCameraLabel->setText(
                        QString(
                            "CÁMARA %1\n\n"
                            "RGB SIMULADA"
                        ).arg(
                            camera + 1
                        )
                    );
                }
            }
        );

        cameraSelector->addWidget(
            button
        );
    }


    layout->addLayout(
        cameraSelector
    );


    return page;
}


void MainWindow::recoverCameras()
{
    if (cameraRecoveryInProgress ||
        vision3DWorker == nullptr ||
        visionHeightSource == nullptr ||
        configVisionSourceCombo == nullptr ||
        configVisionSourceCombo->currentIndex() != 2)
    {
        return;
    }

    cameraRecoveryInProgress = true;

    cameraRecoveryButton->setEnabled(false);
    cameraRecoveryButton->setText("RECUPERANDO...");

    // Cancelar los modos automaticos.
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        testAutoEnabled[body] = false;
        testVisionAutoEnabled[body] = false;
        visionLossSinceMs[body] = 0;
        spatialGapSinceMs[body] = 0;

        if (state != nullptr)
            state->setBodyAutoMode(body, false);
    }

    if (stm32Worker != nullptr)
        {
            clearHeadlandState();
            stm32Worker->stopAllValves();
        }

    visionHeightSource->submitResult(
        VisionHeightSource::VisionResult{});

    mainCameraLabel->clear();
    mainCameraLabel->setText("RECUPERANDO CAMARAS...");

    cameraDiagnosticLabel->setText(
        "DIAGNOSTICO 3D - RECUPERACION");

    for (std::size_t body = 0; body < 6; ++body)
    {
        cameraBodyHeightLabels[body]->setText(
            QString("CUERPO %1\n--- mm").arg(body + 1));
    }

    addLogMessage("Inicio de recuperacion manual de camaras");

    const bool restartYolo =
        yoloInferenceWorker.isRunning();

    QTimer::singleShot(100, this, [this, restartYolo]()
    {
        yoloInferenceWorker.stop();
        rgbCameraWorker.stop();
        vision3DWorker->stop();

        visionHeightSource->submitResult(
            VisionHeightSource::VisionResult{});

        auto *process = new QProcess(this);

        process->setProcessChannelMode(
            QProcess::MergedChannels);

        auto fail = [this, process](const QString& reason)
        {
            addLogMessage(
                "Error de recuperacion: " + reason);

            cameraRecoveryInProgress = false;
            cameraRecoveryButton->setText(
                "RECUPERAR CAMARAS");

            cameraRecoveryButton->setEnabled(true);

            QMessageBox::warning(
                this,
                "Recuperacion de camaras",
                reason);

            process->deleteLater();
        };

        connect(
            process,
            &QProcess::errorOccurred,
            this,
            [process, fail](QProcess::ProcessError error)
            {
                if (error == QProcess::FailedToStart)
                    fail(process->errorString());
            });

        connect(
            process,
            &QProcess::finished,
            this,
            [this, process, restartYolo, fail](
                int exitCode,
                QProcess::ExitStatus exitStatus)
            {
                if (exitCode != 0 ||
                    exitStatus != QProcess::NormalExit)
                {
                    fail(QString::fromLocal8Bit(
                        process->readAll()));
                    return;
                }

                process->deleteLater();

                addLogMessage(
                    "Servicios de camaras reiniciados");

                QTimer::singleShot(
                    5000, this, [this, restartYolo]()
                    {
                        const bool visionStarted =
                            vision3DWorker->start();

                        rgbCameraWorker.start();

                        if (restartYolo && visionStarted)
                            yoloInferenceWorker.start();

                        cameraRecoveryInProgress = false;

                        cameraRecoveryButton->setText(
                            "RECUPERAR CAMARAS");

                        cameraRecoveryButton->setEnabled(true);

                        addLogMessage(
                            visionStarted
                            ? "Adquisicion reiniciada. Verificar imagen."
                            : "Error al reiniciar adquisicion 3D");
                    });
            });

        process->start(
            "/usr/bin/pkexec",
            QStringList{
                "/bin/sh",
                "-c",
                "/usr/bin/systemctl restart nvargus-daemon.service"
                " && "
                "/usr/bin/systemctl restart zed_x_daemon.service"
            });
    });
}


VisionHeightSource::BodyVisionResult
MainWindow::getTasselHeightReference(
    std::size_t body,
    std::size_t camera,
    std::uint64_t nowMs
) const
{
    if (body >= tassel_height::BODY_COUNT ||
        camera >= tasselHeightFrames.size() ||
        !vision3DProcessor ||
        !configVisionSourceCombo ||
        configVisionSourceCombo->currentIndex() != 2 ||
        !tasselDetectionEnabled ||
        !yoloInferenceWorker.isRunning())
    {
        return {};
    }

    const auto config =
        vision3DProcessor->getCameraConfig(camera);

    if (!config.enabled ||
        !config.body_enabled[body])
    {
        return {};
    }

    const auto& frame =
        tasselHeightFrames[camera];

    const auto& measurement =
        frame.estimates[body];

    const auto receivedMs =
        static_cast<std::uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    frame.receivedAt.time_since_epoch()
                ).count());

    return height_reference::fromTassels({
        static_cast<int>(camera),
        frame.timestamp_ms,
        receivedMs,
        measurement.height_mm,
        measurement.valid
    }, nowMs);
}


height_reference::Mode
MainWindow::activeHeightReferenceMode() const
{
    return selectedHeightReferenceMode;
}


VisionHeightSource::BodyVisionResult
MainWindow::getSelectedHeightReference(
    std::size_t body,
    const VisionHeightSource::BodyVisionResult& foliage,
    std::uint64_t nowMs
) const
{
    const auto mode = activeHeightReferenceMode();

    if (mode == height_reference::Mode::Foliage)
        return foliage;

    if (mode != height_reference::Mode::Tassels)
        return {};

    return getTasselReferenceForBody(
        body, foliage, nowMs);
}


VisionHeightSource::BodyVisionResult
MainWindow::getTasselReferenceForBody(
    std::size_t body,
    const VisionHeightSource::BodyVisionResult& foliage,
    std::uint64_t nowMs
) const
{
    if (body >= realAnticipationBodies.size())
        return {};

    const auto& real = realAnticipationBodies[body];

    // Conservar la camara durante la sesion de V5.
    if (real.realAnticipationInitialized &&
        real.realAnticipationLastCamera >= 0)
    {
        return getTasselHeightReference(
            body,
            static_cast<std::size_t>(
                real.realAnticipationLastCamera),
            nowMs);
    }

    // Priorizar la misma camara utilizada por el follaje.
    if (foliage.camera_index >= 0)
    {
        const auto reference =
            getTasselHeightReference(
                body,
                static_cast<std::size_t>(
                    foliage.camera_index),
                nowMs);

        if (reference.capture_timestamp_ms != 0)
            return reference;
    }

    // Si no existe una camara de referencia,
    // buscar una captura reciente de una camara asignada.
    for (std::size_t camera = 0;
         camera < tasselHeightFrames.size();
         ++camera)
    {
        const auto reference =
            getTasselHeightReference(
                body, camera, nowMs);

        if (reference.capture_timestamp_ms != 0)
            return reference;
    }

    return {};
}


void MainWindow::applySelectedHeightReference(
    std::size_t body,
    HagieState::BodyState& bodyState,
    std::uint64_t nowMs
) const
{
    // Camino original: no modificar absolutamente nada.
    if (activeHeightReferenceMode() ==
        height_reference::Mode::Foliage)
    {
        return;
    }

    VisionHeightSource::BodyVisionResult reference {};

    if (visionHeightSource &&
        body < VisionHeightSource::BODY_COUNT)
    {
        const auto result =
            visionHeightSource->getResult();

        reference =
            getSelectedHeightReference(
                body, result.bodies[body], nowMs);
    }

    // Modificar exclusivamente la copia local.
    // No modificar HagieState compartido.
    bodyState.vision_height_mm = reference.height_mm;
    bodyState.vision_valid = reference.valid;
    bodyState.vision_timestamp_ms =
        reference.capture_timestamp_ms;
}


void MainWindow::updateCameraPage()
{
    if (cameraRecoveryInProgress)
        return;

    if (cameraRecoveryButton != nullptr)
    {
        cameraRecoveryButton->setEnabled(
            configVisionSourceCombo != nullptr &&
            configVisionSourceCombo->currentIndex() == 2
        );
    }

    const int visionMode =
        configVisionSourceCombo != nullptr
            ? configVisionSourceCombo->currentIndex()
            : -1;

    const bool showHeights =
        visionMode >= 1 && visionMode <= 3;

    if (visionMode != 2 ||
        !tasselDetectionEnabled ||
        !yoloInferenceWorker.isRunning())
    {
        tasselHeightFrames = {};
    }


    if (cameraHeightPanel != nullptr)
        cameraHeightPanel->setVisible(showHeights);

    if (cameraDiagnosticLabel != nullptr)
        cameraDiagnosticLabel->setVisible(cameraInfoVisible && showHeights);

    const bool regionAvailable =
        visionMode == 2 || visionMode == 3;

    using DisplayClock = std::chrono::steady_clock;

    const auto perfNow = DisplayClock::now();

    if (performanceLastMode != visionMode ||
        performanceLastCamera != selectedRgbCamera)
    {
        cameraDisplayPerformance = {};
        performanceLastMode = visionMode;
        performanceLastCamera = selectedRgbCamera;
    }

    if (cameraPerformanceLabel != nullptr)
    {
        const bool showPerformance =
            regionAvailable &&
            selectedRgbCamera < Vision3DWorker::CAMERA_COUNT;

        cameraPerformanceLabel->setVisible(cameraInfoVisible && (showPerformance));

        if (showPerformance &&
            vision3DWorker != nullptr)
        {
            auto& display =
                cameraDisplayPerformance[selectedRgbCamera];

            if (display.start != DisplayClock::time_point {})
            {
                const double seconds =
                    std::chrono::duration<double>(
                        perfNow - display.start).count();

                if (seconds >= 1.0)
                {
                    display.fps = display.frames / seconds;
                    display.frames = 0;
                    display.start = perfNow;
                }
            }

            if (display.lastFrame != DisplayClock::time_point {} &&
                perfNow - display.lastFrame >
                    std::chrono::seconds(2))
            {
                display.fps = 0.0;
            }

            const auto stats =
                vision3DWorker->getPerformanceStats(
                    selectedRgbCamera);

            QString info = QString(
                "RENDIMIENTO - CAMARA %1")
                .arg(selectedRgbCamera + 1);

            if (stats.valid)
            {
                info += QString(
                    "\nAdquisicion: %1 FPS"
                    " | Procesamiento: %2 FPS"
                    " | Pantalla: %3 FPS"
                    "\nAdquisicion 3D: %4 ms"
                    " | Calculo 3D: %5 ms"
                    " | Preparacion RGB: %6 ms"
                    "\nTotal: %7 ms"
                    " | Nube: %8 puntos")
                    .arg(stats.acquisitionFps, 0, 'f', 1)
                    .arg(stats.processingFps, 0, 'f', 1)
                    .arg(display.fps, 0, 'f', 1)
                    .arg(stats.acquisitionMs, 0, 'f', 1)
                    .arg(stats.processingMs, 0, 'f', 1)
                    .arg(stats.visualizationMs, 0, 'f', 1)
                    .arg(stats.totalMs, 0, 'f', 1)
                    .arg(qulonglong(stats.pointCount));
            }
            else
            {
                info += "\nSIN DATOS ACTUALES";
            }

            if (cameraPerformanceLabel->text() != info)
                cameraPerformanceLabel->setText(info);
        }
    }


    if (cameraRegionButton != nullptr)
        cameraRegionButton->setVisible(false);

    if (cameraRegionBoxButton != nullptr)
        cameraRegionBoxButton->setVisible(false);

    const bool showRegionBox =
        regionAvailable &&
        cameraRegionBoxButton != nullptr &&
        cameraRegionBoxButton->isChecked();

    if (cameraRegionBoxButton != nullptr)
    {
        cameraRegionBoxButton->setText(
            showRegionBox
                ? "OCULTAR CAJA 3D"
                : "MOSTRAR CAJA 3D");
    }

    const bool showRegion =
        regionAvailable &&
        cameraRegionButton != nullptr &&
        cameraRegionButton->isChecked();

    if (vision3DProcessor != nullptr)
    {
        vision3DProcessor->setRegionVisualizationBody(
            showRegion
                ? static_cast<int>(cameraDiagnosticBody)
                : -1);
    }

    if (cameraRegionButton != nullptr)
    {
        cameraRegionButton->setText(
            showRegion
                ? "OCULTAR PUNTOS"
                : "MOSTRAR PUNTOS");
    }

    if (showHeights && visionHeightSource != nullptr)
    {
        const auto result =
            visionHeightSource->getResult();

        const auto nowMs = static_cast<std::uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                std::chrono::steady_clock::now()
                    .time_since_epoch()).count());

        if (cameraDiagnosticLabel != nullptr)
        {
            const auto& d =
                result.bodies[cameraDiagnosticBody];

            QString diagnostic = QString(
                "DIAGNOSTICO 3D - CUERPO %1")
                .arg(cameraDiagnosticBody + 1);

            const bool fresh =
                d.timestamp_ms != 0 &&
                nowMs >= d.timestamp_ms &&
                nowMs - d.timestamp_ms <= 1000;

            if (d.diagnostics_available && fresh)
            {
                diagnostic += QString(
                    " | CAMARA %1\n"
                    "P95: %2 | Altura filtrada: %3"
                    " | Puntos: %4 / %5\n"
                    "Altura camara: %6 mm"
                    " | Roll: %7 | Pitch: %8")
                    .arg(d.camera_index >= 0
                        ? QString::number(d.camera_index + 1)
                        : QString("---"))
                    .arg(d.p95_valid
                        ? QString::number(d.p95_mm, 'f', 1)
                            + " mm"
                        : QString("---"))
                    .arg(d.valid
                        ? QString::number(d.height_mm)
                            + " mm"
                        : QString("---"))
                    .arg(qulonglong(d.valid_points))
                    .arg(qulonglong(d.required_points))
                    .arg(d.camera_height_mm, 0, 'f', 1)
                    .arg(d.orientation_valid
                        ? QString::number(d.roll_deg, 'f', 2)
                            + "°"
                        : QString("NO VALIDO"))
                    .arg(d.orientation_valid
                        ? QString::number(d.pitch_deg, 'f', 2)
                            + "°"
                        : QString("NO VALIDO"));
            }
            else
            {
                diagnostic += "\nSIN DIAGNOSTICO ACTUAL";
            }


            if (visionMode == 2 &&
                selectedRgbCamera < tasselHeightFrames.size() &&
                cameraDiagnosticBody < tassel_height::BODY_COUNT)
            {
                const auto& frame =
                    tasselHeightFrames[selectedRgbCamera];

                const auto& measurement =
                    frame.estimates[cameraDiagnosticBody];

                const auto reference =
                    getTasselHeightReference(
                        cameraDiagnosticBody,
                        selectedRgbCamera,
                        nowMs);

                const bool freshTasselHeight =
                    reference.capture_timestamp_ms != 0;

                diagnostic += QString(
                    "\nPANOJAS - CAMARA %1: ")
                    .arg(selectedRgbCamera + 1);

                if (!tasselDetectionEnabled ||
                    !yoloInferenceWorker.isRunning())
                {
                    diagnostic += "IA DETENIDA";
                }
                else if (!freshTasselHeight)
                {
                    diagnostic += "SIN DATOS 3D RECIENTES";
                }
                else if (!reference.valid)
                {
                    diagnostic += "SIN PANOJAS 3D VALIDAS";
                }
                else
                {
                    diagnostic += QString(
                        "%1 mm | Panojas validas: %2")
                        .arg(reference.height_mm)
                        .arg(qulonglong(measurement.sample_count));
                }
            }

            cameraDiagnosticLabel->setText(diagnostic);
        }

        for (std::size_t body = 0; body < 6; ++body)
        {
            auto *label = cameraBodyHeightLabels[body];

            if (label == nullptr)
                continue;

            const auto& measurement =
                result.bodies[body];

            const bool valid =
                measurement.valid &&
                measurement.timestamp_ms != 0 &&
                nowMs >= measurement.timestamp_ms &&
                nowMs - measurement.timestamp_ms <= 1000;

            label->setText(
                QString("CUERPO %1\n%2 mm")
                    .arg(body + 1)
                    .arg(valid
                        ? QString::number(measurement.height_mm)
                        : QString("---")));

            label->setStyleSheet(
                valid
                ? "background-color: #e4f5e7;"
                  "color: #176b32;"
                  "border: 1px solid #65a875;"
                  "border-radius: 4px;"
                  "font-size: 17px;"
                  "font-weight: bold;"
                : "background-color: #eeeeee;"
                  "color: #777777;"
                  "border: 1px solid #aaaaaa;"
                  "border-radius: 4px;"
                  "font-size: 17px;"
                  "font-weight: bold;");
        }
    }

    if (mainCameraLabel == nullptr)
    {
        return;
    }


    /*
     * ========================================================
     * PROCESAMIENTO Y CONTEO DE LAS 7 CÁMARAS
     * ========================================================
     */

    constexpr std::size_t RGB_CAMERA_COUNT =
        7;


    std::uint64_t latestTimestampMs =
        0;
    bool aiProcessedFrame =
        false;

    const bool realYoloMode =
        configVisionSourceCombo != nullptr &&
        configVisionSourceCombo->currentIndex() == 2;
    const bool svoMode = visionMode == 3;

    const bool detectionEnabled =
        tasselDetectionEnabled && !svoMode;

    const bool inferenceMode =
        detectionEnabled &&
        (realYoloMode || videoRgbActive);


    for (std::size_t camera = 0;
        detectionEnabled && camera < RGB_CAMERA_COUNT;
        ++camera)
    
    {
        TasselDetector::Result cameraResult;

        Vision3DProcessor::PointCloud cloud3D;

        std::uint64_t cloudTimestampMs =
            0;

        bool cloud3DValid =
            false;
        bool rgbOnlyResult = false;


        /*
        * =====================================================
        * OBTENCIÓN DEL RESULTADO DE IA
        * =====================================================
        *
        * Cámaras reales y RGB de video: resultados de YoloInferenceWorker.
        * Sin video, la simulación conserva el detector sintético.
        */
        if (inferenceMode)
        {
            YoloInferenceWorker::Result yoloResult;


            if (!yoloInferenceWorker.getLatestResult(
                    camera,
                    yoloResult
                ))
            {
                continue;
            }


            if (!yoloResult.detectionResult.valid)
            {
                continue;
            }


            /*
            * Nunca consumir dos veces el mismo
            * resultado producido por YOLO.
            */
            if (yoloResult.detectionResult.timestamp_ms ==
                lastConsumedYoloTimestamp[camera])
            {
                continue;
            }


            rgbOnlyResult = yoloResult.rgbOnly;
            cameraResult =
                std::move(
                    yoloResult.detectionResult
                );


            /*
            * Para las cinco cámaras frontales,
            * YoloInferenceWorker conserva la nube
            * correspondiente exactamente al mismo
            * frame RGB utilizado por TensorRT.
            */
            if (!yoloResult.rgbOnly && camera < Vision3DWorker::CAMERA_COUNT)
            {
                if (!yoloResult.pointCloudValid)
                {
                    continue;
                }


                if (yoloResult.pointCloudTimestampMs !=
                    cameraResult.timestamp_ms)
                {
                    continue;
                }


                cloud3D =
                    std::move(
                        yoloResult.pointCloud
                    );

                cloudTimestampMs =
                    yoloResult.pointCloudTimestampMs;

                cloud3DValid =
                    true;
            }


            lastConsumedYoloTimestamp[camera] =
                cameraResult.timestamp_ms;
        }
        else
        {
            /*
            * =================================================
            * DETECTOR SIMULADO
            * =================================================
            */
            RgbFrameSource::Frame cameraFrame;


            if (!rgbCameraWorker.getFrame(
                    camera,
                    cameraFrame
                ))
            {
                continue;
            }


            if (!cameraFrame.valid ||
                cameraFrame.width == 0 ||
                cameraFrame.height == 0 ||
                cameraFrame.data.empty())
            {
                continue;
            }


            if (!tasselDetector.processFrame(
                    camera,
                    cameraFrame,
                    cameraResult
                ))
            {
                continue;
            }


            /*
            * En simulación RGB y nube provienen de
            * fuentes independientes.
            *
            * Conservamos la tolerancia temporal
            * que ya utilizábamos.
            */
            if (camera < Vision3DWorker::CAMERA_COUNT &&
                vision3DWorker != nullptr)
            {
                if (vision3DWorker->getLatestPointCloud(
                        camera,
                        cloud3D,
                        cloudTimestampMs
                    ))
                {
                    constexpr std::uint64_t
                        MAX_RGB_CLOUD_DELTA_MS =
                            150;


                    const std::uint64_t timeDeltaMs =
                        (cameraResult.timestamp_ms >
                        cloudTimestampMs)
                        ?
                        (cameraResult.timestamp_ms -
                        cloudTimestampMs)
                        :
                        (cloudTimestampMs -
                        cameraResult.timestamp_ms);


                    if (timeDeltaMs <=
                        MAX_RGB_CLOUD_DELTA_MS)
                    {
                        cloud3DValid =
                            true;
                    }
                }
            }
        }


        /*
        * El detector produjo un resultado válido.
        */
        aiProcessedFrame =
            true;


        if (cameraResult.timestamp_ms >
            latestTimestampMs)
        {
            latestTimestampMs =
                cameraResult.timestamp_ms;
        }


        /*
        * =====================================================
        * ASOCIACIÓN RGB -> POSICIÓN 3D
        * =====================================================
        *
        * Solo las cámaras frontales 0..4
        * disponen de nube de puntos.
        */
        if (!rgbOnlyResult && camera < Vision3DWorker::CAMERA_COUNT)
        {
            std::vector<
                TasselDetector::Detection
            > validDetections;


            if (cloud3DValid &&
                vision3DProcessor != nullptr)
            {
                Vision3DProcessor::CameraConfig
                    cameraConfig =
                        vision3DProcessor->getCameraConfig(
                            camera
                        );


                for (TasselDetector::Detection detection :
                    cameraResult.detections)
                {
                    Vision3DProcessor::Point3D position3D;


                    if (!vision3DProcessor->getDetectionPosition3D(
                            camera,
                            cloud3D,
                            detection.x,
                            detection.y,
                            detection.width,
                            detection.height,
                            cameraConfig.geometry,
                            position3D
                        ))
                    {
                        continue;
                    }


                    std::size_t detectedBody =
                        0;


                    if (!vision3DProcessor->findBodyForPosition(
                            camera,
                            position3D,
                            detectedBody
                        ))
                    {
                        continue;
                    }


                    detection.position_x =
                        position3D.x;

                    detection.position_y =
                        position3D.y;

                    detection.position_z =
                        position3D.z;

                    detection.position_3d_valid =
                        true;

                    detection.body_index =
                        detectedBody;


                    validDetections.push_back(
                        detection
                    );
                }
            }


            /*
            * Una detección frontal sin nube 3D válida
            * no entra al contador.
            */
            cameraResult.detections =
                std::move(
                    validDetections
                );

            // Altura por panojas: diagnostico independiente.
            // No modifica el contador, V5 ni las consignas.
            if (realYoloMode &&
                inferenceMode &&
                cloud3DValid &&
                cameraResult.timestamp_ms != 0 &&
                cloudTimestampMs == cameraResult.timestamp_ms)
            {
                std::vector<
                    tassel_height::Observation
                > observations;

                observations.reserve(
                    cameraResult.detections.size());

                for (const auto& detection :
                     cameraResult.detections)
                {
                    observations.push_back({
                        detection.body_index,
                        detection.position_z,
                        detection.position_3d_valid
                    });
                }

                auto& measurement =
                    tasselHeightFrames[camera];

                measurement.estimates =
                    tassel_height::estimate(observations);

                measurement.detections =
                    cameraResult.detections;


                measurement.timestamp_ms =
                    cameraResult.timestamp_ms;

                measurement.receivedAt =
                    std::chrono::steady_clock::now();
            }
            else
            {
                tasselHeightFrames[camera] = {};
            }

        }

        else
        {
            /*
            * =====================================================
            * ASIGNACIÓN DE CUERPO POR POSICIÓN RGB
            * =====================================================
            *
            * Las cámaras traseras y el video RGB no utilizan nube 3D.
            *
            * El cuerpo se determina por la posición horizontal
            * del centro del bounding box dentro de la imagen.
            *
            * CAM 5 -> cuerpos 0,1,2
            * CAM 6 -> cuerpos 3,4,5
            */
            for (auto& detection :
                cameraResult.detections)
            {
                const int centerX =
                    detection.x +
                    detection.width / 2;


                detection.body_index =
                    TasselDetector::bodyFromImagePosition(
                        camera,
                        centerX,
                        cameraResult.image_width
                    );
            }
        }

         /*
         * =====================================================
         * TRACKING DE PANOJAS ÚNICAS
         * =====================================================
         *
         * TasselCounter devuelve exactamente cuáles
         * detecciones son nuevas.
         *
         * Esto conserva correctamente:
         *
         * - posición
         * - body_index
         * - tamaño
         * - confianza
         *
         * y evita usar solamente una cantidad.
         */
        const std::vector<
            TasselDetector::Detection
        > newDetections =
            tasselCounter.processDetections(
                cameraResult
            );


        /*
         * No apareció ninguna panoja nueva.
         */
        // El video cuenta con el tracker 2D existente. No aporta
        // observaciones físicas para verificar la remoción de panojas.
        if (newDetections.empty() || rgbOnlyResult)
        {
            continue;
        }


        /*
         * Creamos un resultado que contiene
         * exclusivamente las detecciones nuevas
         * confirmadas por el tracker.
         */
        TasselDetector::Result uniqueResult =
            cameraResult;


        uniqueResult.detections =
            newDetections;


        /*
        * Cámaras 0..4:
        * detección frontal.
        */
        if (camera < 5)
        {
            updateTasselVerificationTiming();
            tasselVerifier.processFrontDetections(
                uniqueResult
            );
        }



        /*
        * Cámaras 5..6:
        * verificación trasera.
        */
        else
        {
            updateTasselVerificationTiming();
            tasselVerifier.processRearDetections(
                uniqueResult
            );
        }
    }

    /*
    * ========================================================
    * ESTADO DEL MÓDULO DE IA
    * ========================================================
    *
    * El worker sigue activo entre resultados de inferencia.
    * La simulación sintética conserva su estado por frame.
    */
    if (state != nullptr)
    {
        HagieState::SystemState system =
            state->getSystemState();

        const bool aiActive = inferenceMode
            ? yoloInferenceWorker.isRunning()
            : aiProcessedFrame;
        if (system.ai_running != aiActive)
        {
            system.ai_running = aiActive;

            state->setSystemState(
                system
            );
        }
    }


    /*
    * Actualizamos vencimientos de panojas
    * pendientes de verificación.
    */
    if (latestTimestampMs != 0)
    {
        updateTasselVerificationTiming();
            tasselVerifier.update(
            latestTimestampMs
        );
    }


    /*
     * ========================================================
     * VISUALIZACIÓN DE LA CÁMARA SELECCIONADA
     * ========================================================
     */

    RgbFrameSource::Frame frame;

    const bool synchronizedView =
        (showRegionBox || showRegion) &&
        selectedRgbCamera < Vision3DWorker::CAMERA_COUNT &&
        vision3DWorker != nullptr;

    std::shared_ptr<
        const Vision3DWorker::SynchronizedFrame
    > synchronizedFrame;

    if (synchronizedView)
    {
        synchronizedFrame =
            vision3DWorker->getSynchronizedFrame(
                selectedRgbCamera);

        if (synchronizedFrame &&
            synchronizedFrame->valid)
        {
            frame = synchronizedFrame->rgb;
        }
    }

    if (!frame.valid &&
        !rgbCameraWorker.getFrame(
            selectedRgbCamera,
            frame
        ))
    {
        mainCameraLabel->setText(
            QString(
                "CÁMARA %1\n\n"
                "SIN FRAME RGB"
            ).arg(
                selectedRgbCamera + 1
            )
        );

        return;
    }


    if (!frame.valid ||
        frame.width == 0 ||
        frame.height == 0 ||
        frame.data.empty())
    {
        return;
    }


    QImage image(
        frame.data.data(),
        static_cast<int>(
            frame.width
        ),
        static_cast<int>(
            frame.height
        ),
        static_cast<int>(
            frame.width * 3
        ),
        QImage::Format_RGB888
    );


    QImage displayImage =
        image.copy();


    TasselDetector::Result detectionResult;

    bool detectionResultValid =
        false;


    /*
    * ========================================================
    * RESULTADO PARA VISUALIZACIÓN
    * ========================================================
    *
    * Video y cámaras reales reutilizan el resultado del mismo worker.
    * La simulación sin video conserva el detector sintético.
    *
    * La GUI nunca ejecuta TensorRT.
    */
    if (inferenceMode)
    {
        YoloInferenceWorker::Result yoloDisplayResult;
        if (yoloInferenceWorker.getLatestResult(selectedRgbCamera, yoloDisplayResult) &&
            yoloDisplayResult.detectionResult.valid)
        {
            if (yoloDisplayResult.rgbOnly &&
                !synchronizedView) {
                frame = std::move(yoloDisplayResult.rgbFrame);
                QImage rgb(frame.data.data(), static_cast<int>(frame.width),
                    static_cast<int>(frame.height), static_cast<int>(frame.width * 3), QImage::Format_RGB888);
                displayImage = rgb.copy();
            }
            if (yoloDisplayResult.detectionResult.timestamp_ms == frame.timestamp_ms) {
                detectionResult = std::move(yoloDisplayResult.detectionResult);
                detectionResultValid = true;
            }
        }
    }
    else if (detectionEnabled)
    {
        detectionResultValid =
            tasselDetector.processFrame(
                selectedRgbCamera,
                frame,
                detectionResult
            );
    }


    if (showRegion && synchronizedFrame)
    {
        const auto& region =
            synchronizedFrame->result.bodies[
                cameraDiagnosticBody];

        const bool synchronized =
            region.region_pixels &&
            region.camera_index ==
                static_cast<int>(selectedRgbCamera) &&
            region.region_frame_timestamp_ms != 0 &&
            region.region_frame_timestamp_ms ==
                frame.timestamp_ms;

        if (synchronized)
        {
            QPainter regionPainter(&displayImage);

            QPen regionPen(QColor(255, 0, 255, 255));
            regionPen.setWidth(3);

            regionPainter.setPen(regionPen);

            for (const auto& pixel : *region.region_pixels)
            {
                if (pixel.x >= 0 &&
                    pixel.y >= 0 &&
                    pixel.x < displayImage.width() &&
                    pixel.y < displayImage.height())
                {
                    regionPainter.drawPoint(
                        pixel.x, pixel.y);
                }
            }
        }
        else
        {
            QPainter regionPainter(&displayImage);
            regionPainter.setPen(Qt::yellow);

            regionPainter.drawText(
                15, displayImage.height() - 20,
                "REGION 3D: ESPERANDO DATOS SINCRONIZADOS");
        }
    }

    if (showRegionBox && synchronizedFrame)
    {
        const auto& region =
            synchronizedFrame->result.bodies[
                cameraDiagnosticBody];

        const bool synchronized =
            region.camera_index ==
                static_cast<int>(selectedRgbCamera) &&
            region.region_frame_timestamp_ms != 0 &&
            region.region_frame_timestamp_ms ==
                frame.timestamp_ms &&
            region.region_image_width > 0 &&
            region.region_image_height > 0;

        if (synchronized)
        {
            const double sx =
                double(displayImage.width()) /
                region.region_image_width;

            const double sy =
                double(displayImage.height()) /
                region.region_image_height;

            QPainter painter(&displayImage);

            painter.setRenderHint(
                QPainter::Antialiasing, true);

            painter.setClipRect(displayImage.rect());

            auto drawRegionLines = [&](const QPen &pen)
            {
                painter.setPen(pen);

                for (const auto& line :
                     region.region_lines)
                {
                    painter.drawLine(
                        QLineF(
                            line.x1 * sx,
                            line.y1 * sy,
                            line.x2 * sx,
                            line.y2 * sy));
                }
            };

            // Contorno negro para alto contraste.
            QPen outlinePen(Qt::black);
            outlinePen.setWidth(12);
            outlinePen.setCapStyle(Qt::RoundCap);

            drawRegionLines(outlinePen);

            // Linea amarilla visible a pleno sol.
            QPen regionPen(QColor(255, 255, 0));
            regionPen.setWidth(6);
            regionPen.setCapStyle(Qt::RoundCap);

            drawRegionLines(regionPen);
        }
        else
        {
            QPainter painter(&displayImage);

            painter.setPen(Qt::yellow);

            painter.drawText(
                15, 30,
                "CAJA 3D: SIN DATOS SINCRONIZADOS");
        }
    }

    if (showRegionBox || showRegion)
    {
        QPainter painter(&displayImage);
        painter.setRenderHint(QPainter::Antialiasing, true);

        QFont font = painter.font();
        font.setBold(true);
        font.setPixelSize(
            std::max(24, displayImage.width() / 50));

        painter.setFont(font);

        const QString text =
            QString("CUERPO %1")
                .arg(cameraDiagnosticBody + 1);

        const QFontMetrics fm(font);

        const int w = fm.horizontalAdvance(text) + 30;
        const int h = fm.height() + 16;

        const QRect badge(
            displayImage.width() - w - 15,
            15, w, h);

        painter.setBrush(Qt::black);
        painter.setPen(QPen(Qt::yellow, 3));
        painter.drawRoundedRect(badge, 6, 6);

        painter.setPen(Qt::yellow);
        painter.drawText(
            badge, Qt::AlignCenter, text);
    }

    if (detectionResultValid)
    {
        QPainter painter(
            &displayImage
        );


        QPen pen;
        pen.setColor(QColor(57, 255, 20));

        pen.setWidth(
            4
        );

        painter.setPen(
            pen
        );


        for (const auto& detection :
            detectionResult.detections)
        {
            painter.drawRect(
                detection.x,
                detection.y,
                detection.width,
                detection.height
            );
        }

        // Etiquetas 3D de diagnostico.
        // Solo para detecciones del mismo frame RGB.
        if (cameraInfoVisible &&
            visionMode == 2 &&
            selectedRgbCamera < tasselHeightFrames.size())
        {
            const auto& measurement =
                tasselHeightFrames[selectedRgbCamera];

            if (measurement.timestamp_ms != 0 &&
                measurement.timestamp_ms == frame.timestamp_ms &&
                measurement.timestamp_ms ==
                    detectionResult.timestamp_ms)
            {
                QFont font = painter.font();

                font.setBold(true);
                font.setPixelSize(
                    std::max(24, displayImage.height() / 22));

                painter.setFont(font);

                const int padding = 5;

                for (const auto& detection :
                     measurement.detections)
                {
                    if (!detection.position_3d_valid ||
                        detection.body_index >= 6 ||
                        !std::isfinite(detection.position_z) ||
                        detection.position_z <= 0.0f)
                    {
                        continue;
                    }

                    const QString caption =
                        QString("C%1 | %2 mm")
                        .arg(detection.body_index + 1)
                        .arg(detection.position_z, 0, 'f', 0);

                    const QRect bounds =
                        painter.boundingRect(
                            displayImage.rect(),
                            Qt::AlignLeft | Qt::TextSingleLine,
                            caption);

                    const int width =
                        bounds.width() + padding * 2;

                    const int height =
                        bounds.height() + padding * 2;

                    const int x = std::clamp(
                        detection.x, 0,
                        std::max(0, displayImage.width() - width));

                    const int y = std::clamp(
                        detection.y - height, 0,
                        std::max(0, displayImage.height() - height));

                    const QRect labelRect(
                        x, y, width, height);

                    painter.fillRect(
                        labelRect, QColor(0, 0, 0, 230));

                    painter.setPen(QColor(57, 255, 20));

                    painter.drawText(
                        labelRect.adjusted(
                            padding, 0, -padding, 0),
                        Qt::AlignLeft | Qt::AlignVCenter,
                        caption);
                }
            }
        }



    }

    if (detectionEnabled)
    {
        QPainter painter(&displayImage);

        const TasselCounter::State counterState =
            tasselCounter.getState();

        const TasselVerifier::State verifierState =
            tasselVerifier.getState();


        const double textScale = std::max(1.0, displayImage.height() / 600.0);
        painter.scale(textScale, textScale);
        QFont textFont = painter.font();
        textFont.setPixelSize(18);
        textFont.setBold(true);
        painter.setFont(textFont);
        painter.setPen(QColor(255, 20, 147));

        painter.drawText(
            10,
            25,
            QString(
                "Detectadas: %1"
            ).arg(
                detectionResultValid
                    ? QString::number(
                        detectionResult.detections.size())
                    : QString("---")
            )
        );


        painter.drawText(10, 50, QString("Frontal acumulado: %1").arg(counterState.front_count));
        painter.drawText(10, 75, QString("Trasero acumulado: %1").arg(counterState.rear_count));
        painter.drawText(10, 100, QString("Pendientes: %1").arg(verifierState.pending));
        painter.drawText(10, 125, QString("Removidas: %1").arg(verifierState.verified_removed));
        painter.drawText(10, 150, QString("Siguen presentes: %1").arg(verifierState.verified_remaining));
        if (frame.rgb_only)
            painter.drawText(10, 175, "CONTEO RGB 2D — SIN VERIFICACIÓN 3D");

    }


    QPixmap pixmap =
        QPixmap::fromImage(
            displayImage
        );


    mainCameraLabel->setPixmap(
        pixmap.scaled(
            mainCameraLabel->size(),
            Qt::KeepAspectRatio,
            Qt::SmoothTransformation
        )
    );

    if (selectedRgbCamera < cameraDisplayPerformance.size() &&
        frame.timestamp_ms != 0 &&
        mainCameraLabel->isVisible())
    {
        auto& display =
            cameraDisplayPerformance[selectedRgbCamera];

        const auto now =
            std::chrono::steady_clock::now();

        if (display.start ==
            std::chrono::steady_clock::time_point {})
        {
            display.start = now;
        }

        if (frame.timestamp_ms != display.lastTimestamp)
        {
            display.lastTimestamp = frame.timestamp_ms;
            display.lastFrame = now;
            ++display.frames;
        }
    }

}
/*
 * ============================================================
 * FALLAS
 * ============================================================
 */

QWidget *MainWindow::createFaultsPage()
{
    QWidget *page =
        new QWidget();

    QVBoxLayout *mainLayout =
        new QVBoxLayout(page);


    QLabel *title =
        new QLabel(
            "DIAGNÓSTICO DE FALLAS"
        );

    title->setAlignment(
        Qt::AlignCenter
    );

    title->setStyleSheet(
        "font-size: 22px;"
        "font-weight: bold;"
    );

    mainLayout->addWidget(title);


    /*
     * Fallas globales.
     */
    systemFaultsLabel =
        new QLabel(
            "Fallas globales: ---"
        );

    systemFaultsLabel->setStyleSheet(
        "font-size: 18px;"
        "font-weight: bold;"
    );

    mainLayout->addWidget(
        systemFaultsLabel
    );


    /*
     * Fallas individuales.
     */
    QGridLayout *faultGrid =
        new QGridLayout();


    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        QFrame *frame =
            new QFrame();

        frame->setFrameShape(
            QFrame::StyledPanel
        );

        QVBoxLayout *layout =
            new QVBoxLayout(frame);


        QLabel *bodyTitle =
            new QLabel(
                QString("CUERPO %1")
                    .arg(body + 1)
            );

        bodyTitle->setAlignment(
            Qt::AlignCenter
        );

        bodyTitle->setStyleSheet(
            "font-size: 16px;"
            "font-weight: bold;"
        );


        bodyFaultDetailLabels[body] =
            new QLabel("OK");

        bodyFaultDetailLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );

        bodyFaultDetailLabels[body]
            ->setWordWrap(true);


        clearNoMovementButtons[body] =
            new QPushButton(
                "RECONOCER FALLA"
            );

        QPushButton *clearButton =
            clearNoMovementButtons[body];

        connect(
            clearButton,
            &QPushButton::clicked,
            this,
            [this, body]()
            {
                if (stm32Worker == nullptr)
                {
                    return;
                }

                if (headlandActive)
                    abortHeadland("RECONOCIMIENTO DE FALLA");

                testAutoEnabled[body] = false;
                testVisionAutoEnabled[body] = false;
                headlandResumeVision[body] = false;
                headlandResumeTest[body] = false;

                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;

                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body), 0);

                stm32Worker->clearBodyFault(
                    static_cast<uint8_t>(body)
                );
            }
        );


        layout->addWidget(
            bodyTitle
        );

        layout->addWidget(
            bodyFaultDetailLabels[body]
        );

        layout->addWidget(
            clearButton
        );


        faultGrid->addWidget(
            frame,
            body / 3,
            body % 3
        );
    }


    mainLayout->addLayout(
        faultGrid
    );

    mainLayout->addStretch();

    return page;
}

/*
 * ============================================================
 * COMUNICACIONES
 * ============================================================
 */

QWidget *MainWindow::createCommunicationsPage()
{
    QWidget *page =
        new QWidget();

    QVBoxLayout *mainLayout =
        new QVBoxLayout(page);


    QLabel *title =
        new QLabel(
            "DIAGNÓSTICO DE COMUNICACIONES"
        );

    title->setAlignment(
        Qt::AlignCenter
    );

    title->setStyleSheet(
        "font-size: 22px;"
        "font-weight: bold;"
    );

    mainLayout->addWidget(
        title
    );


   /*
    * ========================================================
    * STM32
    * ========================================================
    */
    QFrame *stm32Frame =
        new QFrame();

    stm32Frame->setFrameShape(
        QFrame::StyledPanel
    );

    QVBoxLayout *stm32Layout =
        new QVBoxLayout(
            stm32Frame
        );

    QLabel *stm32Title =
        new QLabel(
            "STM32"
        );

    stm32Title->setStyleSheet(
        "font-size: 18px;"
        "font-weight: bold;"
    );

    communicationsStm32StatusLabel =
        new QLabel(
            "Estado: ---"
        );

    communicationsStm32UptimeLabel =
        new QLabel(
            "Uptime: ---"
        );

    communicationsUartErrorsLabel =
        new QLabel(
            "Errores UART: ---"
        );

    communicationsTxDroppedLabel =
        new QLabel(
            "TX descartados: ---"
        );

    stm32Layout->addWidget(
        stm32Title
    );

    stm32Layout->addWidget(
        communicationsStm32StatusLabel
    );

    stm32Layout->addWidget(
        communicationsStm32UptimeLabel
    );

    stm32Layout->addWidget(
        communicationsUartErrorsLabel
    );

    stm32Layout->addWidget(
        communicationsTxDroppedLabel
    );


    /*
    * ========================================================
    * CAN / AXIOMATIC
    * ========================================================
    */
    QFrame *canFrame =
        new QFrame();

    canFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QVBoxLayout *canLayout =
        new QVBoxLayout(
            canFrame
        );

    QLabel *canTitle =
        new QLabel(
            "CAN / AXIOMATIC"
        );

    canTitle->setStyleSheet(
        "font-size: 18px;"
        "font-weight: bold;"
    );

    communicationsCanStatusLabel =
        new QLabel(
            "Estado CAN: ---"
        );

    communicationsAxiomaticModulesLabel =
        new QLabel(
            "Módulos detectados: ---"
        );

    communicationsCanDroppedLabel =
        new QLabel(
            "RX descartados: ---"
        );

    canLayout->addWidget(
        canTitle
    );

    canLayout->addWidget(
        communicationsCanStatusLabel
    );

    canLayout->addWidget(
        communicationsAxiomaticModulesLabel
    );

    canLayout->addWidget(
        communicationsCanDroppedLabel
    );

    communicationsAx020800StatusLabel =
        new QLabel("AX020800: ---");

    communicationsAx020800RxLabel =
        new QLabel("AX020800 RX: ---");

    communicationsAx020800TxLabel =
        new QLabel("AX020800 TX: ---");

    communicationsAx020800ErrorsLabel =
        new QLabel("AX020800 errores TX: ---");

    canLayout->addWidget(communicationsAx020800StatusLabel);
    canLayout->addWidget(communicationsAx020800RxLabel);
    canLayout->addWidget(communicationsAx020800TxLabel);
    canLayout->addWidget(communicationsAx020800ErrorsLabel);

    communicationsAx020800CurrentStatusLabel =
        new QLabel("Telemetría FF01: ---");
    canLayout->addWidget(communicationsAx020800CurrentStatusLabel);

    communicationsAx020800CurrentStatusFF02Label =
        new QLabel("Telemetría FF02: ---");
    canLayout->addWidget(communicationsAx020800CurrentStatusFF02Label);

    communicationsAx020800Current1Label =
        new QLabel("Cuerpo 4 - OUT1 SUBIR: ---");
    canLayout->addWidget(communicationsAx020800Current1Label);

    communicationsAx020800Current2Label =
        new QLabel("Cuerpo 4 - OUT2 BAJAR: ---");
    canLayout->addWidget(communicationsAx020800Current2Label);

    communicationsAx020800Current3Label =
        new QLabel("Cuerpo 5 - OUT3 SUBIR: ---");
    canLayout->addWidget(communicationsAx020800Current3Label);

    communicationsAx020800Current4Label =
        new QLabel("Cuerpo 5 - OUT4 BAJAR: ---");
    canLayout->addWidget(communicationsAx020800Current4Label);

    communicationsAx020800Current5Label =
        new QLabel("Cuerpo 6 - OUT5 SUBIR: ---");
    canLayout->addWidget(communicationsAx020800Current5Label);

    communicationsAx020800Current6Label =
        new QLabel("Cuerpo 6 - OUT6 BAJAR: ---");
    canLayout->addWidget(communicationsAx020800Current6Label);

    communicationsAx020800CurrentRxLabel =
        new QLabel("Mensajes FF01 RX: ---");
    canLayout->addWidget(communicationsAx020800CurrentRxLabel);


    /*
    * ========================================================
    * IMU HAGIE
    * ========================================================
    */
    QFrame *imuFrame =
        new QFrame();

    imuFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QVBoxLayout *imuLayout =
        new QVBoxLayout(
            imuFrame
        );

    QLabel *imuTitle =
        new QLabel(
            "IMU HAGIE"
        );

    imuTitle->setStyleSheet(
        "font-size: 18px;"
        "font-weight: bold;"
    );

    communicationsImuStatusLabel =
        new QLabel(
            "Estado: ---"
        );

    imuLayout->addWidget(
        imuTitle
    );

    imuLayout->addWidget(
        communicationsImuStatusLabel
    );


    /*
    * ========================================================
    * VISIÓN 3D
    * ========================================================
    */
    QFrame *visionFrame =
        new QFrame();

    visionFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QVBoxLayout *visionLayout =
        new QVBoxLayout(
            visionFrame
        );

    QLabel *visionTitle =
        new QLabel(
            "VISIÓN 3D"
        );

    visionTitle->setStyleSheet(
        "font-size: 18px;"
        "font-weight: bold;"
    );

    communicationsVisionStatusLabel =
        new QLabel(
            "Estado: ---"
        );

    visionLayout->addWidget(
        visionTitle
    );

    visionLayout->addWidget(
        communicationsVisionStatusLabel
    );


    /*
    * ========================================================
    * DISTRIBUCIÓN
    * ========================================================
    */
    QGridLayout *communicationsGrid =
        new QGridLayout();

    communicationsGrid->addWidget(
        stm32Frame,
        0,
        0
    );

    communicationsGrid->addWidget(
        canFrame,
        0,
        1
    );

    communicationsGrid->addWidget(
        imuFrame,
        1,
        0
    );

    communicationsGrid->addWidget(
        visionFrame,
        1,
        1
    );

    mainLayout->addLayout(
        communicationsGrid
    );

    mainLayout->addStretch();


    return page;
}

/*
 * ============================================================
 * LOGS
 * ============================================================
 */

QWidget *MainWindow::createLogsPage()
{
    QWidget *page =
        new QWidget();

    QVBoxLayout *mainLayout =
        new QVBoxLayout(page);


    QLabel *title =
        new QLabel(
            "DIAGNÓSTICO - LOGS"
        );

    title->setAlignment(
        Qt::AlignCenter
    );

    title->setStyleSheet(
        "font-size: 22px;"
        "font-weight: bold;"
    );

    mainLayout->addWidget(
        title
    );


   logsTextEdit =
        new QPlainTextEdit();

    logsTextEdit->setReadOnly(
        true
    );

    logsTextEdit->setLineWrapMode(
        QPlainTextEdit::NoWrap
    );


    QHBoxLayout *buttonsLayout =
        new QHBoxLayout();


    logsClearButton =
        new QPushButton(
            "LIMPIAR"
        );

    logsSaveButton =
        new QPushButton(
            "GUARDAR LOG"
        );

    logsPauseButton =
        new QPushButton(
            "PAUSAR"
        );


    logsClearButton->setMinimumHeight(
        50
    );

    logsSaveButton->setMinimumHeight(
        50
    );

    logsPauseButton->setMinimumHeight(
        50
    );


    buttonsLayout->addWidget(
        logsClearButton
    );

    buttonsLayout->addWidget(
        logsSaveButton
    );

    buttonsLayout->addWidget(
        logsPauseButton
    );


    mainLayout->addWidget(
        logsTextEdit,
        1
    );

    mainLayout->addLayout(
        buttonsLayout
    );

    /*
    * Limpiar visor de logs.
    */
    connect(
        logsClearButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            if (logsTextEdit != nullptr)
            {
                logsTextEdit->clear();
            }
        }
    );


    /*
    * Pausar / reanudar visualización de logs.
    */
    connect(
        logsPauseButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            logsPaused =
                !logsPaused;

            logsPauseButton->setText(
                logsPaused
                    ? "REANUDAR"
                    : "PAUSAR"
            );
        }
    );


    /*
    * Guardar logs en archivo de texto.
    */
    connect(
        logsSaveButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            if (logsTextEdit == nullptr)
            {
                return;
            }

            const QString defaultName =
                QString(
                    "hagie_log_%1.txt"
                ).arg(
                    QDateTime::currentDateTime()
                        .toString(
                            "yyyyMMdd_HHmmss"
                        )
                );

            const QString fileName =
                QFileDialog::getSaveFileName(
                    this,
                    "Guardar log",
                    defaultName,
                    "Archivos de texto (*.txt)"
                );

            if (fileName.isEmpty())
            {
                return;
            }

            QFile file(
                fileName
            );

            if (!file.open(
                    QIODevice::WriteOnly |
                    QIODevice::Text))
            {
                return;
            }

            QTextStream stream(
                &file
            );

            stream <<
                logsTextEdit->toPlainText();

            file.close();
        }
    );




    addLogMessage(
        "Sistema de logs iniciado"
    );


    return page;
}

/*
 * ============================================================
 * AGREGAR MENSAJE AL LOG
 * ============================================================
 */

void MainWindow::addLogMessage(
    const QString& message)
{
    if (logsPaused)
    {
        return;
    }

    if (logsTextEdit == nullptr)
    {
        return;
    }


    const QString timestamp =
        QDateTime::currentDateTime()
            .toString(
                "HH:mm:ss"
            );


    logsTextEdit->appendPlainText(
        QString("[%1] %2")
            .arg(
                timestamp,
                message
            )
    );
}

/*
 * ============================================================
 * TEST
 * ============================================================
 */

QWidget *MainWindow::createTestsPage()
{
    QWidget *page =
        new QWidget();

    QVBoxLayout *mainLayout =
        new QVBoxLayout(page);



    QLabel *title =
        new QLabel(
            "PANEL DE TEST - VÁLVULAS Y ENCODERS"
        );

    title->setAlignment(
        Qt::AlignCenter
    );

    title->setStyleSheet(
        "font-size: 22px;"
        "font-weight: bold;"
    );

    mainLayout->addWidget(title);


    /*
     * ========================================================
     * Selector de intensidad para modo MANUAL
     * ========================================================
     */
    QHBoxLayout *commandLayout =
        new QHBoxLayout();

    QLabel *commandLabel =
        new QLabel(
            "Comando de válvula:"
        );

    QComboBox *commandCombo =
        new QComboBox();

    commandCombo->addItem("100", 100);
    commandCombo->addItem("200", 200);
    commandCombo->addItem("300", 300);
    commandCombo->addItem("400", 400);
    commandCombo->addItem("500", 500);
    commandCombo->addItem("750", 750);
    commandCombo->addItem("1000", 1000);

    /*
     * Valor inicial = 300.
     */
    commandCombo->setCurrentIndex(2);

    testValveCommand = 300;


    connect(
        commandCombo,
        QOverload<int>::of(
            &QComboBox::currentIndexChanged
        ),
        this,
        [this, commandCombo](int)
        {
            testValveCommand =
                commandCombo
                    ->currentData()
                    .toInt();
        }
    );


    commandLayout->addStretch();

    commandLayout->addWidget(
        commandLabel
    );

    commandLayout->addWidget(
        commandCombo
    );

    commandLayout->addStretch();


    mainLayout->addLayout(
        commandLayout
    );


    /*
     * ========================================================
     * Grid de los seis cuerpos
     * ========================================================
     */
    QGridLayout *bodyGrid =
        new QGridLayout();


    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        testBodyFrames[body] =
            new QFrame();

        QFrame *frame =
            testBodyFrames[body];

        frame->setFrameShape(
            QFrame::StyledPanel
        );

        frame->setMinimumHeight(
            280
        );


        QVBoxLayout *bodyLayout =
            new QVBoxLayout(frame);

        bodyLayout->setContentsMargins(
            8,
            5,
            8,
            5
        );

        bodyLayout->setSpacing(
            3
        );    


        /*
         * Título.
         */
        QLabel *bodyTitle =
            new QLabel(
                QString("CUERPO %1")
                    .arg(body + 1)
            );

        bodyTitle->setAlignment(
            Qt::AlignCenter
        );

        bodyTitle->setStyleSheet(
            "font-size: 16px;"
            "font-weight: bold;"
        );


        /*
         * Estado actual.
         */
        testHeightLabels[body] =
            new QLabel(
                "Altura: --- mm"
            );

        testHeightLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );


        /*
         * Altura detectada por visión 3D.
         */
        testVisionHeightLabels[body] =
            new QLabel(
                "Visión 3D: --- mm"
            );

        testVisionHeightLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );

        testVisionHeightLabels[body]
            ->setStyleSheet(
                "font-weight: bold;"
                "color: #2b6cff;"
            );


        /*
         * Objetivo calculado a partir de visión.
         * Todavía NO se envía a la STM32.
         */
        testVisionTargetLabels[body] =
            new QLabel(
                "Objetivo 3D: --- mm"
            );

        testVisionTargetLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );

        testVisionTargetLabels[body]
            ->setStyleSheet(
                "font-weight: bold;"
                "color: #7a2cff;"
            );


        testEncoderStatusLabels[body] =
            new QLabel(
                "Encoder: ---"
            );

        testEncoderStatusLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );


        testEncoderDeltaLabels[body] =
            new QLabel(
                "Cambio: 0 mm"
            );

        testEncoderDeltaLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );


        testValveLabels[body] =
            new QLabel(
                "Válvula: 0"
            );

        testValveLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );


        testFaultLabels[body] =
            new QLabel(
                "Estado: OK"
            );

        testFaultLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );

        testFaultLabels[body]
            ->setStyleSheet(
                "font-weight: bold;"
            );


        /*
         * ====================================================
         * Altura objetivo AUTO
         * ====================================================
         */
        QHBoxLayout *targetLayout =
            new QHBoxLayout();

        QLabel *targetLabel =
            new QLabel(
                "Objetivo:"
            );


        testTargetHeightSpin[body] =
            new QSpinBox();

        testTargetHeightSpin[body]
            ->setRange(
                0,
                3000
            );

        testTargetHeightSpin[body]
            ->setSuffix(
                " mm"
            );

        /*
        * Recuperar el último objetivo utilizado
        * solamente como valor de interfaz.
        *
        * Esto NO activa AUTO.
        */
        QSettings testSettings(
            configurationFilePath(),
            QSettings::IniFormat
        );

        QString targetKey =
            QString("Test/target_body_%1")
                .arg(body);

        int savedTarget =
            testSettings.value(
                targetKey,
                500
            ).toInt();

        testTargetHeightSpin[body]
            ->setValue(
                savedTarget
            );

        connect(
            testTargetHeightSpin[body],
            QOverload<int>::of(
                &QSpinBox::valueChanged
            ),
            this,
            [this, body](int value)
            {
                // Envio inmediato exclusivamente en AUTO TEST.
                if (stm32Worker &&
                    testAutoEnabled[body] &&
                    !testVisionAutoEnabled[body])
                {
                    const auto& cal = bodyCalibration[body];

                    if (cal.calibrated &&
                        cal.referenced &&
                        cal.realMinimumHeightMm >= 0 &&
                        cal.realMaximumHeightMm >
                            cal.realMinimumHeightMm &&
                        cal.realMaximumHeightMm <= 32767 &&
                        value >= cal.realMinimumHeightMm &&
                        value <= cal.realMaximumHeightMm)
                    {
                        stm32Worker->setTargetHeight(
                            static_cast<uint8_t>(body),
                            static_cast<uint16_t>(value)
                        );
                    }
                }

                QSettings settings(
                    configurationFilePath(),
                    QSettings::IniFormat
                );
                QString key =
                    QString("Test/target_body_%1")
                        .arg(body);

                settings.setValue(
                    key,
                    value
                );

                settings.sync();
            }
        );    



        targetLayout->addWidget(
            targetLabel
        );

        targetLayout->addWidget(
            testTargetHeightSpin[body]
        );


        /*
         * ====================================================
         * Estado MANUAL / AUTO
         * ====================================================
         */
        testModeLabels[body] =
            new QLabel(
                "Modo: MANUAL"
            );

        testModeLabels[body]
            ->setAlignment(
                Qt::AlignCenter
            );

        testModeLabels[body]
            ->setStyleSheet(
                "font-weight: bold;"
            );


        /*
         * ====================================================
         * Botones MANUAL / AUTO
         * ====================================================
         */
        QHBoxLayout *modeButtonLayout =
            new QHBoxLayout();


        testManualButtons[body] =
            new QPushButton(
                "MANUAL"
            );

        testAutoButtons[body] =
            new QPushButton(
                "AUTO TEST"
            );

        testVisionAutoButtons[body] =
            new QPushButton(
                "AUTO VISIÓN"
            );


        /*
         * Estado inicial.
         */
        testAutoEnabled[body] =
            false;

        testVisionAutoEnabled[body] =
            false;
        visionLossSinceMs[body] = 0;
        spatialGapSinceMs[body] = 0;


        /*
         * MANUAL.
         *
         * El opcode B con comando cero hace que
         * la STM32 vuelva a modo MANUAL.
         */
        connect(
            testManualButtons[body],
            &QPushButton::clicked,
            this,
            [this, body]()
            {
                if (headlandActive)
                    return;

                headlandResumeVision[body] = false;
                headlandResumeTest[body] = false;

                testAutoEnabled[body] =
                    false;

                testVisionAutoEnabled[body] =
                    false;
                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;

                testAutoButtons[body]
                    ->setStyleSheet(
                        ""
                    );

                testVisionAutoButtons[body]
                    ->setStyleSheet(
                        ""
                    );

                testManualButtons[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "background-color: lightgreen;"
                    );

                testModeLabels[body]
                    ->setText(
                        "Modo: MANUAL"
                    );

                testModeLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                    );


                testDownButtons[body]
                    ->setEnabled(true);

                testUpButtons[body]
                    ->setEnabled(true);


                if (stm32Worker == nullptr)
                {
                    return;
                }


                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body),
                    0
                );
            }
        );


        /*
         * AUTO.
         *
         * Enviar inmediatamente la primera
         * consigna D.
         */
        connect(
            testAutoButtons[body],
            &QPushButton::clicked,
            this,
            [this, body]()
            {
                if (headlandActive)
                    return;

                headlandResumeVision[body] = false;
                headlandResumeTest[body] = false;

                if (stm32Worker == nullptr)
                {
                    return;
                }


                if (!bodyAutoReady(body) ||
                    !testTargetHeightSpin[body])
                    return;

                const auto &cal = bodyCalibration[body];

                const int targetValue =
                    testTargetHeightSpin[body]->value();

                if (targetValue < cal.realMinimumHeightMm ||
                    targetValue > cal.realMaximumHeightMm)
                    return;

                uint16_t target =
                    static_cast<uint16_t>(targetValue);


                testAutoEnabled[body] =
                    true;

                testVisionAutoEnabled[body] =
                    false;
                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;

                testManualButtons[body]
                    ->setStyleSheet(
                        ""
                    );

                testVisionAutoButtons[body]
                    ->setStyleSheet(
                        ""
                    );

                testAutoButtons[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "background-color: lightgreen;"
                    );


                testModeLabels[body]
                    ->setText(
                        "Modo: AUTO TEST"
                    );
                    

                testModeLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "color: green;"
                    );


                /*
                 * Mientras estamos en AUTO no
                 * permitimos SUBIR / BAJAR manual.
                 */
                testDownButtons[body]
                    ->setEnabled(false);

                testUpButtons[body]
                    ->setEnabled(false);


                stm32Worker->setTargetHeight(
                    static_cast<uint8_t>(body),
                    target
                );
            }
        );

       
        connect(
            testVisionAutoButtons[body],
            &QPushButton::clicked,
            this,
            [this, body]()
            {
                if (headlandActive)
                    return;

                if (!height_reference::allowsAutomaticOutput(
                        activeHeightReferenceMode()))
                {
                    qWarning()
                        << "[PANOJAS] SALIDA AUTOMATICA INHIBIDA";
                    return;
                }


                headlandResumeVision[body] = false;
                headlandResumeTest[body] = false;

                if (!bodyAutoReady(body) ||
                    stm32Worker == nullptr ||
                    state == nullptr ||
                    heightTargetController == nullptr)
                {
                    return;
                }

                HagieState::SystemState system =
                    state->getSystemState();

                HagieState::BodyState bodyState =
                    state->getBodyState(body);

                uint64_t nowMs =
                    static_cast<uint64_t>(
                        std::chrono::duration_cast<
                            std::chrono::milliseconds>(
                                std::chrono::steady_clock::now()
                                    .time_since_epoch()
                            ).count()
                    );

                const uint64_t visionStaleTimeoutMs =
                    static_cast<uint64_t>(
                        configVisionDataTimeoutSpin != nullptr
                            ? configVisionDataTimeoutSpin->value()
                            : 1000
                    );

                applySelectedHeightReference(body, bodyState, nowMs);

                bool visionFresh =
                    bodyState.vision_valid &&
                    bodyState.vision_timestamp_ms != 0 &&
                    (nowMs - bodyState.vision_timestamp_ms) <=
                        visionStaleTimeoutMs;
                /*
                * Condiciones mínimas para permitir AUTO VISIÓN.
                */
                if (!system.stm32_connected ||
                    !system.vision_running ||
                    !visionFresh ||
                    bodyState.faults != 0 ||
                    !isBodyCoveredByActiveCamera(body))
                {
                    return;
                }


                /*
                * AUTO TEST y AUTO VISIÓN son excluyentes.
                */
                testAutoEnabled[body] =
                    false;

                testVisionAutoEnabled[body] =
                    true;
                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;


                /*
                * Estado visual de botones.
                */
                testManualButtons[body]
                    ->setStyleSheet(
                        ""
                    );

                testAutoButtons[body]
                    ->setStyleSheet(
                        ""
                    );

                testVisionAutoButtons[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "background-color: lightgreen;"
                    );


                testModeLabels[body]
                    ->setText(
                        "Modo: AUTO VISIÓN"
                    );

                testModeLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                        "color: green;"
                    );


                /*
                * En AUTO VISIÓN no permitimos
                * movimiento manual.
                */
                testDownButtons[body]
                    ->setEnabled(false);

                testUpButtons[body]
                    ->setEnabled(false);


               


                /*
                * Obtener la medición 3D correspondiente
                * físicamente a la posición del cuerpo.
                *
                * La cámara está aproximadamente 300 mm
                * por delante.
                */
                uint16_t targetMm = 0;

                const bool targetValid =
                    getRealVisionControlTarget(
                        body, targetMm);


                if (!targetValid)
                {
                    testAutoEnabled[body] = false;
                    testVisionAutoEnabled[body] = false;
                    visionLossSinceMs[body] = 0;
                    spatialGapSinceMs[body] = 0;

                    stm32Worker->setValveCommand(
                        static_cast<uint8_t>(body), 0);

                    testModeLabels[body]->setText(
                        "Modo: MANUAL - V5 NO DISPONIBLE");

                    testModeLabels[body]->setStyleSheet(
                        "font-weight: bold; color: red;");

                    testVisionAutoButtons[body]
                        ->setStyleSheet("");

                    testAutoButtons[body]
                        ->setStyleSheet("");

                    testManualButtons[body]->setStyleSheet(
                        "font-weight: bold;"
                        "background-color: lightgreen;");

                    testDownButtons[body]->setEnabled(false);
                    testUpButtons[body]->setEnabled(false);

                    qWarning()
                        << "[AUTO VISION V5] CANCELADO"
                        << "Cuerpo:" << body + 1;

                    return;
                }


                const bool insufficient =
                    realAnticipationBodies[body]
                        .realAnticipationResult.insufficient_anticipation;

                testModeLabels[body]->setText(
                    insufficient
                        ? "Modo: AUTO VISIÓN - ANTICIPACIÓN INSUFICIENTE"
                        : "Modo: AUTO VISIÓN - V5 ACTIVO"
                );

                testModeLabels[body]->setStyleSheet(
                    insufficient
                        ? "font-weight: bold; color: orange;"
                        : "font-weight: bold; color: green;"
                );


                /*
                * Primera consigna hacia STM32.
                */
                stm32Worker->setTargetHeight(
                    static_cast<uint8_t>(body),
                    targetMm
                );
            }
        );
        
        modeButtonLayout->addWidget(
            testManualButtons[body]
        );

        modeButtonLayout->addWidget(
            testAutoButtons[body]
        );

        modeButtonLayout->addWidget(
            testVisionAutoButtons[body]
        );


        /*
         * ====================================================
         * Botones de movimiento manual
         * ====================================================
         */
        QWidget *manualControlWidget =
            new QWidget();

        manualControlWidget->setMinimumHeight(
            40
        );

        QHBoxLayout *buttonLayout =
            new QHBoxLayout(
                manualControlWidget
            );

        buttonLayout->setContentsMargins(
            0,
            3,
            0,
            3
        );

        buttonLayout->setSpacing(
            5
        );


        testDownButtons[body] =
            new QPushButton(
                "BAJAR"
            );

        QPushButton *stopButton =
            new QPushButton(
                "STOP"
            );

        testUpButtons[body] =
            new QPushButton(
                "SUBIR"
            );


        testDownButtons[body]->setMinimumHeight(30);
        stopButton->setMinimumHeight(30);
        testUpButtons[body]->setMinimumHeight(30);


        QPushButton *downButton =
            testDownButtons[body];

        QPushButton *upButton =
            testUpButtons[body];

        buttonLayout->addWidget(
            downButton
        );

        buttonLayout->addWidget(
            stopButton
        );

        buttonLayout->addWidget(
            upButton
        );




        /*
         * BAJAR.
         */
        connect(
            downButton,
            &QPushButton::pressed,
            this,
            [this, body]()
            {
                if (headlandActive || headlandResumeVision[body] ||
                    headlandResumeTest[body])
                    return;

                if (stm32Worker == nullptr)
                {
                    return;
                }


                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body),
                    static_cast<int16_t>(
                        -testValveCommand
                    )
                );
            }
        );


        connect(
            downButton,
            &QPushButton::released,
            this,
            [this, body]()
            {
                if (headlandActive || headlandResumeVision[body] ||
                    headlandResumeTest[body])
                    return;

                if (stm32Worker == nullptr)
                {
                    return;
                }


                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body),
                    0
                );
            }
        );


        /*
         * STOP.
         *
         * STOP también cancela AUTO.
         */
        connect(
            stopButton,
            &QPushButton::clicked,
            this,
            [this, body]()
            {
                if (headlandActive || headlandResumeVision[body] ||
                    headlandResumeTest[body])
                {
                    abortHeadland("STOP");
                    return;
                }

                testAutoEnabled[body] =
                    false;

                testVisionAutoEnabled[body] =
                    false;
                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;


                testModeLabels[body]
                    ->setText(
                        "Modo: MANUAL"
                    );

                testModeLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                    );


                


                if (stm32Worker == nullptr)
                {
                    return;
                }


                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body),
                    0
                );
            }
        );


        /*
         * SUBIR.
         */
        connect(
            upButton,
            &QPushButton::pressed,
            this,
            [this, body]()
            {
                if (headlandActive || headlandResumeVision[body] ||
                    headlandResumeTest[body])
                    return;

                if (stm32Worker == nullptr)
                {
                    return;
                }


                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body),
                    static_cast<int16_t>(
                        testValveCommand
                    )
                );
            }
        );


        connect(
            upButton,
            &QPushButton::released,
            this,
            [this, body]()
            {
                if (headlandActive || headlandResumeVision[body] ||
                    headlandResumeTest[body])
                    return;

                if (stm32Worker == nullptr)
                {
                    return;
                }


                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body),
                    0
                );
            }
        );


        /*
         * ====================================================
         * Construcción visual del cuerpo
         * ====================================================
         */
        bodyLayout->addWidget(
            bodyTitle
        );

        bodyLayout->addWidget(
            testHeightLabels[body]
        );

        bodyLayout->addWidget(
            testVisionHeightLabels[body]
        );

        bodyLayout->addWidget(
            testVisionTargetLabels[body]
        );

        bodyLayout->addWidget(
            testEncoderStatusLabels[body]
        );

        bodyLayout->addWidget(
            testEncoderDeltaLabels[body]
        );

        bodyLayout->addWidget(
            testValveLabels[body]
        );

        bodyLayout->addWidget(
            testFaultLabels[body]
        );


        bodyLayout->addLayout(
            targetLayout
        );

        bodyLayout->addWidget(
            testModeLabels[body]
        );

        bodyLayout->addLayout(
            modeButtonLayout
        );

        bodyLayout->addWidget(
            manualControlWidget
        );


        bodyGrid->addWidget(
            frame,
            body / 3,
            body % 3
        );
    }


    mainLayout->addLayout(
        bodyGrid
    );


    /*
     * ========================================================
     * Renovación periódica de consignas AUTO
     * ========================================================
     *
     * La STM32 tiene watchdog individual de consigna.
     * Mientras un cuerpo esté en AUTO, reenviamos D
     * periódicamente.
     */
    testAutoTimer =
        new QTimer(this);


    connect(
        testAutoTimer,
        &QTimer::timeout,
        this,
        [this]()
        {
            if (headlandActive)
            {
                updateHeadland();
                return;
            }

            updateHeadlandResume();

            if (stm32Worker == nullptr)
            {
                return;
            }


            for (std::size_t body = 0;
                body < HagieState::BODY_COUNT;
                ++body)
            {
                /*
                * ====================================================
                * AUTO TEST
                * ====================================================
                */
                if (testAutoEnabled[body])
                {
                    if (!bodyAutoReady(body))
                    {
                        testAutoEnabled[body] = false;

                        stm32Worker->setValveCommand(
                            static_cast<uint8_t>(body), 0);

                        if (testModeLabels[body])
                        {
                            testModeLabels[body]->setText(
                                "Modo: MANUAL - AUTO TEST NO DISPONIBLE");

                            testModeLabels[body]->setStyleSheet(
                                "font-weight: bold; color: red;");
                        }

                        continue;
                    }

                    const auto &cal = bodyCalibration[body];

                    const int minimum = cal.realMinimumHeightMm;
                    const int maximum = cal.realMaximumHeightMm;

                    /*
                     * Validar calibración y recorrido.
                     */
                    if (!cal.calibrated ||
                        !cal.referenced ||
                        maximum <= minimum ||
                        minimum < 0 ||
                        maximum > 65535)
                    {
                        continue;
                    }

                    QSpinBox *spin = testTargetHeightSpin[body];

                    if (spin == nullptr)
                    {
                        continue;
                    }

                    /*
                     * Limitar el objetivo al recorrido calibrado.
                     */
                    spin->setRange(minimum, maximum);

                    const int target = spin->value();

                    stm32Worker->setTargetHeight(
                        static_cast<uint8_t>(body),
                        static_cast<uint16_t>(target)
                    );

                    continue;
                }


                /*
                * ====================================================
                * AUTO VISIÓN
                * ====================================================
                */
                if (testVisionAutoEnabled[body])
                {
                    if (state == nullptr ||
                        heightTargetController == nullptr)
                    {
                        continue;
                    }

                    HagieState::SystemState system =
                        state->getSystemState();

                    HagieState::BodyState bodyState =
                        state->getBodyState(body);


                    /*
                    * Si se pierde alguna condición necesaria,
                    * salir de AUTO VISIÓN.
                    */
                   uint64_t nowMs =
                        static_cast<uint64_t>(
                            std::chrono::duration_cast<
                                std::chrono::milliseconds>(
                                    std::chrono::steady_clock::now()
                                        .time_since_epoch()
                                ).count()
                        );

                    const uint64_t visionStaleTimeoutMs =
                        static_cast<uint64_t>(
                            configVisionDataTimeoutSpin != nullptr
                                ? configVisionDataTimeoutSpin->value()
                                : 1000
                        );

                    applySelectedHeightReference(body, bodyState, nowMs);

                    bool visionFresh =
                        bodyState.vision_valid &&
                        bodyState.vision_timestamp_ms != 0 &&
                        (nowMs - bodyState.vision_timestamp_ms) <=
                            visionStaleTimeoutMs;

                    bool bodyCovered =
                        isBodyCoveredByActiveCamera(body);

                    // Tolerancia exclusivamente para perdida
                    // momentanea de altura con telemetria valida.
                    const auto& real = realAnticipationBodies[body];
                    const auto& cal = bodyCalibration[body];

                    const bool safeToWait =
                        V5_REAL_OUTPUT_ENABLED &&
                        stm32Worker &&
                        configVisionSourceCombo &&
                        configVisionSourceCombo->currentIndex() == 2 &&
                        visionHeightSource &&
                        visionHeightSource->isRunning() &&
                        configBodyEnabledCheck[body] &&
                        configBodyEnabledCheck[body]->isChecked() &&
                        cal.realMinimumHeightMm >= 0 &&
                        cal.realMaximumHeightMm > cal.realMinimumHeightMm &&
                        cal.realMaximumHeightMm <= 32767 &&
                        system.stm32_connected &&
                        system.vision_running &&
                        system.system_faults == 0 &&
                        bodyState.faults == 0 &&
                        bodyState.encoder_referenced &&
                        cal.referenced &&
                        cal.calibrated &&
                        bodyState.height_mm >= cal.realMinimumHeightMm &&
                        bodyState.height_mm <= cal.realMaximumHeightMm &&
                        bodyState.encoder_timestamp_ms != 0 &&
                        nowMs >= bodyState.encoder_timestamp_ms &&
                        nowMs - bodyState.encoder_timestamp_ms <= 500 &&
                        bodyCovered &&
                        real.realAnticipationInitialized &&
                        configVisionLossToleranceCheck &&
                        configVisionLossToleranceCheck->isChecked() &&
                        configVisionLossToleranceSpin;

                    // Iniciar la espera aunque el temporizador
                    // de AUTO detecte primero la perdida.
                    const bool recentInvalidVision =
                        !bodyState.vision_valid &&
                        bodyState.vision_timestamp_ms != 0 &&
                        nowMs >= bodyState.vision_timestamp_ms &&
                        nowMs - bodyState.vision_timestamp_ms <=
                            visionStaleTimeoutMs;

                    if (visionLossSinceMs[body] == 0 &&
                        safeToWait &&
                        recentInvalidVision)
                    {
                        visionLossSinceMs[body] = nowMs;

                        stm32Worker->setValveCommand(
                            static_cast<uint8_t>(body), 0);

                        qWarning()
                            << "[V5 VISION] PERDIDA DESDE AUTO"
                            << "Cuerpo:" << body + 1;
                    }

                    if (visionLossSinceMs[body] != 0)
                    {
                        const uint64_t elapsed =
                            nowMs - visionLossSinceMs[body];

                        const uint64_t tolerance =
                            static_cast<uint64_t>(
                                configVisionLossToleranceSpin->value());

                        if (safeToWait &&
                            (visionFresh || recentInvalidVision))
                        {
                            stm32Worker->setValveCommand(
                                static_cast<uint8_t>(body), 0);

                            const bool alerta = elapsed >= tolerance;

                            const QString prefijoAlerta = visionFresh
                                ? "Modo: AUTO VISIÓN - ALERTA V5"
                                : "Modo: AUTO VISIÓN - ALERTA SIN ALTURA";

                            if (alerta &&
                                !testModeLabels[body]->text().startsWith(
                                    prefijoAlerta))
                            {
                                qWarning()
                                    << (visionFresh
                                        ? "[V5] ESPERA PROLONGADA"
                                        : "[V5 VISION] PERDIDA PROLONGADA")
                                    << "Cuerpo:" << body + 1;
                            }

                            testModeLabels[body]->setText(
                                QString(visionFresh
                                    ? (alerta
                                        ? "Modo: AUTO VISIÓN - ALERTA V5 (%1 ms)"
                                        : "Modo: AUTO VISIÓN - ESPERANDO V5 (%1 ms)")
                                    : (alerta
                                        ? "Modo: AUTO VISIÓN - ALERTA SIN ALTURA (%1 ms)"
                                        : "Modo: AUTO VISIÓN - ESPERANDO VISIÓN (%1 ms)"))
                                    .arg(static_cast<qulonglong>(elapsed)));

                            testModeLabels[body]->setStyleSheet(
                                alerta
                                    ? "font-weight: bold; color: red;"
                                    : "font-weight: bold; color: orange;");

                            continue;
                        }

                        testVisionAutoEnabled[body] = false;
                        visionLossSinceMs[body] = 0;
                        spatialGapSinceMs[body] = 0;

                        stm32Worker->setValveCommand(
                            static_cast<uint8_t>(body), 0);

                        testModeLabels[body]->setText(
                            "Modo: MANUAL - PÉRDIDA DE VISIÓN");

                        testModeLabels[body]->setStyleSheet(
                            "font-weight: bold; color: red;");

                        testVisionAutoButtons[body]->setStyleSheet("");

                        testManualButtons[body]->setStyleSheet(
                            "font-weight: bold;"
                            "background-color: lightgreen;");

                        qWarning()
                            << "[V5 VISION] CANCELADO"
                            << "Cuerpo:" << body + 1
                            << "Tiempo:" << elapsed;

                        continue;
                    }

                    if (!system.stm32_connected ||
                        !system.vision_running ||
                        !visionFresh ||
                        bodyState.faults != 0 ||
                        !bodyCovered)
                    {
                        std::cout
                            << "AUTO VISION CANCEL body="
                            << body
                            << " stm32="
                            << system.stm32_connected
                            << " vision_running="
                            << system.vision_running
                            << " visionFresh="
                            << visionFresh
                            << " vision_valid="
                            << bodyState.vision_valid
                            << " vision_age_ms="
                            << (
                                bodyState.vision_timestamp_ms != 0
                                    ? nowMs - bodyState.vision_timestamp_ms
                                    : 0
                            )
                            << " faults=0x"
                            << std::hex
                            << bodyState.faults
                            << std::dec
                            << " covered="
                            << bodyCovered
                            << std::endl;
                    }


                    if (!system.stm32_connected ||
                    !system.vision_running ||
                    !visionFresh ||
                    bodyState.faults != 0 ||
                    !bodyCovered)
                    {
                        testVisionAutoEnabled[body] =
                            false;
                        visionLossSinceMs[body] = 0;
                        spatialGapSinceMs[body] = 0;

                        testModeLabels[body]
                            ->setText(
                                "Modo: MANUAL"
                            );

                        testModeLabels[body]
                            ->setStyleSheet(
                                "font-weight: bold;"
                            );

                        testVisionAutoButtons[body]
                            ->setStyleSheet(
                                ""
                            );

                        testManualButtons[body]
                            ->setStyleSheet(
                                "font-weight: bold;"
                                "background-color: lightgreen;"
                            );

                        stm32Worker->setValveCommand(
                            static_cast<uint8_t>(body),
                            0
                        );

                        continue;
                    }


                    /*
                    * Calcular el objetivo 3D actual.
                    */
                    /*
                    * Obtener la medición 3D que corresponde
                    * físicamente a la posición actual del cuerpo.
                    *
                    * La cámara está aproximadamente 300 mm
                    * por delante del cuerpo.
                    */
                    // Espera espacial: no enviar consignas
                    // mientras el corte atraviesa datos invalidos.
                    if (real.realAnticipationResult.spatial_gap)
                    {
                        const bool freshSpatialResult =
                            real.realAnticipationResultTimestampMs != 0 &&
                            nowMs >= real.realAnticipationResultTimestampMs &&
                            nowMs - real.realAnticipationResultTimestampMs <= 200;

                        if (safeToWait &&
                            visionFresh &&
                            freshSpatialResult)
                        {
                            if (spatialGapSinceMs[body] == 0)
                            {
                                spatialGapSinceMs[body] = nowMs;

                                qWarning()
                                    << "[V5 ESPACIAL] ESPERA"
                                    << "Cuerpo:" << body + 1;
                            }

                            const uint64_t elapsed =
                                nowMs - spatialGapSinceMs[body];

                            const bool alerta =
                                elapsed >= static_cast<uint64_t>(
                                    configVisionLossToleranceSpin->value());

                            stm32Worker->setValveCommand(
                                static_cast<uint8_t>(body), 0);

                            testModeLabels[body]->setText(
                                alerta
                                    ? "Modo: AUTO VISIÓN - ALERTA ESPACIAL"
                                    : "Modo: AUTO VISIÓN - ESPERA ESPACIAL");

                            testModeLabels[body]->setStyleSheet(
                                alerta
                                    ? "font-weight: bold; color: red;"
                                    : "font-weight: bold; color: orange;");

                            continue;
                        }

                        // Si no cumple las condiciones,
                        // la validacion normal cancela AUTO.
                    }
                    else if (spatialGapSinceMs[body] != 0)
                    {
                        spatialGapSinceMs[body] = 0;

                        qInfo()
                            << "[V5 ESPACIAL] FIN DE TRAMO"
                            << "Cuerpo:" << body + 1;
                    }

                    uint16_t targetMm = 0;

                const bool targetValid =
                    getRealVisionControlTarget(
                        body, targetMm);


                    if (!targetValid)
                {
                    // Mantener AUTO seleccionado mientras V5
                    // recupera una consigna, si el sistema es seguro.
                    if (safeToWait && visionFresh)
                    {
                        visionLossSinceMs[body] = nowMs;

                        stm32Worker->setValveCommand(
                            static_cast<uint8_t>(body), 0);

                        testModeLabels[body]->setText(
                            "Modo: AUTO VISIÓN - ESPERANDO V5");

                        testModeLabels[body]->setStyleSheet(
                            "font-weight: bold; color: orange;");

                        qWarning()
                            << "[V5] ESPERANDO CONSIGNA VALIDA"
                            << "Cuerpo:" << body + 1;

                        continue;
                    }

                    testAutoEnabled[body] = false;
                    testVisionAutoEnabled[body] = false;
                    visionLossSinceMs[body] = 0;
                    spatialGapSinceMs[body] = 0;

                    stm32Worker->setValveCommand(
                        static_cast<uint8_t>(body), 0);

                    testModeLabels[body]->setText(
                        "Modo: MANUAL - V5 NO DISPONIBLE");

                    testModeLabels[body]->setStyleSheet(
                        "font-weight: bold; color: red;");

                    testVisionAutoButtons[body]
                        ->setStyleSheet("");

                    testAutoButtons[body]
                        ->setStyleSheet("");

                    testManualButtons[body]->setStyleSheet(
                        "font-weight: bold;"
                        "background-color: lightgreen;");

                    testDownButtons[body]->setEnabled(false);
                    testUpButtons[body]->setEnabled(false);

                    qWarning()
                        << "[AUTO VISION V5] CANCELADO"
                        << "Cuerpo:" << body + 1;

                    continue;
                }


                    const bool insufficient =
                        realAnticipationBodies[body]
                            .realAnticipationResult.insufficient_anticipation;

                    testModeLabels[body]->setText(
                        insufficient
                            ? "Modo: AUTO VISIÓN - ANTICIPACIÓN INSUFICIENTE"
                            : "Modo: AUTO VISIÓN - V5 ACTIVO"
                    );

                    testModeLabels[body]->setStyleSheet(
                        insufficient
                            ? "font-weight: bold; color: orange;"
                            : "font-weight: bold; color: green;"
                    );


                    /*
                    * Renovar consigna hacia STM32.
                    */
                    stm32Worker->setTargetHeight(
                        static_cast<uint8_t>(body),
                        targetMm
                    );
                }
            }
        }
    );


    /*
     * Renovar consigna AUTO cada 50 ms.
     * Las validaciones V5 utilizan tiempos absolutos.
     */
    testAutoTimer->setTimerType(Qt::PreciseTimer);
    testAutoTimer->start(
        50
    );

    
    /*
     * ========================================================
     * Botón global de seguridad
     * ========================================================
     */
    QPushButton *stopAllButton =
        new QPushButton(
            "DETENER TODAS LAS VÁLVULAS"
        );


    stopAllButton->setMinimumHeight(
        60
    );


    stopAllButton->setStyleSheet(
        "font-size: 18px;"
        "font-weight: bold;"
        "background-color: red;"
        "color: white;"
    );


    connect(
        stopAllButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            /*
             * Cancelar AUTO de los seis cuerpos.
             */
            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                testAutoEnabled[body] =
                    false;

                testVisionAutoEnabled[body] =
                    false;
                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;


                testModeLabels[body]
                    ->setText(
                        "Modo: MANUAL"
                    );

                testModeLabels[body]
                    ->setStyleSheet(
                        "font-weight: bold;"
                    );


                testDownButtons[body]
                    ->setEnabled(true);

                testUpButtons[body]
                    ->setEnabled(true);
            }


            if (stm32Worker == nullptr)
            {
                return;
            }


            {
                clearHeadlandState();
                stm32Worker->stopAllValves();
            }
        }
    );


    /*
    * Contenedor exterior:
    * - panel de test desplazable
    * - parada total siempre visible abajo
    */
    QWidget *container =
        new QWidget();

    QVBoxLayout *containerLayout =
        new QVBoxLayout(container);

    containerLayout->setContentsMargins(
        0,
        0,
        0,
        0
    );


    /*
    * Todo el panel de test queda dentro
    * del área desplazable.
    */
    QScrollArea *scrollArea =
        new QScrollArea();

    scrollArea->setWidgetResizable(
        true
    );

    scrollArea->setWidget(
        page
    );

    scrollArea->setFrameShape(
        QFrame::NoFrame
    );

    containerLayout->addWidget(
        scrollArea,
        1
    );

    


    /*
    * Parada de emergencia siempre visible.
    */
    containerLayout->addWidget(
        stopAllButton
    );

    return container;
}


void MainWindow::refreshZedCameraDetection()
{
    /*
     * Guardar cualquier cambio manual del serial
     * de la cámara actualmente seleccionada.
     */
    saveVisionCameraFromWidgets(
        currentVisionCamera
    );


    /*
     * Obtener las ZED físicamente detectadas.
     */
    /*
    * Consultar físicamente las cámaras una sola vez
    * y guardar el resultado en cache.
    */
    detectedZedSerialNumbers =
        ZedGmslPointCloudSource::
            detectConnectedSerialNumbers();


    const auto& detectedSerials =
        detectedZedSerialNumbers;


    /*
     * Limpiar la lista de ZED nuevas.
     */
    if (configVisionDetectedSerialCombo != nullptr)
    {
        configVisionDetectedSerialCombo->clear();
    }

    if (configRearRgbDetectedSerialCombo != nullptr)
    {
        configRearRgbDetectedSerialCombo->clear();
    }


    /*
     * ========================================================
     * 1. REVISAR CÁMARAS ASIGNADAS
     * ========================================================
     */
    for (std::size_t camera = 0;
         camera < Vision3DProcessor::CAMERA_COUNT;
         ++camera)
    {
        const uint32_t assignedSerial =
            visionCameraSerialNumbers[camera];


        if (assignedSerial == 0)
        {
            qInfo(
                "Camera %zu: SIN SERIAL ASIGNADO",
                camera + 1
            );

            continue;
        }


        bool detected = false;


        for (uint32_t detectedSerial :
             detectedSerials)
        {
            if (detectedSerial == assignedSerial)
            {
                detected = true;
                break;
            }
        }


        if (detected)
        {
            qInfo(
                "Camera %zu: DETECTADA - Serial %u",
                camera + 1,
                assignedSerial
            );
        }
        else
        {
            qWarning(
                "Camera %zu: NO ENCONTRADA - Serial %u",
                camera + 1,
                assignedSerial
            );
        }
    }


    /*
     * ========================================================
     * 2. BUSCAR ZED DETECTADAS PERO NO ASIGNADAS
     * ========================================================
     */
    for (uint32_t detectedSerial :
         detectedSerials)
    {
        bool alreadyAssigned = false;


        for (std::size_t camera = 0;
             camera < Vision3DProcessor::CAMERA_COUNT;
             ++camera)
        {
            if (visionCameraSerialNumbers[camera] ==
                detectedSerial)
            {
                alreadyAssigned = true;
                break;
            }
        }

            if (!alreadyAssigned)
        {
            for (std::size_t camera = 0;
                camera < rearRgbCameraSerialNumbers.size();
                ++camera)
            {
                if (rearRgbCameraSerialNumbers[camera] ==
                    detectedSerial)
                {
                    alreadyAssigned = true;
                    break;
                }
            }
        }


        if (!alreadyAssigned)
        {
            qInfo(
                "ZED NUEVA DETECTADA - Serial %u",
                detectedSerial
            );


            if (configVisionDetectedSerialCombo != nullptr)
            {
                configVisionDetectedSerialCombo->addItem(
                    QString::number(
                        detectedSerial
                    ),
                    QVariant::fromValue(
                        static_cast<qulonglong>(
                            detectedSerial
                        )
                    )
                );
            }

            if (configRearRgbDetectedSerialCombo != nullptr)
            {
                configRearRgbDetectedSerialCombo->addItem(
                    QString::number(
                        detectedSerial
                    ),
                    QVariant::fromValue(
                        static_cast<qulonglong>(
                            detectedSerial
                        )
                    )
                );
            }
        }
    }


    /*
     * Habilitar asignación solamente cuando
     * exista alguna ZED nueva.
     *
     * IMPORTANTE:
     * Esto queda FUERA del for anterior.
     */
    const bool hasNewCameras =
        configVisionDetectedSerialCombo != nullptr &&
        configVisionDetectedSerialCombo->count() > 0;


    if (configVisionDetectedSerialCombo != nullptr)
    {
        configVisionDetectedSerialCombo->setEnabled(
            hasNewCameras
        );
    }


    if (configVisionAssignDetectedButton != nullptr)
    {
        configVisionAssignDetectedButton->setEnabled(
            hasNewCameras
        );
    }

    if (configRearRgbDetectedSerialCombo != nullptr)
    {
        configRearRgbDetectedSerialCombo->setEnabled(
            hasNewCameras
        );
    }

    if (configRearRgbAssignDetectedButton != nullptr)
    {
        configRearRgbAssignDetectedButton->setEnabled(
            hasNewCameras
        );
    }


    /*
     * ========================================================
     * 3. ESTADO DE LA CÁMARA SELECCIONADA
     * ========================================================
     */
    const uint32_t selectedSerial =
        visionCameraSerialNumbers[
            currentVisionCamera
        ];


    if (configVisionCameraStatusLabel != nullptr)
    {
        if (selectedSerial == 0)
        {
            configVisionCameraStatusLabel->setText(
                "Estado ZED: SIN CÁMARA ASIGNADA"
            );
        }
        else
        {
            bool selectedDetected = false;


            for (uint32_t detectedSerial :
                 detectedSerials)
            {
                if (detectedSerial ==
                    selectedSerial)
                {
                    selectedDetected = true;
                    break;
                }
            }


            if (selectedDetected)
            {
                configVisionCameraStatusLabel->setText(
                    QString(
                        "Estado ZED: DETECTADA - Serial %1"
                    ).arg(
                        selectedSerial
                    )
                );
            }
            else
            {
                configVisionCameraStatusLabel->setText(
                    QString(
                        "Estado ZED: NO ENCONTRADA - Serial %1"
                    ).arg(
                        selectedSerial
                    )
                );
            }
        }
    }

        if (configRearRgbCameraStatusLabel != nullptr)
    {
        const uint32_t rearSelectedSerial =
            rearRgbCameraSerialNumbers[
                currentRearRgbCamera
            ];

        if (rearSelectedSerial == 0)
        {
            configRearRgbCameraStatusLabel->setText(
                "Estado ZED: SIN CÁMARA ASIGNADA"
            );
        }
        else
        {
            bool rearSelectedDetected = false;

            for (uint32_t detectedSerial :
                 detectedSerials)
            {
                if (detectedSerial ==
                    rearSelectedSerial)
                {
                    rearSelectedDetected = true;
                    break;
                }
            }

            if (rearSelectedDetected)
            {
                configRearRgbCameraStatusLabel->setText(
                    QString(
                        "Estado ZED: DETECTADA - Serial %1"
                    ).arg(
                        rearSelectedSerial
                    )
                );
            }
            else
            {
                configRearRgbCameraStatusLabel->setText(
                    QString(
                        "Estado ZED: NO ENCONTRADA - Serial %1"
                    ).arg(
                        rearSelectedSerial
                    )
                );
            }
        }
    }


    qInfo(
        "ZED: %zu cámara(s) física(s) detectada(s)",
        detectedSerials.size()
    );
}


bool MainWindow::isBodyCoveredByActiveCamera(
    std::size_t body) const
{
    if (body >= HagieState::BODY_COUNT)
    {
        return false;
    }


    for (std::size_t camera = 0;
         camera < Vision3DProcessor::CAMERA_COUNT;
         ++camera)
    {
        const auto& config =
            visionCameraConfigs[camera];


        if (!config.enabled)
        {
            continue;
        }


        if (!config.body_enabled[body])
        {
            continue;
        }


        const uint32_t serial =
            visionCameraSerialNumbers[camera];


        if (serial == 0)
        {
            continue;
        }


        for (uint32_t detectedSerial :
             detectedZedSerialNumbers)
        {
            if (detectedSerial == serial)
            {
                return true;
            }
        }
    }


    return false;
}
/*
 * ============================================================
 * CONFIGURACIÓN
 * ============================================================
 */

QWidget *MainWindow::createConfigurationPage()
{
    QWidget *page =
    new QWidget();

    QVBoxLayout *mainLayout =
        new QVBoxLayout(page);


    /*
    * ========================================================
    * NAVEGACIÓN DE CONFIGURACIÓN
    * ========================================================
    */
    QHBoxLayout *configurationContentLayout =
        new QHBoxLayout();


    /*
    * Menú lateral.
    */
    QFrame *configurationMenuFrame =
        new QFrame();

    configurationMenuFrame->setFrameShape(
        QFrame::StyledPanel
    );

    configurationMenuFrame->setMaximumWidth(
        220
    );

    QVBoxLayout *configurationMenuLayout =
        new QVBoxLayout(
            configurationMenuFrame
        );


    /*
    * Páginas internas.
    */
    QStackedWidget *configurationStack =
        new QStackedWidget();


    QWidget *generalPage =
        new QWidget();

    QVBoxLayout *generalPageLayout =
        new QVBoxLayout(
            generalPage
        );


    QWidget *bodiesPage =
        new QWidget();


        /*
     * ========================================================
     * PÁGINA CALIBRACIÓN DE CUERPOS
     * ========================================================
     */
    QWidget *calibrationPage =
        new QWidget();

    QVBoxLayout *calibrationPageLayout =
        new QVBoxLayout(
            calibrationPage
        );


    QLabel *calibrationTitle =
        new QLabel(
            "CALIBRACIÓN DE CUERPOS"
        );

    calibrationTitle->setAlignment(
        Qt::AlignCenter
    );

    calibrationTitle->setStyleSheet(
        "font-size: 20px;"
        "font-weight: bold;"
    );

    calibrationPageLayout->addWidget(
        calibrationTitle
    );


    /*
     * Selector de cuerpo.
     */
    QHBoxLayout *calibrationBodyLayout =
        new QHBoxLayout();

    QLabel *calibrationBodyLabel =
        new QLabel(
            "Cuerpo:"
        );

    configCalibrationBodyCombo =
        new QComboBox();

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        configCalibrationBodyCombo->addItem(
            QString("CUERPO %1")
                .arg(body + 1)
        );
    }

    

    calibrationBodyLayout->addWidget(
        calibrationBodyLabel
    );

    calibrationBodyLayout->addWidget(
        configCalibrationBodyCombo
    );

    calibrationBodyLayout->addStretch();

    calibrationPageLayout->addLayout(
        calibrationBodyLayout
    );


    /*
     * ========================================================
     * HOMING / RECORRIDO
     * ========================================================
     */
    QLabel *homingTitle =
        new QLabel(
            "HOMING / RECORRIDO DEL ENCODER"
        );

    homingTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
        "margin-top: 15px;"
    );

    calibrationPageLayout->addWidget(
        homingTitle
    );


    configCalibrationEncoderLabel =
        new QLabel(
            "Encoder actual: ---"
        );

    configCalibrationPositionLabel =
        new QLabel(
            "Posición relativa: --- mm"
        );

    configCalibrationCalculatedHeightLabel =
        new QLabel(
            "Altura calculada: --- mm"
        );

    configCalibrationLowerSensorLabel =
        new QLabel(
            "SENSOR INFERIOR: SIN DATOS"
        );

    configCalibrationUpperSensorLabel =
        new QLabel(
            "SENSOR SUPERIOR: SIN DATOS"
        );

    configCalibrationStateLabel =
        new QLabel(
            "Estado: SIN CALIBRAR"
        );

    configCalibrationMessageLabel =
        new QLabel(
            "Mensaje: ---"
        );

    configCalibrationMinLabel =
        new QLabel(
            "Encoder mínimo: ---"
        );

    configCalibrationMaxLabel =
        new QLabel(
            "Encoder máximo: ---"
        );


    configCalibrationLowerSensorLabel->setStyleSheet(
        "font-weight: bold;"
        "font-size: 15px;"
    );

    configCalibrationUpperSensorLabel->setStyleSheet(
        "font-weight: bold;"
        "font-size: 15px;"
    );

    configCalibrationStateLabel->setStyleSheet(
        "font-weight: bold;"
    );

    configCalibrationMessageLabel->setStyleSheet(
        "font-weight: bold;"
    );


    calibrationPageLayout->addWidget(
        configCalibrationEncoderLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationPositionLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationLowerSensorLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationUpperSensorLabel
    );

    calibrationPageLayout->addWidget(
    configCalibrationPositionLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationCalculatedHeightLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationLowerSensorLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationStateLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationStateLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationMessageLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationMinLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationMinLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationMaxLabel
    );


    configCalibrationSetZeroButton =
        new QPushButton(
            "FIJAR POSICIÓN ACTUAL COMO 0 mm"
        );

    configCalibrationSetMaxButton =
        new QPushButton(
            "GUARDAR MÁXIMO ACTUAL"
        );

    configCalibrationSetZeroButton
        ->setMinimumHeight(40);

    configCalibrationSetMaxButton
        ->setMinimumHeight(40);

    calibrationPageLayout->addWidget(
        configCalibrationSetZeroButton
    );

    calibrationPageLayout->addWidget(
        configCalibrationSetMaxButton
    );


    /*
     * ========================================================
     * ALTURA REAL
     * ========================================================
     */
    QLabel *realHeightTitle =
        new QLabel(
            "ALTURA REAL DE LA HERRAMIENTA RESPECTO DEL SUELO"
        );

    realHeightTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
        "margin-top: 15px;"
    );

    calibrationPageLayout->addWidget(
        realHeightTitle
    );


    QHBoxLayout *realHeightLayout =
        new QHBoxLayout();

    QLabel *realHeightLabel =
        new QLabel(
            "Altura medida:"
        );

    configCalibrationRealHeightSpin =
        new QSpinBox();

    configCalibrationRealHeightSpin->setRange(
        0,
        3000
    );

    configCalibrationRealHeightSpin->setSuffix(
        " mm"
    );

    realHeightLayout->addWidget(
        realHeightLabel
    );

    realHeightLayout->addWidget(
        configCalibrationRealHeightSpin
    );

    realHeightLayout->addStretch();

    calibrationPageLayout->addLayout(
        realHeightLayout
    );


    configCalibrationAddPointButton =
        new QPushButton(
            "GUARDAR PUNTO DE CALIBRACIÓN"
        );

    configCalibrationClearButton =
        new QPushButton(
            "BORRAR CALIBRACIÓN"
        );

    configCalibrationPointsLabel =
        new QLabel(
            "Puntos de calibración: ninguno"
        );

    configCalibrationAddPointButton
        ->setMinimumHeight(40);

    configCalibrationClearButton
        ->setMinimumHeight(40);


    calibrationPageLayout->addWidget(
        configCalibrationAddPointButton
    );

    calibrationPageLayout->addWidget(
        configCalibrationPointsLabel
    );

    calibrationPageLayout->addWidget(
        configCalibrationClearButton
    );

    calibrationPageLayout->addStretch(); 
    
    connect(
        configCalibrationBodyCombo,
        QOverload<int>::of(
            &QComboBox::currentIndexChanged
        ),
        this,
        [this](int index)

        {if (index < 0 ||
            index >= static_cast<int>(
                HagieState::BODY_COUNT
            ))
        {
            return;
        }

        /*
        * Guardar la altura medida escrita
        * para el cuerpo que estamos dejando.
        */
        if (currentCalibrationBody <
                HagieState::BODY_COUNT &&
            configCalibrationRealHeightSpin != nullptr)
        {
            bodyCalibration[
                currentCalibrationBody
            ].currentRealHeightMm =
                configCalibrationRealHeightSpin->value();
        }

        /*
        * Cambiar al nuevo cuerpo.
        */
        currentCalibrationBody =
            static_cast<std::size_t>(
                index
            );

        const BodyCalibration &cal =
            bodyCalibration[
                currentCalibrationBody
            ];

        /*
        * Recuperar la altura medida
        * correspondiente a este cuerpo.
        */
        if (configCalibrationRealHeightSpin != nullptr)
        {
            configCalibrationRealHeightSpin->setValue(
                cal.currentRealHeightMm
            );
        }

            /*
             * Actualizar únicamente los datos
             * que ya tenemos en memoria.
             *
             * Encoder y sensores reales se
             * conectarán en el siguiente paso.
             */
            configCalibrationEncoderLabel
                ->setText(
                    "Encoder actual: ---"
                );

            configCalibrationPositionLabel
                ->setText(
                    "Posición relativa: --- mm"
                );

            configCalibrationLowerSensorLabel
                ->setText(
                    "SENSOR INFERIOR: SIN DATOS"
                );

            configCalibrationUpperSensorLabel
                ->setText(
                    "SENSOR SUPERIOR: SIN DATOS"
                );

            if (cal.referenced)
            {
                configCalibrationMinLabel
                    ->setText(
                        QString(
                            "Encoder mínimo: %1"
                        )
                        .arg(
                            cal.encoderZero
                        )
                    );
            }
            else
            {
                configCalibrationMinLabel
                    ->setText(
                        "Encoder mínimo: ---"
                    );
            }

            if (cal.calibrated)
            {
                configCalibrationMaxLabel
                    ->setText(
                        QString(
                            "Encoder máximo: %1"
                        )
                        .arg(
                            cal.encoderMaximum
                        )
                    );

                configCalibrationStateLabel
                    ->setText(
                        "Estado: CALIBRADO"
                    );
            }
            else if (cal.referenced)
            {
                configCalibrationMaxLabel
                    ->setText(
                        "Encoder máximo: ---"
                    );

                configCalibrationStateLabel
                    ->setText(
                        "Estado: REFERENCIADO"
                    );

                /*
                * Persistir inmediatamente la nueva referencia.
                */
                saveConfiguration();
            }
            else
            {
                configCalibrationMaxLabel
                    ->setText(
                        "Encoder máximo: ---"
                    );

                configCalibrationStateLabel
                    ->setText(
                        "Estado: SIN CALIBRAR"
                    );
            }

            

            /*
            * Mostrar los puntos pertenecientes
            * únicamente al cuerpo seleccionado.
            */
            if (cal.points.empty())
            {
                configCalibrationPointsLabel->setText(
                    "Puntos de calibración: ninguno"
                );
            }
            else
            {
                configCalibrationPointsLabel->setText(
                    QString(
                        "Puntos de calibración: %1"
                    ).arg(
                        cal.points.size()
                    )
                );
            }

        }
    );

    connect(
        configCalibrationSetZeroButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            const std::size_t body =
                currentCalibrationBody;

            if (body >= HagieState::BODY_COUNT)
            {
                return;
            }

            const HagieState::BodyState bodyState =
                state->getBodyState(body);

            BodyCalibration &cal =
                bodyCalibration[body];


                            const HagieState::SystemState systemState =
                state->getSystemState();

            /*
             * Con STM32 real conectada, la referencia
             * mecánica solamente puede fijarse cuando
             * el sensor inferior está activo.
             */
            if (systemState.stm32_connected &&
                !bodyState.lower_limit_active)
            {
                configCalibrationMessageLabel->setText(
                    "Mensaje: LLEVAR EL CUERPO AL SENSOR INFERIOR"
                );

                return;
            }

            /*
             * Guardamos la posición actual
             * como referencia mecánica.
             */
            cal.encoderZero = 0;

            cal.referenced = true;

            /*
             * El HOMING de la STM32 define el cero físico.
             * Reafirmar esta referencia no debe borrar
             * una calibración existente.
             */


            configCalibrationMinLabel->setText(
                QString(
                    "Encoder mínimo: %1"
                ).arg(
                    cal.encoderZero
                )
            );

            configCalibrationMaxLabel->setText(
                cal.calibrated
                    ? QString("Encoder máximo: %1").arg(cal.encoderMaximum)
                    : QString("Encoder máximo: ---")
            );

            configCalibrationPositionLabel->setText(
               "Posición relativa: 0 pulsos"
            );

            configCalibrationStateLabel->setText(
                "Estado: REFERENCIADO"
            );
            /*
            * Persistir inmediatamente la nueva referencia.
            */
            saveConfiguration();
        }
    );

    connect(
        configCalibrationSetMaxButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            const std::size_t body =
                currentCalibrationBody;

            if (body >= HagieState::BODY_COUNT)
            {
                return;
            }

            BodyCalibration &cal =
                bodyCalibration[body];

            /*
            * No podemos guardar el máximo
            * si todavía no establecimos el cero.
            */
            if (!cal.referenced)
            {
                configCalibrationStateLabel->setText(
                    "Estado: PRIMERO FIJAR 0 mm"
                );

                return;
            }

            const HagieState::BodyState bodyState =
                state->getBodyState(body);

            const HagieState::SystemState systemState =
                state->getSystemState();

            /*
            * Con la STM32 conectada, solamente se permite
            * guardar el máximo cuando el sensor superior
            * está físicamente activo.
            */
            if (systemState.stm32_connected &&
                !bodyState.upper_limit_active)
            {
                configCalibrationMessageLabel->setText(
                    "Mensaje: LLEVAR EL CUERPO AL SENSOR SUPERIOR"
                );

                return;
            }

            const int64_t currentEncoder =
                bodyState.encoder_relative_count;

            /*
            * El máximo debe estar por encima
            * de la referencia cero.
            */
            if (currentEncoder <= cal.encoderZero)
            {
                configCalibrationStateLabel->setText(
                    "Estado: MÁXIMO INVÁLIDO"
                );

                return;
            }

            cal.encoderMaximum =
                currentEncoder;

            cal.calibrated =
                true;

            /*
            * Actualizar el máximo que será sincronizado
            * con el STM32.
            */
            stm32Worker->setEncoderMaximum(
                static_cast<uint8_t>(body),
                static_cast<uint32_t>(
                    cal.encoderMaximum
                )
            );

            /*
            * Enviar nuevamente la configuración runtime.
            */
            stm32Worker->beginConfigurationSync();

            configCalibrationMaxLabel->setText(
                QString(
                    "Encoder máximo: %1"
                ).arg(
                    cal.encoderMaximum
                )
            );

            configCalibrationStateLabel->setText(
                "Estado: CALIBRADO"
            );
            /*
            * Guardar inmediatamente el máximo
            * de calibración en el archivo INI.
            */
            saveConfiguration();
        }
    );


    
   


    /*
    * ========================================================
    * GUARDAR PUNTO DE CALIBRACIÓN
    * ========================================================
    */
    connect(
        configCalibrationAddPointButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            const std::size_t body =
                currentCalibrationBody;

            if (body >= HagieState::BODY_COUNT)
            {
                return;
            }

            BodyCalibration &cal =
                bodyCalibration[body];

            const HagieState::BodyState bodyState =
                state->getBodyState(body);

            const HagieState::SystemState systemState =
                state->getSystemState();

            /*
             * Para guardar una calibración real necesitamos
             * obligatoriamente comunicación con la STM32.
             * Esta comprobación tiene prioridad sobre las demás.
             */
            if (!systemState.stm32_connected)
            {
                configCalibrationMessageLabel->setText(
                    "Mensaje: STM32 DESCONECTADA - NO SE PUEDE GUARDAR"
                );

                return;
            }

            /*
             * La STM32 admite como máximo 15 puntos
             * dentro del paquete K 0x09.
             */
            if (cal.points.size() >= 15)
            {
                configCalibrationMessageLabel->setText(
                    "Mensaje: MÁXIMO 15 PUNTOS DE CALIBRACIÓN"
                );

                return;
            }

            /*
             * Primero debe existir una referencia
             * mecánica de 0 mm.
             */
            if (!cal.referenced)
            {
                configCalibrationStateLabel->setText(
                    "Estado: PRIMERO FIJAR 0 mm"
                );

                return;
            }

            if (!bodyState.encoder_referenced)
            {
                configCalibrationMessageLabel->setText(
                    "Mensaje: HOMING REQUERIDO - LLEVAR AL SENSOR INFERIOR"
                );

                return;
            }

            /*
            * Posición relativa al HOMING actual.
            * La STM32 ya entrega esta posición
            * referenciada mediante OPCODE 'O'.
            */
            const int64_t encoderPosition =
                bodyState.encoder_relative_count;

            /*
            * Para guardar puntos necesitamos tener
            * definido el recorrido completo.
            */
            if (!cal.calibrated)
            {
                configCalibrationStateLabel->setText(
                    "Estado: PRIMERO GUARDAR MÁXIMO"
                );

                return;
            }

            /*
            * Recorrido mecánico calibrado.
            */
            const int64_t maximumTravel =
                cal.encoderMaximum;

            /*
            * No permitir puntos fuera del
            * recorrido mecánico válido.
            */
            if (encoderPosition < 0 ||
                encoderPosition > maximumTravel)
            {
                configCalibrationMessageLabel->setText(
                    QString(
                        "Mensaje: PUNTO FUERA DE RECORRIDO (%1 pulsos)"
                    ).arg(
                        encoderPosition
                    )
                );

                return;
            }


            /*
            * Altura real medida manualmente
            * desde el suelo.
            */
            const int realHeightMm =
                configCalibrationRealHeightSpin->value();

            CalibrationPoint point;

            point.encoderPosition =
                encoderPosition;

            point.realHeightMm =
                realHeightMm;

            cal.points.push_back(
                point
            );

            updateEncoderCalibrationInWorker(
                body
            );

            stm32Worker->beginConfigurationSync();

            /*
            * Actualizar mínimo y máximo
            * de altura real.
            */
            if (cal.points.size() == 1)
            {
                cal.realMinimumHeightMm =
                    realHeightMm;

                cal.realMaximumHeightMm =
                    realHeightMm;
            }
            else
            {
                if (realHeightMm <
                    cal.realMinimumHeightMm)
                {
                    cal.realMinimumHeightMm =
                        realHeightMm;
                }

                if (realHeightMm >
                    cal.realMaximumHeightMm)
                {
                    cal.realMaximumHeightMm =
                        realHeightMm;
                }
            }

            /*
            * Mostrar cantidad de puntos.
            */
            configCalibrationPointsLabel->setText(
                QString(
                    "Puntos de calibración: %1"
                ).arg(
                    cal.points.size()
                )
            );

            configCalibrationMessageLabel->setText(
                QString(
                    "Mensaje: PUNTO GUARDADO (%1 mm -> %2 mm)"
                )
                .arg(
                    encoderPosition
                )
                .arg(
                    realHeightMm
                )
            );

            /*
            * Guardar inmediatamente el nuevo
            * punto de calibración en el archivo INI.
            */
            saveConfiguration();
        }
    );


        /*
    * ========================================================
    * BORRAR CALIBRACIÓN DEL CUERPO ACTUAL
    * ========================================================
    */
    connect(
        configCalibrationClearButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            const std::size_t body =
                currentCalibrationBody;

            if (body >= HagieState::BODY_COUNT)
            {
                return;
            }

            BodyCalibration &cal =
                bodyCalibration[body];

            /*
             * Borrar toda la calibración
             * correspondiente a este cuerpo.
             */
            cal.referenced = false;
            cal.calibrated = false;

            cal.encoderZero = 0;
            cal.encoderMaximum = 0;

            /*
            * Deshabilitar en el STM32 la protección superior
            * por encoder para este cuerpo.
            */
            stm32Worker->setEncoderMaximum(
                static_cast<uint8_t>(body),
                0
            );



            cal.realMinimumHeightMm = 0;
            cal.realMaximumHeightMm = 0;
            cal.currentRealHeightMm = 0;

            cal.points.clear();

            updateEncoderCalibrationInWorker(
                body
            );

            stm32Worker->beginConfigurationSync();

            /*
             * Actualizar la pantalla.
             */
            configCalibrationRealHeightSpin->setValue(
                0
            );

            configCalibrationMinLabel->setText(
                "Encoder mínimo: ---"
            );

            configCalibrationMaxLabel->setText(
                "Encoder máximo: ---"
            );

            configCalibrationPositionLabel->setText(
                "Posición relativa: SIN REFERENCIA"
            );

            configCalibrationPointsLabel->setText(
                "Puntos de calibración: ninguno"
            );

            configCalibrationStateLabel->setText(
                "Estado: SIN CALIBRAR"
            );

            /*
             * Guardar inmediatamente el borrado
             * en hagie_config.ini.
             */
            saveConfiguration();
        }
    );


    QVBoxLayout *bodiesPageLayout =
        new QVBoxLayout(
            bodiesPage

        );


    QWidget *camerasPage =
        new QWidget();

    QVBoxLayout *camerasPageLayout =
        new QVBoxLayout(
            camerasPage
        );
        QWidget *rearRgbCamerasPage =
        new QWidget();

    QVBoxLayout *rearRgbCamerasPageLayout =
        new QVBoxLayout(
            rearRgbCamerasPage
        );

    QLabel *rearRgbCamerasTitle =
        new QLabel(
            "CONFIGURACIÓN DE CÁMARAS TRASERAS RGB"
        );

    rearRgbCamerasTitle->setAlignment(
        Qt::AlignCenter
    );

    rearRgbCamerasTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    rearRgbCamerasPageLayout->addWidget(
        rearRgbCamerasTitle
    );

    QHBoxLayout *rearRgbCameraSelectorLayout =
        new QHBoxLayout();

    QLabel *rearRgbCameraSelectorLabel =
        new QLabel(
            "Cámara:"
        );

    configRearRgbCameraCombo =
        new QComboBox();

    configRearRgbCameraCombo->addItem(
        "CÁMARA 6",
        5
    );

    configRearRgbCameraCombo->addItem(
        "CÁMARA 7",
        6
    );

    connect(
        configRearRgbCameraCombo,
        QOverload<int>::of(
            &QComboBox::currentIndexChanged
        ),
        this,
        [this](int index)
        {
            if (index < 0)
            {
                return;
            }

            if (currentRearRgbCamera >=
                rearRgbCameraSerialNumbers.size())
            {
                return;
            }

            rearRgbCameraSerialNumbers[
                currentRearRgbCamera
            ] =
                static_cast<uint32_t>(
                    configRearRgbCameraSerial->value()
                );

            currentRearRgbCamera =
                static_cast<std::size_t>(
                    index
                );

            if (currentRearRgbCamera >=
                rearRgbCameraSerialNumbers.size())
            {
                return;
            }

            configRearRgbCameraSerial->setValue(
                static_cast<int>(
                    rearRgbCameraSerialNumbers[
                        currentRearRgbCamera
                    ]
                )
            );
            refreshZedCameraDetection();
        }
    );

    rearRgbCameraSelectorLayout->addWidget(
        rearRgbCameraSelectorLabel
    );

    rearRgbCameraSelectorLayout->addWidget(
        configRearRgbCameraCombo
    );

    rearRgbCameraSelectorLayout->addStretch();

    rearRgbCamerasPageLayout->addLayout(
        rearRgbCameraSelectorLayout
    );

        QHBoxLayout *rearRgbCameraSerialLayout =
        new QHBoxLayout();

    QLabel *rearRgbCameraSerialLabel =
        new QLabel(
            "Serial ZED:"
        );

    configRearRgbCameraSerial =
        new QSpinBox();

    configRearRgbCameraSerial ->setRange(
        0,
        999999999
    );

    configRearRgbCameraSerial->setSpecialValueText(
        "NO CONFIGURADO"
    );

    rearRgbCameraSerialLayout->addWidget(
        rearRgbCameraSerialLabel
    );

    rearRgbCameraSerialLayout->addWidget(
        configRearRgbCameraSerial
    );

    rearRgbCameraSerialLayout->addStretch();

    rearRgbCamerasPageLayout->addLayout(
        rearRgbCameraSerialLayout
    );

    configRearRgbCameraStatusLabel =
    new QLabel(
        "Estado ZED: NO DETECTADA"
    );

    configRearRgbCameraStatusLabel->setStyleSheet(
        "font-weight: bold;"
    );

    rearRgbCamerasPageLayout->addWidget(
       configRearRgbCameraStatusLabel
    );

    configRearRgbDetectButton =
        new QPushButton(
            "DETECTAR CÁMARAS ZED"
        );

    rearRgbCamerasPageLayout->addWidget(
        configRearRgbDetectButton
    );

    connect(
        configRearRgbDetectButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            if (configRearRgbCameraSerial != nullptr &&
                currentRearRgbCamera <
                    rearRgbCameraSerialNumbers.size())
            {
                rearRgbCameraSerialNumbers[
                    currentRearRgbCamera
                ] =
                    static_cast<uint32_t>(
                        configRearRgbCameraSerial->value()
                    );
            }

            refreshZedCameraDetection();
        }
    );

    QHBoxLayout *rearRgbDetectedSerialLayout =
        new QHBoxLayout();

    QLabel *rearRgbDetectedSerialLabel =
        new QLabel(
            "ZED nueva detectada:"
        );

    configRearRgbDetectedSerialCombo =
        new QComboBox();

    configRearRgbDetectedSerialCombo ->setEnabled(
        false
    );

    rearRgbDetectedSerialLayout->addWidget(
        rearRgbDetectedSerialLabel
    );

    rearRgbDetectedSerialLayout->addWidget(
        configRearRgbDetectedSerialCombo
    );

    rearRgbDetectedSerialLayout->addStretch();

    rearRgbCamerasPageLayout->addLayout(
        rearRgbDetectedSerialLayout
    );

    configRearRgbAssignDetectedButton =
        new QPushButton(
            "ASIGNAR A CÁMARA SELECCIONADA"
        );

    configRearRgbAssignDetectedButton->setEnabled(
        false
    );

    rearRgbCamerasPageLayout->addWidget(
        configRearRgbAssignDetectedButton
    );

    connect(
        configRearRgbAssignDetectedButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            if (configRearRgbDetectedSerialCombo == nullptr)
            {
                return;
            }

            if (configRearRgbDetectedSerialCombo->count() == 0)
            {
                return;
            }

            if (currentRearRgbCamera >=
                rearRgbCameraSerialNumbers.size())
            {
                return;
            }

            const QVariant serialData =
                configRearRgbDetectedSerialCombo->currentData();

            const uint32_t selectedSerial =
                static_cast<uint32_t>(
                    serialData.toULongLong()
                );

            rearRgbCameraSerialNumbers[
                currentRearRgbCamera
            ] =
                selectedSerial;

            if (configRearRgbCameraSerial != nullptr)
            {
                configRearRgbCameraSerial->setValue(
                    static_cast<int>(
                        selectedSerial
                    )
                );
            }

            refreshZedCameraDetection();
        }
    );

    rearRgbCamerasPageLayout->addStretch();    

    QWidget *regionsPage =
        new QWidget();

    QVBoxLayout *regionsPageLayout =
        new QVBoxLayout(
            regionsPage
        );

            


    QWidget *controlPage =
        new QWidget();

    QVBoxLayout *controlPageLayout =
        new QVBoxLayout(
            controlPage
        );

        QWidget *tasselVerificationPage =
        new QWidget();

    QVBoxLayout *tasselVerificationPageLayout =
        new QVBoxLayout(
            tasselVerificationPage
        );


    QLabel *tasselVerificationTitle =
        new QLabel(
            "VELOCIDAD DE AVANCE"
        );

    tasselVerificationTitle->setAlignment(
        Qt::AlignCenter
    );

    tasselVerificationTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    tasselVerificationPageLayout->addWidget(
        tasselVerificationTitle
    );


    /*
     * Velocidad estimada.
     */
    QHBoxLayout *speedSourceLayout = new QHBoxLayout();
    configSpeedSourceCombo = new QComboBox();
    configSpeedSourceCombo->addItem("MANUAL / PRUEBAS", 0);
    configSpeedSourceCombo->addItem("SENSOR STM32", 1);
    configCurrentSpeedLabel = new QLabel("Velocidad actual: --- km/h");
    configCurrentSpeedLabel->setStyleSheet("font-weight: bold;");
    speedSourceLayout->addWidget(new QLabel("Fuente de velocidad:"));
    speedSourceLayout->addWidget(configSpeedSourceCombo);
    speedSourceLayout->addWidget(configCurrentSpeedLabel);
    speedSourceLayout->addStretch();
    tasselVerificationPageLayout->addLayout(speedSourceLayout);

    QHBoxLayout *tasselSpeedLayout =
        new QHBoxLayout();

    QLabel *tasselSpeedLabel =
        new QLabel(
            "Velocidad manual (km/h):"
        );

    configTasselSpeedSpin =
        new QDoubleSpinBox();

    configTasselSpeedSpin->setRange(
        0.0,
        30.0
    );

    configTasselSpeedSpin->setDecimals(
        1
    );

    configTasselSpeedSpin->setSingleStep(
        0.5
    );

    configTasselSpeedSpin->setValue(
        6.0
    );

    tasselSpeedLayout->addWidget(
        tasselSpeedLabel
    );

    tasselSpeedLayout->addWidget(
        configTasselSpeedSpin
    );

    tasselSpeedLayout->addStretch();

    tasselVerificationPageLayout->addLayout(
        tasselSpeedLayout
    );

    /*
     * Calibración del sensor de velocidad.
     */
    QHBoxLayout *speedCalibrationLayout = new QHBoxLayout();

    configSpeedPulsesPerMeterSpin = new QDoubleSpinBox();
    configSpeedPulsesPerMeterSpin->setRange(0.0, 1000000.0);
    configSpeedPulsesPerMeterSpin->setDecimals(3);
    configSpeedPulsesPerMeterSpin->setSingleStep(1.0);
    configSpeedPulsesPerMeterSpin->setSpecialValueText(
        "SIN CALIBRAR"
    );
    configSpeedPulsesPerMeterSpin->setToolTip(
        "Pulsos contados divididos por la distancia "
        "recorrida en metros."
    );

    speedCalibrationLayout->addWidget(
        new QLabel("Pulsos por metro:")
    );
    speedCalibrationLayout->addWidget(
        configSpeedPulsesPerMeterSpin
    );

    configSpeedCalibrationDistanceSpin = new QDoubleSpinBox();
    configSpeedCalibrationDistanceSpin->setRange(1.0, 1000.0);
    configSpeedCalibrationDistanceSpin->setDecimals(2);
    configSpeedCalibrationDistanceSpin->setSingleStep(5.0);
    configSpeedCalibrationDistanceSpin->setSuffix(" m");
    configSpeedCalibrationDistanceSpin->setValue(20.0);

    speedCalibrationLayout->addWidget(
        new QLabel("Distancia de calibración:")
    );
    speedCalibrationLayout->addWidget(
        configSpeedCalibrationDistanceSpin
    );
    speedCalibrationLayout->addStretch();

    tasselVerificationPageLayout->addLayout(
        speedCalibrationLayout
    );

    QHBoxLayout *speedButtonsLayout = new QHBoxLayout();
    configSpeedCalibrationStartButton = new QPushButton("INICIAR CALIBRACIÓN");
    configSpeedCalibrationFinishButton = new QPushButton("FINALIZAR CALIBRACIÓN");
    QPushButton *cancelSpeedButton = new QPushButton("CANCELAR");
    configSpeedCalibrationFinishButton->setEnabled(false);
    configSpeedCalibrationStatusLabel = new QLabel(
        "Medí la distancia, iniciá, recorré el tramo y finalizá."
    );
    configSpeedCalibrationStatusLabel->setWordWrap(true);
    speedButtonsLayout->addWidget(configSpeedCalibrationStartButton);
    speedButtonsLayout->addWidget(configSpeedCalibrationFinishButton);
    speedButtonsLayout->addWidget(cancelSpeedButton);
    speedButtonsLayout->addStretch();
    tasselVerificationPageLayout->addLayout(speedButtonsLayout);
    tasselVerificationPageLayout->addWidget(configSpeedCalibrationStatusLabel);

    connect(configSpeedCalibrationStartButton, &QPushButton::clicked,
            this, &MainWindow::startSpeedCalibration);
    connect(configSpeedCalibrationFinishButton, &QPushButton::clicked,
            this, &MainWindow::finishSpeedCalibration);
    connect(cancelSpeedButton, &QPushButton::clicked, this, [this]() {
        cancelSpeedCalibration("Calibración cancelada; se conserva el valor anterior.");
    });
    connect(configSpeedSourceCombo,
            QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int) {
        tasselVerifier.discardPending();
        for (auto& history : visionHeightHistory) history.clear();
        updateSpeedUi();
    });
    connect(configSpeedPulsesPerMeterSpin,
            QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, [this](double) {
        tasselVerifier.discardPending();
        for (auto& history : visionHeightHistory) history.clear();
        updateSpeedUi();
    });



    /*
     * Distancia entre cámaras delanteras y traseras.
     */

    tasselVerificationPageLayout->addSpacing(16);

    QFrame *speedPanojasSeparator = new QFrame();
    speedPanojasSeparator->setFrameShape(QFrame::HLine);
    speedPanojasSeparator->setFrameShadow(QFrame::Sunken);
    tasselVerificationPageLayout->addWidget(speedPanojasSeparator);

    // ========================================================
    // REFERENCIA DE ALTURA
    // ========================================================

    QLabel *heightReferenceTitle =
        new QLabel("REFERENCIA DE ALTURA");

    heightReferenceTitle->setAlignment(Qt::AlignCenter);
    heightReferenceTitle->setStyleSheet(
        "font-size: 16px; font-weight: bold;");

    tasselVerificationPageLayout->addWidget(
        heightReferenceTitle);

    auto *heightReferenceLayout = new QHBoxLayout();

    configHeightReferenceCombo = new QComboBox();

    configHeightReferenceCombo->addItem(
        "FOLLAJE (P95)",
        height_reference::toConfigValue(
            height_reference::Mode::Foliage));

    configHeightReferenceCombo->addItem(
        "PANOJAS",
        height_reference::toConfigValue(
            height_reference::Mode::Tassels));

    configHeightReferenceCombo->addItem(
        "MIXTO",
        height_reference::toConfigValue(
            height_reference::Mode::Mixed));

    auto *referenceModel =
        qobject_cast<QStandardItemModel *>(
            configHeightReferenceCombo->model());

    if (referenceModel)
    {
        for (int i = 0;
             i < configHeightReferenceCombo->count();
             ++i)
        {
            const auto mode =
                height_reference::fromConfigValue(
                    configHeightReferenceCombo
                        ->itemData(i).toInt());

            if (auto *item = referenceModel->item(i))
                item->setEnabled(
                    height_reference::isImplemented(mode));
        }
    }
    else
    {
        configHeightReferenceCombo->setEnabled(false);
    }

    heightReferenceLayout->addWidget(
        new QLabel("Referencia de corte:"));

    heightReferenceLayout->addWidget(
        configHeightReferenceCombo);

    heightReferenceLayout->addStretch();

    tasselVerificationPageLayout->addLayout(
        heightReferenceLayout);

    auto *referenceStatus = new QLabel(
        "PANOJAS: prueba V5 sin salida. MIXTO: en desarrollo");

    referenceStatus->setStyleSheet(
        "color: #984500;");

    tasselVerificationPageLayout->addWidget(
        referenceStatus);

    connect(
        configHeightReferenceCombo,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        [this, referenceStatus](int index)
        {
            if (index < 0)
                return;

            const auto requested =
                height_reference::fromConfigValue(
                    configHeightReferenceCombo
                        ->itemData(index).toInt());

            if (requested == selectedHeightReferenceMode)
                return;

            bool busy = headlandActive;

            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                busy = busy ||
                    testAutoEnabled[body] ||
                    testVisionAutoEnabled[body] ||
                    headlandResumeVision[body] ||
                    headlandResumeTest[body];

                if (state)
                {
                    const auto bs =
                        state->getBodyState(body);

                    busy = busy ||
                        bs.auto_mode ||
                        bs.valve_command != 0;
                }
            }

            if (busy ||
                !height_reference::isImplemented(requested))
            {
                const bool previous =
                    configHeightReferenceCombo->blockSignals(true);

                configHeightReferenceCombo->setCurrentIndex(
                    configHeightReferenceCombo->findData(
                        height_reference::toConfigValue(
                            selectedHeightReferenceMode)));

                configHeightReferenceCombo->blockSignals(previous);

                referenceStatus->setText(
                    "Detener los cuerpos antes de cambiar referencia.");

                return;
            }

            // No mezclar muestras de distintas referencias.
            for (std::size_t body = 0;
                 body < HagieState::BODY_COUNT;
                 ++body)
            {
                resetRealAnticipationHistory(body);

                visionLossSinceMs[body] = 0;
                spatialGapSinceMs[body] = 0;
            }

            tasselHeightFrames = {};

            selectedHeightReferenceMode = requested;

            referenceStatus->setText(
                requested == height_reference::Mode::Tassels
                    ? "PANOJAS: prueba V5 sin salida automatica."
                    : "FOLLAJE: control habitual.");

            qInfo() << "[REFERENCIA ALTURA]"
                << height_reference::toConfigValue(requested);
        });


    QFrame *referenceSeparator = new QFrame();
    referenceSeparator->setFrameShape(QFrame::HLine);

    tasselVerificationPageLayout->addWidget(
        referenceSeparator);

    QLabel *panojasSectionTitle = new QLabel(
        "VERIFICACIÓN DE PANOJAS"
    );
    panojasSectionTitle->setAlignment(Qt::AlignCenter);
    panojasSectionTitle->setStyleSheet(
        "font-size: 16px; font-weight: bold;"
    );
    tasselVerificationPageLayout->addWidget(panojasSectionTitle);

    QHBoxLayout *tasselDistanceLayout =
        new QHBoxLayout();

    QLabel *tasselDistanceLabel =
        new QLabel(
            "Distancia cámaras delanteras / traseras (mm):"
        );

    configTasselCameraDistanceSpin =
        new QSpinBox();

    configTasselCameraDistanceSpin->setRange(
        100,
        20000
    );

    configTasselCameraDistanceSpin->setSingleStep(
        100
    );

    configTasselCameraDistanceSpin->setValue(
        3000
    );

    tasselDistanceLayout->addWidget(
        tasselDistanceLabel
    );

    tasselDistanceLayout->addWidget(
        configTasselCameraDistanceSpin
    );

    tasselDistanceLayout->addStretch();

    tasselVerificationPageLayout->addLayout(
        tasselDistanceLayout
    );


    /*
     * Tolerancia temporal.
     */
    QHBoxLayout *tasselToleranceLayout =
        new QHBoxLayout();

    QLabel *tasselToleranceLabel =
        new QLabel(
            "Tolerancia temporal (%):"
        );

    configTasselTimingToleranceSpin =
        new QDoubleSpinBox();

    configTasselTimingToleranceSpin->setRange(
        0.0,
        100.0
    );

    configTasselTimingToleranceSpin->setDecimals(
        1
    );

    configTasselTimingToleranceSpin->setSingleStep(
        5.0
    );

    configTasselTimingToleranceSpin->setValue(
        30.0
    );

    tasselToleranceLayout->addWidget(
        tasselToleranceLabel
    );

    tasselToleranceLayout->addWidget(
        configTasselTimingToleranceSpin
    );

    tasselToleranceLayout->addStretch();

    tasselVerificationPageLayout->addLayout(
        tasselToleranceLayout
    );


    /*
     * Valores calculados.
     */
    configTasselExpectedTimeLabel =
        new QLabel(
            "Tiempo estimado hasta cámara trasera: --- ms"
        );

    configTasselVerificationWindowLabel =
        new QLabel(
            "Verificación suspendida: sin velocidad válida o máquina detenida."
        );

    configTasselExpectedTimeLabel->setStyleSheet(
        "font-weight: bold;"
    );

    configTasselVerificationWindowLabel->setStyleSheet(
        "font-weight: bold;"
    );

    tasselVerificationPageLayout->addSpacing(
        20
    );

    tasselVerificationPageLayout->addWidget(
        configTasselExpectedTimeLabel
    );

    tasselVerificationPageLayout->addWidget(
        configTasselVerificationWindowLabel
    );

        connect(
        configTasselSpeedSpin,
        QOverload<double>::of(
            &QDoubleSpinBox::valueChanged
        ),
        this,
        [this](double)
        {
            updateTasselVerificationTiming();
        }
    );

    connect(
        configTasselCameraDistanceSpin,
        QOverload<int>::of(
            &QSpinBox::valueChanged
        ),
        this,
        [this](int)
        {
            updateTasselVerificationTiming();
        }
    );

    connect(
        configTasselTimingToleranceSpin,
        QOverload<double>::of(
            &QDoubleSpinBox::valueChanged
        ),
        this,
        [this](double)
        {
            updateTasselVerificationTiming();
        }
    );

    updateTasselVerificationTiming();

    tasselVerificationPageLayout->addStretch();    


    configurationStack->addWidget(
        generalPage
    );

    configurationStack->addWidget(
        bodiesPage
    );

    configurationStack->addWidget(
        camerasPage
    );

    configurationStack->addWidget(
        rearRgbCamerasPage
    );

    configurationStack->addWidget(
        regionsPage
    );

    configurationStack->addWidget(
        controlPage
    );

        configurationStack->addWidget(
        tasselVerificationPage
    );

        configurationStack->addWidget(
        calibrationPage
    );

    QPushButton *generalButton =
    new QPushButton(
        "GENERAL"
    );

    QPushButton *bodiesButton =
        new QPushButton(
            "CUERPOS / ENCODERS"
        );

    QPushButton *camerasButton =
        new QPushButton(
            "CÁMARAS 3D"
        );

    QPushButton *rearRgbCamerasButton =
    new QPushButton(
        "CÁMARAS TRASERAS RGB"
        );    

    QPushButton *regionsButton =
        new QPushButton(
            "REGIONES 3D"
        );

    QPushButton *controlButton =
        new QPushButton(
            "HIDRÁULICA / CONTROL"
        );

    QPushButton *tasselVerificationButton =
        new QPushButton(
            "VELOCIDAD / PANOJAS"
        );

    QPushButton *calibrationButton =
        new QPushButton(
            "CALIBRACIÓN"
        );


    generalButton->setMinimumHeight(50);
    bodiesButton->setMinimumHeight(50);
    camerasButton->setMinimumHeight(50);
    rearRgbCamerasButton->setMinimumHeight(50);
    regionsButton->setMinimumHeight(50);
    controlButton->setMinimumHeight(50);
    tasselVerificationButton->setMinimumHeight(50);
    calibrationButton->setMinimumHeight(50);


    configurationMenuLayout->addWidget(generalButton);
    configurationMenuLayout->addWidget(bodiesButton);
    configurationMenuLayout->addWidget(camerasButton);
    configurationMenuLayout->addWidget(rearRgbCamerasButton);
    configurationMenuLayout->addWidget(regionsButton);
    configurationMenuLayout->addWidget(controlButton);
    configurationMenuLayout->addWidget(tasselVerificationButton);
    configurationMenuLayout->addWidget(calibrationButton);

    configurationMenuLayout->addStretch();

    connect(
        generalButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                0
            );
        }
    );

    connect(
        bodiesButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                1
            );
        }
    );

    connect(
        camerasButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                2
            );
        }
    );

    connect(
        rearRgbCamerasButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                3
            );
        }
    );

    connect(
        regionsButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                4
            );
        }
    );

    connect(
        controlButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                5
            );
        }
    );

    connect(
        tasselVerificationButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                6
            );
        }
    );

    connect(
        calibrationButton,
        &QPushButton::clicked,
        this,
        [configurationStack]()
        {
            configurationStack->setCurrentIndex(
                7
            );
        }
    );


    configurationContentLayout->addWidget(
        configurationMenuFrame
    );

    configurationContentLayout->addWidget(
        configurationStack,
        1
    );

    
    mainLayout->addLayout(
        configurationContentLayout,
        1
    );



         /*
     * ========================================================
     * PARÁMETROS GENERALES DE CÁMARAS Y PROCESAMIENTO
     * ========================================================
     */
    QFrame *cameraGeneralConfigFrame =
        new QFrame();

    cameraGeneralConfigFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QVBoxLayout *cameraGeneralConfigLayout =
        new QVBoxLayout(
            cameraGeneralConfigFrame
        );


    QLabel *cameraGeneralConfigTitle =
        new QLabel(
            "PARÁMETROS GENERALES DE CÁMARAS Y PROCESAMIENTO"
        );

    cameraGeneralConfigTitle->setAlignment(
        Qt::AlignCenter
    );

    cameraGeneralConfigTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    cameraGeneralConfigLayout->addWidget(
        cameraGeneralConfigTitle
    );


    /*
     * FPS cámaras.
     */
    QHBoxLayout *cameraFpsLayout =
        new QHBoxLayout();

    QLabel *cameraFpsLabel =
        new QLabel(
            "FPS cámaras:"
        );

    configCameraFpsCombo =
        new QComboBox();

    configCameraFpsCombo->addItem(
        "15",
        15
    );

    configCameraFpsCombo->addItem(
        "30",
        30
    );

    configCameraFpsCombo->addItem(
        "60",
        60
    );

    cameraFpsLayout->addWidget(
        cameraFpsLabel
    );

    cameraFpsLayout->addWidget(
        configCameraFpsCombo
    );

    cameraFpsLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        cameraFpsLayout
    );


    /*
     * Resolución RGB.
     */
    QHBoxLayout *cameraResolutionLayout =
        new QHBoxLayout();

    QLabel *cameraResolutionLabel =
        new QLabel(
            "Resolución RGB:"
        );

    configCameraResolutionCombo =
        new QComboBox();

    configCameraResolutionCombo->addItem(
        "HD720",
        "HD720"
    );

    configCameraResolutionCombo->addItem(
        "HD1080",
        "HD1080"
    );

    cameraResolutionLayout->addWidget(
        cameraResolutionLabel
    );

    cameraResolutionLayout->addWidget(
        configCameraResolutionCombo
    );

    cameraResolutionLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        cameraResolutionLayout
    );


    /*
     * Timeout de cámara.
     */
    QHBoxLayout *cameraTimeoutLayout =
        new QHBoxLayout();

    QLabel *cameraTimeoutLabel =
        new QLabel(
            "Timeout cámara (ms):"
        );

    configCameraTimeoutSpin =
        new QSpinBox();

    configCameraTimeoutSpin->setRange(
        100,
        10000
    );

    configCameraTimeoutSpin->setSingleStep(
        100
    );

    configCameraTimeoutSpin->setValue(
        1000
    );

    cameraTimeoutLayout->addWidget(
        cameraTimeoutLabel
    );

    cameraTimeoutLayout->addWidget(
        configCameraTimeoutSpin
    );

    cameraTimeoutLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        cameraTimeoutLayout
    );


    /*
     * Reconexión automática.
     */
    configCameraAutoReconnectCheck =
        new QCheckBox(
            "Reconexión automática de cámaras"
        );

    configCameraAutoReconnectCheck->setChecked(
        true
    );

    cameraGeneralConfigLayout->addWidget(
        configCameraAutoReconnectCheck
    );


    /*
     * Intervalo de reconexión.
     */
    QHBoxLayout *cameraReconnectIntervalLayout =
        new QHBoxLayout();

    QLabel *cameraReconnectIntervalLabel =
        new QLabel(
            "Intervalo reconexión (ms):"
        );

    configCameraReconnectIntervalSpin =
        new QSpinBox();

    configCameraReconnectIntervalSpin->setRange(
        500,
        30000
    );

    configCameraReconnectIntervalSpin->setSingleStep(
        500
    );

    configCameraReconnectIntervalSpin->setValue(
        2000
    );

    cameraReconnectIntervalLayout->addWidget(
        cameraReconnectIntervalLabel
    );

    cameraReconnectIntervalLayout->addWidget(
        configCameraReconnectIntervalSpin
    );

    cameraReconnectIntervalLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        cameraReconnectIntervalLayout
    );


    /*
     * Procesar IA cada N frames.
     */
    QHBoxLayout *aiFrameIntervalLayout =
        new QHBoxLayout();

    QLabel *aiFrameIntervalLabel =
        new QLabel(
            "Procesar IA cada N frames:"
        );

    configAiFrameIntervalSpin =
        new QSpinBox();

    configAiFrameIntervalSpin->setRange(
        1,
        30
    );

    configAiFrameIntervalSpin->setValue(
        1
    );

    connect(
        configAiFrameIntervalSpin,
        QOverload<int>::of(
            &QSpinBox::valueChanged
        ),
        this,
        [this](int value)
        {
            yoloInferenceWorker.setFrameInterval(
                static_cast<std::size_t>(
                    value
                )
            );
        }
    );

    aiFrameIntervalLayout->addWidget(
        aiFrameIntervalLabel
    );

    aiFrameIntervalLayout->addWidget(
        configAiFrameIntervalSpin
    );

    aiFrameIntervalLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        aiFrameIntervalLayout
    );


    /*
     * Timeout de datos 3D.
     */
    QHBoxLayout *visionDataTimeoutLayout =
        new QHBoxLayout();

    QLabel *visionDataTimeoutLabel =
        new QLabel(
            "Timeout datos 3D (ms):"
        );

    configVisionDataTimeoutSpin =
        new QSpinBox();

    configVisionDataTimeoutSpin->setRange(
        100,
        10000
    );

    configVisionDataTimeoutSpin->setSingleStep(
        100
    );

    configVisionDataTimeoutSpin->setValue(
        500
    );

    visionDataTimeoutLayout->addWidget(
        visionDataTimeoutLabel
    );

    visionDataTimeoutLayout->addWidget(
        configVisionDataTimeoutSpin
    );

    visionDataTimeoutLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        visionDataTimeoutLayout
    );

    configVisionLossToleranceCheck =
        new QCheckBox("Esperar recuperacion de altura o V5 en AUTO VISION");

    configVisionLossToleranceCheck->setChecked(true);

    cameraGeneralConfigLayout->addWidget(
        configVisionLossToleranceCheck);

    QHBoxLayout *visionLossToleranceLayout =
        new QHBoxLayout();

    visionLossToleranceLayout->addWidget(
        new QLabel("Tiempo para alerta de espera (ms):"));

    configVisionLossToleranceSpin = new QSpinBox();

    configVisionLossToleranceSpin->setRange(100, 2000);
    configVisionLossToleranceSpin->setSingleStep(50);
    configVisionLossToleranceSpin->setValue(500);

    visionLossToleranceLayout->addWidget(
        configVisionLossToleranceSpin);

    visionLossToleranceLayout->addStretch();

    cameraGeneralConfigLayout->addLayout(
        visionLossToleranceLayout);

    connect(configVisionLossToleranceCheck,
            &QCheckBox::toggled,
            configVisionLossToleranceSpin,
            &QSpinBox::setEnabled);



    generalPageLayout->addWidget(
        cameraGeneralConfigFrame
    );

    // ====================================================
    // FILTRADO TEMPORAL DE ALTURA 3D
    // ====================================================

    QFrame *temporalFilterFrame = new QFrame();

    temporalFilterFrame->setFrameShape(
        QFrame::StyledPanel);

    QVBoxLayout *temporalFilterLayout =
        new QVBoxLayout(temporalFilterFrame);

    QLabel *temporalFilterTitle =
        new QLabel("FILTRADO TEMPORAL DE ALTURA 3D");

    temporalFilterTitle->setStyleSheet(
        "font-weight: bold;");

    temporalFilterLayout->addWidget(
        temporalFilterTitle);


    configFilter_median_enabled = new QCheckBox("Habilitar mediana de 3 muestras");
    configFilter_median_enabled->setChecked(false);
    temporalFilterLayout->addWidget(configFilter_median_enabled);

    configFilter_enabled = new QCheckBox("Habilitar filtro EMA");
    configFilter_enabled->setChecked(true);
    temporalFilterLayout->addWidget(configFilter_enabled);

    QHBoxLayout *row_adaptive_enabled =
        new QHBoxLayout();

    row_adaptive_enabled->addWidget(
        new QLabel("EMA adaptativo"));

    configFilter_adaptive_enabled = new QComboBox();

    configFilter_adaptive_enabled->addItem("EMA fijo");
    configFilter_adaptive_enabled->addItem("EMA adaptativo");
    configFilter_adaptive_enabled->setCurrentIndex(0);

    row_adaptive_enabled->addWidget(configFilter_adaptive_enabled);
    row_adaptive_enabled->addStretch();
    temporalFilterLayout->addLayout(row_adaptive_enabled);

    QHBoxLayout *row_alpha =
        new QHBoxLayout();

    row_alpha->addWidget(
        new QLabel("Alpha fijo"));

    configFilter_alpha = new QDoubleSpinBox();

    configFilter_alpha->setRange(0.01, 1.00);
    configFilter_alpha->setDecimals(2);
    configFilter_alpha->setSingleStep(0.05);
    configFilter_alpha->setValue(0.25);

    row_alpha->addWidget(configFilter_alpha);
    row_alpha->addStretch();
    temporalFilterLayout->addLayout(row_alpha);

    QHBoxLayout *row_threshold_small_mm =
        new QHBoxLayout();

    row_threshold_small_mm->addWidget(
        new QLabel("Umbral pequeno (mm)"));

    configFilter_threshold_small_mm = new QDoubleSpinBox();

    configFilter_threshold_small_mm->setRange(0, 2000);
    configFilter_threshold_small_mm->setDecimals(0);
    configFilter_threshold_small_mm->setSingleStep(5);
    configFilter_threshold_small_mm->setValue(20);

    row_threshold_small_mm->addWidget(configFilter_threshold_small_mm);
    row_threshold_small_mm->addStretch();
    temporalFilterLayout->addLayout(row_threshold_small_mm);

    QHBoxLayout *row_threshold_medium_mm =
        new QHBoxLayout();

    row_threshold_medium_mm->addWidget(
        new QLabel("Umbral medio (mm)"));

    configFilter_threshold_medium_mm = new QDoubleSpinBox();

    configFilter_threshold_medium_mm->setRange(0, 2000);
    configFilter_threshold_medium_mm->setDecimals(0);
    configFilter_threshold_medium_mm->setSingleStep(5);
    configFilter_threshold_medium_mm->setValue(50);

    row_threshold_medium_mm->addWidget(configFilter_threshold_medium_mm);
    row_threshold_medium_mm->addStretch();
    temporalFilterLayout->addLayout(row_threshold_medium_mm);

    QHBoxLayout *row_threshold_large_mm =
        new QHBoxLayout();

    row_threshold_large_mm->addWidget(
        new QLabel("Umbral grande (mm)"));

    configFilter_threshold_large_mm = new QDoubleSpinBox();

    configFilter_threshold_large_mm->setRange(0, 2000);
    configFilter_threshold_large_mm->setDecimals(0);
    configFilter_threshold_large_mm->setSingleStep(5);
    configFilter_threshold_large_mm->setValue(100);

    row_threshold_large_mm->addWidget(configFilter_threshold_large_mm);
    row_threshold_large_mm->addStretch();
    temporalFilterLayout->addLayout(row_threshold_large_mm);

    QHBoxLayout *row_alpha_small =
        new QHBoxLayout();

    row_alpha_small->addWidget(
        new QLabel("Alpha pequeno"));

    configFilter_alpha_small = new QDoubleSpinBox();

    configFilter_alpha_small->setRange(0.01, 1.00);
    configFilter_alpha_small->setDecimals(2);
    configFilter_alpha_small->setSingleStep(0.05);
    configFilter_alpha_small->setValue(0.15);

    row_alpha_small->addWidget(configFilter_alpha_small);
    row_alpha_small->addStretch();
    temporalFilterLayout->addLayout(row_alpha_small);

    QHBoxLayout *row_alpha_medium =
        new QHBoxLayout();

    row_alpha_medium->addWidget(
        new QLabel("Alpha medio"));

    configFilter_alpha_medium = new QDoubleSpinBox();

    configFilter_alpha_medium->setRange(0.01, 1.00);
    configFilter_alpha_medium->setDecimals(2);
    configFilter_alpha_medium->setSingleStep(0.05);
    configFilter_alpha_medium->setValue(0.25);

    row_alpha_medium->addWidget(configFilter_alpha_medium);
    row_alpha_medium->addStretch();
    temporalFilterLayout->addLayout(row_alpha_medium);

    QHBoxLayout *row_alpha_large =
        new QHBoxLayout();

    row_alpha_large->addWidget(
        new QLabel("Alpha grande"));

    configFilter_alpha_large = new QDoubleSpinBox();

    configFilter_alpha_large->setRange(0.01, 1.00);
    configFilter_alpha_large->setDecimals(2);
    configFilter_alpha_large->setSingleStep(0.05);
    configFilter_alpha_large->setValue(0.5);

    row_alpha_large->addWidget(configFilter_alpha_large);
    row_alpha_large->addStretch();
    temporalFilterLayout->addLayout(row_alpha_large);

    QHBoxLayout *row_alpha_maximum =
        new QHBoxLayout();

    row_alpha_maximum->addWidget(
        new QLabel("Alpha maximo"));

    configFilter_alpha_maximum = new QDoubleSpinBox();

    configFilter_alpha_maximum->setRange(0.01, 1.00);
    configFilter_alpha_maximum->setDecimals(2);
    configFilter_alpha_maximum->setSingleStep(0.05);
    configFilter_alpha_maximum->setValue(0.8);

    row_alpha_maximum->addWidget(configFilter_alpha_maximum);
    row_alpha_maximum->addStretch();
    temporalFilterLayout->addLayout(row_alpha_maximum);

    connect(
        configFilter_median_enabled,
        &QCheckBox::toggled,
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_enabled,
        &QCheckBox::toggled,
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_adaptive_enabled,
        QOverload<int>::of(&QComboBox::currentIndexChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_alpha,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_threshold_small_mm,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_threshold_medium_mm,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_threshold_large_mm,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_alpha_small,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_alpha_medium,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_alpha_large,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    connect(
        configFilter_alpha_maximum,
        QOverload<double>::of(&QDoubleSpinBox::valueChanged),
        this,
        [this]()
        {
            applyTemporalFilterConfiguration();
        });

    generalPageLayout->addWidget(
        temporalFilterFrame);

    applyTemporalFilterConfiguration();

   
   

    /*
    * ========================================================
    * FUENTE DE VISIÓN 3D
    * ========================================================
    */
    QFrame *visionSourceFrame =
        new QFrame();

    visionSourceFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QHBoxLayout *visionSourceLayout =
        new QHBoxLayout(
            visionSourceFrame
        );

    QLabel *visionSourceLabel =
        new QLabel(
            "Fuente de visión 3D:"
        );

    configVisionSourceCombo =
    new QComboBox();


    configVisionSourceCombo->addItem(
        "SIMULACIÓN ALTURAS",
        0
    );

    configVisionSourceCombo->addItem(
        "SIMULACIÓN CÁMARAS 3D",
        1
    );

    configVisionSourceCombo->addItem(
        "CÁMARAS 3D REALES",
        2
    );

    configVisionSourceCombo->addItem(
        "GRABACIÓN ZED SVO2",
        3
    );


    connect(
        configVisionSourceCombo,
        QOverload<int>::of(
            &QComboBox::currentIndexChanged
        ),
        this,
        [this](int index)
        {
            svoPlaybackControl.reset();

            if (index == 3 && stm32Worker != nullptr)
            {
                stm32Worker->setPlaybackInterlock(true);
            }

            if (videoRgbControls) videoRgbControls->stopVideo();
            /*
            * Detener inferencia antes de reemplazar
            * cualquier fuente RGB.
            */
            yoloInferenceWorker.stop();

            lastConsumedYoloTimestamp.fill(
                0
            );
            tasselHeightFrames = {};

            tasselCounter.reset();
            tasselVerifier.reset();
            
            if (visionHeightSource == nullptr)
            {
                return;
            }

            if (index == 3)
            {
                if (vision3DWorker == nullptr)
                    return;

                vision3DWorker->stop();

                // Referencia horizontal de la maquina en SVO2.
                vision3DWorker->setMachineOrientationOverride(
                    0.0f,
                    0.0f
                );


                if (vision3DProcessor != nullptr)
                {
                    vision3DProcessor->resetTemporalFilter();
                }

                for (auto& history : visionHeightHistory)
                {
                    history.clear();
                }

                lastVisionHistoryTimestamp.fill(0);



                visionHeightSource->setSourceMode(
                    VisionHeightSource::SourceMode::EXTERNAL);

                visionHeightSource->submitResult(
                    VisionHeightSource::VisionResult {});

                for (std::size_t camera = 0;
                     camera < 7; ++camera)
                {
                    rgbCameraWorker.clearFrameSource(camera);
                }

                for (std::size_t camera = 0;
                     camera < 5; ++camera)
                {
                    vision3DWorker->clearPointCloudSource(camera);
                }

                const QString file =
                    QFileDialog::getOpenFileName(
                        this,
                        "Grabación ZED - Cámara 1",
                        QDir::homePath() + "/hagie_recordings",
                        "Grabaciones ZED (*.svo2 *.svo)");

                if (file.isEmpty())
                {
                    addLogMessage(
                        "SVO2: reproducción no iniciada");
                    return;
                }

                auto source =
                    std::make_unique<ZedSvoPointCloudSource>(
                        file, 0, true);

                auto playbackControl =
                    source->getPlaybackControl();

                auto rgbSource =
                    std::make_unique<ZedGmslRgbFrameSource>(
                        0, source->getSharedRgbFrame());

                if (!rgbCameraWorker.setFrameSource(
                        0, std::move(rgbSource)))
                {
                    addLogMessage("SVO2: error fuente RGB");
                    return;
                }

                if (!vision3DWorker->setPointCloudSource(
                        0, std::move(source)))
                {
                    rgbCameraWorker.clearFrameSource(0);
                    addLogMessage("SVO2: error fuente 3D");
                    return;
                }

                svoEditorInputFile = file;
                svoPlaybackControl = playbackControl;

                vision3DWorker->start();

                addLogMessage(
                    "SVO2: reproducción cámara 1 - hidráulica bloqueada");

                return;
            }

            QString visionSourceText;

            if (index == 0)
            {
                visionSourceText =
                    "SIMULACIÓN ALTURAS";
            }
            else if (index == 1)
            {
                visionSourceText =
                    "SIMULACIÓN CÁMARAS 3D";
            }
            else if (index == 2)
            {
                visionSourceText =
                    "CÁMARAS 3D REALES";
            }
            else
            {
                visionSourceText =
                    index == 3
                        ? "GRABACIÓN ZED SVO2"
                        : "DESCONOCIDA";
            }

            addLogMessage(
                QString(
                    "Fuente de visión cambiada a %1"
                ).arg(
                    visionSourceText
                )
            );


            /*
            * ====================================================
            * MODO 0
            * SIMULACIÓN DIRECTA DE ALTURAS
            * ====================================================
            */
            if (index == 0)
            {

            if (vision3DWorker != nullptr)
            {
                vision3DWorker->clearMachineOrientationOverride();
            }
            
       
                        /*
                * Detener el worker de nubes.
                */
                if (vision3DWorker != nullptr)
                {
                    vision3DWorker->stop();
                }


                /*
                * VisionHeightSource vuelve a generar
                * alturas simuladas internamente.
                */
                visionHeightSource->setSourceMode(
                    VisionHeightSource::SourceMode::SIMULATION
                );


                return;
            }


            /*
            * ====================================================
            * MODO 1
            * SIMULACIÓN DE CÁMARAS 3D
            * ====================================================
            */
            if (index == 1)
            {
                /*
                * La salida de visión vendrá desde
                * Vision3DWorker.
                */
                visionHeightSource->setSourceMode(
                    VisionHeightSource::SourceMode::EXTERNAL
                );

                if (vision3DWorker != nullptr)
                {
                    vision3DWorker->setMachineOrientationOverride(
                        2.0f,
                        -1.0f
                    );
                }

                


                if (vision3DWorker == nullptr)
                {
                    return;
                }


                /*
                * Detener antes de reemplazar las fuentes.
                */
                vision3DWorker->stop();


                /*
                * Restaurar RGB simulado de las
                * siete cámaras físicas.
                */
                for (std::size_t camera = 0;
                    camera < RgbCameraWorker::CAMERA_COUNT;
                    ++camera)
                {
                    rgbCameraWorker.clearFrameSource(
                        camera
                    );


                    auto rgbSource =
                        std::make_unique<
                            SimulatedRgbFrameSource
                        >(
                            camera
                        );


                    if (!rgbCameraWorker.setFrameSource(
                            camera,
                            std::move(rgbSource)
                        ))
                    {
                        qWarning(
                            "No se pudo restaurar RGB simulado "
                            "de la cámara %zu",
                            camera + 1
                        );
                    }
                }


                /*
                * Instalar las cinco fuentes simuladas.
                */
                for (std::size_t camera = 0;
                    camera < Vision3DProcessor::CAMERA_COUNT;
                    ++camera)
                {
                    vision3DWorker->clearPointCloudSource(
                        camera
                    );


                    auto source =
                        std::make_unique<
                            SimulatedPointCloudSource
                        >(
                            camera
                        );
                     /*
                    * Orientación IMU simulada para comprobar
                    * el diagnóstico en tiempo real de la GUI.
                    */
                    if (camera == 0)
                    {
                        source->setSimulatedOrientation(
                            3.5f,
                            -0.2f
                        );
                    }
                    else if (camera == 1)
                    {
                        source->setSimulatedOrientation(
                            1.0f,
                            0.5f
                        );
                    }
                    else if (camera == 2)
                    {
                        source->setSimulatedOrientation(
                            -1.2f,
                            0.3f
                        );
                    }   
                    
                    else if (camera == 3)
                    {
                        source->setSimulatedOrientation(
                            0.8f,
                            -0.4f
                        );
                    }
                    else if (camera == 4)
                    {
                        source->setSimulatedOrientation(
                            -0.6f,
                            0.2f
                        );
                    }
                                        
                        

                    if (!vision3DWorker->setPointCloudSource(
                            camera,
                            std::move(source)
                        ))
                    {
                        qWarning(
                            "No se pudo instalar la fuente simulada "
                            "de la cámara %zu",
                            camera
                        );
                    }
                }


                if (!vision3DWorker->start())
                {
                    qWarning(
                        "No se pudo iniciar Vision3DWorker "
                        "en simulación de cámaras 3D"
                    );
                }


                return;
            }


            /*
            * ====================================================
            * MODO 2
            * CÁMARAS 3D REALES
            * ====================================================
            *
            * Todavía no tenemos instalada una fuente
            * real ZED GMSL2.
            *
            * Por seguridad dejamos EXTERNAL pero
            * detenemos el worker actual, que todavía
            * contiene las fuentes simuladas.
            */
            if (index == 2)
            {
                
                                /*
                 * ========================================================
                 * VALIDAR CONFIGURACIÓN TENSORRT
                 * ========================================================
                 */
                const QString enginePath =
                    configYoloEngineEdit
                        ->text()
                        .trimmed();


                bool tensorRtConfigValid =
                    true;


                if (enginePath.isEmpty())
                {
                    qWarning(
                        "TensorRT: no se configuró ningún engine"
                    );

                    addLogMessage(
                        "TensorRT: no se configuró ningún engine"
                    );

                    tensorRtConfigValid =
                        false;
                }
                else if (!QFileInfo::exists(
                             enginePath
                         ))
                {
                    qWarning(
                        "TensorRT: el engine no existe: %s",
                        qPrintable(enginePath)
                    );

                    addLogMessage(
                        QString(
                            "TensorRT: el engine no existe: %1"
                        ).arg(
                            enginePath
                        )
                    );

                    tensorRtConfigValid =
                        false;
                }
                else
                {
                    addLogMessage(
                        QString(
                            "TensorRT: engine encontrado: %1"
                        ).arg(
                            enginePath
                        )
                    );
                }
                /*
                * Invalidar cualquier IMU Hagie simulada
                * al entrar en modo de cámaras reales.
                */

                if (vision3DWorker != nullptr)
                {
                    vision3DWorker->clearMachineOrientationOverride();
                }
                
                /*
                * Actualizar el cache de cámaras ZED
                * antes de iniciar visión real.
                */
                refreshZedCameraDetection();
                
                /*
                * Los resultados vendrán desde
                * las cámaras ZED reales.
                */
                visionHeightSource->setSourceMode(
                    VisionHeightSource::SourceMode::EXTERNAL
                );


                if (vision3DWorker == nullptr)
                {
                    return;
                }


                /*
                * Detener antes de reemplazar fuentes.
                */
                vision3DWorker->stop();

                


                /*
                * Al entrar en modo REAL eliminamos
                * todas las fuentes RGB anteriores.
                *
                * Esto evita mezclar:
                *
                * - frontales ZED reales
                * - traseras simuladas
                */
                for (std::size_t camera = 0;
                    camera < RgbCameraWorker::CAMERA_COUNT;
                    ++camera)
                {
                    rgbCameraWorker.clearFrameSource(
                        camera
                    );
                }


                /*
                * Detectar las ZED físicas disponibles.
                */
                const auto& detectedSerials =
                    detectedZedSerialNumbers;


                std::size_t usableCameraCount =
                    0;


                for (std::size_t camera = 0;
                    camera < Vision3DProcessor::CAMERA_COUNT;
                    ++camera)
                {
                    /*
                    * Limpiar cualquier fuente anterior.
                    */
                    vision3DWorker->clearPointCloudSource(
                        camera
                    );


                    /*
                    * Si la cámara está deshabilitada,
                    * se ignora completamente.
                    */
                    if (!visionCameraConfigs[camera].enabled)
                    {
                        qInfo(
                            "Camera %zu: DESHABILITADA",
                            camera + 1
                        );

                        continue;
                    }


                    const uint32_t serial =
                        visionCameraSerialNumbers[camera];


                    /*
                    * Cámara habilitada pero sin serial.
                    */
                    if (serial == 0)
                    {
                        qWarning(
                            "Camera %zu habilitada pero sin serial ZED configurado",
                            camera + 1
                        );

                        continue;
                    }


                    /*
                    * Verificar si esa ZED está físicamente presente.
                    */
                    bool physicallyDetected =
                        false;


                    for (uint32_t detectedSerial :
                        detectedSerials)
                    {
                        if (detectedSerial == serial)
                        {
                            physicallyDetected =
                                true;

                            break;
                        }
                    }


                    if (!physicallyDetected)
                    {
                        qWarning(
                            "Camera %zu habilitada pero NO ENCONTRADA - Serial %u",
                            camera + 1,
                            serial
                        );

                        /*
                        * No bloqueamos las demás cámaras.
                        */
                        continue;
                    }


                    /*
                    * Instalar la fuente ZED real.
                    */
                    auto source =
                        std::make_unique<
                            ZedGmslPointCloudSource
                        >(
                            camera,
                            serial,
                            configCameraFpsCombo
                                ->currentData()
                                .toInt(),
                            configCameraResolutionCombo
                                ->currentData()
                                .toString()
                                .toStdString(),
                            configCameraTimeoutSpin
                                ->value(),
                            configCameraAutoReconnectCheck
                                ->isChecked(),
                            configCameraReconnectIntervalSpin
                                ->value()
                        );

                    auto sharedRgbFrame =
                        source->getSharedRgbFrame();


                    auto rgbSource =
                        std::make_unique<
                            ZedGmslRgbFrameSource
                        >(
                            camera,
                            sharedRgbFrame
                        );


                    if (!rgbCameraWorker.setFrameSource(
                            camera,
                            std::move(rgbSource)
                        ))
                    {
                        qWarning(
                            "No se pudo instalar RGB ZED Camera %zu - Serial %u",
                            camera + 1,
                            serial
                        );

                        continue;
                    }


                    if (!vision3DWorker->setPointCloudSource(
                            camera,
                            std::move(source)
                        ))
                    {
                        qWarning(
                            "No se pudo instalar ZED Camera %zu - Serial %u",
                            camera + 1,
                            serial
                        );

                        rgbCameraWorker.clearFrameSource(
                            camera
                        );

                        continue;
                    }


                    ++usableCameraCount;


                    qInfo(
                        "Camera %zu lista para visión - Serial %u",
                        camera + 1,
                        serial
                    );
                }

                                /*
                * ========================================================
                * CÁMARAS TRASERAS RGB
                * ========================================================
                *
                * rearRgbCameraSerialNumbers[0] -> Cámara física 6
                * rearRgbCameraSerialNumbers[1] -> Cámara física 7
                *
                * Se utilizan solamente para RGB.
                * No generan nube de puntos.
                */
                for (std::size_t rearCamera = 0;
                    rearCamera < rearRgbCameraSerialNumbers.size();
                    ++rearCamera)
                {
                    /*
                    * Índice lógico dentro de las siete cámaras:
                    *
                    * 5 -> Cámara 6
                    * 6 -> Cámara 7
                    */
                    const std::size_t camera =
                        Vision3DProcessor::CAMERA_COUNT +
                        rearCamera;


                    const uint32_t serial =
                        rearRgbCameraSerialNumbers[
                            rearCamera
                        ];


                    /*
                    * Cámara trasera sin serial configurado.
                    */
                    if (serial == 0)
                    {
                        qWarning(
                            "Camera %zu trasera RGB sin serial ZED configurado",
                            camera + 1
                        );

                        continue;
                    }


                    /*
                    * Verificar que la ZED esté físicamente presente.
                    */
                    bool physicallyDetected =
                        false;


                    for (uint32_t detectedSerial :
                        detectedSerials)
                    {
                        if (detectedSerial == serial)
                        {
                            physicallyDetected =
                                true;

                            break;
                        }
                    }


                    if (!physicallyDetected)
                    {
                        qWarning(
                            "Camera %zu trasera RGB NO ENCONTRADA - Serial %u",
                            camera + 1,
                            serial
                        );

                        continue;
                    }


                    /*
                    * Abrir la ZED trasera solamente como fuente RGB.
                    */
                    auto rgbSource =
                        std::make_unique<
                            ZedGmslRgbOnlyFrameSource
                        >(
                            camera,
                            serial,
                            configCameraFpsCombo
                                ->currentData()
                                .toInt(),
                            configCameraResolutionCombo
                                ->currentData()
                                .toString()
                                .toStdString(),
                            configCameraTimeoutSpin
                                ->value(),
                            configCameraAutoReconnectCheck
                                ->isChecked(),
                            configCameraReconnectIntervalSpin
                                ->value()
                        );


                    if (!rgbCameraWorker.setFrameSource(
                            camera,
                            std::move(rgbSource)
                        ))
                    {
                        qWarning(
                            "No se pudo instalar RGB ZED trasera Camera %zu - Serial %u",
                            camera + 1,
                            serial
                        );

                        continue;
                    }


                    qInfo(
                        "Camera %zu trasera RGB lista - Serial %u",
                        camera + 1,
                        serial
                    );
                }        
                /*
                * Arrancar si existe al menos
                * una cámara utilizable.
                */
                if (usableCameraCount > 0)
                {
                    if (!vision3DWorker->start())
                    {
                        qWarning(
                            "No se pudo iniciar Vision3DWorker "
                            "con cámaras ZED GMSL2"
                        );
                    }
                    else
                    {
                        qInfo(
                            "Vision3DWorker iniciado con %zu cámara(s)",
                            usableCameraCount
                        );


                        /*
                        * ========================================================
                        * INICIAR DETECTOR YOLO TENSORRT
                        * ========================================================
                        */
                                                if (tasselDetectionEnabled && tensorRtConfigValid)
                        {
                            const int formatValue =
                                configYoloFormatCombo
                                    ->currentData()
                                    .toInt();


                            const auto outputFormat =
                                static_cast<
                                    TensorRtTasselDetector::
                                        ModelOutputFormat
                                >(
                                    formatValue
                                );


                            const QByteArray enginePathUtf8 =
                                enginePath.toUtf8();


                            if (!yoloInferenceWorker.initialize(
                                enginePathUtf8.constData(),
                                outputFormat,
                                static_cast<float>(
                                    configYoloConfidenceSpin->value()
                                ),
                                static_cast<float>(
                                    configYoloNmsSpin->value()
                                )
                            ))
                            {
                                qWarning(
                                    "TensorRT: no se pudo inicializar "
                                    "el detector de panojas"
                                );

                                addLogMessage(
                                    "TensorRT: no se pudo inicializar "
                                    "el detector de panojas"
                                );
                            }
                            else if (!yoloInferenceWorker.start())
                            {
                                qWarning(
                                    "TensorRT: no se pudo iniciar "
                                    "YoloInferenceWorker"
                                );

                                addLogMessage(
                                    "TensorRT: no se pudo iniciar "
                                    "YoloInferenceWorker"
                                );
                            }
                            else
                            {
                                qInfo(
                                    "TensorRT: detector de panojas iniciado"
                                );

                                addLogMessage(
                                    "TensorRT: detector de panojas iniciado"
                                );
                            }
                        }
                    }
                }
                else
                
                {
                    qWarning(
                        "No hay cámaras ZED habilitadas y disponibles"
                    );

                    addLogMessage(
                        "Visión 3D: no hay cámaras ZED habilitadas y disponibles"
                    );
                }


                return;
            }
        }
    );
    
    visionSourceLayout->addWidget(
        visionSourceLabel
    );

    visionSourceLayout->addWidget(
        configVisionSourceCombo
    );

    visionSourceLayout->addStretch();

    generalPageLayout->addWidget(
        visionSourceFrame
    );

    // Prueba RGB-D separada de la configuracion y del control de la maquina.
    auto *rgbdPlaybackButton = new QPushButton(
        "Probar grabación ZED (SVO2)…", generalPage);
    generalPageLayout->addWidget(rgbdPlaybackButton);
    rgbdPlaybackButton->setVisible(configVisionSourceCombo->currentIndex() == 1);
    connect(configVisionSourceCombo,
            QOverload<int>::of(&QComboBox::currentIndexChanged),
            rgbdPlaybackButton, [rgbdPlaybackButton](int index) {
        rgbdPlaybackButton->setVisible(index == 1);
    });
    connect(rgbdPlaybackButton, &QPushButton::clicked, this, [this]() {
        openRgbdPlaybackDialog(this);
    });

    videoRgbControls = new VideoRgbControls(generalPage);
    generalPageLayout->addWidget(videoRgbControls);
    videoRgbControls->setVisible(configVisionSourceCombo->currentIndex() == 1);
    videoRgbControls->pythonPath = [this]() { return configYoloPythonEdit->text(); };
    videoRgbControls->onStarted = [this](std::size_t camera) {
        if (!tasselDetectionEnabled)
        {
            addLogMessage(
                "IA: habilitar deteccion de panojas primero");
            return false;
        }

        const QString enginePath =
            configYoloEngineEdit->text().trimmed();

        if (!QFileInfo(enginePath).isFile())
            return false;

        saveConfiguration();
        yoloInferenceWorker.stop();
        yoloInferenceWorker.clearVideoCamera();

        lastConsumedYoloTimestamp.fill(0);
        tasselHeightFrames = {};
        tasselCounter.reset();
        tasselVerifier.reset();

        videoCameraIndex = camera;
        videoFrameCache =
            std::make_shared<VideoRgbFrameSource::Cache>();

        rgbCameraWorker.setFrameSource(
            camera,
            std::make_unique<VideoRgbFrameSource>(
                camera, videoFrameCache));

        videoRgbActive = true;

        const auto outputFormat =
            static_cast<TensorRtTasselDetector::ModelOutputFormat>(
                configYoloFormatCombo->currentData().toInt());

        const QByteArray path = enginePath.toUtf8();

        const bool initialized =
            yoloInferenceWorker.initialize(
                path.constData(),
                outputFormat,
                static_cast<float>(
                    configYoloConfidenceSpin->value()),
                static_cast<float>(
                    configYoloNmsSpin->value()));

        yoloInferenceWorker.setVideoCamera(camera);

        yoloInferenceWorker.setFrameInterval(
            static_cast<std::size_t>(
                configAiFrameIntervalSpin->value()));

        if (initialized && yoloInferenceWorker.start())
            return true;

        videoRgbControls->onStopped();
        yoloInferenceWorker.clearVideoCamera();
        return false;
    };
    videoRgbControls->onFrame = [this](const RgbFrameSource::Frame& frame) {
        if (videoRgbActive && videoFrameCache) videoFrameCache->publish(frame);
    };
    videoRgbControls->frameConsumed = [this]() {
        return videoFrameCache && videoFrameCache->isConsumed();
    };
    videoRgbControls->detectorError = [this]() {
        return QString::fromStdString(yoloInferenceWorker.error());
    };
    videoRgbControls->onStopped = [this]() {
        if (!videoRgbActive) return;
        yoloInferenceWorker.stop();
        yoloInferenceWorker.clearVideoCamera();
        rgbCameraWorker.setFrameSource(videoCameraIndex,
            std::make_unique<SimulatedRgbFrameSource>(videoCameraIndex));
        videoRgbActive = false;
        videoFrameCache.reset();
        lastConsumedYoloTimestamp.fill(0);
        tasselHeightFrames = {};
        tasselCounter.reset();
        tasselVerifier.reset();
    };
    connect(configVisionSourceCombo, QOverload<int>::of(&QComboBox::currentIndexChanged),
            videoRgbControls, [this](int index) {
        videoRgbControls->setVisible(index == 1);
    });


        /*
     * ========================================================
     * DETECTOR DE PANOJAS - TENSORRT
     * ========================================================
     */
    QFrame *yoloConfigFrame =
        new QFrame();

    yoloConfigFrame->setFrameShape(
        QFrame::StyledPanel
    );


    QVBoxLayout *yoloConfigLayout =
        new QVBoxLayout(
            yoloConfigFrame
        );


    QLabel *yoloConfigTitle =
        new QLabel(
            "DETECTOR DE PANOJAS"
        );

    yoloConfigTitle->setAlignment(
        Qt::AlignCenter
    );

    yoloConfigTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    yoloConfigLayout->addWidget(
        yoloConfigTitle
    );

    configTasselDetectionCheck =
        new QCheckBox("Habilitar detección de panojas");

    configTasselDetectionCheck->setChecked(false);

    yoloConfigLayout->addWidget(
        configTasselDetectionCheck);

    connect(
        configTasselDetectionCheck,
        &QCheckBox::toggled,
        this,
        [this](bool enabled)
        {
            tasselDetectionEnabled = enabled;

            if (videoRgbControls)
                videoRgbControls->stopVideo();

            yoloInferenceWorker.stop();
            yoloInferenceWorker.clearVideoCamera();

            lastConsumedYoloTimestamp.fill(0);
            tasselHeightFrames = {};
            tasselCounter.reset();
            tasselVerifier.reset();

            if (state != nullptr)
            {
                auto system = state->getSystemState();
                system.ai_running = false;
                state->setSystemState(system);
            }

            if (!enabled)
            {
                addLogMessage(
                    "IA: deteccion de panojas deshabilitada");
                return;
            }

            if (configVisionSourceCombo->currentIndex() != 2)
                return;

            const QString enginePath =
                configYoloEngineEdit->text().trimmed();

            if (!QFileInfo(enginePath).isFile())
            {
                addLogMessage("IA: engine no encontrado");
                return;
            }

            const auto format =
                static_cast<
                    TensorRtTasselDetector::ModelOutputFormat
                >(configYoloFormatCombo->currentData().toInt());

            const QByteArray path = enginePath.toUtf8();

            yoloInferenceWorker.setFrameInterval(
                static_cast<std::size_t>(
                    configAiFrameIntervalSpin->value()));

            if (yoloInferenceWorker.initialize(
                    path.constData(),
                    format,
                    static_cast<float>(
                        configYoloConfidenceSpin->value()),
                    static_cast<float>(
                        configYoloNmsSpin->value()))
                && yoloInferenceWorker.start())
            {
                addLogMessage("IA: detector de panojas iniciado");
            }
            else
            {
                addLogMessage("IA: error al iniciar detector");
            }
        });



    /*
     * Formato de salida YOLO.
     */
    QHBoxLayout *yoloFormatLayout =
        new QHBoxLayout();

    QLabel *yoloFormatLabel =
        new QLabel(
            "Formato de salida TensorRT:"
        );

    configYoloFormatCombo =
        new QComboBox();

    configYoloFormatCombo->addItem(
        "AUTO",
        static_cast<int>(
            TensorRtTasselDetector::
                ModelOutputFormat::Auto
        )
    );

    configYoloFormatCombo->addItem(
        "YOLO MODERNO RAW",
        static_cast<int>(
            TensorRtTasselDetector::
                ModelOutputFormat::ModernRaw
        )
    );

    configYoloFormatCombo->addItem(
        "YOLOv5 RAW",
        static_cast<int>(
            TensorRtTasselDetector::
                ModelOutputFormat::YoloV5Raw
        )
    );

    configYoloFormatCombo->addItem(
        "END-TO-END NMS",
        static_cast<int>(
            TensorRtTasselDetector::
                ModelOutputFormat::EndToEndNms
        )
    );


    yoloFormatLayout->addWidget(
        yoloFormatLabel
    );

    yoloFormatLayout->addWidget(
        configYoloFormatCombo
    );

    yoloFormatLayout->addStretch();

    yoloConfigLayout->addLayout(
        yoloFormatLayout
    );


    /*
     * Ruta del engine TensorRT.
     */
    QHBoxLayout *yoloEngineLayout =
        new QHBoxLayout();

    QLabel *yoloEngineLabel =
        new QLabel(
            "Engine TensorRT:"
        );

    configYoloEngineEdit =
        new QLineEdit();

    configYoloEngineEdit->setPlaceholderText(
        "/ruta/al/modelo.engine"
    );


    yoloEngineLayout->addWidget(
        yoloEngineLabel
    );

    yoloEngineLayout->addWidget(
        configYoloEngineEdit,
        1
    );

    yoloConfigLayout->addLayout(
        yoloEngineLayout
    );

        /*
     * Confianza mínima.
     */
    QHBoxLayout *yoloConfidenceLayout =
        new QHBoxLayout();

    QLabel *yoloConfidenceLabel =
        new QLabel(
            "Confianza mínima:"
        );

    configYoloConfidenceSpin =
        new QDoubleSpinBox();

    configYoloConfidenceSpin->setRange(
        0.0,
        1.0
    );

    configYoloConfidenceSpin->setDecimals(
        2
    );

    configYoloConfidenceSpin->setSingleStep(
        0.05
    );

    configYoloConfidenceSpin->setValue(
        0.25
    );


    yoloConfidenceLayout->addWidget(
        yoloConfidenceLabel
    );

    yoloConfidenceLayout->addWidget(
        configYoloConfidenceSpin
    );

    yoloConfidenceLayout->addStretch();

    yoloConfigLayout->addLayout(
        yoloConfidenceLayout
    );


    /*
     * Umbral IoU para NMS.
     */
    QHBoxLayout *yoloNmsLayout =
        new QHBoxLayout();

    QLabel *yoloNmsLabel =
        new QLabel(
            "NMS IoU:"
        );

    configYoloNmsSpin =
        new QDoubleSpinBox();

    configYoloNmsSpin->setRange(
        0.0,
        1.0
    );

    configYoloNmsSpin->setDecimals(
        2
    );

    configYoloNmsSpin->setSingleStep(
        0.05
    );

    configYoloNmsSpin->setValue(
        0.45
    );


    yoloNmsLayout->addWidget(
        yoloNmsLabel
    );

    yoloNmsLayout->addWidget(
        configYoloNmsSpin
    );

    yoloNmsLayout->addStretch();

    yoloConfigLayout->addLayout(
        yoloNmsLayout
    );


    const auto detectorPathRow = [this, yoloConfigLayout](const QString& label, const QString& filter) {
        auto *row = new QHBoxLayout();
        row->addWidget(new QLabel(label));
        auto *edit = new QLineEdit();
        row->addWidget(edit, 1);
        auto *browse = new QPushButton("Elegir…");
        row->addWidget(browse);
        connect(browse, &QPushButton::clicked, this, [this, edit, filter]() {
            const auto path = QFileDialog::getOpenFileName(this, "Detector de panojas", edit->text(), filter);
            if (!path.isEmpty()) edit->setText(path);
        });
        yoloConfigLayout->addLayout(row);
        return edit;
    };
    configYoloOnnxEdit = detectorPathRow("Modelo ONNX (CPU):", "Modelo ONNX (*.onnx)");
    configYoloPythonEdit = detectorPathRow("Python CPU:", "Todos (*)");
    const auto applyThresholds = [this](double) {
        yoloInferenceWorker.setThresholds(static_cast<float>(configYoloConfidenceSpin->value()),
                                         static_cast<float>(configYoloNmsSpin->value()));
    };
    connect(configYoloConfidenceSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, applyThresholds);
    connect(configYoloNmsSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, applyThresholds);

    const auto updateDetectorControls =
        [this, yoloConfigFrame](bool enabled)
        {
            for (auto *widget :
                 yoloConfigFrame->findChildren<QWidget*>())
            {
                if (widget != configTasselDetectionCheck)
                    widget->setEnabled(enabled);
            }
        };

    connect(
        configTasselDetectionCheck,
        &QCheckBox::toggled,
        this,
        updateDetectorControls);

    updateDetectorControls(
        configTasselDetectionCheck->isChecked());

    generalPageLayout->addWidget(
        yoloConfigFrame
    );

    generalPageLayout->addStretch();

    /*
    * ========================================================
    * CONFIGURACIÓN DE CÁMARAS 3D
    * ========================================================
    */
    QFrame *visionCameraFrame =
        new QFrame();

    visionCameraFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QVBoxLayout *visionCameraMainLayout =
        new QVBoxLayout(
            visionCameraFrame
        );


    QLabel *visionCameraTitle =
        new QLabel(
            "CONFIGURACIÓN DE CÁMARAS 3D"
        );

    visionCameraTitle->setAlignment(
        Qt::AlignCenter
    );

    visionCameraTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    visionCameraMainLayout->addWidget(
        visionCameraTitle
    );


    /*
    * Selector de cámara.
    */
    QHBoxLayout *cameraSelectorLayout =
        new QHBoxLayout();

    QLabel *cameraSelectorLabel =
        new QLabel(
            "Cámara:"
        );

    configVisionCameraCombo =
        new QComboBox();

    for (std::size_t camera = 0;
        camera < Vision3DProcessor::CAMERA_COUNT;
        ++camera)
    {
        configVisionCameraCombo->addItem(
            QString("CÁMARA %1")
                .arg(camera + 1),
            static_cast<int>(camera)
        );
    }

    connect(
        configVisionCameraCombo,
        QOverload<int>::of(
            &QComboBox::currentIndexChanged
        ),
        this,
        [this](int index)
        {
            if (index < 0)
            {
                return;
            }


            std::size_t newCamera =
                static_cast<std::size_t>(
                    index
                );


            if (newCamera >=
                Vision3DProcessor::CAMERA_COUNT)
            {
                return;
            }


            /*
            * Guardar en memoria los valores
            * de la cámara que estábamos editando.
            */
            saveVisionCameraFromWidgets(
                currentVisionCamera
            );


            /*
            * Cambiar de cámara.
            */
            currentVisionCamera =
                newCamera;


            /*
            * Mostrar los valores propios
            * de la nueva cámara.
            */
            loadVisionCameraIntoWidgets(
                currentVisionCamera
            );
        }
    );

    cameraSelectorLayout->addWidget(
        cameraSelectorLabel
    );

    cameraSelectorLayout->addWidget(
        configVisionCameraCombo
    );

    cameraSelectorLayout->addStretch();

    visionCameraMainLayout->addLayout(
        cameraSelectorLayout
    );

    /*
    * Número de serie ZED.
    */
    QHBoxLayout *cameraSerialLayout =
        new QHBoxLayout();

    QLabel *cameraSerialLabel =
        new QLabel(
            "Serial ZED:"
        );

    configVisionCameraSerial =
        new QSpinBox();

    configVisionCameraSerial->setRange(
        0,
        999999999
    );

    configVisionCameraSerial->setSpecialValueText(
        "NO CONFIGURADO"
    );

    cameraSerialLayout->addWidget(
        cameraSerialLabel
    );

    cameraSerialLayout->addWidget(
        configVisionCameraSerial
    );

    cameraSerialLayout->addStretch();

    visionCameraMainLayout->addLayout(
        cameraSerialLayout
    );

    /*
    * Estado de detección de la cámara seleccionada.
    */
    configVisionCameraStatusLabel =
        new QLabel(
            "Estado ZED: NO DETECTADA"
        );

    configHagieImuLabel =
        new QLabel(
            "IMU Hagie: NO DISPONIBLE"
        );

    configVisionCameraImuLabel =
        new QLabel(
            "IMU cámara: NO DISPONIBLE"
        );

    configVisionCameraMountingErrorLabel =
        new QLabel(
            "Error montaje: NO DISPONIBLE"
        );

    configHagieImuLabel->setStyleSheet(
        "font-weight: bold;"
    );

    configVisionCameraImuLabel->setStyleSheet(
        "font-weight: bold;"
    );

    configVisionCameraMountingErrorLabel->setStyleSheet(
        "font-weight: bold;"
    );

    configVisionCameraStatusLabel->setStyleSheet(
        "font-weight: bold;"
    );


    /*
    * Botón de detección automática.
    */
    configVisionDetectButton =
        new QPushButton(
            "DETECTAR CÁMARAS ZED"
        );

    visionCameraMainLayout->addWidget(
        configVisionCameraStatusLabel
    );

   
    visionCameraMainLayout->addWidget(
        configHagieImuLabel
    );

    visionCameraMainLayout->addWidget(
        configVisionCameraImuLabel
    );

    visionCameraMainLayout->addWidget(
        configVisionCameraMountingErrorLabel
    );

   
    visionCameraMainLayout->addWidget(
        configVisionDetectButton
    );


    /*
    * Seriales ZED detectados pero todavía
    * no asignados a ninguna cámara lógica.
    */
    QHBoxLayout *detectedSerialLayout =
        new QHBoxLayout();

    QLabel *detectedSerialLabel =
        new QLabel(
            "ZED nueva detectada:"
        );

    configVisionDetectedSerialCombo =
        new QComboBox();

    configVisionDetectedSerialCombo->setEnabled(
        false
    );

    detectedSerialLayout->addWidget(
        detectedSerialLabel
    );

    detectedSerialLayout->addWidget(
        configVisionDetectedSerialCombo
    );

    detectedSerialLayout->addStretch();

    visionCameraMainLayout->addLayout(
        detectedSerialLayout
    );


    /*
    * Asignar la ZED seleccionada a la
    * cámara lógica actualmente seleccionada.
    */
    configVisionAssignDetectedButton =
        new QPushButton(
            "ASIGNAR A CÁMARA SELECCIONADA"
        );

    configVisionAssignDetectedButton->setEnabled(
        false
    );

    visionCameraMainLayout->addWidget(
        configVisionAssignDetectedButton
    );

    /*
    * ========================================================
    * DETECCIÓN AUTOMÁTICA DE CÁMARAS ZED
    * ========================================================
    */
   
    connect(
        configVisionDetectButton,
        &QPushButton::clicked,
        this,
        [this]()
        {
            refreshZedCameraDetection();
        }
    );

        connect(
            configVisionAssignDetectedButton,
            &QPushButton::clicked,
            this,
            [this]()
            {
                if (configVisionDetectedSerialCombo == nullptr)
                {
                    return;
                }


                if (configVisionDetectedSerialCombo->count() == 0)
                {
                    return;
                }


                uint32_t newSerial =
                    static_cast<uint32_t>(
                        configVisionDetectedSerialCombo
                            ->currentData()
                            .toULongLong()
                    );


                if (newSerial == 0)
                {
                    return;
                }


                /*
                * Asignar a la cámara lógica seleccionada.
                */
                visionCameraSerialNumbers[
                    currentVisionCamera
                ] =
                    newSerial;


                /*
                * Reflejarlo inmediatamente
                * en el campo de la GUI.
                */
                configVisionCameraSerial->setValue(
                    static_cast<int>(
                        newSerial
                    )
                );


                /*
                * Guardar configuración.
                */
                saveConfiguration();


                /*
                * Mostrar estado actualizado.
                */
                configVisionCameraStatusLabel->setText(
                    QString(
                        "Estado ZED: ASIGNADA - Serial %1"
                    ).arg(
                        newSerial
                    )
                );


                /*
                * Quitar esta cámara de la lista
                * de nuevas disponibles.
                */
                int currentIndex =
                    configVisionDetectedSerialCombo
                        ->currentIndex();


                if (currentIndex >= 0)
                {
                    configVisionDetectedSerialCombo
                        ->removeItem(
                            currentIndex
                        );
                }


                bool hasRemaining =
                    configVisionDetectedSerialCombo
                        ->count() > 0;


                configVisionDetectedSerialCombo
                    ->setEnabled(
                        hasRemaining
                    );


                configVisionAssignDetectedButton
                    ->setEnabled(
                        hasRemaining
                    );


                qInfo(
                    "ZED serial %u asignada a Camera %zu",
                    newSerial,
                    currentVisionCamera + 1
                );
            }
        );
    

    
    


    /*
    * Cámara habilitada.
    */
    configVisionCameraEnabled =
        new QCheckBox(
            "Cámara habilitada"
        );

    visionCameraMainLayout->addWidget(
        configVisionCameraEnabled
    );


    /*
    * Cuerpos atendidos por la cámara.
    */
    QLabel *cameraBodiesLabel =
        new QLabel(
            "Cuerpos atendidos:"
        );

    visionCameraMainLayout->addWidget(
        cameraBodiesLabel
    );

    QHBoxLayout *cameraBodiesLayout =
        new QHBoxLayout();

    for (std::size_t body = 0;
        body < HagieState::BODY_COUNT;
        ++body)
    {
        configVisionCameraBodyChecks[body] =
            new QCheckBox(
                QString("C%1")
                    .arg(body + 1)
            );

        cameraBodiesLayout->addWidget(
            configVisionCameraBodyChecks[body]
        );
    }

    cameraBodiesLayout->addStretch();

    visionCameraMainLayout->addLayout(
        cameraBodiesLayout
    );


    /*
    * Geometría física de cámara.
    */
    QGridLayout *cameraGeometryLayout =
        new QGridLayout();


    QLabel *cameraPositionXLabel =
        new QLabel(
            "Posición X (mm)"
        );

    configVisionCameraPositionX =
        new QDoubleSpinBox();

        

    configVisionCameraPositionX->setRange(
        -20000.0,
        20000.0
    );

    configVisionCameraPositionX->setDecimals(
        1
    );


    QLabel *cameraPositionYLabel =
        new QLabel(
            "Posición Y (mm)"
        );

    configVisionCameraPositionY =
        new QDoubleSpinBox();

    configVisionCameraPositionY->setRange(
        -20000.0,
        20000.0
    );

    configVisionCameraPositionY->setDecimals(
        1
    );




    QLabel *cameraPositionZLabel =
        new QLabel(
            "Posición Z (mm)"
        );

    configVisionCameraPositionZ =
        new QDoubleSpinBox();

    configVisionCameraPositionZ->setRange(
        -5000.0,
        10000.0
    );

    configVisionCameraPositionZ->setDecimals(
        1
    );


    QLabel *cameraHeightLabel =
        new QLabel(
            "Altura cámara/piso (mm)"
        );

    configVisionCameraHeight =
        new QDoubleSpinBox();

    configVisionCameraHeight->setRange(
        0.0,
        10000.0
    );

    configVisionCameraHeight->setDecimals(
        1
    );


    QLabel *cameraRollLabel =
        new QLabel(
            "Roll montaje (°)"
        );

    configVisionCameraRoll =
        new QDoubleSpinBox();

    configVisionCameraRoll->setRange(
        -180.0,
        180.0
    );

    configVisionCameraRoll->setDecimals(
        2
    );


    QLabel *cameraPitchLabel =
        new QLabel(
            "Pitch montaje (°)"
        );

    configVisionCameraPitch =
        new QDoubleSpinBox();

    configVisionCameraPitch->setRange(
        -180.0,
        180.0
    );

    configVisionCameraPitch->setDecimals(
        2
    );
    
    auto updateCurrentCameraPosition =
        [this]()
        {
            if (currentVisionCamera >=
                Vision3DProcessor::CAMERA_COUNT)
            {
                return;
            }

            auto &config =
                visionCameraConfigs[
                    currentVisionCamera
                ];

            config.geometry.position_x_mm =
                static_cast<float>(
                    configVisionCameraPositionX
                        ->value()
                );

            config.geometry.position_y_mm =
                static_cast<float>(
                    configVisionCameraPositionY
                        ->value()
                );

            updateMachineCameraReference();
        };


    connect(
        configVisionCameraPositionX,
        &QDoubleSpinBox::valueChanged,
        this,
        [updateCurrentCameraPosition](double)
        {
            updateCurrentCameraPosition();
        }
    );

    connect(
        configVisionCameraPositionY,
        &QDoubleSpinBox::valueChanged,
        this,
        [updateCurrentCameraPosition](double)
        {
            updateCurrentCameraPosition();
        }
    );


    cameraGeometryLayout->addWidget(
        cameraPositionXLabel,
        0,
        0
    );

    cameraGeometryLayout->addWidget(
        configVisionCameraPositionX,
        0,
        1
    );

    cameraGeometryLayout->addWidget(
        cameraPositionYLabel,
        0,
        2
    );

    cameraGeometryLayout->addWidget(
        configVisionCameraPositionY,
        0,
        3
    );


    cameraGeometryLayout->addWidget(
        cameraPositionZLabel,
        1,
        0
    );

    cameraGeometryLayout->addWidget(
        configVisionCameraPositionZ,
        1,
        1
    );

    cameraGeometryLayout->addWidget(
        cameraHeightLabel,
        1,
        2
    );

    cameraGeometryLayout->addWidget(
        configVisionCameraHeight,
        1,
        3
    );


    cameraGeometryLayout->addWidget(
        cameraRollLabel,
        2,
        0
    );

    cameraGeometryLayout->addWidget(
        configVisionCameraRoll,
        2,
        1
    );

    cameraGeometryLayout->addWidget(
        cameraPitchLabel,
        2,
        2
    );

    cameraGeometryLayout->addWidget(
        configVisionCameraPitch,
        2,
        3
    );


    visionCameraMainLayout->addLayout(
        cameraGeometryLayout
    );


    /*
    * Agregar panel completo a Configuración.
    */
    camerasPageLayout->addWidget(
        visionCameraFrame
    );

    camerasPageLayout->addStretch();

    QGridLayout *bodyGrid =
        new QGridLayout();

    QGridLayout *regionGrid =
        new QGridLayout();


    for (std::size_t body = 0;
        body < HagieState::BODY_COUNT;
        ++body)
    {
        /*
        * ====================================================
        * PANEL CUERPO / ENCODER
        * ====================================================
        */
        QFrame *frame =
            new QFrame();

        frame->setFrameShape(
            QFrame::StyledPanel
        );

        QVBoxLayout *bodyLayout =
            new QVBoxLayout(
                frame
            );


        QLabel *bodyTitle =
            new QLabel(
                QString("CUERPO %1")
                    .arg(body + 1)
            );

        bodyTitle->setAlignment(
            Qt::AlignCenter
        );

        bodyTitle->setStyleSheet(
            "font-size: 16px;"
            "font-weight: bold;"
        );

        bodyLayout->addWidget(
            bodyTitle
        );


        /*
        * ====================================================
        * PANEL REGIÓN VISIÓN 3D
        * ====================================================
        */
        QFrame *regionFrame =
            new QFrame();

        regionFrame->setFrameShape(
            QFrame::StyledPanel
        );

        QVBoxLayout *regionLayout =
            new QVBoxLayout(
                regionFrame
            );


        QLabel *regionBodyTitle =
            new QLabel(
                QString("CUERPO %1")
                    .arg(body + 1)
            );

        regionBodyTitle->setAlignment(
            Qt::AlignCenter
        );

        regionBodyTitle->setStyleSheet(
            "font-size: 16px;"
            "font-weight: bold;"
        );

        regionLayout->addWidget(
            regionBodyTitle
        );


        /*
        * Altura mínima.
        */
        QLabel *minLabel =
            new QLabel(
                "Altura mínima (mm)"
            );

        configMinHeightSpin[body] =
            new QSpinBox();

        configMinHeightSpin[body]
            ->setRange(
                0,
                3000
            );

        configMinHeightSpin[body]
            ->setValue(
                50
            );


        /*
         * Altura máxima.
         */
        QLabel *maxLabel =
            new QLabel(
                "Altura máxima (mm)"
            );

        configMaxHeightSpin[body] =
            new QSpinBox();

        configMaxHeightSpin[body]
            ->setRange(
                0,
                3000
            );

        configMaxHeightSpin[body]
            ->setValue(
                700
            );


        /*
         * Escala encoder.
         */
        QLabel *scaleLabel =
            new QLabel(
                "Escala encoder (mm/pulso)"
            );

        configEncoderScaleSpin[body] =
            new QDoubleSpinBox();

        configEncoderScaleSpin[body]
            ->setDecimals(5);

        configEncoderScaleSpin[body]
            ->setRange(
                0.00001,
                100.0
            );

        configEncoderScaleSpin[body]
            ->setSingleStep(
                0.001
            );

        configEncoderScaleSpin[body]
            ->setValue(
                1.0
            );


        /*
         * Sentido fijo del encoder.
         *
         * Todos los cuerpos utilizan sentido NORMAL.
         * El combo se mantiene internamente porque forma parte
         * de la configuración existente, pero no se muestra
         * al usuario.
         */
        configEncoderDirectionCombo[body] =
            new QComboBox();

        configEncoderDirectionCombo[body]
            ->addItem(
                "Normal",
                -1
            );


        bodyLayout->addWidget(
            minLabel
        );

        bodyLayout->addWidget(
            configMinHeightSpin[body]
        );

        bodyLayout->addWidget(
            maxLabel
        );

        bodyLayout->addWidget(
            configMaxHeightSpin[body]
        );

        bodyLayout->addWidget(
            scaleLabel
        );

        bodyLayout->addWidget(
            configEncoderScaleSpin[body]
        );

        QLabel *visionOffsetLabel =
            new QLabel(
                "Offset visión 3D (mm)"
            );

        configVisionOffsetSpin[body] =
            new QSpinBox();

        configVisionOffsetSpin[body]
            ->setRange(
                -1000,
                1000
            );

        configVisionOffsetSpin[body]
            ->setSingleStep(
                10
            );

        configVisionOffsetSpin[body]
            ->setValue(
                0
            );

        bodyLayout->addWidget(
            visionOffsetLabel
        );

        bodyLayout->addWidget(
            configVisionOffsetSpin[body]
        );

                 /*
         * ====================================================
         * REGIÓN DE VISIÓN 3D
         * ====================================================
         */

        QLabel *visionRegionTitle =
            new QLabel(
                "Región visión 3D"
            );

        visionRegionTitle->setStyleSheet(
            "font-weight: bold;"
        );


        /*
         * X mínimo.
         */
        QLabel *visionMinXLabel =
            new QLabel(
                "X mínimo (mm)"
            );

        configVisionRegionMinX[body] =
            new QDoubleSpinBox();

        configVisionRegionMinX[body]
            ->setDecimals(0);

        configVisionRegionMinX[body]
            ->setRange(
                -50000.0,
                50000.0
            );

        configVisionRegionMinX[body]
            ->setSingleStep(
                10.0
            );


        /*
         * X máximo.
         */
        QLabel *visionMaxXLabel =
            new QLabel(
                "X máximo (mm)"
            );

        configVisionRegionMaxX[body] =
            new QDoubleSpinBox();

        configVisionRegionMaxX[body]
            ->setDecimals(0);

        configVisionRegionMaxX[body]
            ->setRange(
                -50000.0,
                50000.0
            );

        configVisionRegionMaxX[body]
            ->setSingleStep(
                10.0
            );


        /*
         * Y mínimo.
         */
        QLabel *visionMinYLabel =
            new QLabel(
                "Y mínimo (mm)"
            );

        configVisionRegionMinY[body] =
            new QDoubleSpinBox();

        configVisionRegionMinY[body]
            ->setDecimals(0);

        configVisionRegionMinY[body]
            ->setRange(
                -50000.0,
                50000.0
            );

        configVisionRegionMinY[body]
            ->setSingleStep(
                10.0
            );


        /*
         * Y máximo.
         */
        QLabel *visionMaxYLabel =
            new QLabel(
                "Y máximo (mm)"
            );

        configVisionRegionMaxY[body] =
            new QDoubleSpinBox();

        configVisionRegionMaxY[body]
            ->setDecimals(0);

        configVisionRegionMaxY[body]
            ->setRange(
                -50000.0,
                50000.0
            );

        configVisionRegionMaxY[body]
            ->setSingleStep(
                10.0
            );


        /*
         * Z mínimo.
         */
        QLabel *visionMinZLabel =
            new QLabel(
                "Z mínimo (mm)"
            );

        configVisionRegionMinZ[body] =
            new QDoubleSpinBox();

        configVisionRegionMinZ[body]
            ->setDecimals(0);

        configVisionRegionMinZ[body]
            ->setRange(
                -5000.0,
                20000.0
            );

        configVisionRegionMinZ[body]
            ->setSingleStep(
                10.0
            );


        /*
         * Z máximo.
         */
        QLabel *visionMaxZLabel =
            new QLabel(
                "Z máximo (mm)"
            );

        configVisionRegionMaxZ[body] =
            new QDoubleSpinBox();

        configVisionRegionMaxZ[body]
            ->setDecimals(0);

        configVisionRegionMaxZ[body]
            ->setRange(
                -5000.0,
                20000.0
            );

        configVisionRegionMaxZ[body]
            ->setSingleStep(
                10.0
            );


        /*
         * Cantidad mínima de puntos.
         */
        QLabel *visionMinPointsLabel =
            new QLabel(
                "Puntos mínimos"
            );

        configVisionRegionMinPoints[body] =
            new QSpinBox();

        configVisionRegionMinPoints[body]
            ->setRange(
                1,
                100000
            );


        /*
         * Valores por defecto.
         *
         * Coinciden con Vision3DProcessor.
         */
                const double defaultMinX =
            -3000.0 +
            1000.0 * static_cast<double>(body);

        const double defaultMaxX =
            -2000.0 +
            1000.0 * static_cast<double>(body);


        configVisionRegionMinX[body]
            ->setValue(
                defaultMinX
            );

        configVisionRegionMaxX[body]
            ->setValue(
                defaultMaxX
            );

        configVisionRegionMinY[body]
            ->setValue(
                -10000.0
            );

        configVisionRegionMaxY[body]
            ->setValue(
                10000.0
            );

        configVisionRegionMinZ[body]
            ->setValue(
                0.0
            );

        configVisionRegionMaxZ[body]
            ->setValue(
                5000.0
            );


        /*
         * Agregar controles al panel REGIONES 3D.
         */
        regionLayout->addWidget(
            visionRegionTitle
        );

        regionLayout->addWidget(
            visionMinXLabel
        );

        regionLayout->addWidget(
            configVisionRegionMinX[body]
        );

        regionLayout->addWidget(
            visionMaxXLabel
        );

        regionLayout->addWidget(
            configVisionRegionMaxX[body]
        );

        regionLayout->addWidget(
            visionMinYLabel
        );

        regionLayout->addWidget(
            configVisionRegionMinY[body]
        );

        regionLayout->addWidget(
            visionMaxYLabel
        );

        regionLayout->addWidget(
            configVisionRegionMaxY[body]
        );

        regionLayout->addWidget(
            visionMinZLabel
        );

        regionLayout->addWidget(
            configVisionRegionMinZ[body]
        );

        regionLayout->addWidget(
            visionMaxZLabel
        );

        regionLayout->addWidget(
            configVisionRegionMaxZ[body]
        );

        regionLayout->addWidget(
            visionMinPointsLabel
        );

        regionLayout->addWidget(
            configVisionRegionMinPoints[body]
        );


        /*
         * Agregar cada panel a su grid correspondiente.
         */
        bodyGrid->addWidget(
            frame,
            body / 3,
            body % 3
        );

        regionGrid->addWidget(
            regionFrame,
            body / 3,
            body % 3
        );
    }


    bodiesPageLayout->addLayout(
        bodyGrid
    );

    bodiesPageLayout->addStretch();


    regionsPageLayout->addLayout(
        regionGrid
    );

    /*
    * ========================================================
    * Referencia visual de ejes y regiones
    * ========================================================
    */
    machineReferenceWidget =
        new MachineReferenceWidget();

    machineReferenceWidget->setMinimumHeight(
        320
    );

    regionsPageLayout->addWidget(
        machineReferenceWidget
    );

    /*
    * ========================================================
    * Actualización gráfica de regiones 3D
    * ========================================================
    */
    auto updateMachineReference =
        [this]()
        {
            if (machineReferenceWidget == nullptr)
            {
                return;
            }

            for (int body = 0;
                body < HagieState::BODY_COUNT;
                ++body)
            {
                machineReferenceWidget->setBodyRegion(
                    body,
                    configVisionRegionMinX[body]->value(),
                    configVisionRegionMaxX[body]->value(),
                    configVisionRegionMinY[body]->value(),
                    configVisionRegionMaxY[body]->value()
                );
            }
        };


    for (int body = 0;
        body < HagieState::BODY_COUNT;
        ++body)
    {
        connect(
            configVisionRegionMinX[body],
            &QDoubleSpinBox::valueChanged,
            this,
            [updateMachineReference](double)
            {
                updateMachineReference();
            }
        );

        connect(
            configVisionRegionMaxX[body],
            &QDoubleSpinBox::valueChanged,
            this,
            [updateMachineReference](double)
            {
                updateMachineReference();
            }
        );

        connect(
            configVisionRegionMinY[body],
            &QDoubleSpinBox::valueChanged,
            this,
            [updateMachineReference](double)
            {
                updateMachineReference();
            }
        );

        connect(
            configVisionRegionMaxY[body],
            &QDoubleSpinBox::valueChanged,
            this,
            [updateMachineReference](double)
            {
                updateMachineReference();
            }
        );
    }


    /*
    * Dibujar inicialmente los valores actuales.
    */
    updateMachineReference();

    

    regionsPageLayout->addStretch();


    /*
    * ========================================================
    * PARÁMETROS GLOBALES DE CONTROL Y SEGURIDAD
    * ========================================================
    */

    QFrame *controlFrame =
        new QFrame();

    controlFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QGridLayout *controlLayout =
        new QGridLayout(controlFrame);


    QLabel *controlTitle =
        new QLabel(
            "CONTROL HIDRÁULICO Y SEGURIDAD"
        );

    controlTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    controlLayout->addWidget(
        controlTitle,
        0,
        0,
        1,
        4
    );


    /*
    * K 0x02
    * Umbral mínimo de comando.
    */
    QLabel *moveThresholdLabel =
        new QLabel(
            "Comando mínimo para detectar movimiento"
        );

    configMoveThresholdSpin =
        new QSpinBox();

    configMoveThresholdSpin->setRange(
        1,
        1000
    );

    configMoveThresholdSpin->setValue(
        100
    );


    /*
    * K 0x03
    * Movimiento mínimo esperado.
    */
    QLabel *minMovementLabel =
        new QLabel(
            "Desplazamiento mínimo esperado (mm)"
        );

    configMinMovementSpin =
        new QDoubleSpinBox();

    configMinMovementSpin->setDecimals(
        2
    );

    configMinMovementSpin->setRange(
        0.01,
        100.0
    );

    configMinMovementSpin->setSingleStep(
        0.1
    );

    configMinMovementSpin->setValue(
        2.0
    );


    /*
    * K 0x04
    * Timeout NO_MOVEMENT.
    */
    QLabel *noMovementTimeoutLabel =
        new QLabel(
            "Tiempo máximo sin movimiento (ms)"
        );

    configNoMovementTimeoutSpin =
        new QSpinBox();

    configNoMovementTimeoutSpin->setRange(
        100,
        60000
    );

    configNoMovementTimeoutSpin->setSingleStep(
        100
    );

    configNoMovementTimeoutSpin->setValue(
        1000
    );


    /*
    * K 0x05
    * Timeout de consigna AUTO.
    */
    QLabel *targetTimeoutLabel =
        new QLabel(
            "Tiempo máximo sin nueva consigna AUTO (ms)"
        );

    configTargetTimeoutSpin =
        new QSpinBox();

    configTargetTimeoutSpin->setRange(
        100,
        60000
    );

    configTargetTimeoutSpin->setSingleStep(
        100
    );

    configTargetTimeoutSpin->setValue(
        1000
    );


    /*
    * Primera fila de parámetros.
    */
    controlLayout->addWidget(
        moveThresholdLabel,
        1,
        0
    );

    controlLayout->addWidget(
        configMoveThresholdSpin,
        1,
        1
    );

    controlLayout->addWidget(
        minMovementLabel,
        1,
        2
    );

    controlLayout->addWidget(
        configMinMovementSpin,
        1,
        3
    );


    /*
    * Segunda fila.
    */
    controlLayout->addWidget(
        noMovementTimeoutLabel,
        2,
        0
    );

    controlLayout->addWidget(
        configNoMovementTimeoutSpin,
        2,
        1
    );

    controlLayout->addWidget(
        targetTimeoutLabel,
        2,
        2
    );

    controlLayout->addWidget(
        configTargetTimeoutSpin,
        2,
        3
    );


    /*
     * ========================================================
     * K 0x1A
     * Habilitación individual de cuerpos.
     *
     * Etapa actual:
     * cuerpos 1..3 habilitados
     * cuerpos 4..6 deshabilitados
     * ========================================================
     */

    QLabel *bodyEnableTitle =
        new QLabel(
            "HABILITACIÓN DE CUERPOS"
        );

    bodyEnableTitle->setStyleSheet(
        "font-weight: bold;"
    );

    controlLayout->addWidget(
        bodyEnableTitle,
        3,
        0,
        1,
        4
    );


    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        configBodyEnabledCheck[body] =
            new QCheckBox(
                QString("Cuerpo %1")
                    .arg(body + 1)
            );

        configBodyEnabledCheck[body]
            ->setChecked(
                body < 3
            );

        const int row =
            4 +
            static_cast<int>(body / 3);

        const int column =
            static_cast<int>(body % 3);

        controlLayout->addWidget(
            configBodyEnabledCheck[body],
            row,
            column
        );
    }


    controlPageLayout->addWidget(
        controlFrame
    );

        /*
     * ========================================================
     * Gestión hidráulica
     * ========================================================
     */

    QFrame *anticipationFrame = new QFrame();

    anticipationFrame->setFrameShape(
        QFrame::StyledPanel);

    QVBoxLayout *anticipationLayout =
        new QVBoxLayout(anticipationFrame);

    QLabel *anticipationTitle = new QLabel(
        "ANTICIPACIÓN DEL CONTROL DE ALTURA");

    anticipationTitle->setStyleSheet(
        "font-size: 16px; font-weight: bold;");

    anticipationLayout->addWidget(anticipationTitle);

    anticipationLayout->addWidget(new QLabel(
        "Configuración de anticipación - REAL y SVO2"));

    QComboBox *anticipationBodyCombo = new QComboBox();

    QStackedWidget *anticipationStack =
        new QStackedWidget();

    anticipationLayout->addWidget(anticipationBodyCombo);
    anticipationLayout->addWidget(anticipationStack);

    const char *parameterNames[] = {
        "Distancia efectiva de detección",
        "Velocidad de subida",
        "Velocidad de bajada",
        "Retardo hidráulico",
        "Anticipación de bajada",
        "Banda muerta de simulación"
    };

    const char *units[] = {
        " mm", " mm/s", " mm/s",
        " ms", " ms", " mm"
    };

    const double minimums[] = {
        100, 1, 1, 0, 0, 0
    };

    const double maximums[] = {
        10000, 2000, 2000, 2000, 2000, 100
    };

    for (std::size_t body = 0; body < 6; ++body)
    {
        anticipationBodyCombo->addItem(
            QString("Cuerpo %1").arg(body + 1));

        QWidget *page = new QWidget();

        QGridLayout *layout = new QGridLayout(page);

        const double defaults[] = {
            1500.0,
            body == 5 ? 380.0 : 80.0,
            body == 5 ? 340.0 : 100.0,
            150.0,
            body == 5 ? 150.0 : 0.0,
            10.0
        };

        for (int parameter = 0; parameter < 6; ++parameter)
        {
            auto *spin = new QDoubleSpinBox();

            spin->setDecimals(1);

            spin->setRange(
                minimums[parameter],
                maximums[parameter]);

            spin->setSuffix(units[parameter]);
            spin->setSingleStep(10.0);
            spin->setKeyboardTracking(false);
            spin->setValue(defaults[parameter]);

            configAnticipationSpin[body][parameter] = spin;

            layout->addWidget(
                new QLabel(parameterNames[parameter]),
                parameter, 0);

            layout->addWidget(spin, parameter, 1);

            connect(
                spin,
                &QDoubleSpinBox::valueChanged,
                this,
                [this, body](double)
                {
                    if (body == 5)
                        anticipationPlaybackInitialized = false;
                });
        }

        auto *delay = configAnticipationSpin[body][3];
        auto *down = configAnticipationSpin[body][4];

        down->setMaximum(delay->value());

        connect(
            delay,
            &QDoubleSpinBox::valueChanged,
            down,
            &QDoubleSpinBox::setMaximum);

        anticipationStack->addWidget(page);
    }

    connect(
        anticipationBodyCombo,
        &QComboBox::currentIndexChanged,
        anticipationStack,
        &QStackedWidget::setCurrentIndex);

    anticipationBodyCombo->setCurrentIndex(5);

    controlPageLayout->addWidget(anticipationFrame);

    QFrame *hydraulicFrame =
        new QFrame();

    hydraulicFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QGridLayout *hydraulicLayout =
        new QGridLayout(hydraulicFrame);


    QLabel *hydraulicTitle =
        new QLabel(
            "DISTRIBUCIÓN DE DEMANDA HIDRÁULICA"
        );

    hydraulicTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    hydraulicLayout->addWidget(
        hydraulicTitle,
        0,
        0,
        1,
        4
    );


    QLabel *hydraulicModeLabel =
        new QLabel(
            "Modo"
        );

    configHydraulicModeCombo =
        new QComboBox();

    configHydraulicModeCombo->addItem(
        "NORMAL / DESACTIVADA",
        0
    );

    configHydraulicModeCombo->addItem(
        "BÁSICA",
        1
    );


    QLabel *hydraulicThresholdLabel =
        new QLabel(
            "Umbral demanda fuerte"
        );

    configHydraulicHighThresholdSpin =
        new QSpinBox();

    configHydraulicHighThresholdSpin->setRange(
        1,
        1000
    );

    configHydraulicHighThresholdSpin->setValue(
        700
    );


    QLabel *hydraulicMaxBodiesLabel =
        new QLabel(
            "Máximo de cuerpos con demanda fuerte"
        );

    configHydraulicMaxBodiesSpin =
        new QSpinBox();

    configHydraulicMaxBodiesSpin->setRange(
        1,
        static_cast<int>(
            HagieState::BODY_COUNT
        )
    );

    configHydraulicMaxBodiesSpin->setValue(
        2
    );


    QLabel *hydraulicSecondaryLabel =
        new QLabel(
            "Comando para cuerpos secundarios (%)"
        );

    configHydraulicSecondaryPercentSpin =
        new QSpinBox();

    configHydraulicSecondaryPercentSpin->setRange(
        0,
        100
    );

    configHydraulicSecondaryPercentSpin->setSuffix(
        " %"
    );

    configHydraulicSecondaryPercentSpin->setValue(
        40
    );


    hydraulicLayout->addWidget(
        hydraulicModeLabel,
        1,
        0
    );

    hydraulicLayout->addWidget(
        configHydraulicModeCombo,
        1,
        1
    );

    hydraulicLayout->addWidget(
        hydraulicThresholdLabel,
        1,
        2
    );

    hydraulicLayout->addWidget(
        configHydraulicHighThresholdSpin,
        1,
        3
    );


    hydraulicLayout->addWidget(
        hydraulicMaxBodiesLabel,
        2,
        0
    );

    hydraulicLayout->addWidget(
        configHydraulicMaxBodiesSpin,
        2,
        1
    );

    hydraulicLayout->addWidget(
        hydraulicSecondaryLabel,
        2,
        2
    );

    hydraulicLayout->addWidget(
        configHydraulicSecondaryPercentSpin,
        2,
        3
    );

        /*
     * ========================================================
     * Compensación hidráulica individual
     * ========================================================
     */

    QLabel *compensationTitle =
        new QLabel(
            "COMPENSACIÓN INDIVIDUAL POR CUERPO"
        );

    compensationTitle->setStyleSheet(
        "font-weight: bold;"
    );

    hydraulicLayout->addWidget(
        compensationTitle,
        3,
        0,
        1,
        5
    );


    QLabel *compensationBodyLabel =
        new QLabel("Cuerpo");

    QLabel *compensationUpLabel =
        new QLabel("Comp. subida");

    QLabel *compensationDownLabel =
        new QLabel("Comp. bajada");

    QLabel *minimumCurrentUpLabel =
        new QLabel("I mín. subida");

    QLabel *minimumCurrentDownLabel =
        new QLabel("I mín. bajada");


    hydraulicLayout->addWidget(
        compensationBodyLabel,
        4,
        0
    );

    hydraulicLayout->addWidget(
        compensationUpLabel,
        4,
        1
    );

    hydraulicLayout->addWidget(
        compensationDownLabel,
        4,
        2
    );

    hydraulicLayout->addWidget(
        minimumCurrentUpLabel,
        4,
        3
    );

    hydraulicLayout->addWidget(
        minimumCurrentDownLabel,
        4,
        4
    );


    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        QLabel *bodyLabel =
            new QLabel(
                QString("Cuerpo %1")
                    .arg(body + 1)
            );

        configHeightUpCompensationSpin[body] =
            new QSpinBox();

        configHeightUpCompensationSpin[body]->setRange(
            -20,
            20
        );

        configHeightUpCompensationSpin[body]->setSuffix(
            " %"
        );

        configHeightUpCompensationSpin[body]->setValue(
            0
        );


        configHeightDownCompensationSpin[body] =
            new QSpinBox();

        configHeightDownCompensationSpin[body]->setRange(
            -20,
            20
        );

        configHeightDownCompensationSpin[body]->setSuffix(
            " %"
        );

        configHeightDownCompensationSpin[body]->setValue(
            0
        );

        configHeightUpMinimumCurrentSpin[body] =
            new QSpinBox();

        configHeightUpMinimumCurrentSpin[body]->setRange(
            0,
            3000
        );

        configHeightUpMinimumCurrentSpin[body]->setSuffix(
            " mA"
        );

        configHeightUpMinimumCurrentSpin[body]->setSingleStep(
            10
        );

        configHeightUpMinimumCurrentSpin[body]->setValue(
            0
        );

        configHeightDownMinimumCurrentSpin[body] =
            new QSpinBox();

        configHeightDownMinimumCurrentSpin[body]->setRange(
            0,
            3000
        );

        configHeightDownMinimumCurrentSpin[body]->setSuffix(
            " mA"
        );

        configHeightDownMinimumCurrentSpin[body]->setSingleStep(
            10
        );

        configHeightDownMinimumCurrentSpin[body]->setValue(
            0
        );


        int row =
            5 +
            static_cast<int>(body);

        hydraulicLayout->addWidget(
            bodyLabel,
            row,
            0
        );

        hydraulicLayout->addWidget(
            configHeightUpCompensationSpin[body],
            row,
            1
        );

        hydraulicLayout->addWidget(
            configHeightDownCompensationSpin[body],
            row,
            2
        );

        hydraulicLayout->addWidget(
            configHeightUpMinimumCurrentSpin[body],
            row,
            3
        );

        hydraulicLayout->addWidget(
            configHeightDownMinimumCurrentSpin[body],
            row,
            4
        );
    }


    controlPageLayout->addWidget(
        hydraulicFrame
    );

        /*
     * ========================================================
     * Sintonía control de altura
     * ========================================================
     */

    QFrame *heightTuningFrame =
        new QFrame();

    heightTuningFrame->setFrameShape(
        QFrame::StyledPanel
    );

    QGridLayout *heightTuningLayout =
        new QGridLayout(
            heightTuningFrame
        );


    QLabel *heightTuningTitle =
        new QLabel(
            "AJUSTE PID DE ALTURA"
        );

    heightTuningTitle->setStyleSheet(
        "font-size: 16px;"
        "font-weight: bold;"
    );

    heightTuningLayout->addWidget(
        heightTuningTitle,
        0,
        0,
        1,
        4
    );


    /*
     * Kp
     */
    QLabel *heightKpLabel =
        new QLabel(
            "Kp"
        );

    configHeightKpSpin =
        new QDoubleSpinBox();

    configHeightKpSpin->setRange(
        0.0,
        100.0
    );

    configHeightKpSpin->setDecimals(
        2
    );

    configHeightKpSpin->setSingleStep(
        0.10
    );

    configHeightKpSpin->setValue(
        5.00
    );


    /*
     * Ki
     */
    QLabel *heightKiLabel =
        new QLabel(
            "Ki"
        );

    configHeightKiSpin =
        new QDoubleSpinBox();

    configHeightKiSpin->setRange(
        0.0,
        100.0
    );

    configHeightKiSpin->setDecimals(
        2
    );

    configHeightKiSpin->setSingleStep(
        0.10
    );

    configHeightKiSpin->setValue(
        0.00
    );


    /*
     * Kd
     */
    QLabel *heightKdLabel =
        new QLabel(
            "Kd"
        );

    configHeightKdSpin =
        new QDoubleSpinBox();

    configHeightKdSpin->setRange(
        0.0,
        100.0
    );

    configHeightKdSpin->setDecimals(
        2
    );

    configHeightKdSpin->setSingleStep(
        0.10
    );

    configHeightKdSpin->setValue(
        0.00
    );


    /*
     * Banda muerta
     */
    QLabel *heightDeadbandLabel =
        new QLabel(
            "Banda muerta"
        );

    configHeightDeadbandSpin =
        new QDoubleSpinBox();

    configHeightDeadbandSpin->setRange(
        0.0,
        500.0
    );

    configHeightDeadbandSpin->setDecimals(
        2
    );

    configHeightDeadbandSpin->setSingleStep(
        1.0
    );

    configHeightDeadbandSpin->setSuffix(
        " mm"
    );

    configHeightDeadbandSpin->setValue(
        10.00
    );


    /*
     * Fila Kp / Ki
     */
    heightTuningLayout->addWidget(
        heightKpLabel,
        1,
        0
    );

    heightTuningLayout->addWidget(
        configHeightKpSpin,
        1,
        1
    );

    heightTuningLayout->addWidget(
        heightKiLabel,
        1,
        2
    );

    heightTuningLayout->addWidget(
        configHeightKiSpin,
        1,
        3
    );


    /*
     * Fila Kd / banda muerta
     */
    heightTuningLayout->addWidget(
        heightKdLabel,
        2,
        0
    );

    heightTuningLayout->addWidget(
        configHeightKdSpin,
        2,
        1
    );

    heightTuningLayout->addWidget(
        heightDeadbandLabel,
        2,
        2
    );

    heightTuningLayout->addWidget(
        configHeightDeadbandSpin,
        2,
        3
    );

        /*
     * ========================================================
     * Ayuda de sintonía PID
     * ========================================================
     */
    QLabel *heightTuningHelp =
        new QLabel();

    heightTuningHelp->setText(
        "<b>Referencia rápida:</b><br>"
        "<b>Kp:</b> aumenta la rapidez de respuesta. "
        "Un valor excesivo puede producir oscilación.<br>"
        "<b>Ki:</b> corrige errores persistentes respecto del objetivo. "
        "Un valor excesivo puede provocar sobrepaso.<br>"
        "<b>Kd:</b> amortigua cambios rápidos y ayuda a reducir "
        "oscilación y sobrepaso.<br>"
        "<b>Banda muerta:</b> zona alrededor del objetivo donde "
        "la válvula permanece en cero.<br>"
        "<b>Ajuste recomendado:</b> comenzar con Ki = 0 y Kd = 0. "
        "Ajustar primero Kp y agregar Ki/Kd solamente si la respuesta "
        "real lo requiere."
    );

    heightTuningHelp->setWordWrap(
        true
    );

    heightTuningHelp->setStyleSheet(
        "QLabel {"
        "padding: 5px;"
        "background-color: rgba(0, 0, 0, 20);"
        "border-radius: 4px;"
        "}"
    );

    heightTuningLayout->addWidget(
        heightTuningHelp,
        3,
        0,
        1,
        4
    );


    /*
     * ========================================================
     * Gráfica ilustrativa de respuesta
     * ========================================================
     */
    QLabel *pidReferenceGraph =
        new QLabel();

    pidReferenceGraph->setAlignment(
        Qt::AlignCenter
    );

    pidReferenceGraph->setMinimumHeight(
        170
    );


    QPixmap pidPixmap(
        800,
        185
    );

    pidPixmap.fill(
        Qt::white
    );


    QPainter painter(
        &pidPixmap
    );

    painter.setRenderHint(
        QPainter::Antialiasing,
        true
    );


    /*
     * Área de gráfica.
     */
    const int left = 55;
    const int right = 735;
    const int top = 25;
    const int bottom = 155;

    /*
     * Ejes.
     */
    painter.setPen(
        QPen(
            Qt::black,
            1
        )
    );

    painter.drawLine(
        left,
        bottom,
        right,
        bottom
    );

    painter.drawLine(
        left,
        bottom,
        left,
        top
    );


    /*
     * Objetivo.
     */
    QPen targetPen(
        Qt::darkGreen,
        2,
        Qt::DashLine
    );

    painter.setPen(
        targetPen
    );

    const int targetY = 60;

    painter.drawLine(
        left,
        targetY,
        right,
        targetY
    );

    painter.drawText(
        left + 5,
        targetY - 5,
        "OBJETIVO"
    );


    /*
     * Respuesta lenta.
     */
    QPainterPath slowPath;

    slowPath.moveTo(
        left,
        bottom
    );

    slowPath.cubicTo(
        left + 180,
        bottom - 5,
        left + 360,
        targetY + 35,
        right,
        targetY + 8
    );

    painter.setPen(
        QPen(
            Qt::gray,
            2
        )
    );

    painter.drawPath(
        slowPath
    );


    /*
     * Respuesta adecuada.
     */
    QPainterPath goodPath;

    goodPath.moveTo(
        left,
        bottom
    );

    goodPath.cubicTo(
        left + 110,
        bottom - 10,
        left + 230,
        targetY + 3,
        left + 360,
        targetY
    );

    goodPath.cubicTo(
        left + 480,
        targetY,
        left + 590,
        targetY,
        right,
        targetY
    );

    painter.setPen(
        QPen(
            Qt::blue,
            3
        )
    );

    painter.drawPath(
        goodPath
    );


    /*
     * Respuesta oscilante.
     */
    QPainterPath oscillatingPath;

    oscillatingPath.moveTo(
        left,
        bottom
    );

    oscillatingPath.cubicTo(
        left + 100,
        bottom - 20,
        left + 160,
        targetY - 40,
        left + 250,
        targetY - 18
    );

    oscillatingPath.cubicTo(
        left + 330,
        targetY + 28,
        left + 390,
        targetY + 22,
        left + 455,
        targetY + 6
    );

    oscillatingPath.cubicTo(
        left + 530,
        targetY - 15,
        left + 590,
        targetY - 8,
        right,
        targetY
    );

    painter.setPen(
        QPen(
            Qt::red,
            2
        )
    );

    painter.drawPath(
        oscillatingPath
    );


    /*
     * Leyenda de la gráfica.
     */
    painter.setPen(
        Qt::gray
    );

    painter.drawText(
        80,
        178,
        "Lenta"
    );

    painter.setPen(
        Qt::blue
    );

    painter.drawText(
        190,
        178,
        "Adecuada"
    );

    painter.setPen(
        Qt::red
    );

    painter.drawText(
        330,
        178,
        "Oscilante / sobrepaso"
    );

    painter.setPen(
        Qt::black
    );

    painter.drawText(
        565,
        178,
        "Tiempo →"
    );


    painter.end();


    pidReferenceGraph->setPixmap(
        pidPixmap
    );

    heightTuningLayout->addWidget(
        pidReferenceGraph,
        4,
        0,
        1,
        4
    );


    QLabel *pidGraphNote =
        new QLabel(
            "REFERENCIA DE SINTONÍA — GRÁFICA ILUSTRATIVA, "
            "NO REPRESENTA DATOS REALES DE LA MÁQUINA"
        );

    pidGraphNote->setAlignment(
        Qt::AlignCenter
    );

    pidGraphNote->setStyleSheet(
        "font-size: 11px;"
        "font-style: italic;"
    );

    heightTuningLayout->addWidget(
        pidGraphNote,
        5,
        0,
        1,
        4
    );


    controlPageLayout->addWidget(
        heightTuningFrame
    );

    controlPageLayout->addStretch();


    QPushButton *saveButton =
            new QPushButton(
                "GUARDAR CONFIGURACIÓN"
            );

        saveButton->setMinimumHeight(
            50
        );

        saveButton->setStyleSheet(
            "font-size: 18px;"
            "font-weight: bold;"
        );

        connect(
        saveButton,
        &QPushButton::clicked,
        this,
        [this]()
        
        {
            /*
            * Guardar siempre la configuración local,
            * independientemente de que exista STM32.
            */
            saveConfiguration();

            /*
            * Sincronizar con STM32 solamente
            * si el worker está disponible.
            */
            if (stm32Worker != nullptr)
            {
                syncConfigurationToWorker();
            }
        }
    );

    
    


    connect(saveButton, &QPushButton::clicked, videoRgbControls,
        [this]() { videoRgbControls->saveSettings(); });

    /*
    * Contenedor exterior:
    * - contenido desplazable arriba
    * - botón GUARDAR fijo abajo
    */
    QWidget *container =
        new QWidget();

    QVBoxLayout *containerLayout =
        new QVBoxLayout(container);

    containerLayout->setContentsMargins(
        0,
        0,
        0,
        0
    );


    /*
    * Solo la configuración entra en el scroll.
    */
    QScrollArea *scrollArea =
        new QScrollArea();

    scrollArea->setWidgetResizable(
        true
    );

    scrollArea->setWidget(
        page
    );

    scrollArea->setFrameShape(
        QFrame::NoFrame
    );

    containerLayout->addWidget(
        scrollArea,
        1
    );


    /*
    * El botón queda siempre visible.
    */
    containerLayout->addWidget(
        saveButton
    );

    

    return container;
}    

/*
 * ============================================================
 * BARRA DE ESTADO
 * ============================================================
 */

void MainWindow::createStatusBar()
{
    systemStatusLabel =
        new QLabel(this);

    statusBar()->addPermanentWidget(
        systemStatusLabel,
        1
    );

    configSyncLabel =
        new QLabel(this);

    statusBar()->addPermanentWidget(
        configSyncLabel
    );

    updateSystemStatus();
}

HeightAnticipationController::BodyConfiguration
MainWindow::getAnticipationConfiguration(
    std::size_t body) const
{
    auto config =
        anticipationController.getBodyConfiguration(body);

    if (body >= 6)
        return config;

    for (int i = 0; i < 6; ++i)
    {
        if (!configAnticipationSpin[body][i])
            return config;
    }

    config.enabled = true;

    config.detection_distance_mm =
        configAnticipationSpin[body][0]->value();

    config.up_speed_mm_s =
        configAnticipationSpin[body][1]->value();

    config.down_speed_mm_s =
        configAnticipationSpin[body][2]->value();

    config.hydraulic_delay_ms =
        configAnticipationSpin[body][3]->value();

    config.down_anticipation_ms =
        configAnticipationSpin[body][4]->value();

    config.deadband_mm =
        configAnticipationSpin[body][5]->value();

    return config;
}

void MainWindow::updateAnticipationPreview()
{
    constexpr std::size_t body = 5;

    const auto resetPreview = [this]()
    {
        anticipationTravelTracker.reset();
        anticipationController.reset();
        anticipationPlaybackInitialized = false;
        anticipationPlaybackSource.reset();

        anticipationCommands.clear();
        anticipationCropHistory.clear();

        if (heightTrendWidget &&
            configVisionSourceCombo &&
            configVisionSourceCombo->currentIndex() == 3)
        {
            heightTrendWidget->clearAnticipation();
        }

        anticipationCropAtCutMm = 0.0;
        anticipationTrackingErrorMm = 0.0;
        anticipationCropAtCutValid = false;

        anticipationEncoderMm = 0.0;
        anticipationEncoderVelocity = 0.0;
        anticipationTargetMm = 0.0;
        anticipationAppliedTargetMm = 0.0;
        anticipationSimulationTime = 0.0;

        anticipationTargetValid = false;
        anticipationInsufficient = false;
    };

    const bool svoMode =
        configVisionSourceCombo != nullptr &&
        configVisionSourceCombo->currentIndex() == 3;

    const bool realMode =
        configVisionSourceCombo != nullptr &&
        configVisionSourceCombo->currentIndex() == 2;

    if (heightTrendWidget)
        heightTrendWidget->setAnticipationMode(
            svoMode || realMode, realMode);

    if (!svoMode ||
        !svoPlaybackControl ||
        !visionHeightSource ||
        !visionHeightSource->isRunning() ||
        !configTasselSpeedSpin)
    {
        resetPreview();
        return;
    }

    const auto result = visionHeightSource->getResult();
    const auto& vision = result.bodies[body];

    const double speedKmh =
        configTasselSpeedSpin->value();

    if (!vision.valid ||
        !vision.playback_frame_valid ||
        vision.capture_timestamp_ms == 0 ||
        vision.playback_fps <= 0.0 ||
        speedKmh < 0.1)
    {
        resetPreview();
        return;
    }

    const auto nowMs = static_cast<uint64_t>(
        std::chrono::duration_cast<
            std::chrono::milliseconds>(
                std::chrono::steady_clock::now()
                    .time_since_epoch()).count());

    if (vision.timestamp_ms == 0 ||
        nowMs < vision.timestamp_ms ||
        nowMs - vision.timestamp_ms > 1000)
    {
        resetPreview();
        return;
    }

    const std::shared_ptr<void> playbackSource =
        svoPlaybackControl;

    const bool newSession =
        !anticipationPlaybackInitialized ||
        anticipationPlaybackSource.lock() != playbackSource ||
        anticipationPlaybackGeneration !=
            vision.playback_generation ||
        anticipationLastCamera != vision.camera_index ||
        anticipationLastSpeed != speedKmh ||
        anticipationLastFps != vision.playback_fps ||
        vision.playback_frame_index < anticipationLastFrame;

    if (newSession)
    {
        resetPreview();

        const auto config =
            getAnticipationConfiguration(body);

        anticipationController.setBodyConfiguration(
            body, config);

        // Inicializar el encoder virtual con la primera
        // altura valida de la nueva secuencia.
        anticipationEncoderMm = vision.height_mm;
        anticipationTargetMm = vision.height_mm;
        anticipationAppliedTargetMm = vision.height_mm;

        anticipationPlaybackInitialized = true;
        anticipationPlaybackSource = playbackSource;

        anticipationPlaybackGeneration =
            vision.playback_generation;

        anticipationLastCamera = vision.camera_index;
        anticipationLastSpeed = speedKmh;
        anticipationLastFps = vision.playback_fps;

        qInfo() << "[ANTICIPACION RESET]"
                << "Generacion:"
                << vision.playback_generation
                << "Frame:"
                << vision.playback_frame_index;
    }

    if (!newSession &&
        vision.playback_frame_index == anticipationLastFrame)
    {
        return;
    }

    const auto travel =
        anticipationTravelTracker.updatePlayback(
            speedKmh,
            vision.playback_frame_index,
            vision.playback_fps);

    if (!travel.valid)
    {
        resetPreview();
        return;
    }

    const auto config =
        anticipationController.getBodyConfiguration(body);

    // Tiempo original transcurrido entre fotogramas.
    const double elapsedSeconds =
        newSession
            ? 0.0
            : static_cast<double>(
                vision.playback_frame_index -
                anticipationLastFrame) /
                vision.playback_fps;

    // No simular intervalos excesivos sin observaciones.
    if (elapsedSeconds > 0.5)
    {
        resetPreview();
        return;
    }

    // Avanzar el modelo hidraulico hasta el instante
    // de la nueva medicion, sin utilizar datos futuros.
    double remainingTime = elapsedSeconds;

    while (remainingTime > 0.000001)
    {
        while (!anticipationCommands.empty() &&
               anticipationCommands.front().time_s <=
                   anticipationSimulationTime + 0.000001)
        {
            anticipationAppliedTargetMm =
                anticipationCommands.front().target_mm;

            anticipationCommands.pop_front();
        }

        double dt = std::min(0.020, remainingTime);

        if (!anticipationCommands.empty())
        {
            const double untilCommand =
                anticipationCommands.front().time_s -
                anticipationSimulationTime;

            if (untilCommand > 0.000001)
                dt = std::min(dt, untilCommand);
        }

        const double previousEncoder =
            anticipationEncoderMm;

        const double error =
            anticipationAppliedTargetMm -
            anticipationEncoderMm;

        if (std::abs(error) > config.deadband_mm)
        {
            const double maxMovement =
                (error > 0.0
                    ? config.up_speed_mm_s
                    : config.down_speed_mm_s) * dt;

            anticipationEncoderMm += std::clamp(
                error,
                -maxMovement,
                maxMovement);
        }

        anticipationEncoderVelocity =
            (anticipationEncoderMm - previousEncoder) / dt;

        anticipationSimulationTime += dt;
        remainingTime -= dt;
    }

    // Incorporar la nueva medicion al historial espacial.
    anticipationController.addSample(
        body,
        travel.distance_mm,
        vision.height_mm,
        true);

    // Posicion futura de la altura detectada.
    anticipationCropHistory.push_back({
        travel.distance_mm +
            config.detection_distance_mm,
        static_cast<double>(vision.height_mm)
    });

    // Buscar la ultima altura que llego al corte.
    while (anticipationCropHistory.size() >= 2 &&
           anticipationCropHistory[1].position_mm <=
               travel.distance_mm)
    {
        anticipationCropHistory.pop_front();
    }

    anticipationCropAtCutValid =
        !anticipationCropHistory.empty() &&
        anticipationCropHistory.front().position_mm <=
            travel.distance_mm;

    if (anticipationCropAtCutValid)
    {
        anticipationCropAtCutMm =
            anticipationCropHistory.front().height_mm;

        anticipationTrackingErrorMm =
            anticipationEncoderMm -
            anticipationCropAtCutMm;
    }
    else
    {
        anticipationCropAtCutMm = 0.0;
        anticipationTrackingErrorMm = 0.0;
    }

    // Calcular el objetivo anticipado V5.
    const auto anticipated =
        anticipationController.calculate(
            body,
            travel.distance_mm,
            speedKmh,
            anticipationEncoderMm,
            anticipationEncoderVelocity);

    anticipationTargetValid = anticipated.valid;

    anticipationInsufficient =
        anticipated.insufficient_anticipation;

    if (anticipated.valid)
    {
        const double newTarget =
            anticipated.target_mm;

        if (newTarget != anticipationTargetMm)
        {
            anticipationTargetMm = newTarget;

            anticipationCommands.push_back({
                anticipationSimulationTime +
                    config.hydraulic_delay_ms / 1000.0,
                newTarget
            });
        }
    }
    else
    {
        // Sin objetivo valido: detener el modelo virtual.
        anticipationCommands.clear();

        anticipationTargetMm =
            anticipationEncoderMm;

        anticipationAppliedTargetMm =
            anticipationEncoderMm;

        anticipationEncoderVelocity = 0.0;
    }

    if (heightTrendWidget)
    {
        HeightTrendWidget::AnticipationSample sample;

        sample.time_ms = static_cast<qint64>(
            std::llround(
                anticipationSimulationTime * 1000.0));

        sample.p95_mm = vision.p95_mm;
        sample.p95_valid =
            vision.diagnostics_available &&
            vision.p95_valid;

        sample.vision_mm = vision.height_mm;

        sample.crop_mm = anticipationCropAtCutMm;
        sample.crop_valid = anticipationCropAtCutValid;

        sample.target_mm = anticipationTargetMm;
        sample.target_valid = anticipationTargetValid;

        sample.encoder_mm = anticipationEncoderMm;
        sample.error_mm = anticipationTrackingErrorMm;

        heightTrendWidget->addAnticipationSample(sample);
    }

    qInfo() << "[ANTICIPACION SIM]"
            << "Frame:" << vision.playback_frame_index
            << "Tiempo:" << anticipationSimulationTime
            << "Distancia:" << travel.distance_mm
            << "Vision:" << vision.height_mm
            << "Objetivo:" << anticipationTargetMm
            << "Aplicado:" << anticipationAppliedTargetMm
            << "Encoder:" << anticipationEncoderMm
            << "VelVertical:" << anticipationEncoderVelocity
            << "Valido:" << anticipationTargetValid
            << "Insuficiente:" << anticipationInsufficient
            << "CultivoCorte:" << anticipationCropAtCutMm
            << "CorteValido:" << anticipationCropAtCutValid
            << "Error:" << anticipationTrackingErrorMm;

    anticipationLastFrame =
        vision.playback_frame_index;

    qInfo() << "[ANTICIPACION DISTANCIA]"
            << "Cuerpo:" << body + 1
            << "Frame:" << vision.playback_frame_index
            << "Generacion:" << vision.playback_generation
            << "Velocidad:" << travel.speed_kmh
            << "Distancia:" << travel.distance_mm
            << "mm"
            << "Altura:" << vision.height_mm
            << "mm";
}


void MainWindow::updateRealAnticipation()
{
    for (std::size_t body = 0;
         body < realAnticipationBodies.size();
         ++body)
    {
        updateRealAnticipationBody(body);
    }
}

void MainWindow::updateRealAnticipationBody(
    std::size_t body)
{
    if (headlandActive)
        return;

    auto& real = realAnticipationBodies[body];
    constexpr uint64_t encoderTimeoutMs = 500;
    constexpr uint64_t visionTimeoutMs = 500;

    const auto resetReal = [this, &real, body](const char* motivo)
    {
        // Un reinicio de V5 invalida el AUTO anterior.
        if (testVisionAutoEnabled[body])
        {
            testAutoEnabled[body] = false;
            testVisionAutoEnabled[body] = false;
            visionLossSinceMs[body] = 0;
            spatialGapSinceMs[body] = 0;

            if (stm32Worker)
                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body), 0);

            if (testModeLabels[body])
            {
                testModeLabels[body]->setText(
                    QString("Modo: MANUAL - %1")
                        .arg(QString::fromUtf8(motivo)));

                testModeLabels[body]->setStyleSheet(
                    "font-weight: bold; color: red;");
            }

            if (testVisionAutoButtons[body])
                testVisionAutoButtons[body]->setStyleSheet("");

            if (testAutoButtons[body])
                testAutoButtons[body]->setStyleSheet("");

            if (testManualButtons[body])
                testManualButtons[body]->setStyleSheet(
                    "font-weight: bold;"
                    "background-color: lightgreen;");

            qWarning()
                << "[V5 VISION] CANCELACION DEFINITIVA"
                << "Cuerpo:" << body + 1
                << "Motivo:" << motivo;
        }

        visionLossSinceMs[body] = 0;
        spatialGapSinceMs[body] = 0;

        if (real.realAnticipationInitialized)
            qInfo() << "[ANTICIPACION REAL] RESET"
                    << "Cuerpo:" << body + 1
                    << "Motivo:" << motivo;

        resetRealAnticipationHistory(body);
    };

    // Exclusivamente camaras 3D reales.
    if (!configVisionSourceCombo ||
        configVisionSourceCombo->currentIndex() != 2 ||
        !state ||
        !visionHeightSource ||
        !visionHeightSource->isRunning() ||
        !heightTargetController ||
        !configSpeedSourceCombo)
    {
        resetReal("FUENTE 3D NO DISPONIBLE");
        return;
    }

    // Validar habilitacion y cobertura del cuerpo.
    if (!configBodyEnabledCheck[body] ||
        !configBodyEnabledCheck[body]->isChecked() ||
        !isBodyCoveredByActiveCamera(body))
    {
        resetReal("CUERPO SIN HABILITACION O COBERTURA");
        return;
    }

    const auto system = state->getSystemState();
    const auto encoder = state->getBodyState(body);

    const auto referenceMode =
        activeHeightReferenceMode();

    if (referenceMode == height_reference::Mode::Foliage &&
        headlandResumeVision[body] &&
        encoder.vision_timestamp_ms <= headlandResumeSinceMs)
        return;


    auto result = visionHeightSource->getResult();

    const uint64_t nowMs = static_cast<uint64_t>(
        std::chrono::duration_cast<
            std::chrono::milliseconds>(
                std::chrono::steady_clock::now()
                    .time_since_epoch()).count());

    if (referenceMode != height_reference::Mode::Foliage)
    {
        result.bodies[body] =
            getSelectedHeightReference(
                body, result.bodies[body], nowMs);

        if (headlandResumeVision[body] &&
            result.bodies[body].capture_timestamp_ms <=
                headlandResumeSinceMs)
        {
            return;
        }
    }

    const auto& vision = result.bodies[body];

    const int speedSource =
        configSpeedSourceCombo->currentData().toInt();

    const bool sensorMode = speedSource != 0;

    const auto speedState = state->getSpeedState();

    const double pulsesPerMeter =
        configSpeedPulsesPerMeterSpin
            ? configSpeedPulsesPerMeterSpin->value()
            : 0.0;

    const bool sensorFresh =
        speedState.valid &&
        speedState.received_ms != 0 &&
        nowMs >= speedState.received_ms &&
        nowMs - speedState.received_ms <= 500 &&
        std::isfinite(pulsesPerMeter) &&
        pulsesPerMeter > 0.0;

    const double speedKmh =
        sensorMode
            ? (sensorFresh
                ? (speedState.frequency_millihz / 1000.0)
                    * 3.6 / pulsesPerMeter
                : 0.0)
            : getForwardSpeedKmh();

    if (sensorMode && !sensorFresh)
    {
        resetReal("SENSOR AVANCE SIN DATOS");
        return;
    }

    // Validar conexion, referencia y telemetria.
    if (!system.stm32_connected ||
        !system.vision_running ||
        system.system_faults != 0 ||
        encoder.faults != 0 ||
        !encoder.encoder_referenced ||
        !bodyCalibration[body].calibrated ||
        vision.playback_frame_valid ||
        !std::isfinite(speedKmh) ||
        speedKmh < 0.1 ||
        encoder.encoder_timestamp_ms == 0 ||
        nowMs < encoder.encoder_timestamp_ms ||
        nowMs - encoder.encoder_timestamp_ms >
            encoderTimeoutMs ||
        vision.capture_timestamp_ms == 0 ||
        nowMs < vision.capture_timestamp_ms ||
        nowMs - vision.capture_timestamp_ms >
            visionTimeoutMs)
    {
        if (real.realAnticipationInitialized)
        {
            qWarning()
                << "[V5 CAUSA RESET]"
                << "Cuerpo:" << body + 1
                << "STM32:" << system.stm32_connected
                << "VisionRunning:" << system.vision_running
                << "SystemFaults:" << system.system_faults
                << "EncoderFaults:" << encoder.faults
                << "Referenciado:" << encoder.encoder_referenced
                << "Calibrado:" << bodyCalibration[body].calibrated
                << "VisionValida:" << vision.valid
                << "Playback:" << vision.playback_frame_valid
                << "Velocidad:" << speedKmh
                << "Ahora:" << nowMs
                << "TimestampEncoder:" << encoder.encoder_timestamp_ms
                << "TimestampVision:" << vision.capture_timestamp_ms
                << "EdadEncoder:"
                << (static_cast<int64_t>(nowMs) -
                    static_cast<int64_t>(encoder.encoder_timestamp_ms))
                << "EdadVision:"
                << (static_cast<int64_t>(nowMs) -
                    static_cast<int64_t>(vision.capture_timestamp_ms));
        }

        resetReal("TELEMETRIA O ESTADO INVALIDO");
        return;
    }

    const bool visionMissing = !vision.valid;

    if (visionMissing)
    {
        const bool toleranceEnabled =
            configVisionLossToleranceCheck &&
            configVisionLossToleranceCheck->isChecked() &&
            configVisionLossToleranceSpin;

        if (!toleranceEnabled ||
            !testVisionAutoEnabled[body] ||
            !real.realAnticipationInitialized ||
            !stm32Worker)
        {
            resetReal("ALTURA VISION INVALIDA");
            return;
        }

        if (visionLossSinceMs[body] == 0)
        {
            visionLossSinceMs[body] = nowMs;

            stm32Worker->setValveCommand(
                static_cast<uint8_t>(body), 0);

            qWarning()
                << "[V5 VISION] PERDIDA"
                << "Cuerpo:" << body + 1;
        }

        // Mantener AUTO en espera.
        // El tiempo configurado solo determina el aviso.
    }

    const auto config =
        getAnticipationConfiguration(body);

    const auto previousConfig =
        real.realAnticipationController
            .getBodyConfiguration(body);

    const bool configChanged =
        config.enabled != previousConfig.enabled ||
        config.detection_distance_mm !=
            previousConfig.detection_distance_mm ||
        config.up_speed_mm_s !=
            previousConfig.up_speed_mm_s ||
        config.down_speed_mm_s !=
            previousConfig.down_speed_mm_s ||
        config.hydraulic_delay_ms !=
            previousConfig.hydraulic_delay_ms ||
        config.down_anticipation_ms !=
            previousConfig.down_anticipation_ms ||
        config.deadband_mm !=
            previousConfig.deadband_mm;

    const bool travelChanged =
        real.realAnticipationLastSpeedSource != speedSource ||
        (sensorMode &&
         (real.realAnticipationLastPulsesPerMeter !=
              pulsesPerMeter ||
          speedState.total_pulses <
              real.realAnticipationLastPulses ||
          speedState.received_ms <
              real.realAnticipationLastSpeedRxMs ||
          (speedState.uptime_ms -
              real.realAnticipationLastUptimeMs) >
                  0x80000000U ||
          (real.realAnticipationLastSpeedRxMs != 0 &&
           speedState.received_ms -
               real.realAnticipationLastSpeedRxMs > 500))) ||
        (!sensorMode &&
         real.realAnticipationLastManualSpeed != speedKmh);

    if (!real.realAnticipationInitialized ||
        travelChanged ||
        configChanged ||
        (!visionMissing &&
         (real.realAnticipationLastCamera !=
              vision.camera_index ||
          vision.capture_timestamp_ms <
              real.realAnticipationLastCaptureMs)) ||
        encoder.encoder_timestamp_ms <
            real.realAnticipationLastEncoderMs)
    {
        resetReal("CAMBIO CONFIGURACION CAMARA O TIMESTAMP");

        real.realAnticipationController
            .setBodyConfiguration(body, config);

        real.realAnticipationEncoderMm =
            encoder.height_mm;

        real.realAnticipationLastEncoderMs =
            encoder.encoder_timestamp_ms;

        real.realAnticipationLastCamera =
            vision.camera_index;

        real.realAnticipationLastSpeedSource = speedSource;
        real.realAnticipationLastPulsesPerMeter = pulsesPerMeter;
        real.realAnticipationLastManualSpeed = speedKmh;

        real.realAnticipationInitialized = true;

        qInfo() << "[ANTICIPACION REAL] INICIO"
                << "Cuerpo:" << body + 1
                << "Encoder:" << encoder.height_mm
                << "Distancia deteccion:"
                << config.detection_distance_mm;
    }

    // Calcular velocidad vertical solo con
    // una nueva medicion del encoder.
    if (encoder.encoder_timestamp_ms >
        real.realAnticipationLastEncoderMs)
    {
        const double dt =
            static_cast<double>(
                encoder.encoder_timestamp_ms -
                real.realAnticipationLastEncoderMs) / 1000.0;

        if (dt > 0.5)
        {
            resetReal("INTERVALO ENCODER MAYOR A 500 MS");
            return;
        }

        real.realAnticipationEncoderVelocity =
            (static_cast<double>(encoder.height_mm) -
             real.realAnticipationEncoderMm) / dt;

        real.realAnticipationEncoderMm =
            encoder.height_mm;

        real.realAnticipationLastEncoderMs =
            encoder.encoder_timestamp_ms;
    }

    // Actualizar distancia segun la fuente seleccionada.
    const auto previousTravel =
        real.realAnticipationTravelTracker.getResult();

    TravelDistanceTracker::Result travel;

    uint64_t travelTimestampMs = nowMs;

    if (sensorMode)
    {
        travelTimestampMs = speedState.received_ms;

        travel = real.realAnticipationTravelTracker.updateSensor(
            speedState.total_pulses,
            pulsesPerMeter,
            speedKmh,
            speedState.uptime_ms,
            sensorFresh);

        real.realAnticipationLastPulses =
            speedState.total_pulses;

        real.realAnticipationLastSpeedRxMs =
            speedState.received_ms;

        real.realAnticipationLastUptimeMs =
            speedState.uptime_ms;
    }
    else
    {
        travel = real.realAnticipationTravelTracker.updateManual(
            speedKmh, nowMs);
    }

    if (!travel.valid ||
        (previousTravel.valid &&
         travel.distance_mm < previousTravel.distance_mm))
    {
        resetReal("DISTANCIA INVALIDA O RETROCESO");
        return;
    }

    auto& history = real.realAnticipationTravelHistory;

    if (!history.empty() &&
        travelTimestampMs < history.back().timestamp_ms)
    {
        resetReal("TIMESTAMP AVANCE RETROCEDE");
        return;
    }

    if (!history.empty() &&
        travelTimestampMs == history.back().timestamp_ms)
    {
        history.back().distance_mm = travel.distance_mm;
    }
    else
    {
        history.push_back(
            {travelTimestampMs, travel.distance_mm});
    }

    // Conservar cinco segundos de historial.
    while (history.size() > 2 &&
           nowMs - history[1].timestamp_ms > 5000)
    {
        history.pop_front();
    }

    // Utilizar la distancia acumulada sin extrapolacion.
    // Evita retrocesos artificiales al recibir nuevos pulsos.
    const double currentDistanceMm =
        travel.distance_mm;

    // Incorporar solamente capturas nuevas.
    if (vision.capture_timestamp_ms !=
        real.realAnticipationLastCaptureMs)
    {
        const auto target =
            heightTargetController->calculateTarget(
                body,
                vision.height_mm,
                vision.valid);

        if (!visionMissing && !target.valid)
        {
            resetReal("OBJETIVO ALTURA INVALIDO");
            return;
        }

        const uint64_t captureMs =
            vision.capture_timestamp_ms;

        double captureDistanceMm = 0.0;
        bool capturePositionValid = false;

        if (!history.empty() &&
            captureMs >= history.front().timestamp_ms &&
            captureMs <= history.back().timestamp_ms)
        {
            for (std::size_t i = 0; i < history.size(); ++i)
            {
                const auto& right = history[i];

                if (right.timestamp_ms == captureMs)
                {
                    captureDistanceMm = right.distance_mm;
                    capturePositionValid = true;
                    break;
                }

                if (i > 0 && right.timestamp_ms > captureMs)
                {
                    const auto& left = history[i - 1];

                    const double fraction =
                        static_cast<double>(
                            captureMs - left.timestamp_ms) /
                        static_cast<double>(
                            right.timestamp_ms -
                            left.timestamp_ms);

                    captureDistanceMm =
                        left.distance_mm +
                        fraction *
                        (right.distance_mm -
                         left.distance_mm);

                    capturePositionValid = true;
                    break;
                }
            }
        }

        if (capturePositionValid)
        {
            real.realAnticipationController.addSample(
                body,
                captureDistanceMm,
                visionMissing ? 0 : target.target_mm,
                !visionMissing && target.valid);

            real.realAnticipationLastCaptureMs = captureMs;
        }
    }

    // Conservar avance e historial durante la perdida.
    // No utilizar consignas anteriores.
    if (visionMissing)
    {
        real.realAnticipationResult = {};
        real.realAnticipationResultTimestampMs = 0;
        return;
    }

    // Calcular objetivo con el encoder fisico.
    real.realAnticipationResult =
        real.realAnticipationController.calculate(
            body,
            currentDistanceMm,
            speedKmh,
            real.realAnticipationEncoderMm,
            real.realAnticipationEncoderVelocity);

    real.realAnticipationResultTimestampMs =
        (real.realAnticipationResult.valid ||
         real.realAnticipationResult.spatial_gap) ? nowMs : 0;

    // Recuperar AUTO solamente con una captura nueva
    // incorporada al historial y un resultado V5 valido.
    if (visionLossSinceMs[body] != 0 &&
        testVisionAutoEnabled[body] &&
        configVisionLossToleranceCheck &&
        configVisionLossToleranceCheck->isChecked() &&
        configVisionLossToleranceSpin &&
        vision.valid &&
        vision.capture_timestamp_ms >
            visionLossSinceMs[body] &&
        real.realAnticipationLastCaptureMs ==
            vision.capture_timestamp_ms &&
        real.realAnticipationResult.valid &&
        std::isfinite(real.realAnticipationResult.target_mm) &&
        real.realAnticipationResult.target_mm >=
            bodyCalibration[body].realMinimumHeightMm &&
        real.realAnticipationResult.target_mm <=
            bodyCalibration[body].realMaximumHeightMm)
    {
        const uint64_t elapsed =
            nowMs - visionLossSinceMs[body];

        visionLossSinceMs[body] = 0;
        spatialGapSinceMs[body] = 0;

        qInfo()
            << "[V5 VISION] RECUPERADA"
            << "Cuerpo:" << body + 1
            << "Tiempo:" << elapsed;
    }


    qInfo() << "[ANTICIPACION REAL]"
            << "Cuerpo:" << body + 1
            << "Velocidad:" << speedKmh
            << "Fuente:"
            << (sensorMode ? "SENSOR" : "MANUAL")
            << "Distancia:" << currentDistanceMm
            << "Distancia medida:" << travel.distance_mm
            << "Pulsos:" << speedState.total_pulses
            << "Historial:" << history.size()
            << "Vision:" << vision.height_mm
            << "Encoder:" << real.realAnticipationEncoderMm
            << "VelVertical:"
            << real.realAnticipationEncoderVelocity
            << "Objetivo:"
            << real.realAnticipationResult.target_mm
            << "Valido:"
            << real.realAnticipationResult.valid
            << "Insuficiente:"
            << real.realAnticipationResult.insufficient_anticipation
            << "EdadEncoder:"
            << nowMs - encoder.encoder_timestamp_ms
            << "EdadVision:"
            << nowMs - vision.capture_timestamp_ms;

    // IMPORTANTE:
    // Funcion exclusivamente de diagnostico.
    // No enviar consignas al STM32.
}


bool MainWindow::getValidatedV5Target(
    std::size_t body,
    uint16_t& targetMm) const
{
    targetMm = 0;

    if (!height_reference::allowsAutomaticOutput(
            activeHeightReferenceMode()))
    {
        return false;
    }

    if (body >= realAnticipationBodies.size())
        return false;

    const auto& real = realAnticipationBodies[body];

    // No entregar consignas durante una espera de altura o V5.
    if (visionLossSinceMs[body] != 0)
        return false;


    if (
        !state ||
        !stm32Worker ||
        !configVisionSourceCombo ||
        configVisionSourceCombo->currentIndex() != 2 ||
        !visionHeightSource ||
        !visionHeightSource->isRunning() ||
        !real.realAnticipationInitialized ||
        !real.realAnticipationResult.valid)
    {
        return false;
    }

    if (!configBodyEnabledCheck[body] ||
        !configBodyEnabledCheck[body]->isChecked() ||
        !isBodyCoveredByActiveCamera(body))
    {
        return false;
    }

    const auto system = state->getSystemState();
    const auto encoder = state->getBodyState(body);
    const auto& cal = bodyCalibration[body];

    if (!system.stm32_connected ||
        !system.vision_running ||
        system.system_faults != 0 ||
        encoder.faults != 0 ||
        !encoder.encoder_referenced ||
        !cal.referenced ||
        !cal.calibrated)
    {
        return false;
    }

    const uint64_t nowMs = static_cast<uint64_t>(
        std::chrono::duration_cast<
            std::chrono::milliseconds>(
                std::chrono::steady_clock::now()
                    .time_since_epoch()).count());

    if (activeHeightReferenceMode() !=
        height_reference::Mode::Foliage)
    {
        const auto result =
            visionHeightSource->getResult();

        const auto reference =
            getSelectedHeightReference(
                body, result.bodies[body], nowMs);

        if (!reference.valid ||
            reference.camera_index !=
                real.realAnticipationLastCamera ||
            reference.capture_timestamp_ms <
                real.realAnticipationLastCaptureMs)
        {
            return false;
        }
    }

    const auto fresh = [nowMs](
        uint64_t timestamp,
        uint64_t timeout)
    {
        return timestamp != 0 &&
               nowMs >= timestamp &&
               nowMs - timestamp <= timeout;
    };

    if (!fresh(real.realAnticipationResultTimestampMs, 200) ||
        !fresh(real.realAnticipationLastCaptureMs, 500) ||
        !fresh(encoder.encoder_timestamp_ms, 500))
    {
        return false;
    }

    const int minimum = cal.realMinimumHeightMm;
    const int maximum = cal.realMaximumHeightMm;

    if (minimum < 0 ||
        maximum <= minimum ||
        maximum > 32767 ||
        encoder.height_mm < minimum ||
        encoder.height_mm > maximum)
    {
        return false;
    }

    const double requested =
        real.realAnticipationResult.target_mm;

    if (!std::isfinite(requested) ||
        requested < minimum ||
        requested > maximum)
    {
        return false;
    }

    targetMm = static_cast<uint16_t>(
        std::lround(requested));

    return true;
}

bool MainWindow::getRealVisionControlTarget(
    std::size_t body,
    uint16_t& targetMm) const
{
    targetMm = 0;

    if (!V5_REAL_OUTPUT_ENABLED)
        return false;

    return getValidatedV5Target(body, targetMm);
}

void MainWindow::updateDashboard()
{
    updateAnticipationPreview();
    updateRealAnticipation();
    updateSpeedUi();
    if (state == nullptr)
    {
        return;
    }

    const HagieState::SystemState systemState =
    state->getSystemState();

    const auto trendVisionResult =
        visionHeightSource != nullptr
            ? visionHeightSource->getResult()
            : VisionHeightSource::VisionResult{};

    const auto trendNowMs = static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now()
                .time_since_epoch()).count());

    const bool trend3DMode =
        configVisionSourceCombo != nullptr &&
        (configVisionSourceCombo->currentIndex() == 2 ||
         configVisionSourceCombo->currentIndex() == 3);

    /*
    * ============================================================
    * HISTORIAL DE ALTURA 3D
    * ============================================================
    *
    * Guardamos únicamente mediciones nuevas.
    *
    * El timestamp permite evitar duplicar la misma muestra
    * aunque updateDashboard() se ejecute varias veces.
    */
    for (std::size_t body = 0;
        body < HagieState::BODY_COUNT;
        ++body)
    {
        HagieState::BodyState bodyState =
            state->getBodyState(body);

        if (!bodyState.vision_valid ||
            bodyState.vision_timestamp_ms == 0)
        {
            continue;
        }

        if (bodyState.vision_timestamp_ms ==
            lastVisionHistoryTimestamp[body])
        {
            continue;
        }

        VisionHeightSample sample;

        sample.height_mm =
            bodyState.vision_height_mm;

        sample.timestamp_ms =
            bodyState.vision_timestamp_ms;

        sample.valid =
            true;

        visionHeightHistory[body].push_back(
            sample
        );

        lastVisionHistoryTimestamp[body] =
            bodyState.vision_timestamp_ms;


        /*
        * Por ahora limitamos el historial a 10 segundos.
        *
        * Más adelante la selección real dependerá
        * de velocidad y distancia recorrida.
        */
        const uint64_t minimumTimestamp =
            bodyState.vision_timestamp_ms > 10000
                ? bodyState.vision_timestamp_ms - 10000
                : 0;

        while (!visionHeightHistory[body].empty() &&
            visionHeightHistory[body].front().timestamp_ms <
                minimumTimestamp)
        {
            visionHeightHistory[body].pop_front();
        }
    }

    /*
    * ============================================================
    * SIMULACIÓN DEL LAZO DE ALTURA
    * ============================================================
    *
    * Solamente funciona cuando la fuente de visión está
    * en SIMULATION.
    *
    * Simulamos:
    *
    * visión 3D -> objetivo -> respuesta hidráulica -> encoder
    *
    * En modo real este bloque no modifica nada.
    */

    if (visionHeightSource != nullptr &&
        heightTargetController != nullptr &&
        visionHeightSource->getSourceMode() ==
            VisionHeightSource::SourceMode::SIMULATION)
    {
        for (std::size_t body = 0;
            body < HagieState::BODY_COUNT;
            ++body)
        {
            HagieState::BodyState bodyState =
                state->getBodyState(body);


            /*
            * Calcular objetivo exactamente mediante
            * HeightTargetController.
            */
            const uint64_t nowMs =
            static_cast<uint64_t>(
                std::chrono::duration_cast<
                    std::chrono::milliseconds>(
                        std::chrono::steady_clock::now()
                            .time_since_epoch()
                    ).count()
            );

        VisionHeightSample delayedSample =
            getDelayedVisionSample(
                body,
                nowMs
            );

           

        HeightTargetController::TargetResult
            targetResult =
                heightTargetController
                    ->calculateTarget(
                        body,
                        delayedSample.height_mm,
                        delayedSample.valid
                    );


            if (!targetResult.valid)
            {
                continue;
            }


            /*
            * En simulación no dependemos de que STM32Worker
            * esté conectado para publicar el objetivo.
            */
            state->setBodyTarget(
                body,
                targetResult.target_mm
            );


            /*
            * Primera ejecución:
            * arrancar el encoder algo separado del objetivo
            * para poder observar cómo converge.
            */
            if (!simulatedEncoderInitialized[body])
            {
                simulatedEncoderHeightMm[body] =
                    static_cast<double>(
                        targetResult.target_mm
                    ) - 80.0;

                if (simulatedEncoderHeightMm[body] < 0.0)
                {
                    simulatedEncoderHeightMm[body] =
                        0.0;
                }

                simulatedEncoderInitialized[body] =
                    true;
            }


            const double target =
                static_cast<double>(
                    targetResult.target_mm
                );


            /*
             * ====================================================
             * PID DE ALTURA - SOLAMENTE PARA SIMULACIÓN
             * ====================================================
             *
             * Utiliza los mismos Kp, Ki, Kd y banda muerta
             * configurados desde CONTROL / SEGURIDAD.
             *
             * No modifica el PID real ejecutado por la STM32.
             */

            const double error =
                target -
                simulatedEncoderHeightMm[body];

            const double kp =
                configHeightKpSpin->value();

            const double ki =
                configHeightKiSpin->value();

            const double kd =
                configHeightKdSpin->value();

            const double deadbandMm =
                configHeightDeadbandSpin->value();

            /*
             * El ciclo de actualización de la simulación
             * es aproximadamente 100 ms.
             */
            constexpr double dt =
                0.1;

            double control =
                0.0;

            if (std::abs(error) > deadbandMm)
            {
                simulatedPidIntegral[body] +=
                    error * dt;

                /*
                 * Anti-windup sencillo.
                 */
                simulatedPidIntegral[body] =
                    std::clamp(
                        simulatedPidIntegral[body],
                        -500.0,
                        500.0
                    );

                double derivative =
                    0.0;

                if (simulatedPidInitialized[body])
                {
                    derivative =
                        (
                            error -
                            simulatedPidPreviousError[body]
                        ) / dt;
                }

                control =
                    kp * error +
                    ki * simulatedPidIntegral[body] +
                    kd * derivative;

                /*
                 * El comando final tiene el mismo rango
                 * conceptual que el control real.
                 */
                control =
                    std::clamp(
                        control,
                        -1000.0,
                        1000.0
                    );
            }
            else
            {
                /*
                 * Dentro de la banda muerta no mover.
                 */
                control =
                    0.0;
            }

            simulatedPidPreviousError[body] =
                error;

            simulatedPidInitialized[body] =
                true;


            /*
             * Modelo hidráulico simplificado.
             *
             * Un comando de +/-1000 produce aproximadamente
             * 300 mm/s.
             */
            constexpr double maxSpeedMmPerSecond =
                300.0;

            const double simulatedSpeed =
                (
                    control / 1000.0
                ) *
                maxSpeedMmPerSecond;

            simulatedEncoderHeightMm[body] +=
                simulatedSpeed * dt;


            /*
            * Limitar físicamente la simulación.
            */
            if (simulatedEncoderHeightMm[body] < 0.0)
            {
                simulatedEncoderHeightMm[body] =
                    0.0;
            }

            if (simulatedEncoderHeightMm[body] > 2000.0)
            {
                simulatedEncoderHeightMm[body] =
                    2000.0;
            }


            /*
            * Publicarlo como si fuera la lectura
            * proveniente del encoder físico.
            */
            state->setBodyHeight(
                body,
                static_cast<uint16_t>(
                    simulatedEncoderHeightMm[body] + 0.5
                )
            );
        }
    }

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        HagieState::BodyState bodyState =
            state->getBodyState(body);

        heightLabels[body]->setText(
            QString("Altura: %1 mm")
                .arg(bodyState.height_mm)
        );

        targetLabels[body]->setText(
            QString("Objetivo: %1 mm")
                .arg(bodyState.target_mm)
        );

        modeLabels[body]->setText(
            bodyState.auto_mode
                ? "Modo: AUTO"
                : "Modo: MANUAL"
        );

        valveLabels[body]->setText(
            QString("Válvula: %1")
                .arg(bodyState.valve_command)
        );

        if (heightTrendWidget != nullptr)
        {
            double currentUp = 0.0;
            double currentDown = 0.0;
            bool currentValid = false;

            if (systemState.stm32_connected)
            {
                if (body == 3)
                {
                    currentUp = systemState.ax020800_current_1_raw;
                    currentDown = systemState.ax020800_current_2_raw;
                    currentValid = systemState.ax020800_current_valid;
                }
                else if (body == 4)
                {
                    currentUp = systemState.ax020800_current_3_raw;
                    currentDown = systemState.ax020800_current_4_raw;
                    currentValid = systemState.ax020800_current_3to4_valid;
                }
                else if (body == 5)
                {
                    currentUp = systemState.ax020800_current_5_raw;
                    currentDown = systemState.ax020800_current_6_raw;
                    currentValid = systemState.ax020800_current_5to6_valid;
                }
            }

            // Mediciones de vision para la grafica.
            const auto& d = trendVisionResult.bodies[body];

            const bool fresh =
                d.timestamp_ms != 0 &&
                trendNowMs >= d.timestamp_ms &&
                trendNowMs - d.timestamp_ms <= 1000;

            const bool p95Valid =
                trend3DMode &&
                d.diagnostics_available &&
                d.p95_valid &&
                fresh;

            // Objetivo 3D independiente del control hidraulico.
            HeightTargetController::TargetResult visionTarget {};

            if (heightTargetController != nullptr)
            {
                visionTarget =
                    heightTargetController->calculateTarget(
                        body,
                        trend3DMode
                            ? d.height_mm
                            : bodyState.vision_height_mm,
                        trend3DMode
                            ? (d.valid && fresh)
                            : bodyState.vision_valid
                    );
            }

            const bool encoderValid =
                systemState.stm32_connected &&
                bodyState.encoder_referenced &&
                bodyCalibration[body].calibrated;

            if (configVisionSourceCombo &&
                configVisionSourceCombo->currentIndex() == 2)
            {
                const auto& real =
                    realAnticipationBodies[body];

                HeightTrendWidget::AnticipationSample sample;

                sample.body = static_cast<int>(body);
                sample.time_ms = static_cast<qint64>(trendNowMs);

                sample.p95_mm = d.p95_mm;
                sample.p95_valid = p95Valid;

                sample.vision_mm = d.height_mm;
                sample.vision_valid =
                    d.valid && fresh &&
                    !d.playback_frame_valid;

                const auto tasselReference =
                    getTasselReferenceForBody(
                        body, d, trendNowMs);

                sample.tassel_mm =
                    tasselReference.height_mm;

                sample.tassel_valid =
                    tasselReference.valid;


                sample.encoder_mm = bodyState.height_mm;

                sample.encoder_valid =
                    encoderValid &&
                    bodyState.encoder_timestamp_ms != 0 &&
                    trendNowMs >= bodyState.encoder_timestamp_ms &&
                    trendNowMs -
                        bodyState.encoder_timestamp_ms <= 500;

                sample.target_mm =
                    real.realAnticipationResult.target_mm;

                sample.target_valid =
                    real.realAnticipationInitialized &&
                    real.realAnticipationResult.valid &&
                    real.realAnticipationResultTimestampMs != 0 &&
                    trendNowMs >=
                        real.realAnticipationResultTimestampMs &&
                    trendNowMs -
                        real.realAnticipationResultTimestampMs <= 200;

                sample.current_up_ma = currentUp;
                sample.current_down_ma = currentDown;
                sample.current_valid = currentValid;

                // Pendiente: referencia estimada en el corte.
                sample.crop_mm =
                    real.realAnticipationResult.crop_at_cut_mm;

                sample.crop_valid =
                    real.realAnticipationInitialized &&
                    real.realAnticipationResult.crop_at_cut_valid &&
                    real.realAnticipationResultTimestampMs != 0 &&
                    trendNowMs >=
                        real.realAnticipationResultTimestampMs &&
                    trendNowMs -
                        real.realAnticipationResultTimestampMs <= 200 &&
                    real.realAnticipationLastCaptureMs != 0 &&
                    trendNowMs >=
                        real.realAnticipationLastCaptureMs &&
                    trendNowMs -
                        real.realAnticipationLastCaptureMs <= 500;

                sample.error_mm =
                    sample.crop_valid && sample.encoder_valid
                        ? sample.encoder_mm - sample.crop_mm
                        : 0.0;

                heightTrendWidget->addAnticipationSample(sample);
            }

            heightTrendWidget->addSample(
                static_cast<int>(body),
                static_cast<double>(visionTarget.target_mm),
                static_cast<double>(bodyState.height_mm),
                currentUp,
                currentDown,
                currentValid,
                visionTarget.valid,
                encoderValid,
                static_cast<double>(d.p95_mm),
                p95Valid
            );
        }

        if (bodyState.faults == 0)
        {
            faultLabels[body]->setText(
                "Falla: OK"
            );
        }
        else
        {
            faultLabels[body]->setText(
                QString("Falla: 0x%1")
                    .arg(
                        bodyState.faults,
                        0,
                        16
                    )
            );
        }
    }

    
    /*
    * ========================================================
    * CALIBRACIÓN - LECTURA EN VIVO DEL CUERPO SELECCIONADO
    * ========================================================
    */
    if (configCalibrationBodyCombo != nullptr &&
        configCalibrationEncoderLabel != nullptr &&
        configCalibrationPositionLabel != nullptr &&
        configCalibrationMinLabel != nullptr &&
        configCalibrationMaxLabel != nullptr &&
        configCalibrationStateLabel != nullptr)
    {
        const std::size_t body =
            currentCalibrationBody;

        if (body < HagieState::BODY_COUNT)
        {
            const HagieState::BodyState bodyState =
                state->getBodyState(body);

            const BodyCalibration &cal =
                bodyCalibration[body];


            /*
             * Sensores de límite.
             *
             * Solamente mostramos su estado cuando
             * existe comunicación con la STM32.
             */
            if (systemState.stm32_connected)
            {
                configCalibrationLowerSensorLabel->setText(
                    bodyState.lower_limit_active
                        ? "SENSOR INFERIOR: ACTIVO - BAJADA BLOQUEADA"
                        : "SENSOR INFERIOR: LIBRE"
                );

                configCalibrationUpperSensorLabel->setText(
                    bodyState.upper_limit_active
                        ? "SENSOR SUPERIOR: ACTIVO - SUBIDA BLOQUEADA"
                        : "SENSOR SUPERIOR: LIBRE"
                );
            }
            else
            {
                configCalibrationLowerSensorLabel->setText(
                    "SENSOR INFERIOR: SIN DATOS"
                );

                configCalibrationUpperSensorLabel->setText(
                    "SENSOR SUPERIOR: SIN DATOS"
                );
            }    

            /*
            * Lectura actual del encoder.
            */
            configCalibrationEncoderLabel->setText(
                QString(
                    "Encoder bruto: %1 pulsos"
                ).arg(
                    bodyState.encoder_raw_count
                )
            );

            /*
            * Estado SIN REFERENCIA.
            */
            if (!cal.referenced)
            {
                configCalibrationPositionLabel->setText(
                    "Posición relativa: SIN REFERENCIA"
                );

                configCalibrationMinLabel->setText(
                    "Encoder mínimo: ---"
                );

                configCalibrationMaxLabel->setText(
                    "Encoder máximo: ---"
                );

                if (systemState.stm32_connected)
                {
                    configCalibrationStateLabel->setText(
                        bodyState.encoder_referenced
                            ? "Estado: SIN CALIBRAR - HOMING COMPLETADO"
                            : "Estado: SIN CALIBRAR - HOMING REQUERIDO"
                    );
                }
                else
                {
                    configCalibrationStateLabel->setText(
                        "Estado: SIN CALIBRAR - STM32 SIN CONEXIÓN"
                    );
                }

                configCalibrationCalculatedHeightLabel->setText(
                    "Altura calculada: --- mm"
                );
            }

            /*
            * Cero de calibración guardado,
            * pero todavía sin máximo.
            *
            * El estado de HOMING actual proviene
            * de la STM32.
            */
            else if (!cal.calibrated)
            {
                const int64_t relativePosition =
                    bodyState.encoder_relative_count;

                configCalibrationPositionLabel->setText(
                    QString(
                        "Posición relativa: %1 pulsos"
                    ).arg(
                        relativePosition
                    )
                );

                configCalibrationMinLabel->setText(
                    QString(
                        "Encoder mínimo: %1"
                    ).arg(
                        cal.encoderZero
                    )
                );

                configCalibrationMaxLabel->setText(
                    "Encoder máximo: ---"
                );

                if (systemState.stm32_connected)
                {
                    configCalibrationStateLabel->setText(
                        bodyState.encoder_referenced
                            ? "Estado: HOMING COMPLETADO"
                            : "Estado: HOMING REQUERIDO"
                    );
                }
                else
                {
                    configCalibrationStateLabel->setText(
                        "Estado: STM32 SIN CONEXIÓN"
                    );
                }

                configCalibrationCalculatedHeightLabel->setText(
                    "Altura calculada: --- mm"
                );
            }

            /*
            * Estado completamente CALIBRADO.
            */
            else
            {
                const int64_t relativePosition =
                    bodyState.encoder_relative_count;

                /*
                * La posición relativa solamente es válida
                * cuando la STM32 completó el HOMING.
                */
                if (systemState.stm32_connected &&
                    !bodyState.encoder_referenced)
                {
                    configCalibrationPositionLabel->setText(
                        "Posición relativa: SIN REFERENCIA"
                    );

                    configCalibrationCalculatedHeightLabel->setText(
                        "Altura calculada: --- mm"
                    );
                }
                else
                {
                    configCalibrationPositionLabel->setText(
                        QString(
                            "Posición relativa: %1 pulsos"
                        ).arg(
                            relativePosition
                        )
                    );
                }

           /*
            * Calcular altura solamente cuando existe
            * una referencia válida del encoder.
            */
            if (!systemState.stm32_connected ||
                bodyState.encoder_referenced)
            {
                double calculatedHeightMm = 0.0;

                if (interpolateCalibrationHeight(
                        body,
                        relativePosition,
                        calculatedHeightMm))
                {
                    configCalibrationCalculatedHeightLabel->setText(
                        QString(
                            "Altura calculada: %1 mm"
                        ).arg(
                            calculatedHeightMm,
                            0,
                            'f',
                            1
                        )
                    );
                }
                else
                {
                    configCalibrationCalculatedHeightLabel->setText(
                        "Altura calculada: --- mm"
                    );
                }
            }

                configCalibrationMinLabel->setText(
                    QString(
                        "Encoder mínimo: %1"
                    ).arg(
                        cal.encoderZero
                    )
                );

                configCalibrationMaxLabel->setText(
                    QString(
                        "Encoder máximo: %1"
                    ).arg(
                        cal.encoderMaximum
                    )
                );

                if (systemState.stm32_connected)
                {
                    configCalibrationStateLabel->setText(
                        bodyState.encoder_referenced
                            ? "Estado: CALIBRADO - HOMING COMPLETADO"
                            : "Estado: CALIBRADO - HOMING REQUERIDO"
                    );
                }
                else
                {
                    configCalibrationStateLabel->setText(
                        "Estado: CALIBRADO - STM32 SIN CONEXIÓN"
                    );
                }
            }
        }
    }

        /*
     * ========================================================
     * RENDIMIENTO DE DESPANOJADO
     * ========================================================
     */

    const TasselCounter::State counterState =
        tasselCounter.getState();

    const TasselVerifier::State verifierState =
        tasselVerifier.getState();


    if (tasselDetectedLabel != nullptr)
    {
        tasselDetectedLabel->setText(
            QString(
                "Detectadas: %1"
            ).arg(
                counterState.front_count
            )
        );
    }


    if (tasselRemovedLabel != nullptr)
    {
        tasselRemovedLabel->setText(
            QString(
                "Removidas: %1"
            ).arg(
                verifierState.verified_removed
            )
        );
    }


    if (tasselRemainingLabel != nullptr)
    {
        tasselRemainingLabel->setText(
            QString(
                "Presentes: %1"
            ).arg(
                verifierState.verified_remaining
            )
        );
    }


    if (tasselEfficiencyLabel != nullptr)
    {
        const std::uint64_t verifiedTotal =
            verifierState.verified_removed +
            verifierState.verified_remaining;

        if (verifiedTotal > 0)
        {
            const double efficiency =
                100.0 *
                static_cast<double>(
                    verifierState.verified_removed
                ) /
                static_cast<double>(
                    verifiedTotal
                );

            tasselEfficiencyLabel->setText(
                QString(
                    "Efectividad: %1 %"
                ).arg(
                    efficiency,
                    0,
                    'f',
                    1
                )
            );

                        if (efficiency >= 90.0)
            {
                tasselEfficiencyLabel->setStyleSheet(
                    "font-size: 16px;"
                    "font-weight: bold;"
                    "color: #2E7D32;"
                );
            }
            else if (efficiency >= 75.0)
            {
                tasselEfficiencyLabel->setStyleSheet(
                    "font-size: 16px;"
                    "font-weight: bold;"
                    "color: #F9A825;"
                );
            }
            else
            {
                tasselEfficiencyLabel->setStyleSheet(
                    "font-size: 16px;"
                    "font-weight: bold;"
                    "color: #C62828;"
                );
            }
        }
        else
        {
            tasselEfficiencyLabel->setText(
                "Efectividad: -- %"
            );

            tasselEfficiencyLabel->setStyleSheet(
                "font-size: 16px;"
                "font-weight: bold;"
                "color: #616161;"
            );
        }
    }
    updateSystemStatus();
    updateFaultPage();
    updateTestPage();


    /*
    * ========================================================
    * DIAGNÓSTICO DE COMUNICACIONES EN TIEMPO REAL
    * ========================================================
    */
    HagieState::SystemState system =
        state->getSystemState();

    /*
    * ========================================================
    * LOG - CAMBIO DE ESTADO STM32
    * ========================================================
    */
    if (!logStm32StateInitialized)
    {
        logPreviousStm32Connected =
            system.stm32_connected;

        logStm32StateInitialized =
            true;
    }
    else if (system.stm32_connected !=
            logPreviousStm32Connected)
    {
        addLogMessage(
            system.stm32_connected
                ? "STM32 conectada"
                : "STM32 desconectada"
        );

        logPreviousStm32Connected =
            system.stm32_connected;
    }
    /*
    * ========================================================
    * LOG - CAMBIO DE ESTADO CAN / AXIOMATIC
    * ========================================================
    */
    if (!logCanStateInitialized)
    {
        logPreviousCanOk =
            system.can_ok;

        logCanStateInitialized =
            true;

        addLogMessage(
            system.can_ok
                ? "CAN / Axiomatic OK"
                : "CAN / Axiomatic FALLA"
        );
    }
    else if (system.can_ok !=
            logPreviousCanOk)
    {
        addLogMessage(
            system.can_ok
                ? "CAN / Axiomatic OK"
                : "CAN / Axiomatic FALLA"
        );

        logPreviousCanOk =
            system.can_ok;
    }


    /*
    * ========================================================
    * LOG - CAMBIO DE ESTADO VISIÓN 3D
    * ========================================================
    */
    if (!logVisionStateInitialized)
    {
        logPreviousVisionRunning =
            system.vision_running;

        logVisionStateInitialized =
            true;

        addLogMessage(
            system.vision_running
                ? "Visión 3D activa"
                : "Visión 3D detenida"
        );
    }
    else if (system.vision_running !=
            logPreviousVisionRunning)
    {
        addLogMessage(
            system.vision_running
                ? "Visión 3D activa"
                : "Visión 3D detenida"
        );

        logPreviousVisionRunning =
            system.vision_running;
    }

        /*
     * ========================================================
     * LOG - CAMBIO DE ESTADO IA
     * ========================================================
     */
    if (!logAiStateInitialized)
    {
        logPreviousAiRunning =
            system.ai_running;

        logAiStateInitialized =
            true;
    }
    else if (system.ai_running !=
            logPreviousAiRunning)
    {
        addLogMessage(
            system.ai_running
                ? "IA / detector de panojas activo"
                : "IA / detector de panojas detenido"
        );

        logPreviousAiRunning =
            system.ai_running;
    }

     /*
     * ========================================================
     * LOG - RESUMEN PERIÓDICO DE IA / DESPANOJADO
     * ========================================================
     */
    const QDateTime nowLogTime =
        QDateTime::currentDateTime();

    if (!logLastAiSummaryTime.isValid() ||
        logLastAiSummaryTime.msecsTo(nowLogTime) >= 5000)
    {
        const TasselCounter::State counterState =
            tasselCounter.getState();

        const TasselVerifier::State verifierState =
            tasselVerifier.getState();

        const std::uint64_t verifiedTotal =
            verifierState.verified_removed +
            verifierState.verified_remaining;

        QString efficiencyText =
            "--";

        if (verifiedTotal > 0)
        {
            const double efficiency =
                100.0 *
                static_cast<double>(
                    verifierState.verified_removed
                ) /
                static_cast<double>(
                    verifiedTotal
                );

            efficiencyText =
                QString::number(
                    efficiency,
                    'f',
                    1
                );
        }

        const QString aiSummary =
            QString(
                "IA: detectadas=%1 | removidas=%2 | "
                "presentes=%3 | pendientes=%4 | "
                "efectividad=%5 %"
            )
                .arg(counterState.front_count)
                .arg(verifierState.verified_removed)
                .arg(verifierState.verified_remaining)
                .arg(verifierState.pending)
                .arg(efficiencyText);

        if (aiSummary != logPreviousAiSummary)
        {
            addLogMessage(
                aiSummary
            );

            logPreviousAiSummary =
                aiSummary;
        }

        logLastAiSummaryTime =
            nowLogTime;
    }
    /*
     * ========================================================
     * LOG - RESUMEN PERIÓDICO DE VISIÓN 3D
     * ========================================================
     */
    if (!logLastVisionSummaryTime.isValid() ||
        logLastVisionSummaryTime.msecsTo(nowLogTime) >= 5000)
    {
        if (visionHeightSource != nullptr)
        {
            const VisionHeightSource::VisionResult visionResult =
                visionHeightSource->getResult();

            QStringList visionBodyTexts;

            for (std::size_t body = 0;
                 body < VisionHeightSource::BODY_COUNT;
                 ++body)
            {
                const VisionHeightSource::BodyVisionResult& bodyResult =
                    visionResult.bodies[body];

                if (bodyResult.valid)
                {
                    visionBodyTexts.append(
                        QString(
                            "C%1=%2 mm"
                        )
                            .arg(body + 1)
                            .arg(bodyResult.height_mm)
                    );
                }
                else
                {
                    visionBodyTexts.append(
                        QString(
                            "C%1=INVÁLIDA"
                        ).arg(body + 1)
                    );
                }
            }

            const QString visionSummary =
                QString(
                    "VISIÓN 3D: %1"
                ).arg(
                    visionBodyTexts.join(
                        " | "
                    )
                );

            if (visionSummary !=
                logPreviousVisionSummary)
            {
                addLogMessage(
                    visionSummary
                );

                logPreviousVisionSummary =
                    visionSummary;
            }
        }

        logLastVisionSummaryTime =
            nowLogTime;
    }

    if (communicationsStm32StatusLabel != nullptr)
    {
        communicationsStm32StatusLabel->setText(
            system.stm32_connected
                ? "Estado: CONECTADA"
                : "Estado: DESCONECTADA"
        );
    }


    if (communicationsStm32UptimeLabel != nullptr)
    {
        const uint32_t uptimeSeconds =
            system.stm32_uptime_ticks / 1000U;

        const uint32_t hours =
            uptimeSeconds / 3600U;

        const uint32_t minutes =
            (uptimeSeconds % 3600U) / 60U;

        const uint32_t seconds =
            uptimeSeconds % 60U;


        communicationsStm32UptimeLabel->setText(
            QString("Uptime: %1 h %2 min %3 s")
                .arg(hours)
                .arg(minutes)
                .arg(seconds)
        );
    }


    if (communicationsUartErrorsLabel != nullptr)
    {
        communicationsUartErrorsLabel->setText(
            QString("Errores UART: %1")
                .arg(system.uart_error_count)
        );
    }


    if (communicationsTxDroppedLabel != nullptr)
    {
        communicationsTxDroppedLabel->setText(
            QString("TX descartados: %1")
                .arg(system.jetson_tx_queue_dropped)
        );
    }


    if (communicationsCanStatusLabel != nullptr)
    {
        communicationsCanStatusLabel->setText(
            system.can_ok
                ? "Estado CAN: OK"
                : "Estado CAN: FALLA"
        );
    }


    if (communicationsAxiomaticModulesLabel != nullptr)
    {
        communicationsAxiomaticModulesLabel->setText(
            QString("Módulos detectados: %1")
                .arg(system.axiomatic_modules)
        );
    }


    if (communicationsCanDroppedLabel != nullptr)
    {
        communicationsCanDroppedLabel->setText(
            QString("RX descartados: %1")
                .arg(system.axiomatic_rx_dropped)
        );
    }


    if (communicationsAx020800StatusLabel != nullptr)
    {
        communicationsAx020800StatusLabel->setText(
            system.ax020800_connected
                ? "AX020800: CONECTADO"
                : "AX020800: DESCONECTADO"
        );
    }

    if (communicationsAx020800RxLabel != nullptr)
    {
        communicationsAx020800RxLabel->setText(
            QString("AX020800 RX: %1")
                .arg(system.ax020800_rx_count)
        );
    }

    if (communicationsAx020800TxLabel != nullptr)
    {
        communicationsAx020800TxLabel->setText(
            QString("AX020800 TX: %1")
                .arg(system.ax020800_tx_count)
        );
    }

    if (communicationsAx020800ErrorsLabel != nullptr)
    {
        communicationsAx020800ErrorsLabel->setText(
            QString("AX020800 errores TX: %1")
                .arg(system.ax020800_tx_errors)
        );
    }

    if (communicationsAx020800CurrentStatusLabel != nullptr)
    {
        communicationsAx020800CurrentStatusLabel->setText(
            system.stm32_connected && system.ax020800_current_valid
                ? "Telemetría FF01: ACTIVA"
                : "Telemetría FF01: SIN SEÑAL"
        );
    }

    if (communicationsAx020800CurrentStatusFF02Label != nullptr)
    {
        communicationsAx020800CurrentStatusFF02Label->setText(
            system.stm32_connected && system.ax020800_current_5to6_valid
                ? "Telemetría FF02: ACTIVA"
                : "Telemetría FF02: SIN SEÑAL"
        );
    }

    if (communicationsAx020800Current1Label != nullptr)
    {
        communicationsAx020800Current1Label->setText(
            system.stm32_connected && system.ax020800_current_valid
                ? QString("Cuerpo 4 - OUT1 SUBIR: %1 (bruto)")
                    .arg(system.ax020800_current_1_raw)
                : "Cuerpo 4 - OUT1 SUBIR: ---"
        );
    }

    if (communicationsAx020800Current2Label != nullptr)
    {
        communicationsAx020800Current2Label->setText(
            system.stm32_connected && system.ax020800_current_valid
                ? QString("Cuerpo 4 - OUT2 BAJAR: %1 (bruto)")
                    .arg(system.ax020800_current_2_raw)
                : "Cuerpo 4 - OUT2 BAJAR: ---"
        );
    }

    if (communicationsAx020800Current3Label != nullptr)
    {
        communicationsAx020800Current3Label->setText(
            system.stm32_connected && system.ax020800_current_3to4_valid
                ? QString("Cuerpo 5 - OUT3 SUBIR: %1 (bruto)")
                    .arg(system.ax020800_current_3_raw)
                : "Cuerpo 5 - OUT3 SUBIR: ---"
        );
    }

    if (communicationsAx020800Current4Label != nullptr)
    {
        communicationsAx020800Current4Label->setText(
            system.stm32_connected && system.ax020800_current_3to4_valid
                ? QString("Cuerpo 5 - OUT4 BAJAR: %1 (bruto)")
                    .arg(system.ax020800_current_4_raw)
                : "Cuerpo 5 - OUT4 BAJAR: ---"
        );
    }

    if (communicationsAx020800Current5Label != nullptr)
    {
        communicationsAx020800Current5Label->setText(
            system.stm32_connected && system.ax020800_current_5to6_valid
                ? QString("Cuerpo 6 - OUT5 SUBIR: %1 (bruto)")
                    .arg(system.ax020800_current_5_raw)
                : "Cuerpo 6 - OUT5 SUBIR: ---"
        );
    }

    if (communicationsAx020800Current6Label != nullptr)
    {
        communicationsAx020800Current6Label->setText(
            system.stm32_connected && system.ax020800_current_5to6_valid
                ? QString("Cuerpo 6 - OUT6 BAJAR: %1 (bruto)")
                    .arg(system.ax020800_current_6_raw)
                : "Cuerpo 6 - OUT6 BAJAR: ---"
        );
    }

    if (communicationsAx020800CurrentRxLabel != nullptr)
    {
        communicationsAx020800CurrentRxLabel->setText(
            QString("Mensajes FF01 RX: %1")
                .arg(system.ax020800_current_rx_count)
        );
    }

    if (communicationsImuStatusLabel != nullptr)
    {
        communicationsImuStatusLabel->setText(
            system.imu_valid
                ? "Estado: OK"
                : "Estado: NO DISPONIBLE"
        );
    }


    if (communicationsVisionStatusLabel != nullptr)
    {
        communicationsVisionStatusLabel->setText(
            system.vision_running
                ? "Estado: ACTIVA"
                : "Estado: DETENIDA"
        );
    }

    /*
    * ========================================================
    * IMU GENERAL HAGIE EN TIEMPO REAL
    * ========================================================
    */
    if (configHagieImuLabel != nullptr)
{
    PointCloudSource::CameraOrientation
        machineOrientation;


    if (vision3DWorker != nullptr)
    {
        machineOrientation =
            vision3DWorker->getMachineOrientation();
    }


    if (machineOrientation.valid)
    {
        configHagieImuLabel->setText(
            QString(
                "IMU Hagie: Roll %1° | Pitch %2°"
            )
                .arg(
                    machineOrientation.roll_deg,
                    0,
                    'f',
                    2
                )
                .arg(
                    machineOrientation.pitch_deg,
                    0,
                    'f',
                    2
                )
        );
    }
    else
    {
        configHagieImuLabel->setText(
            "IMU Hagie: NO DISPONIBLE"
        );
    }
}

    /*
     * ========================================================
     * DIAGNÓSTICO EN TIEMPO REAL DE IMU DE CÁMARA
     * ========================================================
     */
    if (vision3DWorker != nullptr &&
        currentVisionCamera <
            Vision3DProcessor::CAMERA_COUNT)
    {
        PointCloudSource::CameraOrientation
            cameraOrientation =
                vision3DWorker->getCameraOrientation(
                    currentVisionCamera
                );


        if (configVisionCameraImuLabel != nullptr)
        {
            if (cameraOrientation.valid)
            {
                configVisionCameraImuLabel->setText(
                    QString(
                        "IMU cámara: Roll %1° | Pitch %2°"
                    )
                        .arg(
                            cameraOrientation.roll_deg,
                            0,
                            'f',
                            2
                        )
                        .arg(
                            cameraOrientation.pitch_deg,
                            0,
                            'f',
                            2
                        )
                );
            }
            else
            {
                configVisionCameraImuLabel->setText(
                    "IMU cámara: NO DISPONIBLE"
                );
            }
        }


        if (configVisionCameraMountingErrorLabel != nullptr)
        {
            float rollOffsetDeg = 0.0f;
            float pitchOffsetDeg = 0.0f;


            if (vision3DWorker->getCameraMountingOffset(
                    currentVisionCamera,
                    rollOffsetDeg,
                    pitchOffsetDeg
                ))
            {
                configVisionCameraMountingErrorLabel->setText(
                    QString(
                        "Error montaje: Roll %1° | Pitch %2°"
                    )
                        .arg(
                            rollOffsetDeg,
                            0,
                            'f',
                            2
                        )
                        .arg(
                            pitchOffsetDeg,
                            0,
                            'f',
                            2
                        )
                );
            }
            else
            {
                configVisionCameraMountingErrorLabel->setText(
                    "Error montaje: NO DISPONIBLE"
                );
            }
        }
    }
}


void MainWindow::updateSystemStatus()
{
    if (state == nullptr ||
        systemStatusLabel == nullptr)
    {
        return;
    }

    HagieState::SystemState system =
        state->getSystemState();

    QString stm32Text =
        system.stm32_connected
            ? "STM32: CONECTADA"
            : "STM32: DESCONECTADA";

    QString canText =
        system.can_ok
            ? "CAN: OK"
            : "CAN: FALLA";

    QString imuText =
        system.imu_valid
            ? "IMU: OK"
            : "IMU: NO VÁLIDA";

    QString visionText;

    if (!system.vision_running)
    {
        visionText =
            "VISIÓN: DETENIDA";
    }
    else if (visionHeightSource == nullptr)
    {
        visionText =
            "VISIÓN: ACTIVA";
    }
    else
    {
        VisionHeightSource::SourceMode mode =
            visionHeightSource->getSourceMode();

        if (mode ==
            VisionHeightSource::SourceMode::SIMULATION)
        {
            visionText =
                "VISIÓN: ACTIVA (SIMULACIÓN)";
        }
        else
        {
            visionText =
                "VISIÓN: ACTIVA (CÁMARAS 3D)";
        }
    }

    QString aiText =
        system.ai_running
            ? "IA: ACTIVA"
            : "IA: DETENIDA";

    systemStatusLabel->setText(
        stm32Text
        + " | "
        + canText
        + " | "
        + imuText
        + " | "
        + visionText
        + " | "
        + aiText
    );


    if (stm32Worker != nullptr &&
        configSyncLabel != nullptr)
    {
        STM32Worker::ConfigSyncStatus configStatus =
            stm32Worker->getConfigSyncStatus();

        switch (configStatus)
        {
            case STM32Worker::ConfigSyncStatus::PENDING:
            {
                configSyncLabel->setText(
                    "CONFIG STM32: PENDIENTE"
                );

                configSyncLabel->setStyleSheet(
                    "font-weight: bold;"
                    "color: orange;"
                );

                break;
            }

            case STM32Worker::ConfigSyncStatus::SYNCHRONIZED:
            {
                configSyncLabel->setText(
                    "CONFIG STM32: SINCRONIZADA"
                );

                configSyncLabel->setStyleSheet(
                    "font-weight: bold;"
                    "color: green;"
                );

                break;
            }

            case STM32Worker::ConfigSyncStatus::ERROR:
            {
                configSyncLabel->setText(
                    "CONFIG STM32: ERROR"
                );

                configSyncLabel->setStyleSheet(
                    "font-weight: bold;"
                    "color: red;"
                );

                break;
            }
        }
    }
}

void MainWindow::updateFaultPage()
{
    if (state == nullptr)
    {
        return;
    }

    /*
     * ========================================================
     * FALLAS GLOBALES
     * ========================================================
     */

    HagieState::SystemState system =
        state->getSystemState();

    QStringList systemFaultList;

    if ((system.system_faults & 0x01U) != 0)
    {
        systemFaultList
            << "JETSON_TIMEOUT";
    }

    if ((system.system_faults & 0x02U) != 0)
    {
        systemFaultList
            << "IMU_TIMEOUT";
    }

    if ((system.system_faults & 0x04U) != 0)
    {
        systemFaultList
            << "UART_RX";
    }

    if ((system.system_faults & 0x08U) != 0)
    {
        systemFaultList
            << "UART_TX";
    }

    if ((system.system_faults & 0x10U) != 0)
    {
        systemFaultList
            << "CAN";
    }


    if (systemFaultList.isEmpty())
    {
        systemFaultsLabel->setText(
            "Fallas globales: OK"
        );
    }
    else
    {
        systemFaultsLabel->setText(
            "Fallas globales: "
            + systemFaultList.join(" | ")
        );
    }


    /*
     * ========================================================
     * FALLAS POR CUERPO
     * ========================================================
     */

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        HagieState::BodyState bodyState =
            state->getBodyState(body);


            /*
            * El botón solamente se habilita
            * si existe una falla recuperable.
            *
            * 0x04 = NO_MOVEMENT.
            * 0x20 = TARGET_TIMEOUT.
            */
            if (clearNoMovementButtons[body] != nullptr)
            {
                const bool hasRecoverableFault =
                    (bodyState.faults & 0x24U) != 0;

                clearNoMovementButtons[body]
                    ->setEnabled(
                        hasRecoverableFault
                    );
            }

        QStringList faults;


        if ((bodyState.faults & 0x01U) != 0)
        {
            faults
                << "ENCODER_TIMEOUT";
        }

        if ((bodyState.faults & 0x02U) != 0)
        {
            faults
                << "ENCODER_RANGE";
        }

        if ((bodyState.faults & 0x04U) != 0)
        {
            faults
                << "NO_MOVEMENT";
        }

        if ((bodyState.faults & 0x08U) != 0)
        {
            faults
                << "MIN_LIMIT";
        }

        if ((bodyState.faults & 0x10U) != 0)
        {
            faults
                << "MAX_LIMIT";
        }

        if ((bodyState.faults & 0x20U) != 0)
        {
            faults
                << "TARGET_TIMEOUT";
        }

        if ((bodyState.faults & 0x40U) != 0)
        {
            faults
                << "VALVE_ERROR";
        }


        if (faults.isEmpty())
        {
            bodyFaultDetailLabels[body]
                ->setText("OK");
        }
        else
        {
            bodyFaultDetailLabels[body]
                ->setText(
                    faults.join("\n")
                );
        }
    }
}

void MainWindow::updateMachineCameraReference()
{
    if (machineReferenceWidget == nullptr)
    {
        return;
    }

    for (std::size_t camera = 0;
         camera < Vision3DProcessor::CAMERA_COUNT;
         ++camera)
    {
        const Vision3DProcessor::CameraConfig &config =
            visionCameraConfigs[camera];

        const double xMm =
            static_cast<double>(
                config.geometry.position_x_mm
            );

        const double yMm =
            static_cast<double>(
                config.geometry.position_y_mm
            );

        machineReferenceWidget->setCameraPosition(
            static_cast<int>(camera),
            xMm,
            yMm,
            config.enabled
        );
    }
}

void MainWindow::saveVisionCameraFromWidgets(
    std::size_t camera)
{
    if (camera >= Vision3DProcessor::CAMERA_COUNT)
    {
        return;
    }

    visionCameraSerialNumbers[camera] =
        static_cast<uint32_t>(
            configVisionCameraSerial->value()
        );

    Vision3DProcessor::CameraConfig& config =
        visionCameraConfigs[camera];


    /*
     * Cámara habilitada.
     */
    config.enabled =
        configVisionCameraEnabled->isChecked();


    /*
     * Cuerpos atendidos.
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        config.body_enabled[body] =
            configVisionCameraBodyChecks[body]
                ->isChecked();
    }


    /*
     * Geometría física.
     */
    config.geometry.position_x_mm =
        static_cast<float>(
            configVisionCameraPositionX->value()
        );

    config.geometry.position_y_mm =
        static_cast<float>(
            configVisionCameraPositionY->value()
        );

    config.geometry.position_z_mm =
        static_cast<float>(
            configVisionCameraPositionZ->value()
        );


    /*
     * Altura respecto del piso.
     */
    config.geometry.camera_height_mm =
        static_cast<float>(
            configVisionCameraHeight->value()
        );


    /*
     * Orientación fija de montaje.
     */
    config.geometry.roll_offset_deg =
        static_cast<float>(
            configVisionCameraRoll->value()
        );

    config.geometry.pitch_offset_deg =
        static_cast<float>(
            configVisionCameraPitch->value()
        );
      
      
}


void MainWindow::loadVisionCameraIntoWidgets(
    std::size_t camera)
{
    if (camera >= Vision3DProcessor::CAMERA_COUNT)
    {
        return;
    }

    configVisionCameraSerial->setValue(
        static_cast<int>(
            visionCameraSerialNumbers[camera]
        )
    );

    const Vision3DProcessor::CameraConfig& config =
        visionCameraConfigs[camera];


    /*
     * Cámara habilitada.
     */
    configVisionCameraEnabled->setChecked(
        config.enabled
    );


    /*
     * Cuerpos atendidos.
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        configVisionCameraBodyChecks[body]
            ->setChecked(
                config.body_enabled[body]
            );
    }


    /*
     * Geometría física.
     */
    configVisionCameraPositionX->setValue(
        config.geometry.position_x_mm
    );

    configVisionCameraPositionY->setValue(
        config.geometry.position_y_mm
    );

    configVisionCameraPositionZ->setValue(
        config.geometry.position_z_mm
    );


    /*
     * Altura respecto del piso.
     */
    configVisionCameraHeight->setValue(
        config.geometry.camera_height_mm
    );


    /*
     * Orientación fija de montaje.
     */
    configVisionCameraRoll->setValue(
        config.geometry.roll_offset_deg
    );

    configVisionCameraPitch->setValue(
        config.geometry.pitch_offset_deg
    );

    /*
     * Actualizar estado ZED al cambiar de cámara.
     */
    refreshZedCameraDetection();
}

void MainWindow::applyVisionBodyRegions()
{
    if (vision3DProcessor == nullptr)
    {
        return;
    }

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        Vision3DProcessor::BodyRegion region;

        region.min_x =
            static_cast<float>(
                configVisionRegionMinX[body]->value()
            );

        region.max_x =
            static_cast<float>(
                configVisionRegionMaxX[body]->value()
            );

        region.min_y =
            static_cast<float>(
                configVisionRegionMinY[body]->value()
            );

        region.max_y =
            static_cast<float>(
                configVisionRegionMaxY[body]->value()
            );

        region.min_z =
            static_cast<float>(
                configVisionRegionMinZ[body]->value()
            );

        region.max_z =
            static_cast<float>(
                configVisionRegionMaxZ[body]->value()
            );

        region.min_points =
            static_cast<std::size_t>(
                configVisionRegionMinPoints[body]->value()
            );

        vision3DProcessor->setBodyRegion(
            body,
            region
        );
    }
}

bool MainWindow::speedTelemetryFresh() const
{
    if (!state || !state->getSystemState().stm32_connected) return false;
    const auto speed = state->getSpeedState();
    const uint64_t now = static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    return speed.valid && speed.received_ms != 0 &&
           now >= speed.received_ms && now - speed.received_ms <= 500;
}

double MainWindow::getForwardSpeedKmh() const
{
    if (!configSpeedSourceCombo || configSpeedSourceCombo->currentData().toInt() == 0)
        return configTasselSpeedSpin ? configTasselSpeedSpin->value() : 0.0;
    if (!speedTelemetryFresh() || !configSpeedPulsesPerMeterSpin) return 0.0;
    const double pulsesPerMeter = configSpeedPulsesPerMeterSpin->value();
    if (pulsesPerMeter <= 0.0) return 0.0;
    return (state->getSpeedState().frequency_millihz / 1000.0) *
           3.6 / pulsesPerMeter;
}

void MainWindow::cancelSpeedCalibration(const QString& reason)
{
    speedCalibrationActive = false;
    if (configSpeedCalibrationDistanceSpin)
        configSpeedCalibrationDistanceSpin->setEnabled(true);
    if (configSpeedPulsesPerMeterSpin)
        configSpeedPulsesPerMeterSpin->setEnabled(true);
    if (configSpeedCalibrationStatusLabel)
        configSpeedCalibrationStatusLabel->setText(reason);
    if (configSpeedCalibrationFinishButton)
        configSpeedCalibrationFinishButton->setEnabled(false);
}

void MainWindow::startSpeedCalibration()
{
    if (!speedTelemetryFresh()) {
        cancelSpeedCalibration("SIN DATO del STM32: no se puede iniciar.");
        return;
    }
    const auto speed = state->getSpeedState();
    speedCalibrationStartPulses = speed.total_pulses;
    speedCalibrationLastPulses = speed.total_pulses;
    speedCalibrationLastUptime = speed.uptime_ms;
    speedCalibrationDistanceM = configSpeedCalibrationDistanceSpin->value();
    speedCalibrationActive = true;
    configSpeedCalibrationDistanceSpin->setEnabled(false);
    configSpeedPulsesPerMeterSpin->setEnabled(false);
    configSpeedCalibrationStatusLabel->setText("Calibrando: 0 pulsos.");
    updateSpeedUi();
}

void MainWindow::finishSpeedCalibration()
{
    updateSpeedUi();
    if (!speedCalibrationActive) return;
    const auto speed = state->getSpeedState();
    const uint64_t pulses = speed.total_pulses - speedCalibrationStartPulses;
    if (pulses == 0) {
        cancelSpeedCalibration("No se contaron pulsos; se conserva el valor anterior.");
        return;
    }
    const double scale = static_cast<double>(pulses) / speedCalibrationDistanceM;
    if (!std::isfinite(scale) || scale < 0.001 ||
        scale > configSpeedPulsesPerMeterSpin->maximum()) {
        cancelSpeedCalibration("Resultado fuera de rango; repetí la calibración.");
        return;
    }
    cancelSpeedCalibration("Calibración lista. Presioná GUARDAR CONFIGURACIÓN.");
    configSpeedPulsesPerMeterSpin->setValue(scale);
    updateSpeedUi();
}

void MainWindow::updateSpeedUi()
{
    if (!configSpeedSourceCombo || !configCurrentSpeedLabel ||
        !configSpeedCalibrationStartButton) return;
    const bool fresh = speedTelemetryFresh();
    const bool sensor = configSpeedSourceCombo->currentData().toInt() == 1;
    configTasselSpeedSpin->setEnabled(!sensor);

    if (speedCalibrationActive) {
        if (!fresh) {
            cancelSpeedCalibration("Calibración interrumpida: se perdió el dato del STM32.");
        } else {
            const auto speed = state->getSpeedState();
            const uint32_t elapsed = speed.uptime_ms - speedCalibrationLastUptime;
            if (speed.total_pulses < speedCalibrationLastPulses || elapsed > 0x80000000U) {
                cancelSpeedCalibration("Calibración interrumpida: contador o STM32 reiniciado.");
            } else {
                speedCalibrationLastPulses = speed.total_pulses;
                speedCalibrationLastUptime = speed.uptime_ms;
                configSpeedCalibrationStatusLabel->setText(
                    QString("Calibrando: %1 pulsos en un tramo de %2 m.")
                    .arg(static_cast<qulonglong>(speed.total_pulses - speedCalibrationStartPulses))
                    .arg(speedCalibrationDistanceM, 0, 'f', 2));
            }
        }
    }
    configSpeedCalibrationStartButton->setEnabled(fresh && !speedCalibrationActive);
    configSpeedCalibrationFinishButton->setEnabled(fresh && speedCalibrationActive);

    if (sensor && !fresh)
        configCurrentSpeedLabel->setText("Velocidad actual: SIN DATO");
    else if (sensor && configSpeedPulsesPerMeterSpin->value() <= 0.0)
        configCurrentSpeedLabel->setText("Velocidad actual: SIN CALIBRAR");
    else
        configCurrentSpeedLabel->setText(
            QString("Velocidad actual: %1 km/h (%2)")
            .arg(getForwardSpeedKmh(), 0, 'f', 1)
            .arg(sensor ? "STM32" : "MANUAL"));

    if (dashboardSpeedValueLabel && dashboardSpeedSourceLabel)
    {
        const bool uncalibrated = sensor && fresh &&
            configSpeedPulsesPerMeterSpin->value() <= 0.0;
        const bool unavailable = sensor && !fresh;
        dashboardSpeedValueLabel->setText(
            unavailable ? QString("SIN DATO") :
            uncalibrated ? QString("SIN CALIBRAR") :
            QString("%1").arg(getForwardSpeedKmh(), 0, 'f', 1)
        );
        dashboardSpeedValueLabel->setStyleSheet(
            unavailable || uncalibrated
                ? "font-size: 18px; font-weight: bold; color: #984500;"
                : "font-size: 44px; font-weight: bold; color: #172a3a;"
        );
        dashboardSpeedSourceLabel->setText(
            sensor ? "SENSOR STM32" : "MANUAL / PRUEBAS"
        );
        dashboardSpeedSourceLabel->setStyleSheet(
            sensor
                ? "font-size: 10px; font-weight: bold; color: #176642;"
                : "font-size: 10px; font-weight: bold; color: #984500;"
        );

        if (cameraSpeedValueLabel && cameraSpeedSourceLabel)
        {
            cameraSpeedValueLabel->setText(
                unavailable || uncalibrated
                    ? dashboardSpeedValueLabel->text()
                    : dashboardSpeedValueLabel->text() + " km/h");

            cameraSpeedValueLabel->setStyleSheet(
                unavailable || uncalibrated
                    ? "font-size: 14px; font-weight: bold; color: #984500;"
                    : "font-size: 24px; font-weight: bold; color: #172a3a;");

            cameraSpeedSourceLabel->setText(
                dashboardSpeedSourceLabel->text());

            cameraSpeedSourceLabel->setStyleSheet(
                dashboardSpeedSourceLabel->styleSheet());
        }
    }

    refreshCameraOperationControls();
    updateTasselVerificationTiming();
}

MainWindow::VisionHeightSample
MainWindow::getDelayedVisionSample(
    std::size_t body,
    uint64_t nowMs) const
{
    VisionHeightSample result;

    if (body >= HagieState::BODY_COUNT)
    {
        return result;
    }

    const double speedKmh =
        getForwardSpeedKmh();

    if (speedKmh < 0.1)
    {
        return result;
    }

    constexpr double CAMERA_TO_BODY_DISTANCE_MM =
        300.0;

    const double speedMmPerMs =
        speedKmh / 3.6;

    const double delayMs =
        CAMERA_TO_BODY_DISTANCE_MM /
        speedMmPerMs;

    const uint64_t delayMsRounded =
        static_cast<uint64_t>(
            qRound(delayMs)
        );

    if (nowMs < delayMsRounded)
    {
        return result;
    }

    const uint64_t desiredTimestamp =
        nowMs - delayMsRounded;

    const auto& history =
        visionHeightHistory[body];

    if (history.empty())
    {
        return result;
    }

    /*
     * Buscar la muestra más reciente que ya haya
     * llegado físicamente a la posición del cuerpo.
     */
    for (auto it = history.rbegin();
         it != history.rend();
         ++it)
    {
        if (it->timestamp_ms <= desiredTimestamp)
        {
            return *it;
        }
    }

    return result;
}

void MainWindow::updateTasselVerificationTiming()
{
    if (configTasselSpeedSpin == nullptr ||
        configTasselCameraDistanceSpin == nullptr ||
        configTasselTimingToleranceSpin == nullptr ||
        configTasselExpectedTimeLabel == nullptr ||
        configTasselVerificationWindowLabel == nullptr)
    {
        return;
    }

    const double speedKmh =
        getForwardSpeedKmh();

    const double distanceMm =
        static_cast<double>(
            configTasselCameraDistanceSpin->value()
        );

    const double tolerancePercent =
        configTasselTimingToleranceSpin->value();

    // Below 0.1 km/h the time-based verification is suspended.
    tasselVerifier.setEnabled(speedKmh >= 0.1);
    if (speedKmh < 0.1)
    {
        configTasselExpectedTimeLabel->setText(
            "Tiempo estimado hasta cámara trasera: --- ms"
        );

        configTasselVerificationWindowLabel->setText(
            "Verificación suspendida: sin velocidad válida o máquina detenida."
        );

        return;
    }

    /*
     * km/h -> mm/ms
     *
     * 1 km/h = 1000000 mm / 3600000 ms
     *        = 1 / 3.6 mm/ms
     */
    const double speedMmPerMs =
        speedKmh / 3.6;

    const double expectedTimeMs =
        distanceMm /
        speedMmPerMs;

    const double toleranceFactor =
        tolerancePercent /
        100.0;

    const double minDelayMs =
        expectedTimeMs *
        (1.0 - toleranceFactor);

    const double maxDelayMs =
        expectedTimeMs *
        (1.0 + toleranceFactor);

    tasselVerifier.setVerificationWindow(
        static_cast<std::uint64_t>(
            qRound(minDelayMs)
        ),
        static_cast<std::uint64_t>(
            qRound(maxDelayMs)
        )
    );    

    configTasselExpectedTimeLabel->setText(
        QString(
            "Tiempo estimado hasta cámara trasera: %1 ms"
        ).arg(
            qRound(expectedTimeMs)
        )
    );

    configTasselVerificationWindowLabel->setText(
        QString(
            "Ventana de verificación: %1 - %2 ms"
        )
        .arg(
            qRound(minDelayMs)
        )
        .arg(
            qRound(maxDelayMs)
        )
    );
}

QString MainWindow::configurationFilePath() const
{
    QString configDir =
        QStandardPaths::writableLocation(
            QStandardPaths::AppConfigLocation
        );

    QDir dir;

    if (!dir.mkpath(configDir))
    {
        qWarning()
            << "No se pudo crear el directorio de configuración:"
            << configDir;
    }

    return QDir(configDir).filePath(
        "hagie_config.ini"
    );
}


bool MainWindow::systemReadyForAuto() const
{
    if (state == nullptr)
    {
        return false;
    }

    const HagieState::SystemState system =
        state->getSystemState();

    /*
     * Condiciones generales necesarias para
     * permitir funcionamiento automático.
     */
    if (!system.stm32_connected)
    {
        return false;
    }

    if (!system.can_ok)
    {
        return false;
    }

    return true;
}

bool MainWindow::interpolateCalibrationHeight(
    std::size_t body,
    int64_t encoderPosition,
    double &heightMm
) const
{
    /*
     * Verificar cuerpo válido.
     */
    if (body >= HagieState::BODY_COUNT)
    {
        return false;
    }

    const BodyCalibration &cal =
        bodyCalibration[body];

    /*
     * Necesitamos como mínimo dos puntos
     * para poder interpolar.
     */
    if (cal.points.size() < 2)
    {
        return false;
    }

    /*
     * Buscar el punto inmediatamente inferior
     * y el inmediatamente superior a la
     * posición actual del encoder.
     *
     * No importa en qué orden fueron
     * guardados los puntos.
     */
    const CalibrationPoint *lowerPoint =
        nullptr;

    const CalibrationPoint *upperPoint =
        nullptr;

    for (const CalibrationPoint &point :
         cal.points)
    {
        if (point.encoderPosition <=
            encoderPosition)
        {
            if (lowerPoint == nullptr ||
                point.encoderPosition >
                    lowerPoint->encoderPosition)
            {
                lowerPoint =
                    &point;
            }
        }

        if (point.encoderPosition >=
            encoderPosition)
        {
            if (upperPoint == nullptr ||
                point.encoderPosition <
                    upperPoint->encoderPosition)
            {
                upperPoint =
                    &point;
            }
        }
    }

    /*
     * Saturación fuera del intervalo calibrado.
     *
     * La protección de recorrido detiene la válvula,
     * pero la altura visual permanece en el extremo
     * calibrado y no cae artificialmente a cero.
     */
    if (lowerPoint == nullptr &&
        upperPoint != nullptr)
    {
        heightMm =
            static_cast<double>(
                upperPoint->realHeightMm
            );

        return true;
    }

    if (upperPoint == nullptr &&
        lowerPoint != nullptr)
    {
        heightMm =
            static_cast<double>(
                lowerPoint->realHeightMm
            );

        return true;
    }

    if (lowerPoint == nullptr ||
        upperPoint == nullptr)
    {
        return false;
    }

    /*
     * Si estamos exactamente sobre un
     * punto conocido, no hace falta
     * interpolar.
     */
    if (lowerPoint->encoderPosition ==
        upperPoint->encoderPosition)
    {
        heightMm =
            static_cast<double>(
                lowerPoint->realHeightMm
            );

        return true;
    }

    /*
     * Interpolación lineal entre los dos
     * puntos que rodean la posición actual.
     */
    const double x0 =
        static_cast<double>(
            lowerPoint->encoderPosition
        );

    const double x1 =
        static_cast<double>(
            upperPoint->encoderPosition
        );

    const double y0 =
        static_cast<double>(
            lowerPoint->realHeightMm
        );

    const double y1 =
        static_cast<double>(
            upperPoint->realHeightMm
        );

    const double x =
        static_cast<double>(
            encoderPosition
        );

    heightMm =
        y0 +
        ((x - x0) / (x1 - x0)) *
        (y1 - y0);

    return true;
}

void MainWindow::updateEncoderCalibrationInWorker(
    std::size_t body)
{
    constexpr std::size_t MAX_POINTS =
        15;

    if (stm32Worker == nullptr ||
        body >= HagieState::BODY_COUNT)
    {
        return;
    }

    std::array<int32_t, MAX_POINTS>
        positions {};

    std::array<uint16_t, MAX_POINTS>
        heightsMm {};

    uint8_t pointCount =
        0;

    for (const CalibrationPoint &point :
         bodyCalibration[body].points)
    {
        if (pointCount >= MAX_POINTS)
        {
            break;
        }

        if (
            point.encoderPosition <
                std::numeric_limits<int32_t>::min() ||
            point.encoderPosition >
                std::numeric_limits<int32_t>::max() ||
            point.realHeightMm < 0 ||
            point.realHeightMm >
                std::numeric_limits<uint16_t>::max()
        )
        {
            continue;
        }

        positions[pointCount] =
            static_cast<int32_t>(
                point.encoderPosition
            );

        heightsMm[pointCount] =
            static_cast<uint16_t>(
                point.realHeightMm
            );

        ++pointCount;
    }

    stm32Worker->setEncoderCalibration(
        static_cast<uint8_t>(body),
        positions.data(),
        heightsMm.data(),
        pointCount
    );
}

void MainWindow::saveConfiguration()
{
    QSettings settings(
        configurationFilePath(),
        QSettings::IniFormat
    );

    qInfo()
    << "CONFIG FILE REAL:"
    << settings.fileName();


    /*
    * ========================================================
    * Guardar el valor actualmente visible de altura medida
    * ========================================================
    *
    * El valor del QSpinBox normalmente se guarda al cambiar
    * de cuerpo. Si el usuario pulsa GUARDAR CONFIGURACIÓN
    * sin cambiar de cuerpo, debemos copiarlo primero.
    */
    if (configCalibrationRealHeightSpin != nullptr &&
        currentCalibrationBody < HagieState::BODY_COUNT)
    {
        bodyCalibration[
            currentCalibrationBody
        ].currentRealHeightMm =
            configCalibrationRealHeightSpin->value();
    }

        /*
     * ========================================================
     * Guardar el valor actualmente visible de cámara trasera
     * ========================================================
     *
     * El selector guarda el serial al cambiar de Cámara 6/7,
     * pero el usuario también puede editar el serial y pulsar
     * GUARDAR sin cambiar de cámara.
     */
    if (configRearRgbCameraSerial != nullptr &&
        currentRearRgbCamera <
            rearRgbCameraSerialNumbers.size())
    {
        rearRgbCameraSerialNumbers[
            currentRearRgbCamera
        ] =
            static_cast<uint32_t>(
                configRearRgbCameraSerial->value()
            );
    }

    /*
     * ========================================================
     * Configuración por cuerpo
     * ========================================================
     */

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        QString group =
            QString("Body%1")
                .arg(body + 1);

        settings.beginGroup(group);

        settings.setValue(
            "min_height_mm",
            configMinHeightSpin[body]->value()
        );

        settings.setValue(
            "max_height_mm",
            configMaxHeightSpin[body]->value()
        );

        settings.setValue(
            "encoder_scale_mm_per_pulse",
            configEncoderScaleSpin[body]->value()
        );

        settings.setValue(
            "encoder_direction",
            configEncoderDirectionCombo[body]
                ->currentData()
                .toInt()
        );

        settings.setValue(
            "vision_offset_mm",
            configVisionOffsetSpin[body]
                ->value()
        );

                settings.setValue(
            "vision_region_min_x",
            configVisionRegionMinX[body]->value()
        );

        settings.setValue(
            "vision_region_max_x",
            configVisionRegionMaxX[body]->value()
        );

        settings.setValue(
            "vision_region_min_y",
            configVisionRegionMinY[body]->value()
        );

        settings.setValue(
            "vision_region_max_y",
            configVisionRegionMaxY[body]->value()
        );

        settings.setValue(
            "vision_region_min_z",
            configVisionRegionMinZ[body]->value()
        );

        settings.setValue(
            "vision_region_max_z",
            configVisionRegionMaxZ[body]->value()
        );

        settings.setValue(
            "vision_region_min_points",
            configVisionRegionMinPoints[body]->value()
        );

        settings.setValue(
            "CalibrationReferenced",
            bodyCalibration[body].referenced
        );

        settings.setValue(
            "CalibrationCalibrated",
            bodyCalibration[body].calibrated
        );

        settings.setValue(
            "CalibrationEncoderZero",
            static_cast<qlonglong>(
                bodyCalibration[body].encoderZero
            )
        );

        settings.setValue(
            "CalibrationEncoderMaximum",
            static_cast<qlonglong>(
                bodyCalibration[body].encoderMaximum
            )
        );

        settings.setValue(
            "CalibrationRealMinimumHeightMm",
            bodyCalibration[body].realMinimumHeightMm
        );

        settings.setValue(
            "CalibrationRealMaximumHeightMm",
            bodyCalibration[body].realMaximumHeightMm
        );

        settings.setValue(
            "CalibrationCurrentRealHeightMm",
            bodyCalibration[body].currentRealHeightMm
        );

        

        /*
        * ========================================================
        * PUNTOS DE CALIBRACIÓN ENCODER <-> ALTURA REAL
        * ========================================================
        */

        settings.beginWriteArray(
            "calibration_points"
        );

        const BodyCalibration &cal =
            bodyCalibration[body];

        for (std::size_t i = 0;
            i < cal.points.size();
            ++i)
        {
            settings.setArrayIndex(
                static_cast<int>(i)
            );

            settings.setValue(
                "encoder_position",
                static_cast<qlonglong>(
                    cal.points[i].encoderPosition
                )
            );

            settings.setValue(
                "real_height_mm",
                cal.points[i].realHeightMm
            );
        }

        settings.endArray();

        settings.endGroup();
    }


    /*
     * ========================================================
     * Parámetros globales
     * ========================================================
     */

    settings.beginGroup(
        "Control"
    );

    settings.setValue(
        "move_command_threshold",
        configMoveThresholdSpin->value()
    );

    settings.setValue(
        "min_body_movement_mm",
        configMinMovementSpin->value()
    );

    settings.setValue(
        "no_movement_timeout_ms",
        configNoMovementTimeoutSpin->value()
    );

    settings.setValue(
        "target_timeout_ms",
        configTargetTimeoutSpin->value()
    );


    /*
     * Habilitación individual de cuerpos.
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        settings.setValue(
            QString("body_enabled_%1")
                .arg(body + 1),
            configBodyEnabledCheck[body]
                ->isChecked()
        );
    }

    settings.endGroup();


        /*
     * ========================================================
     * Gestión hidráulica
     * ========================================================
     */
    settings.beginGroup(
        "Hydraulic"
    );



    settings.setValue(
        "management_mode",
        configHydraulicModeCombo
            ->currentData()
            .toInt()
    );

    settings.setValue(
        "high_command_threshold",
        configHydraulicHighThresholdSpin
            ->value()
    );

    settings.setValue(
        "max_high_demand_bodies",
        configHydraulicMaxBodiesSpin
            ->value()
    );

    settings.setValue(
        "secondary_percent",
        configHydraulicSecondaryPercentSpin
            ->value()
    );

        for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        settings.setValue(
            QString("up_compensation_%1")
                .arg(body + 1),
            configHeightUpCompensationSpin[body]
                ->value()
        );

        settings.setValue(
            QString("down_compensation_%1")
                .arg(body + 1),
            configHeightDownCompensationSpin[body]
                ->value()
        );

        settings.setValue(
            QString("up_minimum_current_ma_%1")
                .arg(body + 1),
            configHeightUpMinimumCurrentSpin[body]
                ->value()
        );

        settings.setValue(
            QString("down_minimum_current_ma_%1")
                .arg(body + 1),
            configHeightDownMinimumCurrentSpin[body]
                ->value()
        );
    }

    settings.endGroup();



    settings.beginGroup("HeightAnticipation");

    const char *anticipationKeys[] = {
        "detection_distance_mm",
        "up_speed_mm_s",
        "down_speed_mm_s",
        "hydraulic_delay_ms",
        "down_anticipation_ms",
        "deadband_mm"
    };

    for (std::size_t body = 0; body < 6; ++body)
    {
        settings.beginGroup(
            QString("Body%1").arg(body + 1));

        for (int i = 0; i < 6; ++i)
        {
            settings.setValue(
                anticipationKeys[i],
                configAnticipationSpin[body][i]->value());
        }

        settings.endGroup();
    }

    settings.endGroup();

    settings.beginGroup("HeightControl");

    settings.setValue(
        "kp",
        configHeightKpSpin->value()
    );

    settings.setValue(
        "ki",
        configHeightKiSpin->value()
    );

    settings.setValue(
        "kd",
        configHeightKdSpin->value()
    );

    settings.setValue(
        "deadband_mm",
        configHeightDeadbandSpin->value()
    );

    settings.endGroup();

    

        /*
     * ========================================================
     * Parámetros generales de cámaras y procesamiento
     * ========================================================
     */
    settings.beginGroup(
        "CameraProcessing"
    );

    settings.setValue(
        "camera_fps",
        configCameraFpsCombo
            ->currentData()
            .toInt()
    );

    settings.setValue(
        "rgb_resolution",
        configCameraResolutionCombo
            ->currentData()
            .toString()
    );

    settings.setValue(
        "camera_timeout_ms",
        configCameraTimeoutSpin
            ->value()
    );

    settings.setValue(
        "camera_auto_reconnect",
        configCameraAutoReconnectCheck
            ->isChecked()
    );

    settings.setValue(
        "camera_reconnect_interval_ms",
        configCameraReconnectIntervalSpin
            ->value()
    );

    settings.setValue(
        "ai_frame_interval",
        configAiFrameIntervalSpin
            ->value()
    );

    settings.setValue(
        "vision_data_timeout_ms",
        configVisionDataTimeoutSpin
            ->value()
    );

    settings.setValue(
        "vision_loss_tolerance_enabled",
        configVisionLossToleranceCheck->isChecked());

    settings.setValue(
        "vision_loss_tolerance_ms",
        configVisionLossToleranceSpin->value());


    settings.setValue(
        "temporal_filter_median_enabled",
        configFilter_median_enabled->isChecked());

    settings.setValue(
        "temporal_filter_enabled",
        configFilter_enabled->isChecked());

    settings.setValue(
        "temporal_filter_adaptive_enabled",
        (configFilter_adaptive_enabled->currentIndex() == 1));

    settings.setValue(
        "temporal_filter_alpha",
        configFilter_alpha->value());

    settings.setValue(
        "temporal_filter_threshold_small_mm",
        configFilter_threshold_small_mm->value());

    settings.setValue(
        "temporal_filter_threshold_medium_mm",
        configFilter_threshold_medium_mm->value());

    settings.setValue(
        "temporal_filter_threshold_large_mm",
        configFilter_threshold_large_mm->value());

    settings.setValue(
        "temporal_filter_alpha_small",
        configFilter_alpha_small->value());

    settings.setValue(
        "temporal_filter_alpha_medium",
        configFilter_alpha_medium->value());

    settings.setValue(
        "temporal_filter_alpha_large",
        configFilter_alpha_large->value());

    settings.setValue(
        "temporal_filter_alpha_maximum",
        configFilter_alpha_maximum->value());


    settings.endGroup();


    /*
     * ========================================================
     * Verificación de panojas
     * ========================================================
     */
    settings.beginGroup("HeightReference");

    const auto heightReferenceMode =
        height_reference::modeForCurrentBuild(
            height_reference::fromConfigValue(
                configHeightReferenceCombo
                    ? configHeightReferenceCombo
                        ->currentData().toInt()
                    : 0));

    settings.setValue(
        "mode",
        height_reference::toConfigValue(heightReferenceMode));

    settings.endGroup();

    settings.beginGroup(
        "TasselVerification"
    );

    settings.setValue("speed_source", configSpeedSourceCombo->currentData().toInt());

    settings.setValue(
        "speed_pulses_per_meter",
        configSpeedPulsesPerMeterSpin->value()
    );

    settings.setValue(
        "speed_calibration_distance_m",
        configSpeedCalibrationDistanceSpin->value()
    );

    settings.setValue(
        "estimated_speed_kmh",
        configTasselSpeedSpin
            ->value()
    );

    settings.setValue(
        "camera_distance_mm",
        configTasselCameraDistanceSpin
            ->value()
    );

    settings.setValue(
        "timing_tolerance_percent",
        configTasselTimingToleranceSpin
            ->value()
    );

    settings.endGroup();


    /*
    * ========================================================
    * Fuente de visión 3D
    * ========================================================
    */
    settings.beginGroup(
        "Vision"
    );

    settings.setValue(
        "source_mode",
        configVisionSourceCombo
            ->currentData()
            .toInt()
    );

        settings.setValue(
        "yolo_output_format",
        configYoloFormatCombo
            ->currentData()
            .toInt()
    );

    settings.setValue(
        "tassel_detection_enabled",
        tasselDetectionEnabled);

    settings.setValue(
        "yolo_engine_path",
        configYoloEngineEdit
            ->text()
    );

        settings.setValue(
        "yolo_confidence_threshold",
        configYoloConfidenceSpin
            ->value()
    );

    settings.setValue(
        "yolo_nms_threshold",
        configYoloNmsSpin
            ->value()
    );
    settings.setValue("yolo_onnx_path", configYoloOnnxEdit->text());
    settings.setValue("yolo_python_path", configYoloPythonEdit->text());

    settings.endGroup();


    /*
    * ========================================================
    * Configuración de cámaras 3D
    * ========================================================
    */

    /*
    * Guardar primero lo que actualmente está
    * visible en los widgets.
    */
    if (configVisionCameraCombo != nullptr)
    {
        std::size_t currentCamera =
            static_cast<std::size_t>(
                configVisionCameraCombo->currentIndex()
            );

        if (currentCamera <
            Vision3DProcessor::CAMERA_COUNT)
        {
            saveVisionCameraFromWidgets(
                currentCamera
            );
        }
    }


    /*
    * Guardar las configuraciones de cámaras 3D.
    */
    for (std::size_t camera = 0;
        camera < Vision3DProcessor::CAMERA_COUNT;
        ++camera)
    {
        QString group =
            QString("Camera%1")
                .arg(camera + 1);

        settings.beginGroup(group);


        const auto& config =
            visionCameraConfigs[camera];


       


        settings.setValue(
            "enabled",
            config.enabled
        );

        settings.setValue(
            "serial_number",
            static_cast<qulonglong>(
                visionCameraSerialNumbers[camera]
            )
        );


        /*
        * Cuerpos atendidos por esta cámara.
        */
        for (std::size_t body = 0;
            body < HagieState::BODY_COUNT;
            ++body)
        {
            settings.setValue(
                QString("body_%1")
                    .arg(body + 1),
                config.body_enabled[body]
            );
        }


        /*
        * Posición física de la cámara.
        */
        settings.setValue(
            "position_x_mm",
            config.geometry.position_x_mm
        );

        settings.setValue(
            "position_y_mm",
            config.geometry.position_y_mm
        );

        settings.setValue(
            "position_z_mm",
            config.geometry.position_z_mm
        );


        /*
        * Altura cámara / piso.
        */
        settings.setValue(
            "camera_height_mm",
            config.geometry.camera_height_mm
        );


        /*
        * Correcciones de montaje.
        */
        settings.setValue(
            "roll_offset_deg",
            config.geometry.roll_offset_deg
        );

        settings.setValue(
            "pitch_offset_deg",
            config.geometry.pitch_offset_deg
        );

        


        settings.endGroup();
    }
        /*
     * ========================================================
     * Cámaras traseras RGB
     * ========================================================
     */
    for (std::size_t camera = 0;
         camera < rearRgbCameraSerialNumbers.size();
         ++camera)
    {
        QString group =
            QString("RearRgbCamera%1")
                .arg(camera + 6);

        settings.beginGroup(group);

        settings.setValue(
            "serial_number",
            static_cast<qulonglong>(
                rearRgbCameraSerialNumbers[camera]
            )
        );

        settings.endGroup();
    }

    /*
     * Forzar escritura en disco.
     */

         /*
     * ========================================================
     * Aplicar configuración al procesador 3D
     * ========================================================
     */
    if (vision3DProcessor != nullptr)
    {
        for (std::size_t camera = 0;
             camera < Vision3DProcessor::CAMERA_COUNT;
             ++camera)
        {
            vision3DProcessor->setCameraConfig(
                camera,
                visionCameraConfigs[camera]
            );


            
        }
    }
    applyVisionBodyRegions();
    settings.sync();

    /*
     * ========================================================
     * Actualizar inmediatamente la escala fija del Trend
     * ========================================================
     *
     * Al guardar una nueva altura mínima/máxima, actualizar
     * el cuerpo que actualmente está seleccionado en el Trend.
     * No es necesario volver a seleccionar el cuerpo.
     */
    if (heightTrendWidget != nullptr &&
        trendSelectedBody >= 0 &&
        trendSelectedBody <
            static_cast<int>(HagieState::BODY_COUNT))
    {
        heightTrendWidget->setFixedRange(
            static_cast<double>(
                configMinHeightSpin[trendSelectedBody]->value()
            ),
            static_cast<double>(
                configMaxHeightSpin[trendSelectedBody]->value()
            )
        );
    }
}

void MainWindow::loadConfiguration()
{
    QSettings settings(
        configurationFilePath(),
        QSettings::IniFormat
    );

    /*
     * ========================================================
     * Configuración por cuerpo
     * ========================================================
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        QString group =
            QString("Body%1")
                .arg(body + 1);

        settings.beginGroup(group);

        configMinHeightSpin[body]->setValue(
            settings.value(
                "min_height_mm",
                50
            ).toInt()
        );

        configMaxHeightSpin[body]->setValue(
            settings.value(
                "max_height_mm",
                700
            ).toInt()
        );

        configEncoderScaleSpin[body]->setValue(
            settings.value(
                "encoder_scale_mm_per_pulse",
                1.0
            ).toDouble()
        );

        int direction =
            settings.value(
                "encoder_direction",
                1
            ).toInt();


        configVisionOffsetSpin[body]->setValue(
                settings.value(
                    "vision_offset_mm",
                    0
                ).toInt()
            );

                const double defaultMinX =
            -3.0 +
            static_cast<double>(body);

        const double defaultMaxX =
            -2.0 +
            static_cast<double>(body);


        configVisionRegionMinX[body]->setValue(
            settings.value(
                "vision_region_min_x",
                defaultMinX
            ).toDouble()
        );

        configVisionRegionMaxX[body]->setValue(
            settings.value(
                "vision_region_max_x",
                defaultMaxX
            ).toDouble()
        );

        configVisionRegionMinY[body]->setValue(
            settings.value(
                "vision_region_min_y",
                -10.0
            ).toDouble()
        );

        configVisionRegionMaxY[body]->setValue(
            settings.value(
                "vision_region_max_y",
                10.0
            ).toDouble()
        );

        configVisionRegionMinZ[body]->setValue(
            settings.value(
                "vision_region_min_z",
                0.0
            ).toDouble()
        );

        configVisionRegionMaxZ[body]->setValue(
            settings.value(
                "vision_region_max_z",
                5.0
            ).toDouble()
        );

        configVisionRegionMinPoints[body]->setValue(
            settings.value(
                "vision_region_min_points",
                1
            ).toInt()
        );    

        int index =
            configEncoderDirectionCombo[body]
                ->findData(direction);

        if (index >= 0)
        {
            configEncoderDirectionCombo[body]
                ->setCurrentIndex(index);
        }

        bodyCalibration[body].referenced =
            settings.value(
                "CalibrationReferenced",
                false
            ).toBool();

        bodyCalibration[body].calibrated =
            settings.value(
                "CalibrationCalibrated",
                false
            ).toBool();

        bodyCalibration[body].encoderZero =
            settings.value(
                "CalibrationEncoderZero",
                0
            ).toLongLong();

        bodyCalibration[body].encoderMaximum =
            settings.value(
                "CalibrationEncoderMaximum",
                0
            ).toLongLong();

        bodyCalibration[body].realMinimumHeightMm =
            settings.value(
                "CalibrationRealMinimumHeightMm",
                0
            ).toInt();

        bodyCalibration[body].realMaximumHeightMm =
            settings.value(
                "CalibrationRealMaximumHeightMm",
                0
            ).toInt();

        /*
        * ========================================================
        * ALTURA MANUAL ACTUAL DEL CUERPO
        * ========================================================
        */
        bodyCalibration[body].currentRealHeightMm =
            settings.value(
                "CalibrationCurrentRealHeightMm",
                0
            ).toInt();

        /*
        * ========================================================
        * PUNTOS DE CALIBRACIÓN
        * Encoder relativo <-> altura real
        * ========================================================
        */

        /*
        * Limpiar primero para evitar duplicar puntos
        * si loadConfiguration() se ejecuta nuevamente.
        */
        bodyCalibration[body].points.clear();

        const int pointCount =
            settings.beginReadArray(
                "calibration_points"
            );

        for (int i = 0;
            i < pointCount;
            ++i)
        {
            settings.setArrayIndex(i);

            CalibrationPoint point;

            point.encoderPosition =
                settings.value(
                    "encoder_position",
                    0
                ).toLongLong();

            point.realHeightMm =
                settings.value(
                    "real_height_mm",
                    0
                ).toInt();

            bodyCalibration[body].points.push_back(
                point
            );
        }

        settings.endArray();

        settings.endGroup();
    }

   

    applyVisionBodyRegions();


    /*
     * ========================================================
     * Parámetros globales
     * ========================================================
     */
    settings.beginGroup(
        "Control"
    );

    configMoveThresholdSpin->setValue(
        settings.value(
            "move_command_threshold",
            100
        ).toInt()
    );

    configMinMovementSpin->setValue(
        settings.value(
            "min_body_movement_mm",
            2.0
        ).toDouble()
    );

    configNoMovementTimeoutSpin->setValue(
        settings.value(
            "no_movement_timeout_ms",
            1000
        ).toInt()
    );

    configTargetTimeoutSpin->setValue(
        settings.value(
            "target_timeout_ms",
            1000
        ).toInt()
    );


    /*
     * Habilitación individual de cuerpos.
     *
     * Defaults:
     * cuerpos 1..3 ON
     * cuerpos 4..6 OFF
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        const bool defaultEnabled =
            body < 3;

        configBodyEnabledCheck[body]
            ->setChecked(
                settings.value(
                    QString("body_enabled_%1")
                        .arg(body + 1),
                    defaultEnabled
                ).toBool()
            );
    }

    settings.endGroup();

        /*
     * ========================================================
     * Gestión hidráulica
     * ========================================================
     */
    settings.beginGroup(
        "Hydraulic"
    );

    int hydraulicMode =
        settings.value(
            "management_mode",
            0
        ).toInt();

    int hydraulicModeIndex =
        configHydraulicModeCombo
            ->findData(
                hydraulicMode
            );

    if (hydraulicModeIndex >= 0)
    {
        configHydraulicModeCombo
            ->setCurrentIndex(
                hydraulicModeIndex
            );
    }

    configHydraulicHighThresholdSpin->setValue(
        settings.value(
            "high_command_threshold",
            700
        ).toInt()
    );

    configHydraulicMaxBodiesSpin->setValue(
        settings.value(
            "max_high_demand_bodies",
            2
        ).toInt()
    );

    configHydraulicSecondaryPercentSpin->setValue(
        settings.value(
            "secondary_percent",
            40
        ).toInt()
    );

        for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        configHeightUpCompensationSpin[body]
            ->setValue(
                settings.value(
                    QString("up_compensation_%1")
                        .arg(body + 1),
                    0
                ).toInt()
            );

        configHeightDownCompensationSpin[body]
            ->setValue(
                settings.value(
                    QString("down_compensation_%1")
                        .arg(body + 1),
                    0
                ).toInt()
            );

        configHeightUpMinimumCurrentSpin[body]
            ->setValue(
                settings.value(
                    QString("up_minimum_current_ma_%1")
                        .arg(body + 1),
                    0
                ).toInt()
            );

        configHeightDownMinimumCurrentSpin[body]
            ->setValue(
                settings.value(
                    QString("down_minimum_current_ma_%1")
                        .arg(body + 1),
                    0
                ).toInt()
            );
    }

    settings.endGroup();



    settings.beginGroup("HeightAnticipation");

    const char *anticipationKeys[] = {
        "detection_distance_mm",
        "up_speed_mm_s",
        "down_speed_mm_s",
        "hydraulic_delay_ms",
        "down_anticipation_ms",
        "deadband_mm"
    };

    for (std::size_t body = 0; body < 6; ++body)
    {
        settings.beginGroup(
            QString("Body%1").arg(body + 1));

        const double defaults[] = {
            1500.0,
            body == 5 ? 380.0 : 80.0,
            body == 5 ? 340.0 : 100.0,
            150.0,
            body == 5 ? 150.0 : 0.0,
            10.0
        };

        for (int i = 0; i < 6; ++i)
        {
            configAnticipationSpin[body][i]->setValue(
                settings.value(
                    anticipationKeys[i],
                    defaults[i]).toDouble());
        }

        settings.endGroup();
    }

    settings.endGroup();

    anticipationPlaybackInitialized = false;

    settings.beginGroup("HeightControl");

    configHeightKpSpin->setValue(
        settings.value(
            "kp",
            5.0
        ).toDouble()
    );

    configHeightKiSpin->setValue(
        settings.value(
            "ki",
            0.0
        ).toDouble()
    );

    configHeightKdSpin->setValue(
        settings.value(
            "kd",
            0.0
        ).toDouble()
    );

    configHeightDeadbandSpin->setValue(
        settings.value(
            "deadband_mm",
            10.0
        ).toDouble()
    );

    settings.endGroup();

        /*
     * ========================================================
     * Parámetros generales de cámaras y procesamiento
     * ========================================================
     */
    settings.beginGroup(
        "CameraProcessing"
    );

    int cameraFps =
        settings.value(
            "camera_fps",
            30
        ).toInt();

    QString rgbResolution =
        settings.value(
            "rgb_resolution",
            "HD720"
        ).toString();

    int cameraTimeoutMs =
        settings.value(
            "camera_timeout_ms",
            1000
        ).toInt();

    bool cameraAutoReconnect =
        settings.value(
            "camera_auto_reconnect",
            true
        ).toBool();

    int cameraReconnectIntervalMs =
        settings.value(
            "camera_reconnect_interval_ms",
            2000
        ).toInt();

    int aiFrameInterval =
        settings.value(
            "ai_frame_interval",
            1
        ).toInt();

    int visionDataTimeoutMs =
        settings.value(
            "vision_data_timeout_ms",
            500
        ).toInt();

    configVisionLossToleranceCheck->setChecked(
        settings.value(
            "vision_loss_tolerance_enabled",
            true).toBool());

    configVisionLossToleranceSpin->setValue(
        settings.value(
            "vision_loss_tolerance_ms",
            500).toInt());

    configVisionLossToleranceSpin->setEnabled(
        configVisionLossToleranceCheck->isChecked());


    loadingTemporalFilterConfig = true;


    configFilter_median_enabled->setChecked(
        settings.value(
            "temporal_filter_median_enabled",
            false).toBool());

    configFilter_enabled->setChecked(
        settings.value(
            "temporal_filter_enabled",
            true).toBool());

    configFilter_adaptive_enabled->setCurrentIndex(
        settings.value(
            "temporal_filter_adaptive_enabled",
            false).toBool() ? 1 : 0);

    configFilter_alpha->setValue(
        settings.value(
            "temporal_filter_alpha",
            0.25).toDouble());

    configFilter_threshold_small_mm->setValue(
        settings.value(
            "temporal_filter_threshold_small_mm",
            20).toDouble());

    configFilter_threshold_medium_mm->setValue(
        settings.value(
            "temporal_filter_threshold_medium_mm",
            50).toDouble());

    configFilter_threshold_large_mm->setValue(
        settings.value(
            "temporal_filter_threshold_large_mm",
            100).toDouble());

    configFilter_alpha_small->setValue(
        settings.value(
            "temporal_filter_alpha_small",
            0.15).toDouble());

    configFilter_alpha_medium->setValue(
        settings.value(
            "temporal_filter_alpha_medium",
            0.25).toDouble());

    configFilter_alpha_large->setValue(
        settings.value(
            "temporal_filter_alpha_large",
            0.5).toDouble());

    configFilter_alpha_maximum->setValue(
        settings.value(
            "temporal_filter_alpha_maximum",
            0.8).toDouble());

    loadingTemporalFilterConfig = false;

    applyTemporalFilterConfiguration();



    settings.endGroup();




    int cameraFpsIndex =
        configCameraFpsCombo
            ->findData(
                cameraFps
            );

    if (cameraFpsIndex >= 0)
    {
        configCameraFpsCombo
            ->setCurrentIndex(
                cameraFpsIndex
            );
    }


    int cameraResolutionIndex =
        configCameraResolutionCombo
            ->findData(
                rgbResolution
            );

    if (cameraResolutionIndex >= 0)
    {
        configCameraResolutionCombo
            ->setCurrentIndex(
                cameraResolutionIndex
            );
    }


    configCameraTimeoutSpin->setValue(
        cameraTimeoutMs
    );

    configCameraAutoReconnectCheck->setChecked(
        cameraAutoReconnect
    );

    configCameraReconnectIntervalSpin->setValue(
        cameraReconnectIntervalMs
    );

    configAiFrameIntervalSpin->setValue(
        aiFrameInterval
    );

    yoloInferenceWorker.setFrameInterval(
        static_cast<std::size_t>(
            configAiFrameIntervalSpin->value()
        )
    );

    configVisionDataTimeoutSpin->setValue(
        visionDataTimeoutMs
    );

        /*
     * ========================================================
     * Verificación de panojas
     * ========================================================
     */
    settings.beginGroup("HeightReference");

    const auto heightReferenceMode =
        height_reference::modeForCurrentBuild(
            height_reference::fromConfigValue(
                settings.value("mode", 0).toInt()));

    settings.endGroup();

    if (configHeightReferenceCombo)
    {
        const int index =
            configHeightReferenceCombo->findData(
                height_reference::toConfigValue(
                    heightReferenceMode));

        configHeightReferenceCombo->setCurrentIndex(
            index >= 0 ? index : 0);
    }

    settings.beginGroup(
        "TasselVerification"
    );

    const int savedSpeedSource = settings.value("speed_source", 0).toInt();
    configSpeedSourceCombo->setCurrentIndex(savedSpeedSource == 1 ? 1 : 0);

    configSpeedPulsesPerMeterSpin->setValue(
        settings.value(
            "speed_pulses_per_meter", 0.0
        ).toDouble()
    );

    configSpeedCalibrationDistanceSpin->setValue(
        settings.value(
            "speed_calibration_distance_m", 20.0
        ).toDouble()
    );

    configTasselSpeedSpin->setValue(
        settings.value(
            "estimated_speed_kmh",
            6.0
        ).toDouble()
    );

    configTasselCameraDistanceSpin->setValue(
        settings.value(
            "camera_distance_mm",
            3000
        ).toInt()
    );

    configTasselTimingToleranceSpin->setValue(
        settings.value(
            "timing_tolerance_percent",
            30.0
        ).toDouble()
    );

    settings.endGroup();

    updateTasselVerificationTiming();

    /*
    * ========================================================
    * Fuente de visión 3D
    * ========================================================
    */
    settings.beginGroup(
        "Vision"
    );

    tasselDetectionEnabled =
        settings.value(
            "tassel_detection_enabled",
            false).toBool();

    {
        const QSignalBlocker blocker(
            configTasselDetectionCheck);

        configTasselDetectionCheck->setChecked(
            tasselDetectionEnabled);

        auto *detectorFrame =
            configTasselDetectionCheck->parentWidget();

        for (auto *widget :
             detectorFrame->findChildren<QWidget*>())
        {
            if (widget != configTasselDetectionCheck)
                widget->setEnabled(tasselDetectionEnabled);
        }

    }

    int visionSourceMode =
        settings.value(
            "source_mode",
            2
        ).toInt();

        int yoloOutputFormat =
        settings.value(
            "yolo_output_format",
            static_cast<int>(
                TensorRtTasselDetector::
                    ModelOutputFormat::Auto
            )
        ).toInt();


    QString yoloEnginePath =
        settings.value(
            "yolo_engine_path",
            ""
        ).toString();  
        
        
    double yoloConfidenceThreshold =
        settings.value(
            "yolo_confidence_threshold",
            0.25
        ).toDouble();

    double yoloNmsThreshold =
        settings.value(
            "yolo_nms_threshold",
            0.45
        ).toDouble();    

    settings.endGroup();


    int visionSourceIndex =
        configVisionSourceCombo
            ->findData(
                visionSourceMode
            );

    if (visionSourceIndex >= 0)
    {
        configVisionSourceCombo
            ->blockSignals(true);

        configVisionSourceCombo
            ->setCurrentIndex(
                visionSourceIndex
            );

        configVisionSourceCombo
            ->blockSignals(false);
    }

        int yoloFormatIndex =
        configYoloFormatCombo
            ->findData(
                yoloOutputFormat
            );


    if (yoloFormatIndex >= 0)
    {
        configYoloFormatCombo
            ->setCurrentIndex(
                yoloFormatIndex
            );
    }


    configYoloEngineEdit->setText(
        yoloEnginePath
    );
    configYoloOnnxEdit->setText(settings.value("Vision/yolo_onnx_path",
        settings.value("RgbVideoSimulation/model_path", QDir::homePath() +
            "/Dropbox/Ezequiel/Bayer_solutions/Hagie/Pesos/weights.onnx")).toString());
    configYoloPythonEdit->setText(settings.value("Vision/yolo_python_path",
        settings.value("RgbVideoSimulation/python_path", QDir::homePath() +
            "/hagie_ia/.venv/bin/python")).toString());

    configYoloConfidenceSpin->setValue(
        yoloConfidenceThreshold
    );

    configYoloNmsSpin->setValue(
        yoloNmsThreshold
    );

    /*
    * ========================================================
    * Configuración de cámaras 3D
    * ========================================================
    */
    for (std::size_t camera = 0;
        camera < Vision3DProcessor::CAMERA_COUNT;
        ++camera)
    {
        QString group =
            QString("Camera%1")
                .arg(camera + 1);

        settings.beginGroup(group);


        Vision3DProcessor::CameraConfig& config =
            visionCameraConfigs[camera];


        /*
        * Cámara habilitada.
        */
        config.enabled =
            settings.value(
                "enabled",
                false
            ).toBool();

        qInfo(
            "ZED CONFIG CARGADA: Camera %zu enabled=%d grupo=%s",
            camera + 1,
            static_cast<int>(config.enabled),
            qPrintable(settings.group())
        );

        visionCameraSerialNumbers[camera] =
            static_cast<uint32_t>(
                settings.value(
                    "serial_number",
                    0
                ).toULongLong()
            );    


        /*
        * Cuerpos atendidos.
        */
        for (std::size_t body = 0;
            body < HagieState::BODY_COUNT;
            ++body)
        {
           bool defaultBodyEnabled =
            false;

        if (camera == 0)
        {
            defaultBodyEnabled =
                (body == 0 || body == 1);
        }
        else if (camera == 1)
        {
            defaultBodyEnabled =
                (body == 1 || body == 2);
        }
        else if (camera == 2)
        {
            defaultBodyEnabled =
                (body == 2 || body == 3);
        }
        else if (camera == 3)
        {
            defaultBodyEnabled =
                (body == 3 || body == 4);
        }
        else if (camera == 4)
        {
            defaultBodyEnabled =
                (body == 4 || body == 5);
        }

        config.body_enabled[body] =
            settings.value(
                QString("body_%1")
                    .arg(body + 1),
                defaultBodyEnabled
            ).toBool();
                }


        /*
        * Posición física.
        */
        config.geometry.position_x_mm =
            settings.value(
                "position_x_mm",
                0.0
            ).toFloat();

        config.geometry.position_y_mm =
            settings.value(
                "position_y_mm",
                0.0
            ).toFloat();

        config.geometry.position_z_mm =
            settings.value(
                "position_z_mm",
                0.0
            ).toFloat();


        /*
        * Altura cámara / piso.
        */
        config.geometry.camera_height_mm =
            settings.value(
                "camera_height_mm",
                0.0
            ).toFloat();


        /*
        * Correcciones fijas de montaje.
        */
        config.geometry.roll_offset_deg =
            settings.value(
                "roll_offset_deg",
                0.0
            ).toFloat();

        config.geometry.pitch_offset_deg =
            settings.value(
                "pitch_offset_deg",
                0.0
            ).toFloat();


        settings.endGroup();
    }

    /*
    * Actualizar referencia gráfica con las
    * posiciones reales cargadas de las cámaras.
    */
    updateMachineCameraReference();

        /*
     * ========================================================
     * Cámaras traseras RGB
     * ========================================================
     */
    for (std::size_t camera = 0;
         camera < rearRgbCameraSerialNumbers.size();
         ++camera)
    {
        QString group =
            QString("RearRgbCamera%1")
                .arg(camera + 6);

        settings.beginGroup(group);

        rearRgbCameraSerialNumbers[camera] =
            static_cast<uint32_t>(
                settings.value(
                    "serial_number",
                    0
                ).toULongLong()
            );

        settings.endGroup();
    }

    /*
    * ========================================================
    * Aplicar configuración al procesador 3D
    * ========================================================
    */
    if (vision3DProcessor != nullptr)
    {
        for (std::size_t camera = 0;
            camera < Vision3DProcessor::CAMERA_COUNT;
            ++camera)
        {
            vision3DProcessor->setCameraConfig(
                camera,
                visionCameraConfigs[camera]
            );
        }
    }

    

    /*
    * Mostrar en la GUI la cámara
    * actualmente seleccionada.
    */
    if (configVisionCameraCombo != nullptr)
    {
        int currentCamera =
            configVisionCameraCombo
                ->currentIndex();

        if (currentCamera >= 0 &&
            static_cast<std::size_t>(currentCamera) <
                Vision3DProcessor::CAMERA_COUNT)
        {
            loadVisionCameraIntoWidgets(
                static_cast<std::size_t>(
                    currentCamera
                )
            );
        }
    }
        if (configRearRgbCameraCombo != nullptr &&
        configRearRgbCameraSerial != nullptr)
    {
        int currentRearCamera =
            configRearRgbCameraCombo
                ->currentIndex();

        if (currentRearCamera >= 0 &&
            static_cast<std::size_t>(
                currentRearCamera
            ) <
                rearRgbCameraSerialNumbers.size())
        {
            currentRearRgbCamera =
                static_cast<std::size_t>(
                    currentRearCamera
                );

            configRearRgbCameraSerial->setValue(
                static_cast<int>(
                    rearRgbCameraSerialNumbers[
                        currentRearRgbCamera
                    ]
                )
            );
        }

        /*
        * ========================================================
        * REFRESCAR CALIBRACIÓN DEL CUERPO ACTUAL
        * ========================================================
        *
        * Al iniciar, CUERPO 1 ya está seleccionado y por eso
        * currentIndexChanged no necesariamente se dispara.
        * Mostramos directamente los datos ya cargados del INI.
        */
        if (configCalibrationBodyCombo != nullptr &&
            configCalibrationRealHeightSpin != nullptr &&
            configCalibrationPointsLabel != nullptr)
        {
            int index =
                configCalibrationBodyCombo->currentIndex();

            if (index < 0 ||
                index >= static_cast<int>(
                    HagieState::BODY_COUNT
                ))
            {
                index = 0;
            }

            currentCalibrationBody =
                static_cast<std::size_t>(
                    index
                );

            const BodyCalibration &cal =
                bodyCalibration[
                    currentCalibrationBody
                ];

            configCalibrationRealHeightSpin->setValue(
                cal.currentRealHeightMm
            );

            if (cal.points.empty())
            {
                configCalibrationPointsLabel->setText(
                    "Puntos de calibración: ninguno"
                );
            }
            else
            {
                configCalibrationPointsLabel->setText(
                    QString(
                        "Puntos de calibración: %1"
                    ).arg(
                        cal.points.size()
                    )
                );
            }
        }
    }

    /*
     * Activar la fuente de vision una vez cargada
     * toda la configuracion de las camaras.
     */
    QTimer::singleShot(0, this, [this]()
    {
        if (configVisionSourceCombo != nullptr)
        {
            const int index =
                configVisionSourceCombo->currentIndex();

            Q_EMIT configVisionSourceCombo->currentIndexChanged(index);
        }
    });
}
void MainWindow::syncConfigurationToWorker()
{
    if (stm32Worker == nullptr)
    {
        return;
    }

    

    /*
     * K01 - Límites por cuerpo
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        uint16_t minHeight =
            static_cast<uint16_t>(
                configMinHeightSpin[body]->value()
            );

        uint16_t maxHeight =
            static_cast<uint16_t>(
                configMaxHeightSpin[body]->value()
            );

        if (minHeight >= maxHeight)
        {
            continue;
        }

        stm32Worker->setBodyLimits(
            static_cast<uint8_t>(body),
            minHeight,
            maxHeight
        );
    }

    /*
     * K02
     */
    stm32Worker->setMoveCommandThreshold(
        static_cast<uint16_t>(
            configMoveThresholdSpin->value()
        )
    );

    /*
     * K03
     */
    stm32Worker->setMinBodyMovement(
        static_cast<float>(
            configMinMovementSpin->value()
        )
    );

    /*
     * K04
     */
    stm32Worker->setNoMovementTimeout(
        static_cast<uint32_t>(
            configNoMovementTimeoutSpin->value()
        )
    );

    /*
     * K05
     */
    stm32Worker->setTargetTimeout(
        static_cast<uint32_t>(
            configTargetTimeoutSpin->value()
        )
    );

    /*
     * K06 y K07
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        int directionData =
            configEncoderDirectionCombo[body]
                ->currentData()
                .toInt();

        uint8_t protocolDirection =
            (directionData == 1)
                ? 0
                : 1;

        stm32Worker->setEncoderDirection(
            static_cast<uint8_t>(body),
            protocolDirection
        );

        stm32Worker->setEncoderScale(
            static_cast<uint8_t>(body),
            static_cast<float>(
                configEncoderScaleSpin[body]->value()
            )
        );
        uint32_t maximumCount =
            0;

        if (
            bodyCalibration[body].calibrated &&
            bodyCalibration[body].encoderMaximum > 0 &&
            bodyCalibration[body].encoderMaximum <=
                0xFFFFFFFFLL
        )
        {
            maximumCount =
                static_cast<uint32_t>(
                    bodyCalibration[body].encoderMaximum
                );
        }

        stm32Worker->setEncoderMaximum(
            static_cast<uint8_t>(body),
            maximumCount
        );
        updateEncoderCalibrationInWorker(
            body
        );
    }

        /*
     * K 0x10
     * Modo de gestión hidráulica.
     */
    stm32Worker->setHydraulicManagementMode(
        static_cast<uint8_t>(
            configHydraulicModeCombo
                ->currentData()
                .toInt()
        )
    );

    /*
     * K 0x11
     * Umbral de alta demanda.
     */
    stm32Worker->setHydraulicHighCommandThreshold(
        static_cast<uint16_t>(
            configHydraulicHighThresholdSpin
                ->value()
        )
    );

    /*
     * K 0x12
     * Máximo de cuerpos con alta demanda simultánea.
     */
    stm32Worker->setHydraulicMaxHighDemandBodies(
        static_cast<uint8_t>(
            configHydraulicMaxBodiesSpin
                ->value()
        )
    );

    /*
     * K 0x13
     * Porcentaje para demandas secundarias.
     */
    stm32Worker->setHydraulicSecondaryPercent(
        static_cast<uint8_t>(
            configHydraulicSecondaryPercentSpin
                ->value()
        )
    );

    /*
     * K 0x14
     * Ganancia proporcional Kp.
     */
    stm32Worker->setHeightControlKp(
        static_cast<float>(
            configHeightKpSpin->value()
        )
    );


    /*
     * K 0x15
     * Ganancia integral Ki.
     */
    stm32Worker->setHeightControlKi(
        static_cast<float>(
            configHeightKiSpin->value()
        )
    );


    /*
     * K 0x16
     * Ganancia derivativa Kd.
     */
    stm32Worker->setHeightControlKd(
        static_cast<float>(
            configHeightKdSpin->value()
        )
    );


    /*
     * K 0x17
     * Banda muerta del control de altura.
     */
    stm32Worker->setHeightControlDeadband(
        static_cast<float>(
            configHeightDeadbandSpin->value()
        )
    );

        /*
     * K 0x18 y K 0x19
     * Compensación individual por cuerpo.
     *
     * K18 = subida
     * K19 = bajada
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        stm32Worker->setHeightUpCompensationPercent(
            static_cast<uint8_t>(body),
            static_cast<int8_t>(
                configHeightUpCompensationSpin[body]
                    ->value()
            )
        );

        stm32Worker->setHeightDownCompensationPercent(
            static_cast<uint8_t>(body),
            static_cast<int8_t>(
                configHeightDownCompensationSpin[body]
                    ->value()
            )
        );

        stm32Worker->setHeightUpMinimumCurrent(
            static_cast<uint8_t>(body),
            static_cast<uint16_t>(
                configHeightUpMinimumCurrentSpin[body]
                    ->value()
            )
        );

        stm32Worker->setHeightDownMinimumCurrent(
            static_cast<uint8_t>(body),
            static_cast<uint16_t>(
                configHeightDownMinimumCurrentSpin[body]
                    ->value()
            )
        );
    }
    /*
     * K 0x1A
     * Habilitación individual de cuerpos.
     */
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT;
         ++body)
    {
        stm32Worker->setBodyEnabled(
            static_cast<uint8_t>(body),
            configBodyEnabledCheck[body]
                ->isChecked()
        );
    }


    /*
     * Ya cargamos toda la configuración en runtimeConfig.
     * Ahora comenzar el envío secuencial K -> ACK -> K.
     */
    stm32Worker->beginConfigurationSync();

}

void MainWindow::applyTemporalFilterConfiguration()
{
    if (loadingTemporalFilterConfig)
        return;

    if (!configFilter_enabled)
        return;

    const bool emaEnabled =
        configFilter_enabled->isChecked();

    const bool adaptive =
        configFilter_adaptive_enabled
            ->currentIndex() == 1;

    configFilter_adaptive_enabled
        ->setEnabled(emaEnabled);

    configFilter_alpha
        ->setEnabled(emaEnabled && !adaptive);

    configFilter_threshold_small_mm->setEnabled(emaEnabled && adaptive);
    configFilter_threshold_medium_mm->setEnabled(emaEnabled && adaptive);
    configFilter_threshold_large_mm->setEnabled(emaEnabled && adaptive);
    configFilter_alpha_small->setEnabled(emaEnabled && adaptive);
    configFilter_alpha_medium->setEnabled(emaEnabled && adaptive);
    configFilter_alpha_large->setEnabled(emaEnabled && adaptive);
    configFilter_alpha_maximum->setEnabled(emaEnabled && adaptive);


    if (!vision3DProcessor)
        return;

    Vision3DProcessor::TemporalFilterConfig config {};

    config.median_enabled = configFilter_median_enabled->isChecked();
    config.enabled = configFilter_enabled->isChecked();
    config.adaptive_enabled = (configFilter_adaptive_enabled->currentIndex() == 1);
    config.alpha = configFilter_alpha->value();
    config.threshold_small_mm = configFilter_threshold_small_mm->value();
    config.threshold_medium_mm = configFilter_threshold_medium_mm->value();
    config.threshold_large_mm = configFilter_threshold_large_mm->value();
    config.alpha_small = configFilter_alpha_small->value();
    config.alpha_medium = configFilter_alpha_medium->value();
    config.alpha_large = configFilter_alpha_large->value();
    config.alpha_maximum = configFilter_alpha_maximum->value();


    // Mantener los umbrales en orden ascendente.
    if (config.threshold_medium_mm <
        config.threshold_small_mm)
    {
        config.threshold_medium_mm =
            config.threshold_small_mm;
    }

    if (config.threshold_large_mm <
        config.threshold_medium_mm)
    {
        config.threshold_large_mm =
            config.threshold_medium_mm;
    }

    loadingTemporalFilterConfig = true;

    configFilter_threshold_medium_mm->setValue(
        config.threshold_medium_mm);

    configFilter_threshold_large_mm->setValue(
        config.threshold_large_mm);

    loadingTemporalFilterConfig = false;

    vision3DProcessor->setTemporalFilterConfig(config);
}



void MainWindow::resetRealAnticipationHistory(std::size_t body)
{
    auto &real = realAnticipationBodies[body];
        real.realAnticipationTravelTracker.reset();
        real.realAnticipationController.reset();

        real.realAnticipationInitialized = false;
        real.realAnticipationLastCaptureMs = 0;
        real.realAnticipationLastEncoderMs = 0;
        real.realAnticipationLastCamera = -1;
        real.realAnticipationLastSpeedSource = -1;
        real.realAnticipationLastPulses = 0;
        real.realAnticipationLastSpeedRxMs = 0;
        real.realAnticipationLastUptimeMs = 0;
        real.realAnticipationLastPulsesPerMeter = 0.0;
        real.realAnticipationLastManualSpeed = 0.0;
        real.realAnticipationTravelHistory.clear();

        real.realAnticipationEncoderMm = 0.0;
        real.realAnticipationEncoderVelocity = 0.0;

        real.realAnticipationResult = {};
        real.realAnticipationResultTimestampMs = 0;
}



static uint64_t headlandNowMs()
{
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()
        ).count()
    );
}

bool MainWindow::headlandBodyReady(
    std::size_t body,
    const HagieState::BodyState &bs,
    uint64_t nowMs) const
{
    const auto &cal = bodyCalibration[body];

    return configBodyEnabledCheck[body] &&
           configBodyEnabledCheck[body]->isChecked() &&
           cal.calibrated &&
           cal.referenced &&
           bs.encoder_referenced &&
           bs.faults == 0 &&
           cal.realMinimumHeightMm >= 0 &&
           cal.realMaximumHeightMm > cal.realMinimumHeightMm &&
           cal.realMaximumHeightMm <= 32767 &&
           bs.height_mm >= cal.realMinimumHeightMm &&
           bs.encoder_timestamp_ms != 0 &&
           nowMs >= bs.encoder_timestamp_ms &&
           nowMs - bs.encoder_timestamp_ms <= 500;
}

void MainWindow::clearHeadlandState()
{
    bool wasActive = headlandActive;

    for (bool pending : headlandResumeVision)
        wasActive = wasActive || pending;

    for (bool pending : headlandResumeTest)
        wasActive = wasActive || pending;

    headlandActive = false;
    headlandSelected.fill(false);
    headlandReached.fill(false);
    headlandResumeVision.fill(false);
    headlandResumeTest.fill(false);
    headlandResumeTestTarget.fill(0);
    headlandResumeSinceMs = 0;

    if (wasActive)
    {
        testAutoEnabled.fill(false);
        testVisionAutoEnabled.fill(false);

        visionLossSinceMs.fill(0);
        spatialGapSinceMs.fill(0);
    }

    if (headlandButton)
        headlandButton->setText("MODO CABECERA");
}

void MainWindow::abortHeadland(const char *reason)
{
    clearHeadlandState();

    testAutoEnabled.fill(false);
    testVisionAutoEnabled.fill(false);

    if (stm32Worker)
        stm32Worker->stopAllValves();

    if (headlandButton)
        headlandButton->setText("CABECERA - DETENIDA");

    qWarning() << "[CABECERA] DETENIDA:" << reason;
}

void MainWindow::startHeadland()
{
    if (!stm32Worker || !state ||
        stm32Worker->isPlaybackInterlocked())
    {
        abortHeadland("SISTEMA NO DISPONIBLE");
        return;
    }

    const auto system = state->getSystemState();

    if (!system.stm32_connected ||
        !system.can_ok ||
        system.system_faults != 0)
    {
        abortHeadland("FALLA DE SISTEMA");
        return;
    }

    const uint64_t nowMs = headlandNowMs();

    std::array<bool, HagieState::BODY_COUNT> selected {};
    bool any = false;

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        const bool workVision =
            testVisionAutoEnabled[body] ||
            headlandResumeVision[body];

        const bool workTest =
            testAutoEnabled[body] ||
            headlandResumeTest[body];

        if (!workVision && !workTest)
            continue;

        const auto bs = state->getBodyState(body);

        if (!headlandBodyReady(body, bs, headlandNowMs()))
        {
            qWarning() << "[CABECERA] CUERPO NO DISPONIBLE:"
                       << body + 1;

            abortHeadland("CUERPO SIN CONDICIONES");
            return;
        }

        if (workTest && !workVision)
        {
            const auto *spin = testTargetHeightSpin[body];
            const auto &cal = bodyCalibration[body];

            if (!spin)
            {
                abortHeadland("SIN CONSIGNA AUTO TEST");
                return;
            }

            const int target = testAutoEnabled[body]
                ? spin->value()
                : headlandResumeTestTarget[body];

            if (target < cal.realMinimumHeightMm ||
                target > cal.realMaximumHeightMm)
            {
                abortHeadland("CONSIGNA AUTO TEST INVALIDA");
                return;
            }
        }

        selected[body] = true;
        any = true;
    }

    if (!any)
    {
        abortHeadland("SIN CUERPOS EN AUTO");
        return;
    }

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        const bool restoreVision =
            selected[body] &&
            (testVisionAutoEnabled[body] ||
             headlandResumeVision[body]);

        const bool restoreTest =
            selected[body] &&
            !restoreVision &&
            (testAutoEnabled[body] ||
             headlandResumeTest[body]);

        if (restoreTest && testAutoEnabled[body])
            headlandResumeTestTarget[body] =
                testTargetHeightSpin[body]->value();

        if (!restoreTest)
            headlandResumeTestTarget[body] = 0;

        headlandResumeVision[body] = restoreVision;
        headlandResumeTest[body] = restoreTest;

        headlandMaximum[body] =
            bodyCalibration[body].realMaximumHeightMm;

        if (selected[body])
        {
            qInfo() << "[CABECERA] CUERPO:" << body + 1
                    << "OBJETIVO MAXIMO:" << headlandMaximum[body];

            if (testModeLabels[body])
                testModeLabels[body]->setText(
                    "Modo: CABECERA - SUBIDA");
        }
    }

    testAutoEnabled.fill(false);
    testVisionAutoEnabled.fill(false);

    visionLossSinceMs.fill(0);
    spatialGapSinceMs.fill(0);

    stm32Worker->stopAllValves();

    headlandSelected = selected;
    headlandReached.fill(false);
    headlandStartedMs = nowMs;
    headlandResumeSinceMs = 0;
    headlandActive = true;

    headlandButton->setText("RETOMAR TRABAJO");

    qInfo() << "[CABECERA] INICIADA";
}

void MainWindow::updateHeadland()
{
    if (!state || !stm32Worker ||
        stm32Worker->isPlaybackInterlocked())
    {
        abortHeadland("PERDIDA DE COMUNICACION");
        return;
    }

    const auto system = state->getSystemState();

    if (!system.stm32_connected ||
        !system.can_ok ||
        system.system_faults != 0)
    {
        abortHeadland("FALLA DE SISTEMA");
        return;
    }

    const uint64_t nowMs = headlandNowMs();

    // Validar todos los cuerpos antes de enviar consignas.
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        if (!headlandSelected[body])
            continue;

        const auto bs = state->getBodyState(body);

        if (!headlandBodyReady(body, bs, nowMs) ||
            headlandMaximum[body] !=
                bodyCalibration[body].realMaximumHeightMm)
        {
            abortHeadland("FALLA O CAMBIO DE CALIBRACION");
            return;
        }
    }

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        if (!headlandSelected[body])
            continue;

        const auto bs = state->getBodyState(body);

        const uint64_t bodyNowMs = headlandNowMs();

        const auto decision = HeadlandControl::evaluate(
            headlandBodyReady(body, bs, bodyNowMs) &&
                headlandMaximum[body] ==
                    bodyCalibration[body].realMaximumHeightMm,
            headlandReached[body],
            bs.upper_limit_active,
            bs.height_mm,
            headlandMaximum[body],
            bodyNowMs - headlandStartedMs
        );

        switch (decision.action)
        {
            case HeadlandControl::Action::Hold:
                break;

            case HeadlandControl::Action::Stop:
                headlandReached[body] = true;

                stm32Worker->setValveCommand(
                    static_cast<uint8_t>(body), 0);

                if (testModeLabels[body])
                    testModeLabels[body]->setText(
                        "Modo: CABECERA - ARRIBA");
                break;

            case HeadlandControl::Action::Raise:
                stm32Worker->setTargetHeight(
                    static_cast<uint8_t>(body),
                    decision.targetMm);
                break;

            case HeadlandControl::Action::Abort:
                abortHeadland("CONDICIONES O TIEMPO MAXIMO");
                return;
        }
    }
}

void MainWindow::finishHeadland()
{
    if (!stm32Worker)
    {
        abortHeadland("STM32 NO DISPONIBLE");
        return;
    }

    stm32Worker->stopAllValves();

    headlandActive = false;
    headlandResumeSinceMs = headlandNowMs();

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        if (!headlandSelected[body])
            continue;

        resetRealAnticipationHistory(body);

        if (testModeLabels[body])
            testModeLabels[body]->setText(
                headlandResumeVision[body]
                    ? "Modo: ESPERANDO AUTO VISION"
                    : headlandResumeTest[body]
                        ? "Modo: ESPERANDO AUTO TEST"
                        : "Modo: MANUAL");
    }

    headlandSelected.fill(false);
    headlandReached.fill(false);

    headlandButton->setText("MODO CABECERA");
    qInfo() << "[CABECERA] RETOMAR TRABAJO";
}

void MainWindow::updateHeadlandResume()
{
    bool pending = false;

    for (bool value : headlandResumeVision)
        pending = pending || value;

    for (bool value : headlandResumeTest)
        pending = pending || value;

    if (!pending)
        return;

    if (!state || !stm32Worker ||
        stm32Worker->isPlaybackInterlocked())
    {
        abortHeadland("SISTEMA NO DISPONIBLE");
        return;
    }

    const auto system = state->getSystemState();

    if (!system.stm32_connected ||
        !system.can_ok ||
        system.system_faults != 0)
    {
        abortHeadland("FALLA AL RETOMAR");
        return;
    }

    const uint64_t nowMs = headlandNowMs();

    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        if (!headlandResumeVision[body] &&
            !headlandResumeTest[body])
            continue;

        const auto bs = state->getBodyState(body);
        const auto &real = realAnticipationBodies[body];

        if (!headlandBodyReady(body, bs, headlandNowMs()))
        {
            abortHeadland("CUERPO NO DISPONIBLE AL RETOMAR");
            return;
        }

        if (headlandResumeTest[body])
        {
            if (bs.encoder_timestamp_ms <= headlandResumeSinceMs)
                continue;

            auto *spin = testTargetHeightSpin[body];
            const auto &cal = bodyCalibration[body];
            const int target = headlandResumeTestTarget[body];

            if (!bodyAutoReady(body) ||
                !spin ||
                target < cal.realMinimumHeightMm ||
                target > cal.realMaximumHeightMm)
            {
                abortHeadland("AUTO TEST NO DISPONIBLE");
                return;
            }

            spin->setRange(
                cal.realMinimumHeightMm,
                cal.realMaximumHeightMm);

            spin->setValue(target);

            testVisionAutoEnabled[body] = false;
            testAutoEnabled[body] = true;
            headlandResumeTest[body] = false;

            if (testModeLabels[body])
            {
                testModeLabels[body]->setText("Modo: AUTO TEST");
                testModeLabels[body]->setStyleSheet(
                    "font-weight: bold; color: green;");
            }

            if (testDownButtons[body])
                testDownButtons[body]->setEnabled(false);

            if (testUpButtons[body])
                testUpButtons[body]->setEnabled(false);

            qInfo() << "[CABECERA] AUTO TEST RECUPERADO"
                    << body + 1
                    << "OBJETIVO:" << target;

            continue;
        }

        auto visionBs = bs;

        applySelectedHeightReference(
            body, visionBs, nowMs);

        if (!system.vision_running ||
            !visionBs.vision_valid ||
            !isBodyCoveredByActiveCamera(body) ||
            visionBs.vision_timestamp_ms <= headlandResumeSinceMs ||
            nowMs < visionBs.vision_timestamp_ms ||
            nowMs - visionBs.vision_timestamp_ms > 500 ||
            !real.realAnticipationInitialized ||
            real.realAnticipationResultTimestampMs <=
                headlandResumeSinceMs)
        {
            continue;
        }

        uint16_t targetMm = 0;

        testVisionAutoEnabled[body] = true;

        if (!getRealVisionControlTarget(body, targetMm))
        {
            testVisionAutoEnabled[body] = false;
            continue;
        }

        headlandResumeVision[body] = false;
        testAutoEnabled[body] = false;

        if (testModeLabels[body])
            testModeLabels[body]->setText("Modo: AUTO VISION");

        if (testVisionAutoButtons[body])
            testVisionAutoButtons[body]->setStyleSheet(
                "font-weight: bold; background-color: lightgreen;");

        if (testManualButtons[body])
            testManualButtons[body]->setStyleSheet("");

        if (testAutoButtons[body])
            testAutoButtons[body]->setStyleSheet("");

        if (testDownButtons[body])
            testDownButtons[body]->setEnabled(false);

        if (testUpButtons[body])
            testUpButtons[body]->setEnabled(false);

        qInfo() << "[CABECERA] AUTO VISION RECUPERADO"
                << body + 1;
    }
}


bool MainWindow::bodyAutoReady(std::size_t body) const
{
    if (body >= HagieState::BODY_COUNT ||
        headlandActive ||
        !stm32Worker ||
        !state ||
        stm32Worker->isPlaybackInterlocked())
        return false;

    const auto system = state->getSystemState();
    const auto bs = state->getBodyState(body);

    if (!system.stm32_connected ||
        !system.can_ok ||
        system.system_faults != 0)
        return false;

    return headlandBodyReady(body, bs, headlandNowMs()) &&
           bs.height_mm <= bodyCalibration[body].realMaximumHeightMm;
}

void MainWindow::refreshCameraOperationControls()
{
    refreshTestOperationControls();

    if (cameraHeadlandButton && headlandButton)
    {
        cameraHeadlandButton->setText(
            headlandActive
                ? "RETOMAR"
                : headlandButton->text().contains("DETENIDA")
                    ? "CAB. DETENIDA"
                    : "CABECERA");

        const QString style = headlandActive
            ? "font-size: 13px; font-weight: bold; "
              "background-color: #247b43; color: white;"
            : "font-size: 13px; font-weight: bold; "
              "background-color: #1565c0; color: white;";

        if (cameraHeadlandButton->styleSheet() != style)
            cameraHeadlandButton->setStyleSheet(style);
    }

    if (!cameraOperationBodyLabel ||
        !cameraOperationTargetLabel ||
        !cameraManualModeButton ||
        !cameraAutoTestModeButton ||
        !cameraAutoVisionModeButton)
        return;

    const auto body = cameraDiagnosticBody;

    if (body >= HagieState::BODY_COUNT)
        return;

    cameraOperationBodyLabel->setText(
        QString("CUERPO %1").arg(body + 1));

    const auto *spin = testTargetHeightSpin[body];

    cameraOperationTargetLabel->setText(
        headlandActive
            ? QString("CABECERA ACTIVA")
            : headlandResumeVision[body]
                ? QString("ESPERANDO VISION")
                : spin
                    ? QString("TEST: %1 mm").arg(spin->value())
                    : QString("TEST: --- mm"));

    const bool ready = bodyAutoReady(body);

    const auto &cal = bodyCalibration[body];

    const bool targetValid =
        spin &&
        spin->value() >= cal.realMinimumHeightMm &&
        spin->value() <= cal.realMaximumHeightMm;

    cameraManualModeButton->setEnabled(
        !headlandActive && testManualButtons[body]);

    cameraAutoTestModeButton->setEnabled(
        ready && targetValid && testAutoButtons[body]);

    cameraAutoVisionModeButton->setEnabled(
        ready &&
        testVisionAutoButtons[body] &&
        isBodyCoveredByActiveCamera(body));

    auto paintMode = [](QPushButton *button, bool active)
    {
        QString style =
            "font-size: 13px; font-weight: bold; padding: 2px 4px;";

        if (active)
            style += "background-color: lightgreen;";

        if (button->styleSheet() != style)
            button->setStyleSheet(style);
    };

    paintMode(
        cameraManualModeButton,
        !headlandActive &&
        !headlandResumeVision[body] &&
        !headlandResumeTest[body] &&
        !testAutoEnabled[body] &&
        !testVisionAutoEnabled[body]);

    paintMode(
        cameraAutoTestModeButton,
        testAutoEnabled[body]);

    paintMode(
        cameraAutoVisionModeButton,
        testVisionAutoEnabled[body]);
}


void MainWindow::refreshTestOperationControls()
{
    for (std::size_t body = 0;
         body < HagieState::BODY_COUNT; ++body)
    {
        if (!testManualButtons[body] ||
            !testAutoButtons[body] ||
            !testVisionAutoButtons[body])
            continue;

        const bool ready = bodyAutoReady(body);

        const auto *spin = testTargetHeightSpin[body];
        const auto &cal = bodyCalibration[body];

        const bool targetValid =
            spin &&
            spin->value() >= cal.realMinimumHeightMm &&
            spin->value() <= cal.realMaximumHeightMm;

        testManualButtons[body]->setEnabled(!headlandActive);

        testAutoButtons[body]->setEnabled(
            ready && targetValid);

        testVisionAutoButtons[body]->setEnabled(
            ready && isBodyCoveredByActiveCamera(body));

        const bool autoTest = testAutoEnabled[body];
        const bool autoVision = testVisionAutoEnabled[body];

        const bool manual =
            !headlandActive &&
            !headlandResumeVision[body] &&
            !headlandResumeTest[body] &&
            !autoTest &&
            !autoVision;

        auto paint = [](QPushButton *button, bool active)
        {
            const QString style = active
                ? QString("font-weight: bold; background-color: lightgreen;")
                : QString("");

            if (button->styleSheet() != style)
                button->setStyleSheet(style);
        };

        paint(testManualButtons[body], manual);
        paint(testAutoButtons[body], autoTest);
        paint(testVisionAutoButtons[body], autoVision);

        if (!testModeLabels[body])
            continue;

        const QString mode = testModeLabels[body]->text();

        if (manual &&
            (mode.startsWith("Modo: AUTO") ||
             mode.startsWith("Modo: CABECERA") ||
             mode.startsWith("Modo: ESPERANDO")))
        {
            testModeLabels[body]->setText("Modo: MANUAL");
            testModeLabels[body]->setStyleSheet(
                "font-weight: bold;");
        }
    }
}
