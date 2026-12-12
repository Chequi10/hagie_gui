#include "vision/region_3d_projection.h"
#include "vision/vision_3d_worker.h"


Vision3DWorker::Vision3DWorker(
    HagieState *state,
    Vision3DProcessor *processor,
    VisionHeightSource *heightSource)
    :
    state(state),
    processor(processor),
    heightSource(heightSource)
{
}


Vision3DWorker::~Vision3DWorker()
{
    stop();
}


// ============================================================
// FUENTES DE NUBE DE PUNTOS
// ============================================================

bool Vision3DWorker::setPointCloudSource(
    std::size_t camera,
    std::unique_ptr<PointCloudSource> source)
{
    /*
     * No modificar las fuentes mientras
     * el hilo está trabajando.
     */
    if (running.load())
    {
        return false;
    }


    if (camera >= CAMERA_COUNT)
    {
        return false;
    }


    if (source == nullptr)
    {
        return false;
    }


    /*
     * Verificación adicional:
     * la fuente debe corresponder con
     * la cámara donde se instala.
     */
    if (source->getCameraIndex() != camera)
    {
        return false;
    }


    pointCloudSources[camera] =
        std::move(source);


    return true;
}




void Vision3DWorker::clearPointCloudSource(
    std::size_t camera)
{
    if (running.load())
    {
        return;
    }


    if (camera >= CAMERA_COUNT)
    {
        return;
    }


    /*
     * Eliminar la fuente asociada.
     */
    pointCloudSources[camera].reset();


    /*
     * Invalidar también cualquier orientación
     * que haya quedado almacenada de la fuente anterior.
     *
     * Esto evita, por ejemplo, mostrar datos de una
     * IMU simulada después de cambiar a cámara real.
     */
    cameraOrientations[camera] =
        PointCloudSource::CameraOrientation {};
}


bool Vision3DWorker::hasPointCloudSource(
    std::size_t camera) const
{
    if (camera >= CAMERA_COUNT)
    {
        return false;
    }


    return
        pointCloudSources[camera] != nullptr;
}

bool Vision3DWorker::getLatestPointCloud(
    std::size_t camera,
    Vision3DProcessor::PointCloud& cloud,
    std::uint64_t& timestampMs) const
{
    timestampMs =
        0;


    if (camera >= CAMERA_COUNT)
    {
        cloud.clear();
        return false;
    }


    std::lock_guard<std::mutex> lock(
        latestPointCloudMutex
    );


    if (!latestPointCloudValid[camera])
    {
        cloud.clear();
        return false;
    }


    cloud =
        latestPointClouds[camera];

    timestampMs =
        latestPointCloudTimestampMs[camera];


    return true;
}

PointCloudSource::CameraOrientation
Vision3DWorker::getCameraOrientation(
    std::size_t camera) const
{
    if (camera >= CAMERA_COUNT)
    {
        return
            PointCloudSource::CameraOrientation {};
    }


    /*
     * Si el worker está detenido,
     * no consideramos válida ninguna
     * orientación de cámara almacenada.
     */
    if (!running.load())
    {
        return
            PointCloudSource::CameraOrientation {};
    }


    return
        cameraOrientations[camera];
}

bool Vision3DWorker::getCameraMountingOffset(
    std::size_t camera,
    float& rollOffsetDeg,
    float& pitchOffsetDeg) const
{
    rollOffsetDeg = 0.0f;
    pitchOffsetDeg = 0.0f;


    if (camera >= CAMERA_COUNT)
    {
        return false;
    }

    if (!running.load())
    {
        return false;
    }


    if (state == nullptr)
    {
        return false;
    }


    PointCloudSource::CameraOrientation
        cameraOrientation =
            cameraOrientations[camera];


    if (!cameraOrientation.valid)
    {
        return false;
    }


    PointCloudSource::CameraOrientation
        machineOrientation =
            getMachineOrientation();


    if (!machineOrientation.valid)
    {
        return false;
    }


    /*
     * Diferencia entre la orientación
     * propia de la cámara y la orientación
     * general de la máquina.
     *
     * Por ahora SOLO diagnóstico.
     *
     * No modifica automáticamente
     * roll_offset_deg ni pitch_offset_deg.
     */
    rollOffsetDeg =
        cameraOrientation.roll_deg
        - machineOrientation.roll_deg;


    pitchOffsetDeg =
        cameraOrientation.pitch_deg
        - machineOrientation.pitch_deg;


    return true;
}


void Vision3DWorker::setMachineOrientationOverride(
    float rollDeg,
    float pitchDeg)
{
    machineOrientationOverrideRollDeg.store(
        rollDeg
    );

    machineOrientationOverridePitchDeg.store(
        pitchDeg
    );

    machineOrientationOverrideEnabled.store(
        true
    );
}


void Vision3DWorker::clearMachineOrientationOverride()
{
    machineOrientationOverrideEnabled.store(
        false
    );
}


PointCloudSource::CameraOrientation
Vision3DWorker::getMachineOrientation() const
{
    PointCloudSource::CameraOrientation orientation;


    /*
     * ========================================================
     * ORIENTACIÓN SIMULADA / OVERRIDE
     * ========================================================
     */
    if (machineOrientationOverrideEnabled.load())
    {
        orientation.valid =
            true;

        orientation.roll_deg =
            machineOrientationOverrideRollDeg.load();

        orientation.pitch_deg =
            machineOrientationOverridePitchDeg.load();

        return orientation;
    }


    /*
     * ========================================================
     * ORIENTACIÓN REAL DE LA HAGIE
     * ========================================================
     */
    if (state == nullptr)
    {
        return orientation;
    }


    HagieState::ImuState imu =
        state->getImuState();


    orientation.valid =
        imu.valid;

    orientation.roll_deg =
        imu.roll_deg;

    orientation.pitch_deg =
        imu.pitch_deg;


    return orientation;
}

// ============================================================
// CONTROL
// ============================================================

bool Vision3DWorker::start()
{
    /*
     * Ya iniciado.
     */
    if (running.load())
    {
        return true;
    }


    /*
     * Dependencias obligatorias.
     */
    if (state == nullptr ||
        processor == nullptr ||
        heightSource == nullptr)
    {
        return false;
    }


    /*
     * Debe existir al menos una fuente.
     */
    bool sourceAvailable =
        false;


    for (std::size_t camera = 0;
         camera < CAMERA_COUNT;
         ++camera)
    {
        if (pointCloudSources[camera] != nullptr)
        {
            sourceAvailable =
                true;

            break;
        }

    }


    if (!sourceAvailable)
    {
        return false;
    }


    /*
     * Iniciar las fuentes.
     */
    /*
    * Iniciar las fuentes disponibles.
    *
    * Si una cámara falla al arrancar,
    * las demás continúan funcionando.
    *
    * La fuente fallida queda instalada
    * para poder intentar reconectarla
    * posteriormente.
    */
    for (std::size_t camera = 0;
        camera < CAMERA_COUNT;
        ++camera)
    {
        if (pointCloudSources[camera] == nullptr)
        {
            continue;
        }

        pointCloudSources[camera]->start();
    }

    running.store(
        true
    );


    workerThread =
        std::thread(
            &Vision3DWorker::workerLoop,
            this
        );


    return true;
}


void Vision3DWorker::stop()
{
    bool wasRunning =
        running.exchange(
            false
        );


    if (wasRunning &&
        workerThread.joinable())
    {
        workerThread.join();
    }
    else if (workerThread.joinable())
    {
        workerThread.join();
    }


    /*
     * Detener todas las fuentes.
     */
    for (std::size_t camera = 0;
         camera < CAMERA_COUNT;
         ++camera)
    {
        if (pointCloudSources[camera] != nullptr)
        {
            pointCloudSources[camera]->stop();
        }
    }

    {
        std::lock_guard<std::mutex> lock(
            synchronizedFrameMutex);

        synchronizedFrames.fill(nullptr);
    }

    {
        std::lock_guard<std::mutex> lock(
            performanceMutex);

        performanceStats = {};
        performanceAccumulators = {};
    }

}


bool Vision3DWorker::isRunning() const
{
    return running.load();
}


// ============================================================
// PROCESAMIENTO DE UNA CÁMARA
// ============================================================

bool Vision3DWorker::processCamera(
    std::size_t camera,
    VisionHeightSource::VisionResult& result)
{
    if (camera >= CAMERA_COUNT)
    {
        return false;
    }


    if (processor == nullptr)
    {
        return false;
    }


    PointCloudSource *source =
        pointCloudSources[camera].get();


    if (source == nullptr)
    {
        return false;
    }


    /*
     * Pedir una nube nueva.
     */
    using PerfClock = std::chrono::steady_clock;

    const auto totalStart = PerfClock::now();

    Vision3DProcessor::PointCloud cloud;


    const auto acquisitionStart = PerfClock::now();

    if (!source->getPointCloud(cloud))
    {
        {
            std::lock_guard<std::mutex> lock(
                synchronizedFrameMutex);

            synchronizedFrames[camera].reset();
        }

        cameraOrientations[camera] =
            PointCloudSource::CameraOrientation {};

        processor->setCameraOrientation(
            camera,
            Vision3DProcessor::Orientation {});

        std::lock_guard<std::mutex> lock(
            latestPointCloudMutex);

        latestPointClouds[camera].clear();
        latestPointCloudValid[camera] = false;
        latestPointCloudTimestampMs[camera] = 0;

        return false;
    }

    /*
     * Leer la orientación de la IMU correspondiente
     * a la nube recién adquirida.
     */
    const auto acquisitionEnd = PerfClock::now();

    PointCloudSource::CameraOrientation cameraOrientation;

    Vision3DProcessor::Orientation orientation;

    if (source->getCameraOrientation(cameraOrientation))
    {
        cameraOrientations[camera] = cameraOrientation;

        orientation.valid = cameraOrientation.valid;
        orientation.roll_deg = cameraOrientation.roll_deg;
        orientation.pitch_deg = cameraOrientation.pitch_deg;
    }
    else
    {
        cameraOrientations[camera] =
            PointCloudSource::CameraOrientation {};
    }

    processor->setCameraOrientation(
        camera,
        orientation
    );


    /*
    * Timestamp asociado a esta nube.
    *
    * Si la fuente dispone de un timestamp propio
    * de adquisición, utilizarlo.
    *
    * En las ZED será exactamente el mismo timestamp
    * del grab() utilizado para obtener RGB y XYZ.
    *
    * Las demás fuentes utilizan como respaldo
    * el reloj monotónico del worker.
    */
    std::uint64_t cloudTimestampMs = 0;

    if (!source->getLastPointCloudTimestampMs(
            cloudTimestampMs
        ))
    {
        cloudTimestampMs =
            static_cast<std::uint64_t>(
                std::chrono::duration_cast<
                    std::chrono::milliseconds
                >(
                    std::chrono::steady_clock::now()
                        .time_since_epoch()
                ).count()
            );
    }

    /*
     * Guardar una copia de la nube más reciente.
     *
     * Otro hilo podrá usarla para relacionar
     * detecciones RGB con puntos XYZ.
     */
    {
        std::lock_guard<std::mutex> lock(
            latestPointCloudMutex
        );

        latestPointClouds[camera] =
            cloud;

        latestPointCloudValid[camera] =
            true;


        latestPointCloudTimestampMs[camera] =
            cloudTimestampMs;
    }


    /*
     * Procesar la nube usando la configuración
     * correspondiente a esta cámara.
     */
    std::uint64_t captureTimestampMs = 0;

    source->getCaptureTimestampMs(
        captureTimestampMs);

    // Detectar discontinuidades de reproduccion SVO2.
    std::size_t frame = 0;

    if (source->getFrameIndex(frame))
    {

        if (lastSvoFrameValid[camera])
        {
            const std::size_t previous =
                lastSvoFrame[camera];

            const bool sameFrame =
                frame == previous;

            const bool nextFrame =
                frame > previous &&
                frame - previous == 1;

            if (!sameFrame && !nextFrame)
            {
                processor->resetTemporalFilter();
            }
        }

        lastSvoFrame[camera] = frame;
        lastSvoFrameValid[camera] = true;
    }
    else
    {
        lastSvoFrameValid[camera] = false;
    }

    const auto processingStart = PerfClock::now();

    result =
        processor->processPointCloud(
            camera,
            cloud,
            captureTimestampMs
        );

    const auto processingEnd = PerfClock::now();

    // Asociar cada altura con su captura original.
    PointCloudSource::PlaybackMetadata playbackMetadata;

    const bool playbackValid =
        source->getPlaybackMetadata(playbackMetadata);

    for (auto& body : result.bodies)
    {
        if (body.camera_index != static_cast<int>(camera))
            continue;

        body.capture_timestamp_ms =
            captureTimestampMs;

        body.playback_frame_valid =
            playbackValid;

        if (playbackValid)
        {
            body.playback_frame_index =
                playbackMetadata.frame_index;

            body.playback_fps =
                playbackMetadata.fps;

            body.playback_generation =
                playbackMetadata.generation;
        }
    }

    // Identificador de captura RGB y XYZ.

    if (source->getCaptureTimestampMs(
            captureTimestampMs))
    {
        PointCloudSource::CameraIntrinsics intrinsics;

        const bool calibrated =
            source->getCameraIntrinsics(intrinsics);

        for (std::size_t index = 0;
             index < result.bodies.size();
             ++index)
        {
            auto& body = result.bodies[index];

            if (body.region_pixels)
            {
                body.region_frame_timestamp_ms =
                    captureTimestampMs;
            }

            if (!calibrated)
                continue;

            std::array<
                Vision3DProcessor::Point3D, 8
            > vertices {};

            if (!processor->getRegionVertices(
                    camera, index, vertices))
                continue;

            const auto lines =
                Region3DProjection::project(
                    vertices,
                    intrinsics,
                    intrinsics.width,
                    intrinsics.height);

            body.region_image_width =
                intrinsics.width;

            body.region_image_height =
                intrinsics.height;

            body.region_frame_timestamp_ms =
                captureTimestampMs;

            for (const auto& line : lines)
            {
                body.region_lines.push_back({
                    line.x1(), line.y1(),
                    line.x2(), line.y2()
                });
            }
        }
    }


    // Publicar RGB y resultado 3D de la misma captura.
    auto synchronized =
        std::make_shared<SynchronizedFrame>();

    if (captureTimestampMs != 0 &&
        source->getLatestRgbFrame(synchronized->rgb) &&
        synchronized->rgb.timestamp_ms == captureTimestampMs)
    {
        synchronized->result = result;
        synchronized->valid = true;

        std::lock_guard<std::mutex> lock(
            synchronizedFrameMutex);

        synchronizedFrames[camera] =
            std::move(synchronized);
    }
    else
    {
        std::lock_guard<std::mutex> lock(
            synchronizedFrameMutex);

        synchronizedFrames[camera].reset();
    }

    const auto totalEnd = PerfClock::now();

    const auto elapsedMs = [](auto start, auto end)
    {
        return std::chrono::duration<double, std::milli>(
            end - start).count();
    };

    auto& acc = performanceAccumulators[camera];

    if (acc.windowStart == PerfClock::time_point {})
        acc.windowStart = totalStart;

    if (captureTimestampMs != 0 &&
        captureTimestampMs != acc.lastCapture)
    {
        ++acc.captures;
        acc.lastCapture = captureTimestampMs;
    }

    ++acc.processed;

    acc.acquisitionSum += elapsedMs(
        acquisitionStart, acquisitionEnd);

    acc.processingSum += elapsedMs(
        processingStart, processingEnd);

    acc.visualizationSum += elapsedMs(
        processingEnd, totalEnd);

    acc.totalSum += elapsedMs(
        totalStart, totalEnd);

    const double seconds =
        std::chrono::duration<double>(
            totalEnd - acc.windowStart).count();

    if (seconds >= 1.0)
    {
        PerformanceStats stats;

        stats.valid = true;
        stats.acquisitionFps = acc.captures / seconds;
        stats.processingFps = acc.processed / seconds;

        const double n = static_cast<double>(acc.processed);

        stats.acquisitionMs = acc.acquisitionSum / n;
        stats.processingMs = acc.processingSum / n;
        stats.visualizationMs = acc.visualizationSum / n;
        stats.totalMs = acc.totalSum / n;

        stats.pointCount = cloud.size();

        stats.updatedMs = static_cast<std::uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                totalEnd.time_since_epoch()).count());

        {
            std::lock_guard<std::mutex> lock(
                performanceMutex);

            performanceStats[camera] = stats;
        }

        const auto lastCapture = acc.lastCapture;

        acc = PerformanceAccumulator {};
        acc.lastCapture = lastCapture;
        acc.windowStart = totalEnd;
    }

    return true;
}


// ============================================================
// LOOP PRINCIPAL
// ============================================================

void Vision3DWorker::workerLoop()
{
    lastSvoFrame.fill(0);
    lastSvoFrameValid.fill(false);

    if (processor != nullptr)
    {
        processor->resetTemporalFilter();
    }

    while (running.load())
    {   
        /*
        * ====================================================
        * ACTUALIZAR ORIENTACIÓN DESDE IMU
        * ====================================================
        *
        * La STM32 publica la IMU en HagieState.
        *
        * Vision3DProcessor utiliza roll y pitch para
        * compensar la inclinación de la máquina antes
        * de calcular las alturas.
        */
        if (state != nullptr &&
            processor != nullptr)
        {
            PointCloudSource::CameraOrientation
                machineOrientation =
                    getMachineOrientation();


            Vision3DProcessor::Orientation orientation;


            orientation.valid =
                machineOrientation.valid;


            orientation.roll_deg =
                machineOrientation.roll_deg;


            orientation.pitch_deg =
                machineOrientation.pitch_deg;


            processor->setOrientation(
                orientation
            );
        }
        /*
         * Resultado independiente de cada cámara.
         */
        std::array<
            VisionHeightSource::VisionResult,
            CAMERA_COUNT
        > cameraResults {};


        bool anyResult =
            false;


        /*
         * ====================================================
         * OBTENER Y PROCESAR LAS CÁMARAS
         * ====================================================
         */
        for (std::size_t camera = 0;
             camera < CAMERA_COUNT;
             ++camera)
        {
            if (!running.load())
            {
                break;
            }


            if (pointCloudSources[camera] == nullptr)
            {
                continue;
            }

            /*
            * ====================================================
            * LEER IMU PROPIA DE LA CÁMARA
            * ====================================================
            *
            * Si la cámara dispone de IMU integrada,
            * guardar su orientación.
            *
            * Esta orientación NO reemplaza la IMU
            * general de la Hagie.
            *
            * Se utilizará posteriormente para
            * calibración y diagnóstico del montaje.
            */
            PointCloudSource::CameraOrientation
                cameraOrientation;


            if (pointCloudSources[camera]
                    ->getCameraOrientation(
                        cameraOrientation
                    ))
            {
                cameraOrientations[camera] =
                    cameraOrientation;
            }
            else
            {
                cameraOrientations[camera] =
                    PointCloudSource::CameraOrientation {};
            }


            if (processCamera(
                    camera,
                    cameraResults[camera]
                ))
            {
                anyResult =
                    true;
            }
        }
        


        /*
         * ====================================================
         * FUSIÓN MULTICÁMARA
         * ====================================================
         */
        if (!running.load())
        {
            break;
        }

        if (anyResult &&
            processor != nullptr &&
            heightSource != nullptr)
        {
            uint64_t nowMs =
                static_cast<uint64_t>(
                    std::chrono::duration_cast<
                        std::chrono::milliseconds>(
                            std::chrono::steady_clock::now()
                                .time_since_epoch()
                        ).count()
                );


            VisionHeightSource::VisionResult
                mergedResult =
                    processor->mergeCameraResults(
                        cameraResults,
                        nowMs,
                        RESULT_TIMEOUT_MS
                    );


            /*
             * Publicar el resultado final.
             *
             * VisionHeightSource se encarga de
             * escribir las alturas en HagieState.
             */
            heightSource->submitResult(
                mergedResult
            );
        }
        else if (heightSource != nullptr &&
                 running.load())
        {
            heightSource->submitResult(
                VisionHeightSource::VisionResult {});
        }


        /*
         * ====================================================
         * FRECUENCIA DEL WORKER
         * ====================================================
         */
        std::this_thread::sleep_for(
            LOOP_INTERVAL
        );
    }
}

std::shared_ptr<const Vision3DWorker::SynchronizedFrame>
Vision3DWorker::getSynchronizedFrame(
    std::size_t camera) const
{
    if (camera >= CAMERA_COUNT || !running.load())
        return nullptr;

    std::lock_guard<std::mutex> lock(
        synchronizedFrameMutex);

    return synchronizedFrames[camera];
}


Vision3DWorker::PerformanceStats
Vision3DWorker::getPerformanceStats(
    std::size_t camera) const
{
    if (camera >= CAMERA_COUNT || !running.load())
        return {};

    std::lock_guard<std::mutex> lock(
        performanceMutex);

    const auto stats = performanceStats[camera];

    const auto nowMs = static_cast<std::uint64_t>(
        std::chrono::duration_cast<
            std::chrono::milliseconds>(
            std::chrono::steady_clock::now()
                .time_since_epoch()).count());

    if (!stats.valid ||
        nowMs < stats.updatedMs ||
        nowMs - stats.updatedMs > 2000)
        return {};

    return stats;
}
