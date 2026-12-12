#include "vision_3d_processor.h"


#include <algorithm>
#include <chrono>
#include <cmath>



Vision3DProcessor::Vision3DProcessor()
{
    /*
     * Configuración provisoria.
     *
     * Todavía no conocemos la geometría
     * definitiva de montaje de las cámaras
     * respecto de los seis cuerpos.
     *
     * Por ahora dividimos el eje X
     * en seis regiones consecutivas.
     */
    bodyRegions[0].min_x = -3000.0f;
    bodyRegions[0].max_x = -2000.0f;

    bodyRegions[1].min_x = -2000.0f;
    bodyRegions[1].max_x = -1000.0f;

    bodyRegions[2].min_x = -1000.0f;
    bodyRegions[2].max_x = 0.0f;

    bodyRegions[3].min_x = 0.0f;
    bodyRegions[3].max_x = 1000.0f;

    bodyRegions[4].min_x = 1000.0f;
    bodyRegions[4].max_x = 2000.0f;

    bodyRegions[5].min_x = 2000.0f;
    bodyRegions[5].max_x = 3000.0f;
}

void Vision3DProcessor::setOrientation(
    const Orientation& orientation)
{
    this->orientation =
        orientation;
}


Vision3DProcessor::Orientation
Vision3DProcessor::getOrientation() const
{
    return orientation;
}


void Vision3DProcessor::setCameraGeometry(
    const CameraGeometry& geometry)
{
    cameraGeometry =
        geometry;
}


Vision3DProcessor::CameraGeometry
Vision3DProcessor::getCameraGeometry() const
{
    return cameraGeometry;
}

void Vision3DProcessor::setCameraConfig(
    std::size_t camera,
    const CameraConfig& config)
{
    /*
     * Protección contra un índice
     * de cámara inválido.
     */
    if (camera >= CAMERA_COUNT)
    {
        return;
    }

    cameraConfigs[camera] =
        config;
}


Vision3DProcessor::CameraConfig
Vision3DProcessor::getCameraConfig(
    std::size_t camera) const
{
    /*
     * Si el índice no existe,
     * devolvemos una configuración vacía
     * y deshabilitada.
     */
    if (camera >= CAMERA_COUNT)
    {
        return CameraConfig {};
    }

    return cameraConfigs[camera];
}


// ============================================================
// ORIENTACIÓN INDIVIDUAL DE CÁMARA
// ============================================================

void Vision3DProcessor::setCameraOrientation(
    std::size_t camera,
    const Orientation& cameraOrientation)
{
    if (camera >= CAMERA_COUNT)
    {
        return;
    }

    cameraOrientations[camera] = cameraOrientation;
}

Vision3DProcessor::Orientation
Vision3DProcessor::getCameraOrientation(
    std::size_t camera) const
{
    if (camera >= CAMERA_COUNT)
    {
        return Orientation {};
    }

    return cameraOrientations[camera];
}

void Vision3DProcessor::setAxisMapping(
    const AxisMapping& mapping)
{
    axisMapping =
        mapping;
}


Vision3DProcessor::AxisMapping
    Vision3DProcessor::getAxisMapping() const
    {
        return axisMapping;
    }


void Vision3DProcessor::setBodyRegion(
    std::size_t body,
    const BodyRegion& region)
{
    if (body >= BODY_COUNT)
    {
        return;
    }


    if (region.min_x >= region.max_x)
    {
        return;
    }


    bodyRegions[body] =
        region;
}


Vision3DProcessor::BodyRegion
Vision3DProcessor::getBodyRegion(
    std::size_t body) const
{
    if (body >= BODY_COUNT)
    {
        return BodyRegion {};
    }


    return bodyRegions[body];
}

bool Vision3DProcessor::findBodyForPosition(
    std::size_t camera,
    const Point3D& position,
    std::size_t& body) const
{
    if (camera >= CAMERA_COUNT)
    {
        return false;
    }


    const CameraConfig& config =
        cameraConfigs[camera];


    if (!config.enabled)
    {
        return false;
    }


    for (std::size_t candidateBody = 0;
         candidateBody < BODY_COUNT;
         ++candidateBody)
    {
        if (!config.body_enabled[candidateBody])
        {
            continue;
        }


        const BodyRegion& region =
            bodyRegions[candidateBody];


        if (position.x < region.min_x ||
            position.x >= region.max_x)
        {
            continue;
        }


        if (position.y < region.min_y ||
            position.y > region.max_y)
        {
            continue;
        }


        if (position.z < region.min_z ||
            position.z > region.max_z)
        {
            continue;
        }


        body =
            candidateBody;

        return true;
    }


    return false;
}



VisionHeightSource::VisionResult
Vision3DProcessor::processPointCloud(
    const PointCloud& cloud) const
{
    VisionHeightSource::VisionResult result;


    for (std::size_t body = 0;
         body < BODY_COUNT;
         ++body)
    {
        VisionHeightSource::BodyVisionResult instantResult =
            calculateBodyHeight(
                cloud,
                body
            );


        result.bodies[body] =
            applyTemporalFilter(
                body,
                instantResult
            );
    }


    return result;
}

VisionHeightSource::VisionResult
Vision3DProcessor::processPointCloud(
    std::size_t camera,
    const PointCloud& cloud,
    uint64_t captureTimestampMs) const
{
    VisionHeightSource::VisionResult result;


    /*
     * Cámara inexistente.
     *
     * Devolvemos todos los cuerpos como
     * mediciones no válidas.
     */
    if (camera >= CAMERA_COUNT)
    {
        return result;
    }


    const CameraConfig& config =
        cameraConfigs[camera];


    /*
     * Cámara deshabilitada.
     */
    if (!config.enabled)
    {
        return result;
    }


    /*
     * Procesar solamente los cuerpos
     * asignados a esta cámara.
     */
    for (std::size_t body = 0;
         body < BODY_COUNT;
         ++body)
    {
        if (!config.body_enabled[body])
        {
            result.bodies[body].valid =
                false;

            continue;
        }


        VisionHeightSource::BodyVisionResult instantResult =
    calculateBodyHeight(
            cloud,
            body,
            config.geometry,
            cameraOrientations[camera].valid
                ? cameraOrientations[camera]
                : orientation
        );

        instantResult.camera_index =
            static_cast<int>(camera);


        result.bodies[body] =
            applyTemporalFilter(
                body,
                instantResult,
                captureTimestampMs
            );
    }


    return result;
}

Vision3DProcessor::Point3D
Vision3DProcessor::normalizeAxes(
    const Point3D& point) const
{
    auto getAxisValue =
        [&point](Axis axis) -> float
        {
            switch (axis)
            {
                case Axis::X:
                    return point.x;

                case Axis::Y:
                    return point.y;

                case Axis::Z:
                    return point.z;
            }

            return 0.0f;
        };


    Point3D normalized =
        point;


    normalized.x =
        static_cast<float>(
            axisMapping.lateral_sign
        )
        *
        getAxisValue(
            axisMapping.lateral
        );


    normalized.y =
        static_cast<float>(
            axisMapping.longitudinal_sign
        )
        *
        getAxisValue(
            axisMapping.longitudinal
        );


    normalized.z =
        static_cast<float>(
            axisMapping.vertical_sign
        )
        *
        getAxisValue(
            axisMapping.vertical
        );


    return normalized;
}

Vision3DProcessor::Point3D
Vision3DProcessor::transformCameraToMachine(
    const Point3D& point,
    const CameraGeometry& geometry) const
{
    Point3D transformed =
        point;


    transformed.x =
        point.x +
        geometry.position_x_mm;

    transformed.y =
        point.y +
        geometry.position_y_mm;

    transformed.z =
        point.z +
        geometry.position_z_mm;


    return transformed;
}


Vision3DProcessor::Point3D
Vision3DProcessor::levelPointWithOrientation(
    const Point3D& point) const
{
    /*
     * Mantener compatibilidad con el procesamiento
     * que utiliza la geometría general.
     */
    return levelPointWithOrientation(
        point,
        cameraGeometry
    );
}


Vision3DProcessor::Point3D
Vision3DProcessor::levelPointWithOrientation(
    const Point3D& point,
    const CameraGeometry& geometry) const
{
    return levelPointWithOrientation(
        point, geometry, orientation
    );
}

Vision3DProcessor::Point3D
Vision3DProcessor::levelPointWithOrientation(
    const Point3D& point,
    const CameraGeometry& geometry,
    const Orientation& selectedOrientation) const
{
    /*
     * Si la IMU todavía no es válida,
     * mantenemos el comportamiento actual.
     */
    if (!selectedOrientation.valid)
    {
        return point;
    }


    constexpr float DEG_TO_RAD =
        3.14159265358979323846f / 180.0f;


    /*
     * Inclinación instantánea de la máquina
     * más offset fijo de ESTA cámara.
     */
    float roll =
        -(
            selectedOrientation.roll_deg +
            geometry.roll_offset_deg
        )
        * DEG_TO_RAD;


    float pitch =
        -(
            selectedOrientation.pitch_deg +
            geometry.pitch_offset_deg
        )
        * DEG_TO_RAD;


    float cosRoll =
        std::cos(roll);

    float sinRoll =
        std::sin(roll);

    float cosPitch =
        std::cos(pitch);

    float sinPitch =
        std::sin(pitch);


    /*
     * Corrección de roll.
     *
     * Rotación alrededor de Y.
     */
    Point3D afterRoll =
        point;


    afterRoll.x =
        cosRoll * point.x +
        sinRoll * point.z;

    afterRoll.y =
        point.y;

    afterRoll.z =
        -sinRoll * point.x +
        cosRoll * point.z;


    /*
     * Corrección de pitch.
     *
     * Rotación alrededor de X.
     */
    Point3D leveled =
        afterRoll;


    leveled.x =
        afterRoll.x;

    leveled.y =
        cosPitch * afterRoll.y -
        sinPitch * afterRoll.z;

    leveled.z =
        sinPitch * afterRoll.y +
        cosPitch * afterRoll.z;


    return leveled;
}

bool Vision3DProcessor::getDetectionPosition3D(
    std::size_t camera,
    const PointCloud& cloud,
    int imageX,
    int imageY,
    int imageWidth,
    int imageHeight,
    const CameraGeometry& geometry,
    Point3D& position
) const
{
    if (camera >= CAMERA_COUNT)
    {
        return false;
    }

    const Orientation& selectedOrientation =
        cameraOrientations[camera].valid
            ? cameraOrientations[camera]
            : orientation;

    if (imageWidth <= 0 ||
        imageHeight <= 0)
    {
        return false;
    }


        /*
     * ========================================================
     * REGION CENTRAL DE LA DETECCION
     * ========================================================
     *
     * No utilizamos todo el bounding box.
     *
     * Los bordes suelen contener fondo, hojas
     * u objetos vecinos que pueden falsear
     * la profundidad de la panoja.
     *
     * Conservamos aproximadamente el 60 %
     * central de la detección.
     */
    constexpr float DETECTION_CENTRAL_RATIO =
        0.60f;


    const int marginX =
        static_cast<int>(
            imageWidth *
            (1.0f - DETECTION_CENTRAL_RATIO) *
            0.5f
        );

    const int marginY =
        static_cast<int>(
            imageHeight *
            (1.0f - DETECTION_CENTRAL_RATIO) *
            0.5f
        );


    const int minX =
        imageX + marginX;

    const int maxX =
        imageX + imageWidth - marginX;

    const int minY =
        imageY + marginY;

    const int maxY =
        imageY + imageHeight - marginY;


    std::vector<float> positionsX;
    std::vector<float> positionsY;
    std::vector<float> positionsZ;


    for (const Point3D& point : cloud)
    {
        /*
         * Este punto debe conocer el píxel
         * de profundidad del cual provino.
         */
        if (!point.image_coordinates_valid)
        {
            continue;
        }


        /*
         * Quedarnos solamente con puntos 3D
         * que estén dentro del bounding box
         * de la panoja detectada en RGB.
         */
        if (point.image_x < minX ||
            point.image_x >= maxX ||
            point.image_y < minY ||
            point.image_y >= maxY)
        {
            continue;
        }


        /*
         * Llevar el punto al mismo sistema
         * físico usado por la máquina.
         */
        Point3D normalizedPoint =
            normalizeAxes(
                point
            );


        Point3D machinePoint =
            transformCameraToMachine(
                normalizedPoint,
                geometry
            );


        Point3D leveledPoint =
            levelPointWithOrientation(
                machinePoint,
                geometry,
                selectedOrientation
            );

        if (geometry.camera_height_mm > 0.0f)
        {
            Point3D localLeveled =
                levelPointWithOrientation(
                    normalizedPoint,
                    geometry,
                    selectedOrientation
                );

            leveledPoint.z =
                geometry.camera_height_mm
                + localLeveled.z;
        }


        if (!std::isfinite(leveledPoint.x) ||
            !std::isfinite(leveledPoint.y) ||
            !std::isfinite(leveledPoint.z))
        {
            continue;
        }


        /*
         * X lateral: conservar la posición física
         * respecto de la máquina, sin rotación IMU.
         *
         * Y y Z: utilizar coordenadas compensadas.
         */
        positionsX.push_back(
            machinePoint.x
        );

        positionsY.push_back(
            leveledPoint.y
        );

        positionsZ.push_back(
            leveledPoint.z
        );
    }


    /*
     * No encontramos profundidad válida
     * dentro de esta detección.
     */
    if (positionsX.empty())
    {
        return false;
    }


    /*
     * Usamos MEDIANA en vez de un único punto.
     *
     * Esto hace la posición mucho más resistente
     * a errores de profundidad y puntos aislados.
     */
    std::sort(
        positionsX.begin(),
        positionsX.end()
    );

    std::sort(
        positionsY.begin(),
        positionsY.end()
    );

    std::sort(
        positionsZ.begin(),
        positionsZ.end()
    );


    const std::size_t middle =
        positionsX.size() / 2;


    position.x =
        positionsX[middle];

    position.y =
        positionsY[middle];

    position.z =
        positionsZ[middle];


    /*
     * La posición resultante representa
     * físicamente la detección completa,
     * no un píxel concreto.
     */
    position.image_x =
        imageX + imageWidth / 2;

    position.image_y =
        imageY + imageHeight / 2;

    position.image_coordinates_valid =
        true;


    return true;
}

void Vision3DProcessor::setTemporalFilterConfig(
    const TemporalFilterConfig& config)
{
    std::lock_guard<std::mutex> lock(
        temporalFilterMutex);

    temporalFilterConfig = config;

    filteredHeightMm.fill(0.0f);
    temporalFilterInitialized.fill(false);
    medianSampleCount.fill(0);
    medianHistory = {};
    lastFilterCapture.fill(0);
    lastFilterInput.fill(0);
    lastFilterOutput.fill(0);
    lastFilterCamera.fill(-1);
}


Vision3DProcessor::TemporalFilterConfig
Vision3DProcessor::getTemporalFilterConfig() const
{
    std::lock_guard<std::mutex> lock(
        temporalFilterMutex);

    return temporalFilterConfig;
}


void Vision3DProcessor::resetTemporalFilter()
{
    std::lock_guard<std::mutex> lock(
        temporalFilterMutex);

    filteredHeightMm.fill(0.0f);
    temporalFilterInitialized.fill(false);
    medianSampleCount.fill(0);
    medianHistory = {};
    lastFilterCapture.fill(0);
    lastFilterInput.fill(0);
    lastFilterOutput.fill(0);
    lastFilterCamera.fill(-1);
}

VisionHeightSource::BodyVisionResult
Vision3DProcessor::calculateBodyHeight(
    const PointCloud& cloud,
    std::size_t body) const
{
    VisionHeightSource::BodyVisionResult result;


    if (body >= BODY_COUNT)
    {
        return result;
    }


    const BodyRegion& region =
        bodyRegions[body];


    /*
     * Guardamos todas las alturas válidas
     * encontradas dentro de la región.
     */
    std::vector<float> validHeights;


    for (const Point3D& point : cloud)
    {
        /*
         * 1. Normalizar los ejes.
         *
         * Sistema interno:
         *
         * X = lateral
         * Y = longitudinal
         * Z = vertical
         */
        Point3D normalizedPoint =
            normalizeAxes(
                point
            );


        /*
         * 2. Corregir inclinación usando IMU.
         */
        Point3D leveledPoint =
            levelPointWithOrientation(
                normalizedPoint
            );


        /*
         * 3. Descartar NaN e infinitos.
         */
        if (!std::isfinite(leveledPoint.x) ||
            !std::isfinite(leveledPoint.y) ||
            !std::isfinite(leveledPoint.z))
        {
            continue;
        }


        /*
         * 4. Determinar la región lateral
         *    usando coordenadas de máquina.
         *
         * IMPORTANTE:
         *
         * Para decidir a qué cuerpo pertenece
         * el punto utilizamos X antes de la
         * corrección IMU.
         */
        if (normalizedPoint.x < region.min_x ||
            normalizedPoint.x >= region.max_x)
        {
            continue;
        }


        /*
         * 5. Filtrar rango longitudinal.
         */
        if (leveledPoint.y < region.min_y ||
            leveledPoint.y > region.max_y)
        {
            continue;
        }


        /*
         * 6. Filtrar rango vertical.
         */
        if (leveledPoint.z < region.min_z ||
            leveledPoint.z > region.max_z)
        {
            continue;
        }


        /*
         * El punto superó todos los filtros.
         */
        validHeights.push_back(
            leveledPoint.z
        );
    }


    /*
     * No aceptar la medición si no tenemos
     * suficientes puntos válidos.
     */
    result.diagnostics_available = true;
    result.valid_points = validHeights.size();
    result.required_points = region.min_points;

    result.timestamp_ms =
        static_cast<uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    std::chrono::steady_clock::now()
                        .time_since_epoch()
                ).count()
        );

    if (validHeights.empty() ||
        validHeights.size() < region.min_points)
    {
        result.valid =
            false;

        return result;
    }


    /*
     * Ordenar alturas de menor a mayor.
     */
    std::sort(
        validHeights.begin(),
        validHeights.end()
    );


    /*
     * ========================================================
     * ALTURA REPRESENTATIVA: PERCENTIL 95
     * ========================================================
     *
     * Ya no usamos maxZ.
     *
     * Un punto espurio extremadamente alto
     * no debería dominar toda la medición.
     */
    constexpr float HEIGHT_PERCENTILE =
        0.95f;


    std::size_t percentileIndex =
        static_cast<std::size_t>(
            HEIGHT_PERCENTILE *
            static_cast<float>(
                validHeights.size() - 1
            )
        );


    float representativeZ =
        validHeights[
            percentileIndex
        ];


    /*
    * La nube y el sistema interno trabajan
    * directamente en milímetros.
    */
    float heightMm =
        representativeZ;


    if (heightMm < 0.0f ||
        heightMm > 65535.0f)
    {
        result.valid =
            false;

        return result;
    }


    result.p95_mm = heightMm;
    result.p95_valid = true;

    result.height_mm =
        static_cast<uint16_t>(
            heightMm
        );


    result.valid =
        true;


    result.timestamp_ms =
        static_cast<uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    std::chrono::steady_clock::now()
                        .time_since_epoch()
                ).count()
        );


    return result;
}


// ============================================================
// CÁLCULO DE ALTURA CON GEOMETRÍA DE CÁMARA
// ============================================================

VisionHeightSource::BodyVisionResult
Vision3DProcessor::calculateBodyHeight(
    const PointCloud& cloud,
    std::size_t body,
    const CameraGeometry& geometry) const
{
    return calculateBodyHeight(
        cloud, body, geometry, orientation
    );
}

VisionHeightSource::BodyVisionResult
Vision3DProcessor::calculateBodyHeight(
    const PointCloud& cloud,
    std::size_t body,
    const CameraGeometry& geometry,
    const Orientation& selectedOrientation) const
{
    VisionHeightSource::BodyVisionResult result;

    result.camera_height_mm = geometry.camera_height_mm;
    result.orientation_valid = selectedOrientation.valid;
    result.roll_deg = selectedOrientation.roll_deg;
    result.pitch_deg = selectedOrientation.pitch_deg;


    if (body >= BODY_COUNT)
    {
        return result;
    }


    const BodyRegion& region =
        bodyRegions[body];


    /*
     * Alturas válidas detectadas
     * para este cuerpo.
     */
    std::vector<float> validHeights;

    std::shared_ptr<
        std::vector<VisionHeightSource::RegionPixel>
    > regionPixels;

    if (regionVisualizationBody.load() ==
        static_cast<int>(body))
    {
        regionPixels = std::make_shared<
            std::vector<VisionHeightSource::RegionPixel>>();
    }


    for (const Point3D& point : cloud)
    {
        /*
         * 1. Normalizar ejes de la cámara.
         */
        Point3D normalizedPoint =
            normalizeAxes(
                point
            );


        /*
         * 2. Transformar desde coordenadas locales
         *    de la cámara al sistema común
         *    de coordenadas de la máquina.
         */
        Point3D machinePoint =
            transformCameraToMachine(
                normalizedPoint,
                geometry
            );


        /*
         * 3. Compensar inclinación de la máquina
         *    utilizando la IMU.
         */
        Point3D leveledPoint =
            levelPointWithOrientation(
                machinePoint,
                geometry,
                selectedOrientation
            );

        /*
         * Referencia de altura de cámara.
         *
         * Si camera_height_mm > 0:
         * nivelamos el punto local y sumamos
         * la altura calibrada respecto del suelo.
         *
         * Si vale 0, conservamos el cálculo
         * original para compatibilidad.
         */
        if (geometry.camera_height_mm > 0.0f)
        {
            Point3D localLeveled =
                levelPointWithOrientation(
                    normalizedPoint,
                    geometry,
                    selectedOrientation
                );

            leveledPoint.z =
                geometry.camera_height_mm
                + localLeveled.z;
        }


        /*
         * 4. Descartar puntos inválidos.
         */
        if (!std::isfinite(leveledPoint.x) ||
            !std::isfinite(leveledPoint.y) ||
            !std::isfinite(leveledPoint.z))
        {
            continue;
        }


        /*
         * 5. Región lateral.
         *
         * Para decidir a qué cuerpo pertenece
         * usamos X en coordenadas de máquina,
         * antes de aplicar la nivelación IMU.
         */
        if (machinePoint.x < region.min_x ||
            machinePoint.x >= region.max_x)
        {
            continue;
        }


        /*
         * 6. Rango longitudinal permitido.
         */
        if (leveledPoint.y < region.min_y ||
            leveledPoint.y > region.max_y)
        {
            continue;
        }


        /*
         * 7. Rango vertical permitido.
         */
        if (leveledPoint.z < region.min_z ||
            leveledPoint.z > region.max_z)
        {
            continue;
        }


        /*
         * Punto aceptado.
         */
        validHeights.push_back(
            leveledPoint.z
        );

        if (regionPixels &&
            point.image_coordinates_valid)
        {
            regionPixels->push_back({
                point.image_x,
                point.image_y
            });
        }
    }


    /*
     * Cantidad mínima de puntos.
     */
    result.region_pixels = regionPixels;

    result.diagnostics_available = true;
    result.valid_points = validHeights.size();
    result.required_points = region.min_points;

    result.timestamp_ms =
        static_cast<uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    std::chrono::steady_clock::now()
                        .time_since_epoch()
                ).count()
        );

    if (validHeights.empty() ||
        validHeights.size() < region.min_points)
    {
        result.valid =
            false;

        return result;
    }


    /*
     * Ordenar alturas.
     */
    std::sort(
        validHeights.begin(),
        validHeights.end()
    );


    /*
     * Percentil 95.
     */
    constexpr float HEIGHT_PERCENTILE =
        0.95f;


    std::size_t percentileIndex =
        static_cast<std::size_t>(
            HEIGHT_PERCENTILE *
            static_cast<float>(
                validHeights.size() - 1
            )
        );


    float representativeZ =
        validHeights[
            percentileIndex
        ];


    float heightMm =
        representativeZ;


    if (heightMm < 0.0f ||
        heightMm > 65535.0f)
    {
        result.valid =
            false;

        return result;
    }


    result.p95_mm = heightMm;
    result.p95_valid = true;

    result.height_mm =
        static_cast<uint16_t>(
            heightMm
        );


    result.valid =
        true;


    result.timestamp_ms =
        static_cast<uint64_t>(
            std::chrono::duration_cast<
                std::chrono::milliseconds>(
                    std::chrono::steady_clock::now()
                        .time_since_epoch()
                ).count()
        );


    return result;
}

VisionHeightSource::BodyVisionResult
Vision3DProcessor::applyTemporalFilter(
    std::size_t body,
    const VisionHeightSource::BodyVisionResult& input,
    uint64_t captureTimestampMs) const
{
    if (body >= BODY_COUNT)
        return input;

    std::lock_guard<std::mutex> lock(
        temporalFilterMutex);

    if (!input.valid)
    {
        temporalFilterInitialized[body] = false;
        medianSampleCount[body] = 0;
        lastFilterCapture[body] = 0;
        return input;
    }

    // No acumular muestras de una captura repetida.
    if (captureTimestampMs != 0 &&
        lastFilterCapture[body] == captureTimestampMs &&
        lastFilterCamera[body] == input.camera_index)
    {
        if (lastFilterInput[body] == input.height_mm)
        {
            auto output = input;
            output.height_mm = lastFilterOutput[body];
            lastFilterOutput[body] = output.height_mm;
        return output;
        }

        // El mismo cuadro fue recalculado con otra altura.
        temporalFilterInitialized[body] = false;
        medianSampleCount[body] = 0;
    }

    // Reiniciar ante cambio de camara.
    if (lastFilterCapture[body] != 0 &&
        lastFilterCamera[body] != input.camera_index)
    {
        temporalFilterInitialized[body] = false;
        medianSampleCount[body] = 0;
    }

    lastFilterCapture[body] = captureTimestampMs;
    lastFilterCamera[body] = input.camera_index;
    lastFilterInput[body] = input.height_mm;

    float newHeight =
        static_cast<float>(input.height_mm);

    const auto& config = temporalFilterConfig;

    // Mediana temporal de tres muestras.
    if (config.median_enabled)
    {
        auto& history = medianHistory[body];
        auto& count = medianSampleCount[body];

        if (count < 3)
        {
            history[count] = newHeight;
            ++count;
        }
        else
        {
            history[0] = history[1];
            history[1] = history[2];
            history[2] = newHeight;
        }

        if (count == 3)
        {
            auto sorted = history;

            std::sort(
                sorted.begin(),
                sorted.end());

            newHeight = sorted[1];
        }
    }

    VisionHeightSource::BodyVisionResult output =
        input;

    // La mediana puede funcionar sin EMA.
    if (!config.enabled)
    {
        output.height_mm =
            static_cast<uint16_t>(
                std::lround(newHeight));

        lastFilterOutput[body] = output.height_mm;
        return output;
    }

    if (!temporalFilterInitialized[body])
    {
        filteredHeightMm[body] = newHeight;
        temporalFilterInitialized[body] = true;
    }
    else
    {
        float alpha = config.alpha;

        // EMA adaptativo.
        if (config.adaptive_enabled)
        {
            const float difference =
                std::abs(
                    newHeight -
                    filteredHeightMm[body]);

            if (difference <= config.threshold_small_mm)
                alpha = config.alpha_small;

            else if (difference <= config.threshold_medium_mm)
                alpha = config.alpha_medium;

            else if (difference <= config.threshold_large_mm)
                alpha = config.alpha_large;

            else
                alpha = config.alpha_maximum;
        }

        alpha = std::clamp(alpha, 0.0f, 1.0f);

        filteredHeightMm[body] =
            alpha * newHeight +
            (1.0f - alpha) *
            filteredHeightMm[body];
    }

    output.height_mm =
        static_cast<uint16_t>(
            std::lround(filteredHeightMm[body]));

    lastFilterOutput[body] = output.height_mm;
    return output;
}

bool Vision3DProcessor::isResultFresh(
    const VisionHeightSource::BodyVisionResult& result,
    uint64_t now_ms,
    uint64_t timeout_ms) const
{
    if (!result.valid)
    {
        return false;
    }

    if (result.timestamp_ms == 0)
    {
        return false;
    }

    if (now_ms < result.timestamp_ms)
    {
        return false;
    }

    return
        (now_ms - result.timestamp_ms)
        <= timeout_ms;
}

VisionHeightSource::VisionResult
Vision3DProcessor::mergeCameraResults(
    const std::array<
        VisionHeightSource::VisionResult,
        CAMERA_COUNT
    >& cameraResults,
    uint64_t now_ms,
    uint64_t timeout_ms) const
{
    VisionHeightSource::VisionResult merged;


    for (std::size_t body = 0;
         body < BODY_COUNT;
         ++body)
    {
        bool foundValid =
            false;


        VisionHeightSource::BodyVisionResult
            bestResult;


        for (std::size_t camera = 0;
             camera < CAMERA_COUNT;
             ++camera)
        {
            const auto& candidate =
                cameraResults[camera]
                    .bodies[body];


            if (!isResultFresh(
                    candidate,
                    now_ms,
                    timeout_ms))
            {
                continue;
            }


            /*
             * Si más de una cámara entrega
             * el mismo cuerpo, nos quedamos
             * con la medición más reciente.
             */
            if (!foundValid ||
                candidate.timestamp_ms >
                    bestResult.timestamp_ms)
            {
                bestResult =
                    candidate;

                foundValid =
                    true;
            }
        }


        if (foundValid)
        {
            merged.bodies[body] =
                bestResult;
        }
        else
        {
            // Conservar el diagnostico aunque
            // la medicion no sea valida.
            for (std::size_t camera = 0;
                 camera < CAMERA_COUNT;
                 ++camera)
            {
                const auto& candidate =
                    cameraResults[camera].bodies[body];

                auto& diagnostic = merged.bodies[body];

                if (candidate.diagnostics_available &&
                    (!diagnostic.diagnostics_available ||
                     candidate.valid_points >
                         diagnostic.valid_points))
                {
                    diagnostic = candidate;
                }
            }

            merged.bodies[body].valid = false;
        }
    }


    return merged;
}

bool Vision3DProcessor::getRegionVertices(
    std::size_t camera,
    std::size_t body,
    std::array<Point3D, 8>& vertices) const
{
    vertices = {};

    if (camera >= CAMERA_COUNT ||
        body >= BODY_COUNT)
        return false;

    const auto& config = cameraConfigs[camera];

    if (!config.enabled ||
        !config.body_enabled[body])
        return false;

    const auto& geometry = config.geometry;
    const auto& region = bodyRegions[body];

    const auto selectedOrientation =
        cameraOrientations[camera].valid
            ? cameraOrientations[camera]
            : orientation;

    // Misma transformacion utilizada por el P95.
    auto transform = [&](const Point3D& point)
    {
        const auto normalized =
            normalizeAxes(point);

        const auto machine =
            transformCameraToMachine(
                normalized, geometry);

        auto leveled =
            levelPointWithOrientation(
                machine,
                geometry,
                selectedOrientation);

        if (geometry.camera_height_mm > 0.0f)
        {
            const auto local =
                levelPointWithOrientation(
                    normalized,
                    geometry,
                    selectedOrientation);

            leveled.z =
                geometry.camera_height_mm + local.z;
        }

        Point3D result;
        result.x = machine.x;
        result.y = leveled.y;
        result.z = leveled.z;

        return result;
    };

    // Construir la transformacion afin.
    Point3D origin {};
    Point3D ex {}, ey {}, ez {};

    constexpr double step = 1000.0;

    ex.x = step;
    ey.y = step;
    ez.z = step;

    const auto o = transform(origin);
    const auto x = transform(ex);
    const auto y = transform(ey);
    const auto z = transform(ez);

    const double a = (x.x - o.x) / step;
    const double b = (y.x - o.x) / step;
    const double c = (z.x - o.x) / step;

    const double d = (x.y - o.y) / step;
    const double e = (y.y - o.y) / step;
    const double f = (z.y - o.y) / step;

    const double g = (x.z - o.z) / step;
    const double h = (y.z - o.z) / step;
    const double i = (z.z - o.z) / step;

    const double det =
        a * (e*i - f*h)
        - b * (d*i - f*g)
        + c * (d*h - e*g);

    if (!std::isfinite(det) ||
        std::abs(det) < 0.0001)
        return false;

    // Invertir la transformacion para cada vertice.
    for (std::size_t n = 0; n < 8; ++n)
    {
        const double X =
            ((n & 1) ? region.max_x
                     : region.min_x) - o.x;

        const double Y =
            ((n & 2) ? region.max_y
                     : region.min_y) - o.y;

        const double Z =
            ((n & 4) ? region.max_z
                     : region.min_z) - o.z;

        auto& v = vertices[n];

        v.x = (
            (e*i-f*h)*X +
            (c*h-b*i)*Y +
            (b*f-c*e)*Z
        ) / det;

        v.y = (
            (f*g-d*i)*X +
            (a*i-c*g)*Y +
            (c*d-a*f)*Z
        ) / det;

        v.z = (
            (d*h-e*g)*X +
            (b*g-a*h)*Y +
            (a*e-b*d)*Z
        ) / det;

        if (!std::isfinite(v.x) ||
            !std::isfinite(v.y) ||
            !std::isfinite(v.z))
            return false;
    }

    return true;
}
