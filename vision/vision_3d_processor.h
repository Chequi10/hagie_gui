#ifndef VISION_3D_PROCESSOR_H
#define VISION_3D_PROCESSOR_H


#include <array>
#include <atomic>
#include <mutex>
#include <cstddef>
#include <cstdint>
#include <vector>


#include "vision/vision_height_source.h"


class Vision3DProcessor
{
public:

    static constexpr std::size_t BODY_COUNT = 6;

    static constexpr std::size_t CAMERA_COUNT = 5;


    // ========================================================
    // PUNTO 3D GENÉRICO
    // ========================================================

    /*
     * Punto 3D genérico.
     *
     * No depende todavía de tipos específicos
     * del SDK ZED.
     */
    struct Point3D
    {
        /*
        * Coordenadas físicas 3D.
        *
        * Sistema Hagie:
        *
        * X = lateral
        * Y = longitudinal
        * Z = vertical
        */
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;


        /*
        * ========================================================
        * PÍXEL DE ORIGEN
        * ========================================================
        *
        * Posición del píxel de la imagen de profundidad
        * que originó este punto 3D.
        *
        * Esto permitirá relacionar posteriormente:
        *
        * detección RGB de una panoja
        *          ↓
        * píxel de imagen
        *          ↓
        * posición física X,Y,Z
        *
        * Las fuentes que no tengan correspondencia
        * píxel-3D simplemente dejarán valid=false.
        */
        int image_x = -1;
        int image_y = -1;

        bool image_coordinates_valid = false;
    };


    using PointCloud =
        std::vector<Point3D>;


    // ========================================================
    // MAPEO DE EJES
    // ========================================================

    /*
     * Ejes posibles de la nube original.
     */
    enum class Axis
    {
        X,
        Y,
        Z
    };


    /*
     * Define cómo interpretamos los ejes de entrada.
     *
     * El sistema interno normalizado siempre será:
     *
     * X = lateral
     * Y = longitudinal
     * Z = vertical
     *
     * Los signos permiten invertir cada eje
     * sin modificar el resto del algoritmo.
     */
    struct AxisMapping
    {
        Axis lateral =
            Axis::X;

        Axis longitudinal =
            Axis::Y;

        Axis vertical =
            Axis::Z;


        int lateral_sign =
            1;

        int longitudinal_sign =
            1;

        int vertical_sign =
            1;
    };


    // ========================================================
    // ORIENTACIÓN IMU
    // ========================================================

    /*
     * Orientación instantánea de la máquina.
     *
     * Estos valores vendrán de la IMU.
     */
    struct Orientation
    {
        float roll_deg = 0.0f;

        float pitch_deg = 0.0f;

        bool valid = false;
    };


    // ========================================================
    // GEOMETRÍA DE CÁMARA
    // ========================================================

    /*
     * Geometría fija de montaje de la cámara.
     *
     * camera_height_mm:
     * altura de la cámara respecto del piso.
     *
     * roll_offset_deg / pitch_offset_deg:
     * correcciones fijas debidas al montaje físico
     * de la cámara.
     */
    struct CameraGeometry
    {
        float camera_height_mm = 0.0f;

        float roll_offset_deg = 0.0f;

        float pitch_offset_deg = 0.0f;


        /*
        * Posición física de la cámara
        * respecto del sistema de coordenadas
        * general de la máquina.
        *
        * Unidad: milímetros.
        */
        float position_x_mm = 0.0f;
        float position_y_mm = 0.0f;
        float position_z_mm = 0.0f;

    };

    /*
    * Configuración de una cámara 3D.
    *
    * enabled:
    * indica si la cámara está disponible.
    *
    * body_enabled:
    * indica qué cuerpos son atendidos
    * por esta cámara.
    */
    struct CameraConfig
    {
        bool enabled = false;

        CameraGeometry geometry;

        std::array<
            bool,
            BODY_COUNT
        > body_enabled {};
    };


    // ========================================================
    // REGIONES DE LOS CUERPOS
    // ========================================================

    /*
     * Configuración espacial de cada cuerpo.
     *
     * Por ahora solamente se definen
     * límites laterales sobre el eje X normalizado.
     */

     /*
    * Todos los límites espaciales están
    * expresados en milímetros.
    */
    struct BodyRegion
    {
        float min_x = 0.0f;
        float max_x = 0.0f;

        float min_y = -10000.0f;
        float max_y = 10000.0f;

        float min_z = 0.0f;
        float max_z = 5000.0f;

        std::size_t min_points = 1;
    };


    // ========================================================
    // Filtro
    // ========================================================

    struct TemporalFilterConfig
    {
        bool enabled = true;
        float alpha = 0.25f;

        bool median_enabled = false;
        bool adaptive_enabled = false;

        float threshold_small_mm = 20.0f;
        float threshold_medium_mm = 50.0f;
        float threshold_large_mm = 100.0f;

        float alpha_small = 0.15f;
        float alpha_medium = 0.25f;
        float alpha_large = 0.50f;
        float alpha_maximum = 0.80f;
    };


    // ========================================================
    // CONSTRUCTOR
    // ========================================================

    Vision3DProcessor();


    // ========================================================
    // MAPEO DE EJES
    // ========================================================

    void setAxisMapping(
        const AxisMapping& mapping
    );


    AxisMapping getAxisMapping() const;


    // ========================================================
    // ORIENTACIÓN IMU
    // ========================================================

    void setOrientation(
        const Orientation& orientation
    );


    Orientation getOrientation() const;

    // Orientación individual de cada cámara.
    void setCameraOrientation(
        std::size_t camera,
        const Orientation& cameraOrientation
    );

    Orientation getCameraOrientation(
        std::size_t camera
    ) const;


    void setCameraConfig(
        std::size_t camera,
        const CameraConfig& config
    );

    CameraConfig getCameraConfig(
        std::size_t camera
    ) const;


    // ========================================================
    // GEOMETRÍA DE CÁMARA
    // ========================================================

    void setCameraGeometry(
        const CameraGeometry& geometry
    );


    CameraGeometry getCameraGeometry() const;


    // ========================================================
    // REGIONES POR CUERPO
    // ========================================================

    /*
     * Configurar la región lateral
     * correspondiente a un cuerpo.
     */
    void setBodyRegion(
        std::size_t body,
        const BodyRegion& region
    );


    BodyRegion getBodyRegion(
        std::size_t body
    ) const;


    /*
     * Determina a qué cuerpo pertenece una posición
     * física 3D utilizando las regiones configuradas
     * en la GUI.
     *
     * También verifica que la cámara esté habilitada
     * para atender ese cuerpo.
     */
    bool findBodyForPosition(
        std::size_t camera,
        const Point3D& position,
        std::size_t& body
    ) const;


    // ========================================================
    // PROCESAMIENTO DE NUBE
    // ========================================================

    /*
     * Procesar una nube completa.
     *
     * La salida tiene exactamente el formato
     * que entiende VisionHeightSource.
     */
    VisionHeightSource::VisionResult
    processPointCloud(
        const PointCloud& cloud
    ) const;


    VisionHeightSource::VisionResult
    processPointCloud(
        std::size_t camera,
        const PointCloud& cloud,
        uint64_t captureTimestampMs = 0
    ) const;

    bool getDetectionPosition3D(
        std::size_t camera,
        const PointCloud& cloud,
        int imageX,
        int imageY,
        int imageWidth,
        int imageHeight,
        const CameraGeometry& geometry,
        Point3D& position
    ) const;



    void setTemporalFilterConfig(
        const TemporalFilterConfig& config
    );

    TemporalFilterConfig getTemporalFilterConfig() const;

    void resetTemporalFilter();

    bool getRegionVertices(
        std::size_t camera,
        std::size_t body,
        std::array<Point3D, 8>& vertices
    ) const;


    void setRegionVisualizationBody(int body)
    {
        regionVisualizationBody.store(body);
    }

    bool isResultFresh(
        const VisionHeightSource::BodyVisionResult& result,
        uint64_t now_ms,
        uint64_t timeout_ms
    ) const;

    VisionHeightSource::VisionResult mergeCameraResults(
        const std::array<
            VisionHeightSource::VisionResult,
            CAMERA_COUNT
        >& cameraResults,
        uint64_t now_ms,
        uint64_t timeout_ms
    ) const;


private:

    // ========================================================
    // NORMALIZACIÓN DE EJES
    // ========================================================

    /*
     * Convierte los ejes de entrada al sistema interno:
     *
     * X = lateral
     * Y = longitudinal
     * Z = vertical
     */
    Point3D normalizeAxes(
        const Point3D& point
    ) const;

    /*
    * Compensa la inclinación de la máquina
    * utilizando roll y pitch de la IMU.
    *
    * La entrada ya debe estar normalizada:
    *
    * X = lateral
    * Y = longitudinal
    * Z = vertical
    */
    Point3D levelPointWithOrientation(
        const Point3D& point
    ) const;

        Point3D levelPointWithOrientation(
        const Point3D& point,
        const CameraGeometry& geometry
    ) const;

    Point3D levelPointWithOrientation(
        const Point3D& point,
        const CameraGeometry& geometry,
        const Orientation& selectedOrientation
    ) const;


    std::atomic<int> regionVisualizationBody {-1};

    mutable std::mutex temporalFilterMutex;

    TemporalFilterConfig temporalFilterConfig;

    mutable std::array<uint64_t, BODY_COUNT>
        lastFilterCapture {};

    mutable std::array<uint16_t, BODY_COUNT>
        lastFilterInput {};

    mutable std::array<uint16_t, BODY_COUNT>
        lastFilterOutput {};

    mutable std::array<int, BODY_COUNT>
        lastFilterCamera {};

    mutable std::array<
        std::array<float, 3>,
        BODY_COUNT
    > medianHistory {};

    mutable std::array<
        std::size_t,
        BODY_COUNT
    > medianSampleCount {};

    mutable std::array<
        float,
        BODY_COUNT
    > filteredHeightMm {};

    mutable std::array<
        bool,
        BODY_COUNT
    > temporalFilterInitialized {};


    // ========================================================
    // CÁLCULO DE ALTURA
    // ========================================================

    /*
     * Estimar la altura correspondiente
     * a un cuerpo determinado.
     */
    VisionHeightSource::BodyVisionResult
    calculateBodyHeight(
        const PointCloud& cloud,
        std::size_t body
    ) const;

    VisionHeightSource::BodyVisionResult
    calculateBodyHeight(
        const PointCloud& cloud,
        std::size_t body,
        const CameraGeometry& geometry
    ) const;

    VisionHeightSource::BodyVisionResult calculateBodyHeight(
        const PointCloud& cloud,
        std::size_t body,
        const CameraGeometry& geometry,
        const Orientation& selectedOrientation
    ) const;


    // ========================================================
    // CONFIGURACIÓN ACTUAL
    // ========================================================

    Orientation orientation;

    // Orientaciones individuales de las cámaras.
    std::array<Orientation, CAMERA_COUNT>
        cameraOrientations {};


    CameraGeometry cameraGeometry;


    AxisMapping axisMapping;

    std::array<
        CameraConfig,
        CAMERA_COUNT
    > cameraConfigs {};


    /*
     * Regiones espaciales por cuerpo.
     */
    std::array<
        BodyRegion,
        BODY_COUNT
    > bodyRegions {};


    Point3D transformCameraToMachine(
        const Point3D& point,
        const CameraGeometry& geometry
    ) const;

    Point3D transformPointToLeveledMachine(
        const Point3D& normalizedPoint,
        const CameraGeometry& geometry,
        const Orientation& selectedOrientation
    ) const;

    VisionHeightSource::BodyVisionResult
    applyTemporalFilter(
        std::size_t body,
        const VisionHeightSource::BodyVisionResult& input,
        uint64_t captureTimestampMs = 0
    ) const;
};


#endif