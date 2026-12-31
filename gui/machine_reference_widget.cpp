#include "machine_reference_widget.h"

#include <QPainter>
#include <QPaintEvent>
#include <QFontMetrics>
#include <algorithm>
#include <cmath>


MachineReferenceWidget::MachineReferenceWidget(
    QWidget *parent
)
    : QWidget(parent)
{
    setMinimumSize(
        420,
        300
    );
}


void MachineReferenceWidget::setBodyRegion(
    int body,
    double xMinMm,
    double xMaxMm,
    double yMinMm,
    double yMaxMm
)
{
    if (body < 0 ||
        body >= BODY_COUNT)
    {
        return;
    }

    BodyRegion &region =
        bodyRegions[
            static_cast<std::size_t>(body)
        ];

    region.xMinMm =
        std::min(xMinMm, xMaxMm);

    region.xMaxMm =
        std::max(xMinMm, xMaxMm);

    region.yMinMm =
        std::min(yMinMm, yMaxMm);

    region.yMaxMm =
        std::max(yMinMm, yMaxMm);

    region.valid = true;

    update();
}


void MachineReferenceWidget::clearBodyRegion(
    int body
)
{
    if (body < 0 ||
        body >= BODY_COUNT)
    {
        return;
    }

    bodyRegions[
        static_cast<std::size_t>(body)
    ].valid = false;

    update();
}


void MachineReferenceWidget::clearAllRegions()
{
    for (BodyRegion &region :
         bodyRegions)
    {
        region.valid = false;
    }

    update();
}

void MachineReferenceWidget::setCameraPosition(
    int camera,
    double xMm,
    double yMm,
    bool enabled
)
{
    if (camera < 0 ||
        camera >= CAMERA_COUNT)
    {
        return;
    }

    CameraPosition &position =
        cameraPositions[
            static_cast<std::size_t>(camera)
        ];

    position.xMm = xMm;
    position.yMm = yMm;

    position.enabled = enabled;

    update();
}


void MachineReferenceWidget::paintEvent(
    QPaintEvent *event
)
{
    Q_UNUSED(event);

    QPainter painter(this);

    painter.setRenderHint(
        QPainter::Antialiasing,
        true
    );

    painter.fillRect(
        rect(),
        palette().base()
    );


    /*
     * Márgenes.
     */
    const int margin = 35;

    const QRectF graphRect(
        margin,
        margin,
        width() - 2 * margin,
        height() - 2 * margin
    );


    /*
     * Origen.
     */
    // Extensiones del plano de la maquina.
    double minX = -500.0;
    double maxX =  500.0;
    double minY = -400.0;
    double maxY = 1000.0;

    auto includePoint = [&](double x, double y)
    {
        if (!std::isfinite(x) || !std::isfinite(y))
            return;

        minX = std::min(minX, x);
        maxX = std::max(maxX, x);
        minY = std::min(minY, y);
        maxY = std::max(maxY, y);
    };

    // Incluir todas las regiones.
    for (const auto &region : bodyRegions)
    {
        if (!region.valid)
            continue;

        includePoint(region.xMinMm, region.yMinMm);
        includePoint(region.xMaxMm, region.yMaxMm);
    }

    // Incluir todas las camaras habilitadas.
    for (const auto &camera : cameraPositions)
    {
        if (camera.enabled)
            includePoint(camera.xMm, camera.yMm);
    }

    // Margen alrededor de los elementos.
    const double padX =
        std::max(150.0, (maxX - minX) * 0.10);

    const double padY =
        std::max(150.0, (maxY - minY) * 0.10);

    minX -= padX;
    maxX += padX;
    minY -= padY;
    maxY += padY;

    // Escalas independientes para aprovechar la pantalla.
    const double scaleX =
        graphRect.width() / (maxX - minX);

    const double scaleY =
        graphRect.height() / (maxY - minY);

    const QPointF origin(
        graphRect.left() - minX * scaleX,
        graphRect.top() + maxY * scaleY
    );

    const double maxAbsX =
        std::max(std::abs(minX), std::abs(maxX));

    const double maxAbsY =
        std::max(std::abs(minY), std::abs(maxY));

    /*
     * Conversión coordenadas máquina -> pantalla.
     *
     * +X = derecha
     * +Y = adelante
     *
     * Ojo:
     * en pantalla Y positivo va hacia abajo,
     * por eso se resta.
     */
    auto machineToScreen =
        [&](double xMm,
            double yMm)
        {
            return QPointF(
            origin.x() +
                xMm * scaleX,

            origin.y() -
                yMm * scaleY
        );
        };


    /*
     * ========================================================
     * Ejes
     * ========================================================
     */

    QPen axisPen(
        palette().text().color(),
        2
    );

    painter.setPen(
        axisPen
    );


    /*
     * Eje X
     */
    painter.drawLine(
        QPointF(
            graphRect.left(),
            origin.y()
        ),
        QPointF(
            graphRect.right(),
            origin.y()
        )
    );


    /*
     * Eje Y
     */
    painter.drawLine(
        QPointF(
            origin.x(),
            graphRect.bottom()
        ),
        QPointF(
            origin.x(),
            graphRect.top()
        )
    );


    /*
     * Flechas.
     */
    const double arrow = 8.0;


    /*
     * +X
     */
    painter.drawLine(
        QPointF(
            graphRect.right(),
            origin.y()
        ),
        QPointF(
            graphRect.right() - arrow,
            origin.y() - arrow
        )
    );

    painter.drawLine(
        QPointF(
            graphRect.right(),
            origin.y()
        ),
        QPointF(
            graphRect.right() - arrow,
            origin.y() + arrow
        )
    );


    /*
     * -X
     */
    painter.drawLine(
        QPointF(
            graphRect.left(),
            origin.y()
        ),
        QPointF(
            graphRect.left() + arrow,
            origin.y() - arrow
        )
    );

    painter.drawLine(
        QPointF(
            graphRect.left(),
            origin.y()
        ),
        QPointF(
            graphRect.left() + arrow,
            origin.y() + arrow
        )
    );


    /*
     * +Y
     */
    painter.drawLine(
        QPointF(
            origin.x(),
            graphRect.top()
        ),
        QPointF(
            origin.x() - arrow,
            graphRect.top() + arrow
        )
    );

    painter.drawLine(
        QPointF(
            origin.x(),
            graphRect.top()
        ),
        QPointF(
            origin.x() + arrow,
            graphRect.top() + arrow
        )
    );


    /*
     * -Y
     */
    painter.drawLine(
        QPointF(
            origin.x(),
            graphRect.bottom()
        ),
        QPointF(
            origin.x() - arrow,
            graphRect.bottom() - arrow
        )
    );

    painter.drawLine(
        QPointF(
            origin.x(),
            graphRect.bottom()
        ),
        QPointF(
            origin.x() + arrow,
            graphRect.bottom() - arrow
        )
    );


    /*
     * Etiquetas de ejes.
     */
    painter.drawText(
        QPointF(
            graphRect.right() - 25,
            origin.y() - 8
        ),
        "+X"
    );

    painter.drawText(
        QPointF(
            graphRect.left() + 5,
            origin.y() - 8
        ),
        "-X"
    );

    painter.drawText(
        QPointF(
            origin.x() + 8,
            graphRect.top() + 18
        ),
        "+Y"
    );

    painter.drawText(
        QPointF(
            origin.x() + 8,
            graphRect.bottom() - 8
        ),
        "-Y"
    );

        /*
     * ========================================================
     * Graduaciones de los ejes en milímetros
     * ========================================================
     */

    double tickStepX = 250.0;
    double tickStepY = 500.0;

    while (tickStepX * scaleX < 65.0)
        tickStepX *= 2.0;

    while (tickStepY * scaleY < 40.0)
        tickStepY *= 2.0;
    const double tickSize = 5.0;

    QFont tickFont =
        painter.font();

    tickFont.setPointSizeF(
        std::max(
            7.0,
            tickFont.pointSizeF() - 1.0
        )
    );

    painter.setFont(
        tickFont
    );

    QFontMetrics tickMetrics(
        tickFont
    );


    /*
     * Graduaciones del eje X.
     */
    for (double xMm = tickStepX;
         xMm <= maxAbsX;
         xMm += tickStepX)
    {
        for (double sign : {-1.0, 1.0})
        {
            const double valueMm =
                sign * xMm;

            const QPointF point =
                machineToScreen(
                    valueMm,
                    0.0
                );

            if (point.x() < graphRect.left() + 20 ||
                point.x() > graphRect.right() - 20)
                continue;

            painter.drawLine(
                QPointF(
                    point.x(),
                    origin.y() - tickSize
                ),
                QPointF(
                    point.x(),
                    origin.y() + tickSize
                )
            );

            const QString text =
                QString::number(
                    static_cast<int>(valueMm)
                );

            const int textWidth =
                tickMetrics.horizontalAdvance(
                    text
                );

            painter.drawText(
                QPointF(
                    point.x() -
                        textWidth * 0.5,
                    origin.y() + 20.0
                ),
                text
            );
        }
    }


    /*
     * Graduaciones del eje Y.
     */
    for (double yMm = tickStepY;
         yMm <= maxAbsY;
         yMm += tickStepY)
    {
        for (double sign : {-1.0, 1.0})
        {
            const double valueMm =
                sign * yMm;

            const QPointF point =
                machineToScreen(
                    0.0,
                    valueMm
                );

            if (point.y() < graphRect.top() + 20 ||
                point.y() > graphRect.bottom() - 20)
                continue;

            painter.drawLine(
                QPointF(
                    origin.x() - tickSize,
                    point.y()
                ),
                QPointF(
                    origin.x() + tickSize,
                    point.y()
                )
            );

            const QString text =
                QString::number(
                    static_cast<int>(valueMm)
                );

            const int textWidth =
                tickMetrics.horizontalAdvance(
                    text
                );

            painter.drawText(
                QPointF(
                    origin.x() -
                        textWidth -
                        8.0,
                    point.y() + 4.0
                ),
                text
            );
        }
    }


    /*
     * Unidad de los ejes.
     */
    painter.drawText(
        QPointF(
            graphRect.right() - 55.0,
            origin.y() + 35.0
        ),
        "mm"
    );


    /*
     * Origen.
     */
    painter.drawEllipse(
        origin,
        4,
        4
    );

    painter.drawText(
        origin +
            QPointF(
                7,
                -7
            ),
        "(0,0)"
    );


    /*
     * Sentido de avance.
     */
    painter.drawText(
        QPointF(
            origin.x() + 25,
            graphRect.top() + 18
        ),
        "ADELANTE"
    );


    /*
     * ========================================================
     * Regiones de los 6 cuerpos
     * ========================================================
     */

    QPen regionPen(
        palette().highlight().color(),
        2,
        Qt::DashLine
    );

    painter.setPen(
        regionPen
    );


    for (int body = 0;
         body < BODY_COUNT;
         ++body)
    {
        const BodyRegion &region =
            bodyRegions[
                static_cast<std::size_t>(body)
            ];

        if (!region.valid)
        {
            continue;
        }

        const bool yValid =
            region.yMinMm >= 0.0 &&
            region.yMaxMm >= 0.0;

        QColor regionColor =
            yValid
                ? QColor(0, 150, 0)
                : QColor(200, 0, 0);

        QPen regionPen(
            regionColor,
            2,
            Qt::DashLine
        );

        painter.setPen(
            regionPen
        );


        const QPointF p1 =
            machineToScreen(
                region.xMinMm,
                region.yMaxMm
            );

        const QPointF p2 =
            machineToScreen(
                region.xMaxMm,
                region.yMinMm
            );


        QRectF bodyRect(
            p1,
            p2
        );

        bodyRect =
            bodyRect.normalized();


        painter.drawRect(
            bodyRect
        );


        painter.setPen(
            QPen(
                regionColor,
                2
            )
        );


        /*
         * Nombre del cuerpo.
         */
        painter.drawText(
            bodyRect,
            Qt::AlignCenter,
            QString(
                "C%1"
            ).arg(
                body + 1
            )
        );

        painter.setPen(
            QColor(0, 150, 0)
        );

        painter.drawText(
            20,
            height() - 12,
            "VERDE: Y no negativo"
        );

        painter.setPen(
            QColor(200, 0, 0)
        );

        painter.drawText(
            170,
            height() - 12,
            "ROJO: Y negativo"
        );
    }


    /*
    * ========================================================
    * Cámaras frontales 3D
    * ========================================================
    */
    for (int camera = 0;
        camera < CAMERA_COUNT;
        ++camera)
    {
        const CameraPosition &position =
            cameraPositions[
                static_cast<std::size_t>(camera)
            ];

        if (!position.enabled)
        {
            continue;
        }

        const QPointF cameraPoint =
        machineToScreen(
            position.xMm,
            position.yMm
        );

        painter.setPen(
            QPen(
                QColor(140, 0, 200),
                2
            )
        );

        painter.setBrush(
            QColor(140, 0, 200)
        );

        painter.drawEllipse(
            cameraPoint,
            6,
            6
        );

        painter.setBrush(
            Qt::NoBrush
        );

        const double labelOffsetY =
            -10.0 -
            static_cast<double>(camera % 3) * 14.0;

        const double labelOffsetX =
            8.0;

        painter.drawText(
            cameraPoint +
                QPointF(
                    labelOffsetX,
                    labelOffsetY
                ),
            QString("CAM%1").arg(camera + 1)
        );
    }

    /*
     * Marco externo.
     */
    painter.setPen(
        QPen(
            palette().mid().color(),
            1
        )
    );

    painter.drawRect(
        rect().adjusted(
            0,
            0,
            -1,
            -1
        )
    );
}