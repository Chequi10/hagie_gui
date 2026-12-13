#include "height_trend_widget.h"

#include <QPainter>
#include <QPaintEvent>
#include <algorithm>
#include <QPainterPath>
#include <limits>
#include <cmath>


HeightTrendWidget::HeightTrendWidget(
    QWidget *parent
)
    : QWidget(parent)
{
    setMinimumHeight(180);

    timer.start();

    setAutoFillBackground(true);
}


void HeightTrendWidget::setVisibleWindowSeconds(
    double seconds
)
{
    if (seconds > 1.0)
    {
        visibleWindowSeconds = seconds;
        update();
    }
}

void HeightTrendWidget::setAutoScale(
    bool enabled
)
{
    autoScale = enabled;
    update();
}


void HeightTrendWidget::setFixedRange(
    double min_mm,
    double max_mm
)
{
    if (max_mm <= min_mm)
    {
        return;
    }

    fixedMinMm = min_mm;
    fixedMaxMm = max_mm;

    update();
}


void HeightTrendWidget::addSample(
    int body,
    double target_mm,
    double encoder_mm,
    double current_up_ma,
    double current_down_ma,
    bool current_valid,
    bool target_valid,
    bool encoder_valid,
    double p95_mm,
    bool p95_valid
)
{
    if (body < 0 ||
        body >= BODY_COUNT)
    {
        return;
    }

    Sample sample;

    sample.time_ms =
        timer.elapsed();

    sample.target_mm =
        target_mm;

    sample.encoder_mm =
        encoder_mm;

    sample.current_up_ma = current_up_ma;
    sample.current_down_ma = current_down_ma;
    sample.current_valid = current_valid;
    sample.target_valid = target_valid;
    sample.encoder_valid = encoder_valid;
    sample.p95_mm = p95_mm;
    sample.p95_valid = p95_valid;

    samples[body].push_back(sample);


    const qint64 oldestAllowedTime =
        sample.time_ms -
        static_cast<qint64>(
            MAX_HISTORY_SECONDS *
            1000.0
        );


    while (!samples[body].isEmpty() &&
           samples[body].front().time_ms <
               oldestAllowedTime)
    {
        samples[body].removeFirst();
    }


    if (body == selectedBody)
    {
        update();
    }
}

void HeightTrendWidget::setSelectedBody(
    int body
)
{
    if (body < 0 ||
        body >= BODY_COUNT)
    {
        return;
    }

    selectedBody =
        body;

    update();
}


void HeightTrendWidget::paintEvent(
    QPaintEvent *event
)
{
    Q_UNUSED(event);


    QPainter painter(this);

    painter.setRenderHint(
        QPainter::Antialiasing,
        true
    );


    /*
     * Fondo.
     */
    painter.fillRect(
        rect(),
        palette().window()
    );


    if (anticipationMode && (anticipationRealMode || selectedBody == 5))
    {
        paintAnticipation(painter);
        return;
    }

    const int leftMargin   = 85;
    const int rightMargin  = 85;
    const int topMargin = 55;
    const int bottomMargin = 35;


    QRect graphRect(
        leftMargin,
        topMargin,
        width() -
            leftMargin -
            rightMargin,
        height() -
            topMargin -
            bottomMargin
    );


    if (graphRect.width() <= 0 ||
        graphRect.height() <= 0)
    {
        return;
    }


    /*
     * Título.
     */
    painter.setPen(
        palette().text().color()
    );

    QFont titleFont =
        painter.font();

    titleFont.setBold(true);
    titleFont.setPointSize(11);

    painter.setFont(titleFont);

    painter.drawText(
        QRect(
            0,
            2,
            width(),
            25
        ),
        Qt::AlignCenter,
        QString("TENDENCIA DE ALTURA - CUERPO %1")
            .arg(selectedBody + 1)
    );


    /*
     * Ejes.
     */
    painter.setPen(
        QPen(
            palette().text().color(),
            1
        )
    );

    painter.drawRect(
        graphRect
    );


    


    const qint64 now =
        timer.elapsed();


    const qint64 visibleStart =
        now -
        static_cast<qint64>(
            visibleWindowSeconds *
            1000.0
        );

    const QVector<Sample> &bodySamples =
    samples[selectedBody];



    if (bodySamples.isEmpty())
    {
        painter.drawText(
            graphRect,
            Qt::AlignCenter,
            "Sin datos"
        );

        return;
    }
      

    /*
     * Buscar mínimo y máximo
     * solamente dentro de la ventana visible.
     */
    double minValue;
    double maxValue;


if (autoScale)
{
    /*
     * Escala automática:
     * buscar mínimo y máximo solamente
     * dentro de la ventana visible.
     */

        minValue =
            std::numeric_limits<double>::max();

        maxValue =
            std::numeric_limits<double>::lowest();


        for (const Sample &sample : bodySamples)
        {
            if (sample.time_ms <
                visibleStart)
            {
                continue;
            }


            if (sample.p95_valid)
            {
                minValue = std::min(minValue, sample.p95_mm);
                maxValue = std::max(maxValue, sample.p95_mm);
            }

            if (sample.target_valid)
            {
                minValue = std::min(minValue, sample.target_mm);
                maxValue = std::max(maxValue, sample.target_mm);
            }

            if (sample.encoder_valid)
            {
                minValue = std::min(minValue, sample.encoder_mm);
                maxValue = std::max(maxValue, sample.encoder_mm);
            }
        }


        if (minValue > maxValue)
        {
            minValue = fixedMinMm;
            maxValue = fixedMaxMm;
        }


        double range =
            maxValue - minValue;


        if (range < 50.0)
        {
            range = 50.0;
        }


        minValue -=
            range * 0.15;

        maxValue +=
            range * 0.15;


        /*
        * Una altura física negativa
        * no tiene sentido en este sistema.
        */
        if (minValue < 0.0)
        {
            minValue = 0.0;
}
    }
    else
    {
        /*
        * Escala fija.
        */
        minValue =
            fixedMinMm;

        maxValue =
            fixedMaxMm;
    }


    /*
     * Funciones de conversión.
     */
    auto mapX =
        [&](qint64 time_ms)
        {
            double normalized =
                static_cast<double>(
                    time_ms -
                    visibleStart
                ) /
                (
                    visibleWindowSeconds *
                    1000.0
                );


            return graphRect.left() +
                normalized *
                graphRect.width();
        };


    // Escala independiente de corriente real (mA).
    constexpr double CURRENT_MAX_MA = 3500.0;
    auto mapCurrentY = [&](double current_ma) {
        const double value = std::max(0.0, std::min(CURRENT_MAX_MA, current_ma));
        return graphRect.bottom() - (value / CURRENT_MAX_MA) * graphRect.height();
    };

    auto mapY =
        [&](double value)
        {
            double normalized =
                (value - minValue) /
                (maxValue - minValue);


            return graphRect.bottom() -
                normalized *
                graphRect.height();
        };


    /*
     * Grilla horizontal.
     */
    painter.setPen(
        QPen(
            QColor(180, 180, 180),
            1,
            Qt::DashLine
        )
    );


    constexpr int horizontalDivisions =
        5;


    for (int i = 0;
         i <= horizontalDivisions;
         ++i)
    {
        double value =
            minValue +
            (
                maxValue - minValue
            ) *
            static_cast<double>(i) /
            horizontalDivisions;


        int y =
            static_cast<int>(
                mapY(value)
            );


        painter.drawLine(
            graphRect.left(),
            y,
            graphRect.right(),
            y
        );


        painter.setPen(
            palette().text().color()
        );


        painter.drawText(
                5,
                y - 10,
                leftMargin - 12,
                20,
            Qt::AlignRight |
            Qt::AlignVCenter,
            QString::number(
                value,
                'f',
                0
            ) + " mm"
        );


        painter.setPen(
            QPen(
                QColor(180, 180, 180),
                1,
                Qt::DashLine
            )
        );
    }


    // Eje derecho: corriente del AX020800, 0..3500 mA.
    if (true)
    {
        painter.setPen(palette().text().color());
        for (int i = 0; i <= 5; ++i)
        {
            const double ma = i * (CURRENT_MAX_MA / 5.0);
            const int y = static_cast<int>(mapCurrentY(ma));
            painter.drawText(graphRect.right() + 5, y - 10,
                             rightMargin - 10, 20,
                             Qt::AlignLeft | Qt::AlignVCenter,
                             QString::number(ma, 'f', 0) + " mA");
        }
    }

    /*
     * Línea objetivo.
     */

    /*
    * Ninguna curva puede dibujarse
    * fuera del área del gráfico.
    */
    painter.save();
    painter.setClipRect(graphRect); 
    // P95 original, sin filtro temporal.
    QPainterPath p95Path;
    bool p95Started = false;

    for (const Sample &sample : bodySamples)
    {
        if (sample.time_ms < visibleStart)
            continue;

        if (!sample.p95_valid)
        {
            p95Started = false;
            continue;
        }

        const QPointF point(
            mapX(sample.time_ms),
            mapY(sample.p95_mm)
        );

        if (!p95Started)
        {
            p95Path.moveTo(point);
            p95Started = true;
        }
        else
        {
            p95Path.lineTo(point);
        }
    }

    painter.setPen(QPen(QColor(220, 0, 220), 1.5));
    painter.drawPath(p95Path);

    QPainterPath targetPath;

    bool targetStarted =
        false;


    for (const Sample &sample : bodySamples)
    {
        if (sample.time_ms <
            visibleStart)
        {
            continue;
        }


        if (!sample.target_valid)
        {
            targetStarted = false;
            continue;
        }

        QPointF point(
            mapX(sample.time_ms),
            mapY(sample.target_mm)
        );


        if (!targetStarted)
        {
            targetPath.moveTo(point);
            targetStarted = true;
        }
        else
        {
            targetPath.lineTo(point);
        }
    }


    painter.setPen(
        QPen(
            QColor(220, 40, 40),
            2
        )
    );

    painter.drawPath(
        targetPath
    );


    /*
     * Línea encoder.
     */
    QPainterPath encoderPath;

    bool encoderStarted =
        false;


    for (const Sample &sample : bodySamples)
    {
        if (sample.time_ms <
            visibleStart)
        {
            continue;
        }


        if (!sample.encoder_valid)
        {
            encoderStarted = false;
            continue;
        }

        QPointF point(
            mapX(sample.time_ms),
            mapY(sample.encoder_mm)
        );


        if (!encoderStarted)
        {
            encoderPath.moveTo(point);
            encoderStarted = true;
        }
        else
        {
            encoderPath.lineTo(point);
        }
    }


    painter.setPen(
        QPen(
            QColor(30, 90, 220),
            2
        )
    );

    painter.drawPath(
        encoderPath
    );

    // Corrientes REALES del AX020800. Si no hay telemetría válida,
    // interrumpir la curva; no sustituir la medición por cero.
    if (true)
    {
        auto drawCurrent = [&](bool up, const QColor &color)
        {
            QPainterPath path;
            bool started = false;
            for (const Sample &sample : bodySamples)
            {
                if (sample.time_ms < visibleStart)
                    continue;
                if (!sample.current_valid)
                {
                    if (started)
                    {
                        painter.setPen(QPen(color, 2));
                        painter.drawPath(path);
                        path = QPainterPath();
                        started = false;
                    }
                    continue;
                }
                const double ma = up ? sample.current_up_ma : sample.current_down_ma;
                const QPointF point(mapX(sample.time_ms), mapCurrentY(ma));
                if (!started)
                {
                    path.moveTo(point);
                    started = true;
                }
                else
                    path.lineTo(point);
            }
            if (started)
            {
                painter.setPen(QPen(color, 2));
                painter.drawPath(path);
            }
        };
        drawCurrent(true, QColor(0, 155, 70));
        drawCurrent(false, QColor(230, 135, 20));
    }

    painter.restore();


    /*
     * Leyenda fuera del area de curvas.
     */
    painter.setFont(QWidget::font());

    const int legendY = graphRect.top() - 12;
    const int legendX = graphRect.left();

    painter.setPen(QColor(220, 0, 220));
    painter.drawText(legendX, legendY, "P95 original");

    painter.setPen(QColor(220, 40, 40));
    painter.drawText(legendX + 120, legendY, "Objetivo 3D");

    painter.setPen(QColor(30, 90, 220));
    painter.drawText(legendX + 240, legendY, "Encoder");

    painter.setPen(QColor(0, 155, 70));
    painter.drawText(legendX + 330, legendY, "SUBIR (mA)");

    painter.setPen(QColor(230, 135, 20));
    painter.drawText(legendX + 445, legendY, "BAJAR (mA)");

    /*
     * Escala temporal.
     */
    painter.setPen(
        palette().text().color()
    );


    painter.drawText(
        graphRect.left(),
        graphRect.bottom() + 5,
        100,
        25,
        Qt::AlignLeft |
        Qt::AlignVCenter,
        QString("-%1 s")
            .arg(
                visibleWindowSeconds,
                0,
                'f',
                0
            )
    );


    painter.drawText(
        graphRect.right() - 100,
        graphRect.bottom() + 5,
        100,
        25,
        Qt::AlignRight |
        Qt::AlignVCenter,
        "AHORA"
    );
}

void HeightTrendWidget::setAnticipationMode(bool enabled, bool realMode)
{
    if (anticipationMode == enabled &&
        anticipationRealMode == realMode)
        return;

    anticipationMode = enabled;
    anticipationRealMode = realMode;
    clearAnticipation();
}

void HeightTrendWidget::clearAnticipation()
{
    for (auto& history : anticipationSamples)
        history.clear();

    update();
}

void HeightTrendWidget::addAnticipationSample(
    const AnticipationSample &sample)
{
    if (sample.body < 0 || sample.body >= BODY_COUNT)
        return;

    auto& history = anticipationSamples[sample.body];

    if (!history.isEmpty() &&
        sample.time_ms <
            history.back().time_ms)
    {
        history.clear();
    }

    if (!history.isEmpty() &&
        sample.time_ms ==
            history.back().time_ms)
    {
        history.back() = sample;
    }
    else
    {
        history.push_back(sample);
    }

    const qint64 oldest =
        sample.time_ms - 1800000;

    while (!history.isEmpty() &&
           history.front().time_ms < oldest)
    {
        history.removeFirst();
    }

    if (selectedBody == sample.body)
        update();
}

void HeightTrendWidget::paintAnticipation(
    QPainter &painter)
{
    const auto& history = anticipationSamples[selectedBody];

    const QRect graph(
        85, 80,
        width() - (anticipationRealMode ? 170 : 110),
        height() - 185);

    if (graph.width() <= 0 ||
        graph.height() <= 0)
        return;

    painter.setPen(palette().text().color());

    painter.drawText(
        QRect(0, 0, width(), 24),
        Qt::AlignCenter,
        QString("ANTICIPACION 3D - CUERPO %1 (%2)")
            .arg(selectedBody + 1)
            .arg(anticipationRealMode ? "REAL" : "SVO2"));

    struct Curve
    {
        double AnticipationSample::*value;
        bool AnticipationSample::*valid;
        QColor color;
        const char *name;
        bool current = false;
    };

    const Curve curves[] = {
        {&AnticipationSample::p95_mm,
         &AnticipationSample::p95_valid,
         QColor(220, 0, 220), "P95 bruto"},

        {&AnticipationSample::vision_mm,
         &AnticipationSample::vision_valid,
         QColor(220, 40, 40), "Vision filtrada"},

        {&AnticipationSample::crop_mm,
         &AnticipationSample::crop_valid,
         QColor(0, 155, 70), "Cultivo en corte"},

        {&AnticipationSample::target_mm,
         &AnticipationSample::target_valid,
         QColor(0, 170, 200), "Objetivo V5"},

        {&AnticipationSample::encoder_mm,
         &AnticipationSample::encoder_valid,
         QColor(30, 90, 220), anticipationRealMode ? "Encoder fisico" : "Encoder virtual"},

        {&AnticipationSample::current_up_ma,
         &AnticipationSample::current_valid,
         QColor(0, 155, 70), "SUBIR (mA)", true},

        {&AnticipationSample::current_down_ma,
         &AnticipationSample::current_valid,
         QColor(230, 135, 20), "BAJAR (mA)", true}
    };

    int legendX = graph.left();
    int legendY = 40;

    for (const auto &curve : curves)
    {
        if (!anticipationCurveVisible[&curve - curves] ||
            (curve.current && !anticipationRealMode))
            continue;

        const QString name =
            QString::fromLatin1(curve.name);

        const int itemWidth =
            painter.fontMetrics().horizontalAdvance(name)
            + 35;

        if (legendX + itemWidth > graph.right())
        {
            legendX = graph.left();
            legendY += 20;
        }

        painter.setPen(QPen(curve.color, 2));
        painter.drawLine(
            legendX, legendY - 4,
            legendX + 16, legendY - 4);

        painter.drawText(
            legendX + 21, legendY, name);

        legendX += itemWidth;
    }

    painter.setPen(palette().text().color());
    painter.drawRect(graph);

    if (history.isEmpty())
    {
        painter.drawText(
            graph, Qt::AlignCenter,
            anticipationRealMode ? "Esperando datos reales" : "Esperando datos SVO2");
        return;
    }

    const auto &last = history.back();

    const qint64 now = last.time_ms;

    const double windowMs =
        visibleWindowSeconds * 1000.0;

    const double start = now - windowMs;

    double minValue = fixedMinMm;
    double maxValue = fixedMaxMm;

    if (autoScale)
    {
        minValue =
            std::numeric_limits<double>::max();

        maxValue =
            std::numeric_limits<double>::lowest();

        for (const auto &sample : history)
        {
            if (sample.time_ms < start)
                continue;

            for (const auto &curve : curves)
            {
                if (!anticipationCurveVisible[&curve - curves] ||
            (curve.current && !anticipationRealMode))
                    continue;

                if (curve.valid &&
                    !(sample.*(curve.valid)))
                    continue;

                if (curve.current)
                    continue;

                const double value =
                    sample.*(curve.value);

                minValue = std::min(minValue, value);
                maxValue = std::max(maxValue, value);
            }
        }

        if (minValue > maxValue)
        {
            minValue = fixedMinMm;
            maxValue = fixedMaxMm;
        }

        const double center =
            (minValue + maxValue) / 2.0;

        const double range =
            std::max(50.0, maxValue - minValue);

        minValue = std::max(
            0.0, center - range * 0.65);

        maxValue = center + range * 0.65;
    }

    const auto mapX = [&](qint64 time)
    {
        return graph.left() +
            (time - start) / windowMs *
            graph.width();
    };

    const auto mapY = [&](double value)
    {
        return graph.bottom() -
            (value - minValue) /
            (maxValue - minValue) *
            graph.height();
    };

    for (int i = 0; i <= 5; ++i)
    {
        const double value =
            minValue +
            (maxValue - minValue) * i / 5.0;

        const int y = static_cast<int>(mapY(value));

        painter.setPen(
            QPen(QColor(160, 160, 160),
                 1, Qt::DashLine));

        painter.drawLine(
            graph.left(), y,
            graph.right(), y);

        painter.setPen(palette().text().color());

        painter.drawText(
            QRect(0, y - 10, 78, 20),
            Qt::AlignRight | Qt::AlignVCenter,
            QString::number(value, 'f', 0) + " mm");
    }

    constexpr double CURRENT_MAX_MA = 3500.0;

    const auto mapCurrentY = [&](double ma)
    {
        const double value =
            std::max(0.0, std::min(CURRENT_MAX_MA, ma));

        return graph.bottom() -
            value / CURRENT_MAX_MA * graph.height();
    };

    if (anticipationRealMode &&
        (anticipationCurveVisible[5] ||
         anticipationCurveVisible[6]))
    {
        painter.setPen(palette().text().color());

        for (int i = 0; i <= 5; ++i)
        {
            const double ma =
                i * CURRENT_MAX_MA / 5.0;

            const int y =
                static_cast<int>(mapCurrentY(ma));

            painter.drawText(
                QRect(graph.right() + 5,
                      y - 10, 75, 20),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::number(ma, 'f', 0) + " mA");
        }
    }

    painter.save();
    painter.setClipRect(graph);

    for (const auto &curve : curves)
    {
        if (!anticipationCurveVisible[&curve - curves] ||
            (curve.current && !anticipationRealMode))
            continue;

        QPainterPath path;
        bool started = false;

        for (const auto &sample : history)
        {
            if (sample.time_ms < start)
                continue;

            if (curve.valid &&
                !(sample.*(curve.valid)))
            {
                started = false;
                continue;
            }

            const QPointF point(
                mapX(sample.time_ms),
                curve.current
                    ? mapCurrentY(sample.*(curve.value))
                    : mapY(sample.*(curve.value)));

            if (!started)
            {
                path.moveTo(point);
                started = true;
            }
            else
            {
                path.lineTo(point);
            }
        }

        painter.setPen(QPen(
            curve.color, 2,
            curve.current ? Qt::DashLine : Qt::SolidLine));

        painter.drawPath(path);
    }

    painter.restore();
    painter.setPen(palette().text().color());

    painter.drawText(
        graph.left(),
        graph.bottom() + 20,
        QString("-%1 s").arg(visibleWindowSeconds));

    painter.drawText(
        QRect(graph.right() - 100,
              graph.bottom() + 5, 100, 20),
        Qt::AlignRight,
        "AHORA");

    // Estadisticas de seguimiento de la ventana visible.
    int validCount = 0;
    int withinTolerance = 0;

    double sumAbsolute = 0.0;
    double sumSquared = 0.0;

    double maxPositive = 0.0;
    double maxNegative = 0.0;

    for (const auto &sample : history)
    {
        if (sample.time_ms < start ||
            !sample.crop_valid ||
            !sample.encoder_valid ||
            !std::isfinite(sample.error_mm))
        {
            continue;
        }

        const double error = sample.error_mm;

        ++validCount;

        sumAbsolute += std::abs(error);
        sumSquared += error * error;

        maxPositive = std::max(maxPositive, error);
        maxNegative = std::min(maxNegative, error);

        if (std::abs(error) <= 10.0)
            ++withinTolerance;
    }

    const auto formatMm = [](double value)
    {
        return QString::number(value, 'f', 1) + " mm";
    };

    const QString instant =
        last.crop_valid &&
        last.encoder_valid &&
        std::isfinite(last.error_mm)
        ? formatMm(last.error_mm)
        : QString("-- mm");

    const QString mae =
        validCount > 0
        ? formatMm(sumAbsolute / validCount)
        : QString("-- mm");

    const QString rms =
        validCount > 0
        ? formatMm(std::sqrt(sumSquared / validCount))
        : QString("-- mm");

    const QString positive =
        validCount > 0
        ? formatMm(maxPositive)
        : QString("-- mm");

    const QString negative =
        validCount > 0
        ? formatMm(maxNegative)
        : QString("-- mm");

    const QString tolerance =
        validCount > 0
        ? QString::number(
            100.0 * withinTolerance / validCount,
            'f', 1) + " %"
        : QString("-- %");

    const QString labels[] = {
        "Error instantaneo",
        "Error medio absoluto",
        "Error RMS",
        "Maximo positivo",
        "Maximo negativo",
        "Dentro de +/-10 mm"
    };

    const QString values[] = {
        instant,
        mae,
        rms,
        positive,
        negative,
        tolerance
    };

    const int panelTop = graph.bottom() + 30;
    const int cellWidth = graph.width() / 3;

    painter.save();

    const QFont normalFont = painter.font();

    QFont valueFont = normalFont;
    valueFont.setBold(true);

    for (int i = 0; i < 6; ++i)
    {
        const int column = i % 3;
        const int row = i / 3;

        const int x =
            graph.left() + column * cellWidth;

        const int y =
            panelTop + row * 40;

        painter.setFont(normalFont);
        painter.setPen(palette().text().color());

        painter.drawText(
            QRect(x, y, cellWidth, 18),
            Qt::AlignCenter,
            labels[i]);

        painter.setFont(valueFont);

        painter.drawText(
            QRect(x, y + 18, cellWidth, 20),
            Qt::AlignCenter,
            values[i]);
    }

    painter.restore();
}


void HeightTrendWidget::setAnticipationCurveVisible(
    int curve, bool visible)
{
    if (curve < 0 || curve >= 7)
        return;

    anticipationCurveVisible[curve] = visible;

    update();
}
