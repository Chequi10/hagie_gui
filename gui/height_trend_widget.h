#pragma once

#include <QWidget>
#include <QVector>
#include <QElapsedTimer>
#include <QStringList>

class QPainter;

class HeightTrendWidget : public QWidget
{
    Q_OBJECT

public:
    explicit HeightTrendWidget(QWidget *parent = nullptr);

    void addSample(
        int body,
        double target_mm,
        double encoder_mm,
        double current_up_ma = 0.0,
        double current_down_ma = 0.0,
        bool current_valid = false,
        bool target_valid = true,
        bool encoder_valid = true,
        double p95_mm = 0.0,
        bool p95_valid = false
    );

    struct AnticipationSample
    {
        int body = 5;

        qint64 time_ms = 0;

        double p95_mm = 0.0;
        double vision_mm = 0.0;
        double crop_mm = 0.0;
        double target_mm = 0.0;
        double encoder_mm = 0.0;
        double error_mm = 0.0;

        bool p95_valid = false;
        bool crop_valid = false;
        bool target_valid = false;

        bool vision_valid = true;
        bool encoder_valid = true;

        double current_up_ma = 0.0;
        double current_down_ma = 0.0;

        bool current_valid = false;

        double tassel_mm = 0.0;
        bool tassel_valid = false;
    };

    void addAnticipationSample(
        const AnticipationSample &sample);

    void clearAnticipation();

    void setAnticipationMode(bool enabled, bool realMode = false);

    void setAnticipationCurveVisible(
        int curve, bool visible);

    void setSelectedBody(
        int body
    );

    void setVisibleWindowSeconds(
        double seconds
    );

    void setAutoScale(
        bool enabled
    );

    void setFixedRange(
        double min_mm,
        double max_mm
    );

signals:
    void trackingStatisticsChanged(const QStringList &values);

protected:
    void paintEvent(
        QPaintEvent *event
    ) override;

private:
    struct Sample
    {
        qint64 time_ms;
        double target_mm;
        double encoder_mm;
        double current_up_ma;
        double current_down_ma;
        bool current_valid;
        bool target_valid;
        bool encoder_valid;
        double p95_mm;
        bool p95_valid;
    };

    // HAGIE_AX020800_TREND_V1: OUT1/OUT2 solo para cuerpo 1.
    static constexpr int BODY_COUNT = 6;

    QVector<Sample> samples[BODY_COUNT];

    QVector<AnticipationSample>
        anticipationSamples[BODY_COUNT];

    bool anticipationMode = false;
    bool anticipationRealMode = false;

    bool anticipationCurveVisible[8] = {
        true, true, true, true, true, true, true, true
    };

    void paintAnticipation(QPainter &painter);
    void publishTrackingStatistics(const QStringList &values);
    QStringList lastTrackingStatistics;

    int selectedBody = 0;

    QElapsedTimer timer;

    double visibleWindowSeconds = 15.0;

    static constexpr double MAX_HISTORY_SECONDS =
        1800.0; // 30 minutos

    bool autoScale = false;

    double fixedMinMm = 50.0;
    double fixedMaxMm = 700.0;
};