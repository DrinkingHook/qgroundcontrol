#pragma once

#include <QtCore/QObject>
#include <QtCore/QPointF>
#include <QtCore/QList>
#include <QtGui/QImage>

class FarmlandDetector : public QObject
{
    Q_OBJECT

public:
    explicit FarmlandDetector(QObject* parent = nullptr);

    struct DetectionResult {
        QList<QPointF>  imagePolygon;
        bool            success = false;
        QString         errorMsg;
    };

    DetectionResult detectFarmland(const QImage& satelliteImage);
    DetectionResult detectFarmland(const QImage& satelliteImage, const QList<QPointF>& priorPolygon);
};
