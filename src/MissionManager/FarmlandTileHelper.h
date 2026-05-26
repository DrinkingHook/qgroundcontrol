#pragma once

#include <QtCore/QObject>
#include <QtCore/QList>
#include <QtNetwork/QNetworkAccessManager>
#include <QtNetwork/QNetworkReply>
#include <QtGui/QImage>
#include <QtPositioning/QGeoCoordinate>

class FarmlandTileHelper : public QObject
{
    Q_OBJECT

public:
    FarmlandTileHelper(QObject* parent = nullptr);

    struct TileResult {
        QImage      image;
        QGeoCoordinate topLeft;
        QGeoCoordinate bottomRight;
        int         zoomLevel;
        int         tilesX0 = 0;
        int         tilesY0 = 0;
        int         tilesX1 = 0;
        int         tilesY1 = 0;
    };

    void startDownload(const QGeoCoordinate& center, double radiusMeters);

signals:
    void downloadFinished(const TileResult& result);
    void downloadFailed(const QString& error);

private slots:
    void _tileDownloaded(QNetworkReply* reply);
    void _tryFinish(void);

private:
    void _calculateTileBounds(void);
    void _startProviderDownload(const QString& mapType);
    void _onProviderDone(bool success);

    QNetworkAccessManager  _networkManager;
    QGeoCoordinate         _center;
    double                 _radiusMeters;
    int                    _zoomLevel;

    struct TileInfo {
        int         x;
        int         y;
        QByteArray  data;
    };

    QList<TileInfo> _completedTiles;
    int             _tilesX0;
    int             _tilesY0;
    int             _tilesX1;
    int             _tilesY1;
    QGeoCoordinate  _topLeft;
    QGeoCoordinate  _bottomRight;
    int             _activeDownloads;
    int             _failedCount;

    QStringList     _providerQueue;
    int             _providerIndex;
};
