#include "FarmlandTileHelper.h"
#include "QGCMapUrlEngine.h"

#include <QtGui/QPainter>
#include <QtNetwork/QNetworkRequest>
#include <QtCore/qmath.h>
#include <cmath>
#include <algorithm>

static const QStringList _kProviderFallbackOrder = {
    QStringLiteral("Esri World Satellite"),
    QStringLiteral("Bing Satellite"),
    QStringLiteral("Street Map"),
};

FarmlandTileHelper::FarmlandTileHelper(QObject* parent)
    : QObject(parent)
    , _networkManager(this)
    , _activeDownloads(0)
    , _failedCount(0)
    , _providerIndex(0)
{
}

void FarmlandTileHelper::startDownload(const QGeoCoordinate& center, double radiusMeters)
{
    _center = center;
    _radiusMeters = radiusMeters;
    _completedTiles.clear();
    _activeDownloads = 0;
    _failedCount = 0;
    _zoomLevel = 18;
    _providerQueue = _kProviderFallbackOrder;
    _providerIndex = 0;

    _calculateTileBounds();

    // Validate bounds before downloading
    if (!std::isfinite(_topLeft.latitude()) || !std::isfinite(_topLeft.longitude()) ||
        !std::isfinite(_bottomRight.latitude()) || !std::isfinite(_bottomRight.longitude())) {
        emit downloadFailed(QStringLiteral("Invalid tile bounds"));
        return;
    }

    _startProviderDownload(_providerQueue[_providerIndex]);
}

void FarmlandTileHelper::_calculateTileBounds(void)
{
    QGeoCoordinate north = _center.atDistanceAndAzimuth(_radiusMeters, 0);
    QGeoCoordinate south = _center.atDistanceAndAzimuth(_radiusMeters, 180);
    QGeoCoordinate east  = _center.atDistanceAndAzimuth(_radiusMeters, 90);
    QGeoCoordinate west  = _center.atDistanceAndAzimuth(_radiusMeters, 270);

    double northLat = north.isValid() ? north.latitude() : _center.latitude() + 0.01;
    double southLat = south.isValid() ? south.latitude() : _center.latitude() - 0.01;
    double eastLon  = east.isValid()  ? east.longitude()  : _center.longitude() + 0.01;
    double westLon  = west.isValid()  ? west.longitude()  : _center.longitude() - 0.01;

    if (!std::isfinite(northLat)) northLat = _center.latitude() + 0.01;
    if (!std::isfinite(southLat)) southLat = _center.latitude() - 0.01;
    if (!std::isfinite(eastLon))  eastLon  = _center.longitude() + 0.01;
    if (!std::isfinite(westLon))  westLon  = _center.longitude() - 0.01;

    _topLeft = QGeoCoordinate(qMax(northLat, southLat), qMin(westLon, eastLon));
    _bottomRight = QGeoCoordinate(qMin(northLat, southLat), qMax(westLon, eastLon));
}

void FarmlandTileHelper::_startProviderDownload(const QString& mapType)
{
    _completedTiles.clear();
    _activeDownloads = 0;
    _failedCount = 0;

    double tileLon0 = _topLeft.longitude();
    double tileLat0 = _topLeft.latitude();
    double tileLon1 = _bottomRight.longitude();
    double tileLat1 = _bottomRight.latitude();

    if (!std::isfinite(tileLon0)) tileLon0 = _center.longitude() - 0.01;
    if (!std::isfinite(tileLat0)) tileLat0 = _center.latitude() + 0.01;
    if (!std::isfinite(tileLon1)) tileLon1 = _center.longitude() + 0.01;
    if (!std::isfinite(tileLat1)) tileLat1 = _center.latitude() - 0.01;

    _tilesX0 = UrlFactory::long2tileX(mapType, tileLon0, _zoomLevel);
    _tilesY0 = UrlFactory::lat2tileY(mapType, tileLat0, _zoomLevel);
    _tilesX1 = UrlFactory::long2tileX(mapType, tileLon1, _zoomLevel);
    _tilesY1 = UrlFactory::lat2tileY(mapType, tileLat1, _zoomLevel);

    // Update _topLeft/_bottomRight to match the actual tile grid extent
    double n = static_cast<double>(1 << _zoomLevel);
    double backLon0 = static_cast<double>(_tilesX0) / n * 360.0 - 180.0;
    double backLat0 = std::atan(std::sinh(M_PI - (static_cast<double>(_tilesY0) / n) * 2.0 * M_PI)) * 180.0 / M_PI;
    double backLon1 = static_cast<double>(_tilesX1 + 1) / n * 360.0 - 180.0;
    double backLat1 = std::atan(std::sinh(M_PI - (static_cast<double>(_tilesY1 + 1) / n) * 2.0 * M_PI)) * 180.0 / M_PI;
    if (std::isfinite(backLat0) && std::isfinite(backLon0) &&
        std::isfinite(backLat1) && std::isfinite(backLon1)) {
        _topLeft = QGeoCoordinate(backLat0, backLon0);
        _bottomRight = QGeoCoordinate(backLat1, backLon1);
    }

    for (int x = _tilesX0; x <= _tilesX1; x++) {
        for (int y = _tilesY0; y <= _tilesY1; y++) {
            QUrl url = UrlFactory::getTileURL(mapType, x, y, _zoomLevel);
            if (!url.isValid()) {
                _failedCount++;
                continue;
            }
            // Prefer HTTPS
            if (url.scheme() == QStringLiteral("http")) {
                url.setScheme(QStringLiteral("https"));
            }
            QNetworkRequest request(url);
            request.setRawHeader("User-Agent", "Mozilla/5.0 QGroundControl/4.5");
            request.setTransferTimeout(15000);
            QNetworkReply* reply = _networkManager.get(request);
            reply->setProperty("tileX", x);
            reply->setProperty("tileY", y);
            connect(reply, &QNetworkReply::finished, this, [this, reply]() {
                _tileDownloaded(reply);
            });
            _activeDownloads++;
        }
    }

    if (_activeDownloads == 0) {
        _onProviderDone(false);
    }
}

void FarmlandTileHelper::_tileDownloaded(QNetworkReply* reply)
{
    _activeDownloads--;

    int x = reply->property("tileX").toInt();
    int y = reply->property("tileY").toInt();

    if (reply->error() == QNetworkReply::NoError) {
        TileInfo info;
        info.x = x;
        info.y = y;
        info.data = reply->readAll();
        _completedTiles.append(info);
    } else {
        _failedCount++;
    }

    reply->deleteLater();
    _tryFinish();
}

void FarmlandTileHelper::_tryFinish(void)
{
    if (_activeDownloads > 0) {
        return;
    }

    if (_completedTiles.isEmpty()) {
        _onProviderDone(false);
        return;
    }

    int numXTiles = _tilesX1 - _tilesX0 + 1;
    int numYTiles = _tilesY1 - _tilesY0 + 1;

    QImage stitched(numXTiles * 256, numYTiles * 256, QImage::Format_RGB32);
    stitched.fill(Qt::black);
    QPainter painter(&stitched);

    for (const TileInfo& tile : _completedTiles) {
        int px = (tile.x - _tilesX0) * 256;
        int py = (tile.y - _tilesY0) * 256;
        QImage tileImg;
        if (tileImg.loadFromData(tile.data)) {
            painter.drawImage(px, py, tileImg);
        }
    }

    painter.end();

    TileResult result;
    result.image = stitched;
    result.topLeft = _topLeft;
    result.bottomRight = _bottomRight;
    result.zoomLevel = _zoomLevel;
    result.tilesX0 = _tilesX0;
    result.tilesY0 = _tilesY0;
    result.tilesX1 = _tilesX1;
    result.tilesY1 = _tilesY1;

    emit downloadFinished(result);
}

void FarmlandTileHelper::_onProviderDone(bool success)
{
    if (success) {
        return;
    }

    _providerIndex++;
    if (_providerIndex < _providerQueue.size()) {
        _startProviderDownload(_providerQueue[_providerIndex]);
    } else {
        emit downloadFailed(QStringLiteral("No tiles downloaded successfully"));
    }
}
