#include "FarmlandDetector.h"

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-enum-enum-conversion"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/imgcodecs.hpp>
#pragma GCC diagnostic pop

FarmlandDetector::FarmlandDetector(QObject* parent)
    : QObject(parent)
{
}

static bool _touchesBoundary(const std::vector<cv::Point>& contour, const cv::Size& imgSize, int margin)
{
    for (const auto& pt : contour) {
        if (pt.x <= margin || pt.y <= margin ||
            pt.x >= imgSize.width - margin || pt.y >= imgSize.height - margin) {
            return true;
        }
    }
    return false;
}

static double _imageAreaFraction(const std::vector<cv::Point>& contour, double imageArea)
{
    return cv::contourArea(contour) / imageArea;
}

static bool _selectBestContour(std::vector<std::vector<cv::Point>>& contours, const cv::Size& imgSize,
                                std::vector<cv::Point>& outContour, double minAreaFraction)
{
    double imageArea = static_cast<double>(imgSize.width) * imgSize.height;

    std::vector<std::vector<cv::Point>> candidates;
    for (const auto& c : contours) {
        if (_imageAreaFraction(c, imageArea) < minAreaFraction) continue;
        if (_touchesBoundary(c, imgSize, 3)) continue;
        candidates.push_back(c);
    }

    if (candidates.empty()) {
        for (const auto& c : contours) {
            if (_imageAreaFraction(c, imageArea) < minAreaFraction) continue;
            candidates.push_back(c);
        }
    }

    if (candidates.empty()) return false;

    cv::Point center(imgSize.width / 2, imgSize.height / 2);
    std::sort(candidates.begin(), candidates.end(),
        [&](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
            double areaA = cv::contourArea(a);
            double areaB = cv::contourArea(b);

            if (areaA > areaB * 2.0) return true;
            if (areaB > areaA * 2.0) return false;

            cv::Moments mA = cv::moments(a);
            cv::Moments mB = cv::moments(b);
            cv::Point cA(static_cast<int>(mA.m10 / mA.m00), static_cast<int>(mA.m01 / mA.m00));
            cv::Point cB(static_cast<int>(mB.m10 / mB.m00), static_cast<int>(mB.m01 / mB.m00));
            return cv::norm(cA - center) < cv::norm(cB - center);
        });

    outContour = candidates.front();
    return true;
}

static bool _touchesPolyBorder(const std::vector<cv::Point>& contour,
                                const std::vector<cv::Point>& polyBorder, double maxDist)
{
    for (const auto& pt : contour) {
        double d = cv::pointPolygonTest(polyBorder, pt, true);
        if (std::abs(d) < maxDist) return true;
    }
    return false;
}

// --- LAB k-means clustering: segments the field by color homogeneity ---
static bool _kmeansField(const cv::Mat& rgb, const std::vector<cv::Point>& priorPolygon,
                          std::vector<cv::Point>& outContour)
{
    cv::Size imgSize = rgb.size();
    qDebug() << "KMeans: image" << imgSize.width << "x" << imgSize.height;

    // Dilate polygon mask slightly so edge pixels are included
    cv::Mat mask = cv::Mat::zeros(imgSize, CV_8UC1);
    std::vector<std::vector<cv::Point>> fillVec = {priorPolygon};
    cv::fillPoly(mask, fillVec, cv::Scalar(255));
    cv::dilate(mask, mask, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3)));

    // Convert to float LAB
    cv::Mat lab;
    cv::cvtColor(rgb, lab, cv::COLOR_RGB2Lab);
    lab.convertTo(lab, CV_32FC3);

    // Collect pixel samples within mask
    std::vector<cv::Vec3f> pixelData;
    pixelData.reserve(cv::countNonZero(mask));
    for (int y = 0; y < imgSize.height; y++) {
        for (int x = 0; x < imgSize.width; x++) {
            if (mask.at<uchar>(y, x)) {
                pixelData.push_back(lab.at<cv::Vec3f>(y, x));
            }
        }
    }

    if (static_cast<int>(pixelData.size()) < 200) {
        qDebug() << "KMeans: too few pixels" << pixelData.size();
        return false;
    }

    cv::Mat samples(static_cast<int>(pixelData.size()), 3, CV_32F, pixelData.data());

    // K-means with k=2, try 3 times with different initializations
    cv::Mat labels, centers;
    double compactness = cv::kmeans(samples, 2, labels,
        cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.5),
        3, cv::KMEANS_PP_CENTERS, centers);

    qDebug() << "KMeans: compactness" << compactness;

    // Create per-cluster masks in image space
    cv::Mat clusterMask[2];
    clusterMask[0] = cv::Mat::zeros(imgSize, CV_8UC1);
    clusterMask[1] = cv::Mat::zeros(imgSize, CV_8UC1);

    int idx = 0;
    for (int y = 0; y < imgSize.height; y++) {
        for (int x = 0; x < imgSize.width; x++) {
            if (mask.at<uchar>(y, x)) {
                int c = labels.at<int>(idx++);
                clusterMask[c].at<uchar>(y, x) = 255;
            }
        }
    }

    double area0 = cv::countNonZero(clusterMask[0]);
    double area1 = cv::countNonZero(clusterMask[1]);
    qDebug() << "KMeans: cluster areas" << area0 << area1;

    // Determine which cluster contains the polygon centroid
    cv::Moments M = cv::moments(priorPolygon);
    cv::Point centroid(static_cast<int>(M.m10 / M.m00), static_cast<int>(M.m01 / M.m00));

    int primaryCluster = -1;
    for (int ci = 0; ci < 2; ci++) {
        if (centroid.inside(cv::Rect(0, 0, imgSize.width, imgSize.height)) &&
            clusterMask[ci].at<uchar>(centroid) > 0) {
            primaryCluster = ci;
            break;
        }
    }

    if (primaryCluster < 0) {
        // If centroid not found in either cluster, pick the larger one
        primaryCluster = (area0 > area1) ? 0 : 1;
    }

    // The other cluster = "background within polygon"
    int otherCluster = 1 - primaryCluster;

    // Clean up the primary cluster
    cv::Mat kernel5 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(clusterMask[primaryCluster], clusterMask[primaryCluster], cv::MORPH_OPEN, kernel5);
    cv::morphologyEx(clusterMask[primaryCluster], clusterMask[primaryCluster], cv::MORPH_CLOSE, kernel5);

    // Find contours of the primary cluster
    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(clusterMask[primaryCluster], contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    qDebug() << "KMeans:" << contours.size() << "contours from primary cluster";

    if (contours.empty()) return false;

    // Select the contour that:
    // 1. Contains the centroid, OR
    // 2. Is largest and doesn't closely follow the polygon boundary
    std::vector<cv::Point> bestContour;
    double bestArea = 0;

    for (const auto& c : contours) {
        double a = cv::contourArea(c);
        int containsCenter = cv::pointPolygonTest(c, centroid, false);
        bool touchesPoly = _touchesPolyBorder(c, priorPolygon, 5.0);

        qDebug() << "KMeans: contour area" << a << "containsCenter" << containsCenter << "touchesPoly" << touchesPoly;

        if (containsCenter >= 0) {
            if (!touchesPoly) {
                bestContour = c;
                bestArea = a;
                break;
            }
            if (a > bestArea) {
                bestContour = c;
                bestArea = a;
            }
        }
    }

    if (bestContour.empty()) {
        bestContour = contours[0];
        bestArea = cv::contourArea(contours[0]);
    }

    double polyArea = cv::contourArea(priorPolygon);
    qDebug() << "KMeans: best contour area" << bestArea << "poly area" << polyArea;

    if (bestArea < polyArea * 0.05) {
        qDebug() << "KMeans: contour too small";
        return false;
    }

    // Erode the contour slightly so it doesn't perfectly match the polygon boundary
    cv::Mat erosionMask = cv::Mat::zeros(imgSize, CV_8UC1);
    std::vector<std::vector<cv::Point>> bestVec = {bestContour};
    cv::drawContours(erosionMask, bestVec, 0, cv::Scalar(255), cv::FILLED);

    cv::Mat kernel3 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
    cv::erode(erosionMask, erosionMask, kernel3);

    // If after erosion it's still too similar to polygon, try the OTHER cluster
    bool stillFollowsPoly = false;
    {
        std::vector<std::vector<cv::Point>> erodedContours;
        cv::findContours(erosionMask, erodedContours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
        if (!erodedContours.empty()) {
            for (const auto& ec : erodedContours) {
                if (_touchesPolyBorder(ec, priorPolygon, 3.0)) {
                    stillFollowsPoly = true;
                    break;
                }
            }
        }
    }

    if (stillFollowsPoly) {
        qDebug() << "KMeans: still follows polygon boundary, trying other cluster";
        // Try the other cluster
        cv::morphologyEx(clusterMask[otherCluster], clusterMask[otherCluster], cv::MORPH_OPEN, kernel5);
        cv::morphologyEx(clusterMask[otherCluster], clusterMask[otherCluster], cv::MORPH_CLOSE, kernel5);

        std::vector<std::vector<cv::Point>> otherContours;
        cv::findContours(clusterMask[otherCluster], otherContours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (const auto& oc : otherContours) {
            double a = cv::contourArea(oc);
            int containsCenter = cv::pointPolygonTest(oc, centroid, false);
            bool touchesPoly = _touchesPolyBorder(oc, priorPolygon, 5.0);

            if (containsCenter >= 0 && !touchesPoly && a > bestArea) {
                bestContour = oc;
                bestArea = a;
                break;
            }
        }
    }

    if (bestContour.empty() || bestArea < polyArea * 0.05) {
        qDebug() << "KMeans: no valid contour found";
        return false;
    }

    outContour = bestContour;
    return true;
}

// --- Adaptive edge detection within the user's polygon ---
static bool _edgeDetectWithinPoly(const cv::Mat& rgb, const std::vector<cv::Point>& priorPolygon,
                                   std::vector<cv::Point>& outContour)
{
    cv::Size imgSize = rgb.size();

    // Dilate mask so the polygon boundary itself isn't detected as an edge
    cv::Mat polyMask = cv::Mat::zeros(imgSize, CV_8UC1);
    std::vector<std::vector<cv::Point>> fillVec = {priorPolygon};
    cv::fillPoly(polyMask, fillVec, cv::Scalar(255));

    cv::Mat insideMask;
    cv::erode(polyMask, insideMask,
              cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5)));

    // Also create a narrow band just inside the polygon boundary
    cv::Mat boundaryBand;
    cv::dilate(polyMask, boundaryBand,
               cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5)));
    cv::subtract(boundaryBand, insideMask, boundaryBand);

    cv::Mat gray;
    cv::cvtColor(rgb, gray, cv::COLOR_RGB2GRAY);

    // Try multiple Canny threshold pairs
    struct { int low; int high; } thresholds[] = {
        {10, 40}, {20, 60}, {30, 80}, {40, 120}, {50, 150}
    };

    std::vector<cv::Point> bestEdgeContour;
    double bestScore = 0;

    for (const auto& th : thresholds) {
        cv::Mat edges;
        cv::Canny(gray, edges, th.low, th.high);

        // Only keep edges inside the polygon (excluding boundary band)
        cv::Mat edgesInside;
        edges.copyTo(edgesInside, insideMask);

        // Check if there are meaningful edges (not just following polygon boundary)
        cv::Mat edgesOnBoundary;
        edges.copyTo(edgesOnBoundary, boundaryBand);
        double boundaryEdgeRatio = cv::countNonZero(edgesOnBoundary) /
            std::max(1.0, static_cast<double>(cv::countNonZero(edgesInside)));

        if (boundaryEdgeRatio > 0.5) {
            // Most edges are on the polygon boundary — skip this threshold
            continue;
        }

        // Connect nearby edges
        cv::Mat kernel3 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(3, 3));
        cv::morphologyEx(edgesInside, edgesInside, cv::MORPH_CLOSE, kernel3);
        cv::dilate(edgesInside, edgesInside, kernel3);

        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hier;
        cv::findContours(edgesInside, contours, hier, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        for (const auto& c : contours) {
            double a = cv::contourArea(c);
            // Penalize contours that touch the polygon boundary band
            bool touchesBand = false;
            for (const auto& pt : c) {
                if (boundaryBand.at<uchar>(pt) > 0) {
                    touchesBand = true;
                    break;
                }
            }

            double penalty = touchesBand ? 0.3 : 1.0;
            double score = a * penalty;
            // Favor more compact shapes
            double perimeter = cv::arcLength(c, true);
            if (perimeter > 0) {
                double circularity = 4 * M_PI * a / (perimeter * perimeter);
                score *= (1.0 + circularity);
            }

            if (score > bestScore && a > cv::contourArea(priorPolygon) * 0.05) {
                bestScore = score;
                bestEdgeContour = c;
            }
        }
    }

    if (bestEdgeContour.empty()) return false;

    // Fill the contour and find its outer boundary
    cv::Mat filled = cv::Mat::zeros(imgSize, CV_8UC1);
    std::vector<std::vector<cv::Point>> bestVec = {bestEdgeContour};
    cv::drawContours(filled, bestVec, -1, cv::Scalar(255), cv::FILLED);

    cv::Mat kernel5 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(filled, filled, cv::MORPH_CLOSE, kernel5);

    std::vector<std::vector<cv::Point>> filledContours;
    cv::findContours(filled, filledContours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    for (const auto& fc : filledContours) {
        if (cv::contourArea(fc) > cv::contourArea(priorPolygon) * 0.05) {
            outContour = fc;
            return true;
        }
    }

    return false;
}

// --- Flood fill from polygon centroid ---
static bool _floodFillField(const cv::Mat& gray, const cv::Size& imgSize,
                             std::vector<cv::Point>& outContour)
{
    cv::Point center(imgSize.width / 2, imgSize.height / 2);

    int tolerances[] = {10, 15, 20, 25, 30, 40};

    for (int tol : tolerances) {
        cv::Mat mask = cv::Mat::zeros(imgSize.height + 2, imgSize.width + 2, CV_8UC1);
        cv::floodFill(gray, mask, center, cv::Scalar(255), nullptr,
                      cv::Scalar(tol, tol, tol),
                      cv::Scalar(tol, tol, tol),
                      cv::FLOODFILL_MASK_ONLY);

        cv::Mat region = mask(cv::Rect(1, 1, imgSize.width, imgSize.height));

        double filledPixels = cv::countNonZero(region);
        double totalPixels = static_cast<double>(imgSize.width) * imgSize.height;
        double fillRatio = filledPixels / totalPixels;

        if (fillRatio < 0.05) continue;
        if (fillRatio > 0.95) continue;

        cv::Mat kernel5 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(region, region, cv::MORPH_OPEN, kernel5);
        cv::morphologyEx(region, region, cv::MORPH_CLOSE, kernel5);

        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(region, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (!contours.empty()) {
            auto largest = std::max_element(contours.begin(), contours.end(),
                [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
                    return cv::contourArea(a) < cv::contourArea(b);
                });

            if (!_touchesBoundary(*largest, imgSize, 3) &&
                _imageAreaFraction(*largest, totalPixels) > 0.01) {
                outContour = *largest;
                return true;
            }
        }
    }

    return false;
}

// --- GrabCut segmentation using user's polygon as prior ---
static bool _grabCutField(const cv::Mat& rgb, const std::vector<cv::Point>& priorPolygon,
                           std::vector<cv::Point>& outContour)
{
    cv::Size imgSize = rgb.size();
    qDebug() << "GrabCut: image" << imgSize.width << "x" << imgSize.height;

    std::vector<cv::Point> clippedPrior = priorPolygon;
    for (auto& pt : clippedPrior) {
        pt.x = std::clamp(pt.x, 0, imgSize.width - 1);
        pt.y = std::clamp(pt.y, 0, imgSize.height - 1);
    }

    cv::Rect polyRect = cv::boundingRect(clippedPrior);
    double polyArea = static_cast<double>(polyRect.width) * polyRect.height;
    double imageArea = static_cast<double>(imgSize.width) * imgSize.height;

    if (polyArea < imageArea * 0.01 || polyArea > imageArea * 0.99) {
        qDebug() << "GrabCut: skipping — polygon area ratio" << (polyArea / imageArea);
        return false;
    }

    cv::Mat mask = cv::Mat::zeros(imgSize, CV_8UC1);
    mask.setTo(cv::GC_BGD);

    std::vector<std::vector<cv::Point>> fillPolys = {clippedPrior};
    cv::fillPoly(mask, fillPolys, cv::Scalar(cv::GC_PR_FGD));

    int insetX = std::max(1, polyRect.width / 8);
    int insetY = std::max(1, polyRect.height / 8);
    cv::Rect innerRect(polyRect.x + insetX, polyRect.y + insetY,
                       polyRect.width - 2 * insetX, polyRect.height - 2 * insetY);
    innerRect = innerRect & cv::Rect(0, 0, imgSize.width, imgSize.height);
    if (innerRect.area() > 100) {
        mask(innerRect).setTo(cv::GC_FGD);
    }

    cv::Mat bgModel, fgModel;
    try {
        cv::grabCut(rgb, mask, cv::Rect(), bgModel, fgModel, 12, cv::GC_INIT_WITH_MASK);
    } catch (const cv::Exception& e) {
        qDebug() << "GrabCut: exception" << e.what();
        return false;
    }

    cv::Mat fgMask = (mask == cv::GC_FGD) | (mask == cv::GC_PR_FGD);

    double fgRatio = cv::countNonZero(fgMask) / imageArea;
    qDebug() << "GrabCut: foreground ratio" << fgRatio;

    if (fgRatio < 0.005 || fgRatio > 0.98) {
        qDebug() << "GrabCut: foreground ratio out of range";
        return false;
    }

    cv::Mat kernel5 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(fgMask, fgMask, cv::MORPH_OPEN, kernel5);
    cv::morphologyEx(fgMask, fgMask, cv::MORPH_CLOSE, kernel5);

    // Fill holes
    std::vector<std::vector<cv::Point>> holeContours;
    std::vector<cv::Vec4i> hierarchy;
    cv::findContours(fgMask, holeContours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);
    for (size_t i = 0; i < holeContours.size(); i++) {
        if (hierarchy[i][3] >= 0) {
            cv::drawContours(fgMask, holeContours, static_cast<int>(i), cv::Scalar(255), cv::FILLED);
        }
    }

    std::vector<std::vector<cv::Point>> contours;
    std::vector<cv::Vec4i> hierarchy2;
    cv::findContours(fgMask, contours, hierarchy2, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    qDebug() << "GrabCut:" << contours.size() << "outer contours found";
    bool ok = _selectBestContour(contours, imgSize, outContour, 0.02);
    if (ok) {
        qDebug() << "GrabCut: selected contour area" << cv::contourArea(outContour);
    }
    return ok;
}

FarmlandDetector::DetectionResult FarmlandDetector::detectFarmland(const QImage& satelliteImage, const QList<QPointF>& priorPolygon)
{
    DetectionResult result;

    if (satelliteImage.isNull()) {
        result.errorMsg = QStringLiteral("Input image is null");
        return result;
    }

    if (priorPolygon.size() < 3) {
        return detectFarmland(satelliteImage);
    }

    QImage img = satelliteImage.convertToFormat(QImage::Format_RGB888);
    cv::Mat mat(img.height(), img.width(), CV_8UC3, img.bits(), img.bytesPerLine());
    if (mat.empty()) {
        result.errorMsg = QStringLiteral("Failed to convert image");
        return result;
    }

    cv::Size imgSize = mat.size();
    std::vector<cv::Point> priorCV;
    for (const auto& pt : priorPolygon) {
        priorCV.push_back(cv::Point(
            static_cast<int>(std::round(pt.x())),
            static_cast<int>(std::round(pt.y()))));
    }

    std::vector<cv::Point> bestContour;

    // --- Method 1: LAB k-means clustering (finds field by color homogeneity) ---
    qDebug() << "=== Trying KMeans ===";
    if (_kmeansField(mat, priorCV, bestContour)) {
        qDebug() << "KMeans: success, contour area" << cv::contourArea(bestContour);
        goto found;
    }

    // --- Method 2: Adaptive edge detection within polygon ---
    qDebug() << "=== Trying edge detection ===";
    if (_edgeDetectWithinPoly(mat, priorCV, bestContour)) {
        qDebug() << "Edge: success, contour area" << cv::contourArea(bestContour);
        goto found;
    }

    // --- Method 3: GrabCut ---
    qDebug() << "=== Trying GrabCut ===";
    if (_grabCutField(mat, priorCV, bestContour)) {
        qDebug() << "GrabCut: success, contour area" << cv::contourArea(bestContour);
        goto found;
    }

    // --- Method 4: Flood fill ---
    {
        qDebug() << "=== Trying flood fill ===";
        cv::Mat gray;
        cv::cvtColor(mat, gray, cv::COLOR_RGB2GRAY);
        cv::GaussianBlur(gray, gray, cv::Size(5, 5), 0);

        if (_floodFillField(gray, imgSize, bestContour)) {
            goto found;
        }
    }

    // --- Method 5: HSV vegetation segmentation ---
    {
        qDebug() << "=== Trying HSV ===";
        cv::Mat hsv;
        cv::cvtColor(mat, hsv, cv::COLOR_RGB2HSV);

        cv::Mat greenMask;
        cv::inRange(hsv, cv::Scalar(25, 20, 20), cv::Scalar(85, 255, 255), greenMask);

        cv::Mat yellowMask;
        cv::inRange(hsv, cv::Scalar(10, 20, 20), cv::Scalar(30, 200, 200), yellowMask);

        cv::Mat vegMask;
        cv::bitwise_or(greenMask, yellowMask, vegMask);

        cv::Mat kernel7 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
        cv::morphologyEx(vegMask, vegMask, cv::MORPH_CLOSE, kernel7);
        cv::morphologyEx(vegMask, vegMask, cv::MORPH_OPEN, kernel7);

        cv::erode(vegMask, vegMask, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5)));
        cv::dilate(vegMask, vegMask, kernel7);

        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(vegMask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (_selectBestContour(contours, imgSize, bestContour, 0.02)) {
            goto found;
        }
    }

    // --- Method 6: Full-image edge detection ---
    {
        qDebug() << "=== Trying full edge ===";
        cv::Mat gray;
        cv::cvtColor(mat, gray, cv::COLOR_RGB2GRAY);

        cv::Mat edges;
        cv::Canny(gray, edges, 30, 100);

        cv::Mat kernel5 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel5);
        cv::dilate(edges, edges, kernel5);

        std::vector<std::vector<cv::Point>> fillContours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(edges, fillContours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        std::sort(fillContours.begin(), fillContours.end(),
            [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
                return cv::contourArea(a) > cv::contourArea(b);
            });

        cv::Mat filled = cv::Mat::zeros(imgSize, CV_8UC1);
        int n = std::min(5, static_cast<int>(fillContours.size()));
        for (int i = 0; i < n; i++) {
            cv::drawContours(filled, fillContours, i, cv::Scalar(255), cv::FILLED);
        }

        cv::morphologyEx(filled, filled, cv::MORPH_OPEN, kernel5);
        cv::morphologyEx(filled, filled, cv::MORPH_CLOSE, kernel5);

        std::vector<std::vector<cv::Point>> edgeContours;
        cv::findContours(filled, edgeContours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (_selectBestContour(edgeContours, imgSize, bestContour, 0.02)) {
            goto found;
        }
    }

    // --- Final fallback: no-prior detection ---
    qDebug() << "=== Falling back to no-prior ===";
    return detectFarmland(satelliteImage);

found:
    double imageArea = static_cast<double>(imgSize.width) * imgSize.height;
    double contourArea = cv::contourArea(bestContour);
    if (contourArea < imageArea * 0.005) {
        result.errorMsg = QStringLiteral("Detected region too small (%1 of %2)").arg(contourArea).arg(imageArea);
        return result;
    }

    double epsilon = cv::arcLength(bestContour, true) * 0.012;
    std::vector<cv::Point> approx;
    cv::approxPolyDP(bestContour, approx, epsilon, true);

    if (approx.size() < 3) {
        result.errorMsg = QStringLiteral("Simplified polygon has fewer than 3 vertices");
        return result;
    }

    for (const auto& pt : approx) {
        result.imagePolygon.append(QPointF(static_cast<double>(pt.x), static_cast<double>(pt.y)));
    }

    result.success = true;
    return result;
}

FarmlandDetector::DetectionResult FarmlandDetector::detectFarmland(const QImage& satelliteImage)
{
    DetectionResult result;

    if (satelliteImage.isNull()) {
        result.errorMsg = QStringLiteral("Input image is null");
        return result;
    }

    QImage img = satelliteImage.convertToFormat(QImage::Format_RGB888);
    cv::Mat mat(img.height(), img.width(), CV_8UC3, img.bits(), img.bytesPerLine());
    if (mat.empty()) {
        result.errorMsg = QStringLiteral("Failed to convert image");
        return result;
    }

    cv::Size imgSize = mat.size();
    double imageArea = static_cast<double>(imgSize.width) * imgSize.height;
    std::vector<cv::Point> bestContour;

    // --- Method 1: Flood fill on smoothed grayscale ---
    {
        cv::Mat gray;
        cv::cvtColor(mat, gray, cv::COLOR_RGB2GRAY);

        cv::Mat smoothed;
        cv::GaussianBlur(gray, smoothed, cv::Size(5, 5), 0);

        if (_floodFillField(smoothed, imgSize, bestContour)) {
            goto found;
        }
    }

    // --- Method 2: Flood fill on HSV Value channel ---
    {
        cv::Mat hsv;
        cv::cvtColor(mat, hsv, cv::COLOR_RGB2HSV);
        std::vector<cv::Mat> channels;
        cv::split(hsv, channels);

        cv::Mat smoothed;
        cv::GaussianBlur(channels[2], smoothed, cv::Size(5, 5), 0);

        if (_floodFillField(smoothed, imgSize, bestContour)) {
            goto found;
        }
    }

    // --- Method 3: Flood fill on Hue channel ---
    {
        cv::Mat hsv;
        cv::cvtColor(mat, hsv, cv::COLOR_RGB2HSV);
        std::vector<cv::Mat> channels;
        cv::split(hsv, channels);

        cv::Mat smoothed;
        cv::GaussianBlur(channels[0], smoothed, cv::Size(5, 5), 0);

        if (_floodFillField(smoothed, imgSize, bestContour)) {
            goto found;
        }
    }

    // --- Method 4: HSV vegetation segmentation ---
    {
        cv::Mat hsv;
        cv::cvtColor(mat, hsv, cv::COLOR_RGB2HSV);

        cv::Mat greenMask;
        cv::inRange(hsv, cv::Scalar(25, 20, 20), cv::Scalar(85, 255, 255), greenMask);

        cv::Mat yellowMask;
        cv::inRange(hsv, cv::Scalar(10, 20, 20), cv::Scalar(30, 200, 200), yellowMask);

        cv::Mat vegMask;
        cv::bitwise_or(greenMask, yellowMask, vegMask);

        cv::Mat kernel7 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(7, 7));
        cv::morphologyEx(vegMask, vegMask, cv::MORPH_CLOSE, kernel7);
        cv::morphologyEx(vegMask, vegMask, cv::MORPH_OPEN, kernel7);

        cv::erode(vegMask, vegMask, cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5)));
        cv::dilate(vegMask, vegMask, kernel7);

        std::vector<std::vector<cv::Point>> contours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(vegMask, contours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (_selectBestContour(contours, imgSize, bestContour, 0.02)) {
            goto found;
        }
    }

    // --- Method 5: Edge detection ---
    {
        cv::Mat gray;
        cv::cvtColor(mat, gray, cv::COLOR_RGB2GRAY);

        cv::Mat edges;
        cv::Canny(gray, edges, 30, 100);

        cv::Mat kernel5 = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
        cv::morphologyEx(edges, edges, cv::MORPH_CLOSE, kernel5);
        cv::dilate(edges, edges, kernel5);

        std::vector<std::vector<cv::Point>> fillContours;
        std::vector<cv::Vec4i> hierarchy;
        cv::findContours(edges, fillContours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        std::sort(fillContours.begin(), fillContours.end(),
            [](const std::vector<cv::Point>& a, const std::vector<cv::Point>& b) {
                return cv::contourArea(a) > cv::contourArea(b);
            });

        cv::Mat filled = cv::Mat::zeros(imgSize, CV_8UC1);
        int n = std::min(5, static_cast<int>(fillContours.size()));
        for (int i = 0; i < n; i++) {
            cv::drawContours(filled, fillContours, i, cv::Scalar(255), cv::FILLED);
        }

        cv::morphologyEx(filled, filled, cv::MORPH_OPEN, kernel5);
        cv::morphologyEx(filled, filled, cv::MORPH_CLOSE, kernel5);

        std::vector<std::vector<cv::Point>> edgeContours;
        cv::findContours(filled, edgeContours, hierarchy, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        if (_selectBestContour(edgeContours, imgSize, bestContour, 0.02)) {
            goto found;
        }
    }

    result.errorMsg = QStringLiteral("No suitable field boundary found");
    return result;

found:
    double contourArea = cv::contourArea(bestContour);
    if (contourArea < imageArea * 0.005) {
        result.errorMsg = QStringLiteral("Detected region too small (%1 of %2)").arg(contourArea).arg(imageArea);
        return result;
    }

    double epsilon = cv::arcLength(bestContour, true) * 0.012;
    std::vector<cv::Point> approx;
    cv::approxPolyDP(bestContour, approx, epsilon, true);

    if (approx.size() < 3) {
        result.errorMsg = QStringLiteral("Simplified polygon has fewer than 3 vertices");
        return result;
    }

    for (const auto& pt : approx) {
        result.imagePolygon.append(QPointF(static_cast<double>(pt.x), static_cast<double>(pt.y)));
    }

    result.success = true;
    return result;
}
