#include <bitset>
// This file is part of OpenCV project.
// It is subject to the license terms in the LICENSE file found in the top-level directory
// of this distribution and at http://opencv.org/license.html
// Adapted for Athena from modules/objdetect/src/aruco/aruco_detector.cpp
// (OpenCV 5.1, Apache-2.0, see LICENSE-OpenCV). Retain the AprilTag
// candidate grouping and cell voting rules on OpenCV 4.6. Only the
// single-dictionary, non-inverted, no-pyramid path is used.
#include <array>
#include <opencv2/core/version.hpp>
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 7
#include <opencv2/aruco.hpp>
#else
#include <opencv2/objdetect/aruco_detector.hpp>
#endif
#include <opencv2/imgproc.hpp>
namespace markers
{
using namespace cv;
using namespace std;
struct DetectorParameters : cv::aruco::DetectorParameters
{
  float minGroupDistance = .21f, validBitIdThreshold = .49f;
  DetectorParameters()
  {
    minMarkerDistanceRate = .125;
    minSideLengthCanonicalImg = 0;
    markerBorderBits = 2;
    adaptiveThreshWinSizeMax = 53;
    adaptiveThreshWinSizeStep = 6;
    perspectiveRemovePixelPerCell = 8;
    perspectiveRemoveIgnoredMarginPerCell = .25;
    errorCorrectionRate = .8;
  }
};
struct Dictionary
{
  int markerSize = 6;
  vector<array<uint64_t, 4>> codes;
  Dictionary()
  {
    auto dict = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
#if CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR < 7
    const Mat& bytes = dict->bytesList;
#else
    const Mat& bytes = dict.bytesList;
#endif
    for (int i = 0; i < bytes.rows; i++)
    {
      array<uint64_t, 4> row{};
      for (int r = 0; r < 4; r++)
      {
        const auto* b = bytes.ptr(i) + 5 * r;
        for (int j = 0; j < 36; j++)
          row[r] = row[r] * 2 + ((b[j / 8] >> ((j < 32 ? 7 : 3) - j % 8)) & 1);
      }
      codes.push_back(row);
    }
  }
  // A cell uncertain in both directions counts against both hypotheses.
  bool identify(const Mat& ratios, int& idx, int& rotation, double rate, float threshold) const
  {
    uint64_t ones = 0, zeros = 0;
    for (int i = 0; i < 36; i++)
    {
      float v = ratios.at<float>(i / 6, i % 6);
      ones = ones * 2 + (v > threshold);
      zeros = zeros * 2 + (1.f - v > threshold);
    }
    for (int i = 0; i < (int)codes.size(); i++)
    {
      int distance = 37;
      for (int r = 0; r < 4; r++)
      {
        auto bits = codes[i][r];
        int d = std::bitset<64>((ones & ~bits) | (zeros & bits)).count();
        if (d < distance)
        {
          distance = d;
          rotation = r;
        }
      }
      if (distance <= int(5 * rate))
      {
        idx = i;
        return true;
      }
    }
    return false;
  }
};
/**
 * @brief Threshold input image using adaptive thresholding
 */
static void _threshold(InputArray _in, OutputArray _out, int winSize, double constant)
{

  CV_Assert(winSize >= 3);
  if (winSize % 2 == 0)
    winSize++; // win size must be odd
  adaptiveThreshold(_in, _out, 255, ADAPTIVE_THRESH_MEAN_C, THRESH_BINARY_INV, winSize, constant);
}

/**
 * @brief Given a thresholded image, find the contours, calculate their polygonal approximation
 * and take those that accomplish some conditions
 */
static void _findMarkerContours(const Mat& in, vector<vector<Point2f>>& candidates,
                                vector<vector<Point>>& contoursOut, double minPerimeterRate,
                                double maxPerimeterRate, double accuracyRate, double minCornerDistanceRate,
                                int minSize)
{

  CV_Assert(minPerimeterRate > 0 && maxPerimeterRate > 0 && accuracyRate > 0 && minCornerDistanceRate >= 0);

  // calculate maximum and minimum sizes in pixels
  unsigned int minPerimeterPixels = (unsigned int)(minPerimeterRate * max(in.cols, in.rows));
  unsigned int maxPerimeterPixels = (unsigned int)(maxPerimeterRate * max(in.cols, in.rows));

  // for aruco3 functionality
  if (minSize != 0)
  {
    minPerimeterPixels = 4 * minSize;
  }

  vector<vector<Point>> contours;
  findContours(in, contours, RETR_LIST, CHAIN_APPROX_NONE);
  // now filter list of contours
  for (unsigned int i = 0; i < contours.size(); i++)
  {
    // check perimeter
    if (contours[i].size() < minPerimeterPixels || contours[i].size() > maxPerimeterPixels)
      continue;

    // check is square and is convex
    vector<Point> approxCurve;
    approxPolyDP(contours[i], approxCurve, double(contours[i].size()) * accuracyRate, true);
    if (approxCurve.size() != 4 || !isContourConvex(approxCurve))
      continue;

    // check min distance between corners
    double minDistSq = max(in.cols, in.rows) * max(in.cols, in.rows);
    for (int j = 0; j < 4; j++)
    {
      double d = (double)(approxCurve[j].x - approxCurve[(j + 1) % 4].x) *
                     (double)(approxCurve[j].x - approxCurve[(j + 1) % 4].x) +
                 (double)(approxCurve[j].y - approxCurve[(j + 1) % 4].y) *
                     (double)(approxCurve[j].y - approxCurve[(j + 1) % 4].y);
      minDistSq = min(minDistSq, d);
    }
    double minCornerDistancePixels = double(contours[i].size()) * minCornerDistanceRate;
    if (minDistSq < minCornerDistancePixels * minCornerDistancePixels)
      continue;

    // if it passes all the test, add to candidates vector
    vector<Point2f> currentCandidate;
    currentCandidate.resize(4);
    for (int j = 0; j < 4; j++)
    {
      currentCandidate[j] = Point2f((float)approxCurve[j].x, (float)approxCurve[j].y);
    }
    candidates.push_back(currentCandidate);
    contoursOut.push_back(contours[i]);
  }
}

/**
 * @brief Assure order of candidate corners is clockwise direction
 */
static void _reorderCandidatesCorners(vector<vector<Point2f>>& candidates)
{

  for (unsigned int i = 0; i < candidates.size(); i++)
  {
    double dx1 = candidates[i][1].x - candidates[i][0].x;
    double dy1 = candidates[i][1].y - candidates[i][0].y;
    double dx2 = candidates[i][2].x - candidates[i][0].x;
    double dy2 = candidates[i][2].y - candidates[i][0].y;
    double crossProduct = (dx1 * dy2) - (dy1 * dx2);

    if (crossProduct < 0.0)
    { // not clockwise direction
      swap(candidates[i][1], candidates[i][3]);
    }
  }
}

static float getAverageModuleSize(const vector<Point2f>& markerCorners, int markerSize, int markerBorderBits)
{
  float averageArucoModuleSize = 0.f;
  for (size_t i = 0ull; i < 4ull; i++)
  {
    averageArucoModuleSize +=
        sqrt(normL2Sqr<float>(Point2f(markerCorners[i] - markerCorners[(i + 1ull) % 4ull])));
  }
  int numModules = markerSize + markerBorderBits * 2;
  averageArucoModuleSize /= ((float)markerCorners.size() * numModules);
  return averageArucoModuleSize;
}

static bool checkMarker1InMarker2(const vector<Point2f>& marker1, const vector<Point2f>& marker2)
{
  return pointPolygonTest(marker2, marker1[0], false) >= 0 &&
         pointPolygonTest(marker2, marker1[1], false) >= 0 &&
         pointPolygonTest(marker2, marker1[2], false) >= 0 &&
         pointPolygonTest(marker2, marker1[3], false) >= 0;
}

struct MarkerCandidate
{
  vector<Point2f> corners;
  vector<Point> contour;
  float perimeter = 0.f;
};

struct MarkerCandidateTree : MarkerCandidate
{
  int parent = -1;
  int depth = 0;
  vector<MarkerCandidate> closeContours;

  MarkerCandidateTree() {}

  MarkerCandidateTree(vector<Point2f>&& corners_, vector<Point>&& contour_)
  {
    corners = std::move(corners_);
    contour = std::move(contour_);
    perimeter = 0.f;
    for (size_t i = 0ull; i < 4ull; i++)
    {
      perimeter += sqrt(normL2Sqr<float>(Point2f(corners[i] - corners[(i + 1ull) % 4ull])));
    }
  }

  bool operator<(const MarkerCandidateTree& m) const
  {
    // sorting the contors in descending order
    return perimeter > m.perimeter;
  }
};

// returns the average distance between the marker points
float static inline getAverageDistance(const std::vector<Point2f>& marker1,
                                       const std::vector<Point2f>& marker2)
{
  float minDistSq = std::numeric_limits<float>::max();
  // fc is the first corner considered on one of the markers, 4 combinations are possible
  for (int fc = 0; fc < 4; fc++)
  {
    float distSq = 0;
    for (int c = 0; c < 4; c++)
    {
      // modC is the corner considering first corner is fc
      int modC = (c + fc) % 4;
      distSq += normL2Sqr<float>(marker1[modC] - marker2[c]);
    }
    distSq /= 4.f;
    minDistSq = min(minDistSq, distSq);
  }
  return sqrt(minDistSq);
}

/**
 * @brief Initial steps on finding square candidates
 */
static void _detectInitialCandidates(const Mat& grey, vector<vector<Point2f>>& candidates,
                                     vector<vector<Point>>& contours, const DetectorParameters& params)
{

  CV_Assert(params.adaptiveThreshWinSizeMin >= 3 && params.adaptiveThreshWinSizeMax >= 3);
  CV_Assert(params.adaptiveThreshWinSizeMax >= params.adaptiveThreshWinSizeMin);
  CV_Assert(params.adaptiveThreshWinSizeStep > 0);

  // number of window sizes (scales) to apply adaptive thresholding
  int nScales =
      (params.adaptiveThreshWinSizeMax - params.adaptiveThreshWinSizeMin) / params.adaptiveThreshWinSizeStep +
      1;

  vector<vector<vector<Point2f>>> candidatesArrays((size_t)nScales);
  vector<vector<vector<Point>>> contoursArrays((size_t)nScales);

  ////for each value in the interval of thresholding window sizes
  parallel_for_(Range(0, nScales),
                [&](const Range& range)
                {
                  const int begin = range.start;
                  const int end = range.end;

                  for (int i = begin; i < end; i++)
                  {
                    int currScale = params.adaptiveThreshWinSizeMin + i * params.adaptiveThreshWinSizeStep;
                    // threshold
                    Mat thresh;
                    _threshold(grey, thresh, currScale, params.adaptiveThreshConstant);

                    // detect rectangles
                    _findMarkerContours(thresh, candidatesArrays[i], contoursArrays[i],
                                        params.minMarkerPerimeterRate, params.maxMarkerPerimeterRate,
                                        params.polygonalApproxAccuracyRate, params.minCornerDistanceRate,
                                        params.minSideLengthCanonicalImg);
                  }
                });
  // join candidates
  for (int i = 0; i < nScales; i++)
  {
    for (unsigned int j = 0; j < candidatesArrays[i].size(); j++)
    {
      candidates.push_back(candidatesArrays[i][j]);
      contours.push_back(contoursArrays[i][j]);
    }
  }
}

/**
 * @brief Given an input image and candidate corners, extract the cell pixel ratio of the candidate, including
 * the border bits
 */
static Mat _extractCellPixelRatio(InputArray _image, const vector<Point2f>& corners, int markerSize,
                                  int markerBorderBits, int cellSize, double cellMarginRate,
                                  double minStdDevOtsu)
{
  CV_Assert(_image.getMat().channels() == 1);
  CV_Assert(corners.size() == 4ull);
  CV_Assert(markerBorderBits > 0 && cellSize > 0 && cellMarginRate >= 0 && cellMarginRate <= 0.5);
  CV_Assert(minStdDevOtsu >= 0);

  // number of bits in the marker
  int markerSizeWithBorders = markerSize + 2 * markerBorderBits;
  int cellMarginPixels = int(cellMarginRate * cellSize);

  Mat resultImg; // marker image after removing perspective
  int resultImgSize = markerSizeWithBorders * cellSize;
  Mat resultImgCorners(4, 1, CV_32FC2);
  resultImgCorners.ptr<Point2f>(0)[0] = Point2f(0, 0);
  resultImgCorners.ptr<Point2f>(0)[1] = Point2f((float)resultImgSize - 1, 0);
  resultImgCorners.ptr<Point2f>(0)[2] = Point2f((float)resultImgSize - 1, (float)resultImgSize - 1);
  resultImgCorners.ptr<Point2f>(0)[3] = Point2f(0, (float)resultImgSize - 1);

  // remove perspective
  Mat transformation = getPerspectiveTransform(corners, resultImgCorners);
  warpPerspective(_image, resultImg, transformation, Size(resultImgSize, resultImgSize), INTER_NEAREST);

  // output image containing the ratio of white pixels in each cell
  Mat cellPixelRatio(markerSizeWithBorders, markerSizeWithBorders, CV_32FC1, Scalar::all(0));

  // check if standard deviation is enough to apply Otsu
  // if not enough, it probably means all pixels are the same color (black or white)
  Mat mean, stddev;
  // Remove some border just to avoid border noise from perspective transformation
  Mat innerRegion = resultImg.colRange(cellSize / 2, resultImg.cols - cellSize / 2)
                        .rowRange(cellSize / 2, resultImg.rows - cellSize / 2);
  meanStdDev(innerRegion, mean, stddev);
  if (stddev.ptr<double>(0)[0] < minStdDevOtsu)
  {
    // all black or all white, depending on mean value
    if (mean.ptr<double>(0)[0] > 127)
    {
      cellPixelRatio.setTo(1);
    }
    else
    {
      cellPixelRatio.setTo(0);
    }

    return cellPixelRatio;
  }

  // now extract code, first threshold using Otsu
  threshold(resultImg, resultImg, 125, 255, THRESH_BINARY | THRESH_OTSU);

  // for each cell
  for (int y = 0; y < markerSizeWithBorders; y++)
  {
    for (int x = 0; x < markerSizeWithBorders; x++)
    {
      int Xstart = x * (cellSize) + cellMarginPixels;
      int Ystart = y * (cellSize) + cellMarginPixels;
      Mat square =
          resultImg(Rect(Xstart, Ystart, cellSize - 2 * cellMarginPixels, cellSize - 2 * cellMarginPixels));
      // count white pixels on each cell to assign its value
      size_t nZ = (size_t)countNonZero(square);

      // define the cell pixel ratio as the ratio of the white pixels. For inverted markers, the ratio will be
      // inverted.
      cellPixelRatio.at<float>(y, x) = (nZ / (float)square.total());
    }
  }

  return cellPixelRatio;
}

/**
 * @brief Return number of erroneous bits in border, i.e. bits for which pixel ratio > validBitIdThreshold.
 */
static int _getBorderErrors(const Mat& cellPixelRatio, int markerSize, int borderSize,
                            float validBitIdThreshold)
{

  int sizeWithBorders = markerSize + 2 * borderSize;

  CV_Assert(markerSize > 0 && cellPixelRatio.cols == sizeWithBorders &&
            cellPixelRatio.rows == sizeWithBorders);

  // Get border error. cellPixelRatio has the opposite color as the borders.
  int totalErrors = 0;
  for (int y = 0; y < sizeWithBorders; y++)
  {
    for (int k = 0; k < borderSize; k++)
    {
      // Left and right vertical sides
      if (cellPixelRatio.ptr<float>(y)[k] > validBitIdThreshold)
        totalErrors++;
      if (cellPixelRatio.ptr<float>(y)[sizeWithBorders - 1 - k] > validBitIdThreshold)
        totalErrors++;
    }
  }
  for (int x = borderSize; x < sizeWithBorders - borderSize; x++)
  {
    for (int k = 0; k < borderSize; k++)
    {
      // Top and bottom horizontal sides
      if (cellPixelRatio.ptr<float>(k)[x] > validBitIdThreshold)
        totalErrors++;
      if (cellPixelRatio.ptr<float>(sizeWithBorders - 1 - k)[x] > validBitIdThreshold)
        totalErrors++;
    }
  }
  return totalErrors;
}
static uint8_t _identifyOneCandidate(const Dictionary& dictionary, const Mat& _image,
                                     const vector<Point2f>& _corners, int& idx,
                                     const DetectorParameters& params, int& rotation, float& markerConfidence,
                                     bool confidenceNeeded, const float scale = 1.f)
{
  CV_DbgAssert(params.markerBorderBits > 0);
  uint8_t typ = 1;
  // get bits
  // scale corners to the correct size to search on the corresponding image pyramid
  vector<Point2f> scaled_corners(4);
  for (int i = 0; i < 4; ++i)
  {
    scaled_corners[i].x = _corners[i].x * scale;
    scaled_corners[i].y = _corners[i].y * scale;
  }

  Mat cellPixelRatio =
      _extractCellPixelRatio(_image, scaled_corners, dictionary.markerSize, params.markerBorderBits,
                             params.perspectiveRemovePixelPerCell,
                             params.perspectiveRemoveIgnoredMarginPerCell, params.minOtsuStdDev);

  // analyze border bits
  int maximumErrorsInBorder =
      int(dictionary.markerSize * dictionary.markerSize * params.maxErroneousBitsInBorderRate);
  int borderErrors = _getBorderErrors(cellPixelRatio, dictionary.markerSize, params.markerBorderBits,
                                      params.validBitIdThreshold);

  // check if it is a white marker
  if (params.detectInvertedMarker)
  {
    Mat invCellPixelRatio = 1.f - cellPixelRatio;
    int invBError = _getBorderErrors(invCellPixelRatio, dictionary.markerSize, params.markerBorderBits,
                                     params.validBitIdThreshold);
    // white marker
    if (invBError < borderErrors)
    {
      borderErrors = invBError;
      invCellPixelRatio.copyTo(cellPixelRatio);
      typ = 2;
    }
  }
  if (borderErrors > maximumErrorsInBorder)
    return 0; // border is wrong

  // take only inner bits
  Mat onlyCellPixelRatio =
      cellPixelRatio.rowRange(params.markerBorderBits, cellPixelRatio.rows - params.markerBorderBits)
          .colRange(params.markerBorderBits, cellPixelRatio.cols - params.markerBorderBits);

  // try to identify the marker
  if (!dictionary.identify(onlyCellPixelRatio, idx, rotation, params.errorCorrectionRate,
                           params.validBitIdThreshold))
    return 0;

  return typ;
}
static void correctCornerPosition(vector<Point2f>& _candidate, int rotate)
{
  std::rotate(_candidate.begin(), _candidate.begin() + 4 - rotate, _candidate.end());
}

static size_t _findOptPyrImageForCanonicalImg(const vector<Mat>& img_pyr, const int scaled_width,
                                              const int cur_perimeter, const int min_perimeter)
{
  CV_Assert(scaled_width > 0);
  size_t optLevel = 0;
  float dist = std::numeric_limits<float>::max();
  for (size_t i = 0; i < img_pyr.size(); ++i)
  {
    const float scale = img_pyr[i].cols / static_cast<float>(scaled_width);
    const float perimeter_scaled = cur_perimeter * scale;
    // instead of std::abs() favor the larger pyramid level by checking if the distance is postive
    // will slow down the algorithm but find more corners in the end
    const float new_dist = perimeter_scaled - min_perimeter;
    if (new_dist < dist && new_dist > 0.f)
    {
      dist = new_dist;
      optLevel = i;
    }
  }
  return optLevel;
}
struct Detector
{
  DetectorParameters detectorParams;
  void detectCandidates(const Mat& grey, vector<vector<Point2f>>& candidates, vector<vector<Point>>& contours)
  {
    /// 1. DETECT FIRST SET OF CANDIDATES
    _detectInitialCandidates(grey, candidates, contours, detectorParams);
    /// 2. SORT CORNERS
    _reorderCandidatesCorners(candidates);
  }

  /**
   * @brief FILTER OUT NEAR CANDIDATES PAIRS AND TOO NEAR CANDIDATES TO IMAGE BORDER
   *
   * save the outer/inner border (i.e. potential candidates) to vector<MarkerCandidateTree>,
   * clear candidates and contours
   */
  vector<MarkerCandidateTree> filterTooCloseCandidates(const Size& imageSize,
                                                       vector<vector<Point2f>>& candidates,
                                                       vector<vector<Point>>& contours, int markerSize)
  {
    CV_Assert(detectorParams.minMarkerDistanceRate >= 0. && detectorParams.minDistanceToBorder >= 0);
    vector<MarkerCandidateTree> candidateTree(candidates.size());
    for (size_t i = 0ull; i < candidates.size(); i++)
    {
      candidateTree[i] = MarkerCandidateTree(std::move(candidates[i]), std::move(contours[i]));
    }

    // sort candidates from big to small
    std::stable_sort(candidateTree.begin(), candidateTree.end());
    // group index for each candidate
    vector<int> groupId(candidateTree.size(), -1);
    vector<vector<size_t>> groupedCandidates;
    vector<bool> isSelectedContours(candidateTree.size(), true);

    for (size_t i = 0ull; i < candidateTree.size(); i++)
    {
      for (size_t j = i + 1ull; j < candidateTree.size(); j++)
      {
        float minDist = getAverageDistance(candidateTree[i].corners, candidateTree[j].corners);
        // if mean distance is too low, group markers
        // the distance between the points of two independent markers should be more than half the side of the
        // marker half the side of the marker = (perimeter / 4) * 0.5 = perimeter * 0.125
        if (minDist < candidateTree[j].perimeter * (float)detectorParams.minMarkerDistanceRate)
        {
          isSelectedContours[i] = false;
          isSelectedContours[j] = false;
          // i and j are not related to a group
          if (groupId[i] < 0 && groupId[j] < 0)
          {
            // mark candidates with their corresponding group number
            groupId[i] = groupId[j] = (int)groupedCandidates.size();
            // create group
            groupedCandidates.push_back({i, j});
          }
          // i is related to a group
          else if (groupId[i] > -1 && groupId[j] == -1)
          {
            int group = groupId[i];
            groupId[j] = group;
            // add to group
            groupedCandidates[group].push_back(j);
          }
          // j is related to a group
          else if (groupId[j] > -1 && groupId[i] == -1)
          {
            int group = groupId[j];
            groupId[i] = group;
            // add to group
            groupedCandidates[group].push_back(i);
          }
        }
      }
      // group of one candidate
      if (isSelectedContours[i])
      {
        isSelectedContours[i] = false;
        groupId[i] = (int)groupedCandidates.size();
        groupedCandidates.push_back({i});
      }
    }

    for (vector<size_t>& grouped : groupedCandidates)
    {
      if (detectorParams.detectInvertedMarker) // if detectInvertedMarker choose smallest contours
        std::stable_sort(grouped.begin(), grouped.end(),
                         [](const size_t& a, const size_t& b) { return a > b; });
      else // if detectInvertedMarker==false choose largest contours
        std::stable_sort(grouped.begin(), grouped.end());
      size_t currId = grouped[0];
      // check if it is too near to the image border
      bool tooNearBorder = false;
      for (const auto& corner : candidateTree[currId].corners)
      {
        if (corner.x < detectorParams.minDistanceToBorder || corner.y < detectorParams.minDistanceToBorder ||
            corner.x > imageSize.width - 1 - detectorParams.minDistanceToBorder ||
            corner.y > imageSize.height - 1 - detectorParams.minDistanceToBorder)
        {
          tooNearBorder = true;
          break;
        }
      }
      if (tooNearBorder)
      {
        continue;
      }
      isSelectedContours[currId] = true;
      for (size_t i = 1ull; i < grouped.size(); i++)
      {
        size_t id = grouped[i];
        float dist = getAverageDistance(candidateTree[id].corners, candidateTree[currId].corners);
        float moduleSize =
            getAverageModuleSize(candidateTree[id].corners, markerSize, detectorParams.markerBorderBits);
        if (dist > detectorParams.minGroupDistance * moduleSize)
        {
          currId = id;
          candidateTree[grouped[0]].closeContours.push_back(candidateTree[id]);
        }
      }
    }

    vector<MarkerCandidateTree> selectedCandidates;
    selectedCandidates.reserve(groupedCandidates.size());
    for (size_t i = 0ull; i < candidateTree.size(); i++)
    {
      if (isSelectedContours[i])
      {
        selectedCandidates.push_back(std::move(candidateTree[i]));
      }
    }

    // find hierarchy in the candidate tree
    for (int i = (int)selectedCandidates.size() - 1; i >= 0; i--)
    {
      for (int j = i - 1; j >= 0; j--)
      {
        if (checkMarker1InMarker2(selectedCandidates[i].corners, selectedCandidates[j].corners))
        {
          selectedCandidates[i].parent = j;
          selectedCandidates[j].depth = max(selectedCandidates[j].depth, selectedCandidates[i].depth + 1);
          break;
        }
      }
    }
    return selectedCandidates;
  }

  /**
   * @brief Identify square candidates according to a marker dictionary
   */
  void identifyCandidates(const Mat& grey, const vector<Mat>& image_pyr,
                          vector<MarkerCandidateTree>& selectedContours, vector<vector<Point2f>>& accepted,
                          vector<vector<Point>>& contours, vector<int>& ids,
                          const Dictionary& currentDictionary, vector<vector<Point2f>>& rejected,
                          vector<float>& markersConfidence, bool confidenceNeeded) const
  {
    size_t ncandidates = selectedContours.size();

    vector<float> markersConfidenceTmp(ncandidates, 0.f);
    vector<int> idsTmp(ncandidates, -1);
    vector<int> rotated(ncandidates, 0);
    vector<uint8_t> validCandidates(ncandidates, 0);
    vector<uint8_t> was(ncandidates, false);
    bool checkCloseContours = true;

    int maxDepth = 0;
    for (size_t i = 0ull; i < selectedContours.size(); i++)
      maxDepth = max(selectedContours[i].depth, maxDepth);
    vector<vector<size_t>> depths(maxDepth + 1);
    for (size_t i = 0ull; i < selectedContours.size(); i++)
    {
      depths[selectedContours[i].depth].push_back(i);
    }

    //// Analyze each of the candidates
    int depth = 0;
    size_t counter = 0;
    while (counter < ncandidates)
    {
      parallel_for_(
          Range(0, (int)depths[depth].size()),
          [&](const Range& range)
          {
            const int begin = range.start;
            const int end = range.end;
            for (int i = begin; i < end; i++)
            {
              size_t v = depths[depth][i];
              was[v] = true;
              Mat img = grey;
              // implements equation (4)
              if (detectorParams.useAruco3Detection)
              {
                const int minPerimeter = detectorParams.minSideLengthCanonicalImg * 4;
                const size_t nearestImgId = _findOptPyrImageForCanonicalImg(
                    image_pyr, grey.cols, static_cast<int>(selectedContours[v].contour.size()), minPerimeter);
                img = image_pyr[nearestImgId];
              }
              const float scale =
                  detectorParams.useAruco3Detection ? img.cols / static_cast<float>(grey.cols) : 1.f;

              validCandidates[v] = _identifyOneCandidate(currentDictionary, img, selectedContours[v].corners,
                                                         idsTmp[v], detectorParams, rotated[v],
                                                         markersConfidenceTmp[v], confidenceNeeded, scale);

              if (validCandidates[v] == 0 && checkCloseContours)
              {
                for (const MarkerCandidate& closeMarkerCandidate : selectedContours[v].closeContours)
                {
                  validCandidates[v] = _identifyOneCandidate(
                      currentDictionary, img, closeMarkerCandidate.corners, idsTmp[v], detectorParams,
                      rotated[v], markersConfidenceTmp[v], confidenceNeeded, scale);
                  if (validCandidates[v] > 0)
                  {
                    selectedContours[v].corners = closeMarkerCandidate.corners;
                    selectedContours[v].contour = closeMarkerCandidate.contour;
                    break;
                  }
                }
              }
            }
          });

      // visit the parent vertices of the detected markers to skip identify parent contours
      for (size_t v : depths[depth])
      {
        if (validCandidates[v] > 0)
        {
          int parent = selectedContours[v].parent;
          while (parent != -1)
          {
            if (!was[parent])
            {
              was[parent] = true;
              counter++;
            }
            parent = selectedContours[parent].parent;
          }
        }
        counter++;
      }
      depth++;
    }

    for (size_t i = 0ull; i < selectedContours.size(); i++)
    {
      if (validCandidates[i] > 0)
      {
        // shift corner positions to the correct rotation
        correctCornerPosition(selectedContours[i].corners, rotated[i]);

        accepted.push_back(selectedContours[i].corners);
        contours.push_back(selectedContours[i].contour);
        ids.push_back(idsTmp[i]);
      }
      else
      {
        rejected.push_back(selectedContours[i].corners);
      }
    }

    if (confidenceNeeded)
    {
      for (size_t i = 0ull; i < selectedContours.size(); i++)
      {
        if (validCandidates[i] > 0)
        {
          markersConfidence.push_back(markersConfidenceTmp[i]);
        }
      }
    }
  }
};
void detect(const Mat& gray, vector<vector<Point2f>>& corners, vector<int>& ids)
{
  static const Dictionary dictionary;
  Detector detector;
  vector<vector<Point>> contours;
  vector<vector<Point2f>> rejected;
  vector<float> unused;
  detector.detectCandidates(gray, corners, contours);
  auto selected = detector.filterTooCloseCandidates(gray.size(), corners, contours, 6);
  corners.clear();
  contours.clear();
  detector.identifyCandidates(gray, {}, selected, corners, contours, ids, dictionary, rejected, unused,
                              false);
}
} // namespace markers
