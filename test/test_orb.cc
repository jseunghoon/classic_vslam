#include <opencv2/opencv.hpp>
#include <opencv2/features2d.hpp>
#include <iostream>
#include <vector>
#include <filesystem>
#include "timer_util.h"
#include "pointcloud_viewer.h"

// --------------------------------------------------
// ORB feature 추출 (grayscale 사용)
// --------------------------------------------------
void extractORB(const cv::Mat& gray,
                std::vector<cv::KeyPoint>& keypoints,
                cv::Mat& descriptors,
                int n_features = 1000)
{
    if (gray.empty())
    {
        std::cerr << "Input image is empty!" << std::endl;
        return;
    }

    cv::Ptr<cv::ORB> orb = cv::ORB::create(n_features);

    orb->detectAndCompute(gray, cv::noArray(), keypoints, descriptors);
}

// --------------------------------------------------
// ORB feature 추출
// --------------------------------------------------
void featureBFMatcher(
    const cv::Mat& desc1,
    const cv::Mat& desc2,
    std::vector<cv::DMatch>& good_matches,
    float ratio_thresh)
{
    good_matches.clear();

    cv::BFMatcher matcher(cv::NORM_HAMMING);

    std::vector<std::vector<cv::DMatch>> knn_matches;
    matcher.knnMatch(desc1, desc2, knn_matches, 2);

    for (const auto& m : knn_matches)
    {
        if (m.size() < 2) continue;

        if (m[0].distance < ratio_thresh * m[1].distance)
            good_matches.push_back(m[0]);
    }
}

// --------------------------------------------------
// FLANN matcher (LSH 기반)
// ORB는 binary descriptor라서
// KD-tree가 아니라 LSH(Locality Sensitive Hashing) 를 써야 함.
// 평균적으로 BF보다 훨씬 빠름
// 근사 최근접 탐색 (Approximate NN)
// 대량 feature에서 효율적
// --------------------------------------------------

void featureFlannMatcher(
    const cv::Mat& desc1,
    const cv::Mat& desc2,
    std::vector<cv::DMatch>& good_matches,
    float ratio_thresh)
{
    good_matches.clear();

    cv::Ptr<cv::flann::IndexParams> indexParams =
        cv::makePtr<cv::flann::LshIndexParams>(12, 20, 2);

    cv::Ptr<cv::flann::SearchParams> searchParams =
        cv::makePtr<cv::flann::SearchParams>(50);

    cv::FlannBasedMatcher matcher(indexParams, searchParams);

    std::vector<std::vector<cv::DMatch>> knn_matches;
    matcher.knnMatch(desc1, desc2, knn_matches, 2);

    for (const auto& m : knn_matches)
    {
        if (m.size() < 2) continue;

        if (m[0].distance < ratio_thresh * m[1].distance)
            good_matches.push_back(m[0]);
    }
}

// Spatially Constrained Matching
// 🔥 전체 descriptor를 다 비교하지 말고
// 👉 "공간적으로 가까운 keypoint 후보들만 매칭"
// BF: O(N²)
// Spatial: O(N * k)   (k << N)
// Grid 기반 Spatial Matching
// 이전 이미지(kp2)를 grid로 나눈다
// 현재 이미지의 각 kp1에 대해 같은 grid cell (또는 주변 cell) 안에 있는 후보만 비교
// Hamming distance 최소값 선택
// threshold로 잘못된 매칭 제거

inline int hammingDistance(const uchar* a, const uchar* b)
{
    const uint64_t* pa = reinterpret_cast<const uint64_t*>(a);
    const uint64_t* pb = reinterpret_cast<const uint64_t*>(b);

    return __builtin_popcountll(pa[0] ^ pb[0]) +
           __builtin_popcountll(pa[1] ^ pb[1]) +
           __builtin_popcountll(pa[2] ^ pb[2]) +
           __builtin_popcountll(pa[3] ^ pb[3]);
}

void spatialFeatureMatcher(
    const std::vector<cv::KeyPoint>& kp1,
    const std::vector<cv::KeyPoint>& kp2,
    const cv::Mat& desc1,
    const cv::Mat& desc2,
    std::vector<cv::DMatch>& matches,
    int img_width,
    int img_height,
    int grid_size,
    int hamming_thresh)
{
    matches.clear();

    if (desc1.empty() || desc2.empty())
        return;

    // 1️⃣ grid 크기 계산
    int grid_cols = img_width / grid_size + 1;
    int grid_rows = img_height / grid_size + 1;

    // 2️⃣ kp2를 grid에 배치
    std::vector<std::vector<int>> grid(grid_cols * grid_rows);

    for (int i = 0; i < kp2.size(); ++i)
    {
        int col = kp2[i].pt.x / grid_size;
        int row = kp2[i].pt.y / grid_size;

        int index = row * grid_cols + col;
        grid[index].push_back(i);
    }

    // 3️⃣ 각 kp1에 대해 근처 grid에서만 탐색
    for (int i = 0; i < kp1.size(); ++i)
    {
        int col = kp1[i].pt.x / grid_size;
        int row = kp1[i].pt.y / grid_size;

        int best_dist = INT_MAX;
        int best_idx = -1;

        const uchar* d1 = desc1.ptr<uchar>(i);

        // 🔥 현재 cell + 주변 8개 cell 탐색
        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                int ncol = col + dx;
                int nrow = row + dy;

                if (ncol < 0 || nrow < 0 || ncol >= grid_cols || nrow >= grid_rows)
                    continue;

                int index = nrow * grid_cols + ncol;
                for (int j : grid[index])
                {
                    //int dist = cv::norm(desc1.row(i), desc2.row(j), cv::NORM_HAMMING);    // VERY SLOW

                    const uchar* d2 = desc2.ptr<uchar>(j);
                    int dist = hammingDistance(d1, d2);

                    if (dist < best_dist)
                    {
                        best_dist = dist;
                        best_idx = j;
                    }
                }
            }
        }

        // 4️⃣ threshold filtering
        if (best_idx >= 0 && best_dist < hamming_thresh)
        {
            matches.emplace_back(i, best_idx, best_dist);
        }
    }
}

// (1) 2D-2D matching
//         ↓
// (2) triangulate → 3D 생성
//         ↓
// (3) solvePnPRansac → pose + outlier 제거

// 단계	         사용 데이터	  제거하는 outlier 종류
// F/E RANSAC	2D–2D	        epipolar 위반 매칭
// PnP RANSAC	3D–2D	        reprojection 위반 3D

// Fundamental Matrix는:
// x2^T F x1 = 0
// Epipolar constraint 검증.

// Fundamental Matrix
// x2.T F x1 = 0
// 을 만족하는 epipolar constraint를 표현한다.

// 특징
// 카메라 내부 파라미터 몰라도 사용 가능
// 픽셀 좌표 그대로 사용
// 일반적인 두 뷰 관계 표현

// Essential Matrix (E)

// Essential Matrix는
// x2.T E x1 = 0
// 이지만,
// E = K.T F K
// 즉, **정규화 좌표(카메라 좌표계)**에서 정의된다.

// 특징
// 카메라 내부 파라미터 K를 알아야 함
// R, t를 바로 복원 가능
// 실제 motion 추정에 더 적합

// PnP는:
// || x - K[R|t]X || < threshold
// Reprojection constraint 검증.
// 서로 다른 기하 조건이다.


// 기하학적 outlier 필터링
void ransacFilterMatches(
    const std::vector<cv::KeyPoint>& kp1,
    const std::vector<cv::KeyPoint>& kp2,
    const std::vector<cv::DMatch>& input_matches,
    std::vector<cv::DMatch>& inlier_matches,
    double ransac_thresh,
    double confidence)
{
    inlier_matches.clear();

    if (input_matches.size() < 8)
        return;

    std::vector<cv::Point2f> pts1, pts2;

    for (const auto& m : input_matches)
    {
        pts1.push_back(kp1[m.queryIdx].pt);
        pts2.push_back(kp2[m.trainIdx].pt);
    }

    std::vector<uchar> mask;
    cv::findFundamentalMat(pts1, pts2, cv::FM_RANSAC, ransac_thresh, confidence, mask);

    for (size_t i = 0; i < mask.size(); ++i)
    {
        if (mask[i])
            inlier_matches.push_back(input_matches[i]);
    }
    printf("ransacFilterMatches: input matches %zu, fiiltered matches %zu\n", input_matches.size(), inlier_matches.size());
}

//
// 입력: 두 이미지의 매칭 키포인트, 카메라 intrinsic 파라메터
// 출력: 카메라의 상대 포즈 R, t, 매칭 포인트의 3D 좌표
// 두 이미지에서 3d points 좌표는 camera intrinsic K의 scale은 정해지지 않으며 임의로 정함
// 두 카메라의 baseline (카메라 사이 거리)를 모르면 scale을 확정할 수 없음.
// Monocular slam에서는 첫 두프레임에서 정한 scale을 이후 frame에서 사용하도록 초기화 과정 필요함
//

struct TriangulatedPoint
{
    cv::Point3d pos;

    int kp1_idx;  // 이전 프레임 keypoint index
    int kp2_idx;  // 현재 프레임 keypoint index
};

void estimatePoseAndTriangulate(
    const std::vector<cv::KeyPoint>& kp1,
    const std::vector<cv::KeyPoint>& kp2,
    const std::vector<cv::DMatch>& matches,
    const cv::Mat& K,                 // CV_64F
    cv::Mat& R,                       // CV_64F
    cv::Mat& t,                       // CV_64F
    std::vector<TriangulatedPoint>& triangulatedPoints)
{
    //points3D.clear();
    triangulatedPoints.clear();

    if (matches.size() < 8)
        return;

    // ---------------------------
    // 1. 매칭점 추출
    // ---------------------------
    std::vector<cv::Point2d> pts1, pts2;
    for (const auto& m : matches)
    {
        pts1.emplace_back(kp1[m.queryIdx].pt);
        pts2.emplace_back(kp2[m.trainIdx].pt);
    }

    // ---------------------------
    // 2. Essential Matrix (RANSAC)
    // ---------------------------
    cv::Mat maskE;
    cv::Mat E = cv::findEssentialMat(pts1, pts2, K, cv::RANSAC, 0.999, 1.0, maskE);

    if (E.empty())
        return;

    std::cout << "Essential Inliers: " << cv::countNonZero(maskE) << " / " << pts1.size() << std::endl;

    // ---------------------------
    // 3. recoverPose (cheirality)
    // ---------------------------
    cv::Mat maskPose;
    int inliers = cv::recoverPose(E, pts1, pts2, K, R, t, maskPose);

    std::cout << "recoverPose Inliers: " << inliers << std::endl;

    // ---------------------------
    // 4. Projection matrices (CV_64F)
    // ---------------------------
    cv::Mat P1 = cv::Mat::zeros(3, 4, CV_64F);
    K.copyTo(P1.colRange(0, 3));   // [K | 0]

    cv::Mat Rt = cv::Mat::zeros(3, 4, CV_64F);
    R.copyTo(Rt.colRange(0, 3));
    t.copyTo(Rt.col(3));

    cv::Mat P2 = K * Rt;

    // ---------------------------
    // 5. Inlier만 추출
    // ---------------------------
    std::vector<cv::Point2d> inlier1, inlier2;
    std::vector<int> inlier_match_indices;

    for (int i = 0; i < maskPose.rows; i++)
    {
        if (maskPose.at<uchar>(i))
        {
            inlier1.push_back(pts1[i]);
            inlier2.push_back(pts2[i]);
            inlier_match_indices.push_back(i);
        }
    }

    if (inlier1.size() < 8)
        return;

    // ---------------------------
    // 6. Triangulation
    // ---------------------------
    cv::Mat points4D;
    cv::triangulatePoints(P1, P2, inlier1, inlier2, points4D);

    // ---------------------------
    // 7. 3D 변환 + 필터링
    // ---------------------------
    const double reproj_thresh = 3.0;
    //const double parallax_thresh = 1.0 * CV_PI / 180.0; // 1도. 너무 큰 threshold, baseline이 작은 (각도가 크게 변하지 않은) 많은 점이 필터링됨
    const double parallax_thresh = 0.2 * CV_PI / 180.0; // 0.2도

    for (int i = 0; i < points4D.cols; i++)
    {
        cv::Mat x = points4D.col(i);
        x /= x.at<double>(3);

        cv::Point3d p(x.at<double>(0), x.at<double>(1), x.at<double>(2));

        // -----------------------
        // Z > 0 필터 (두 카메라)
        // -----------------------
        if (p.z <= 0)
            continue;

        cv::Mat p_h = (cv::Mat_<double>(4,1) << p.x, p.y, p.z, 1.0);
        cv::Mat p_cam2 = Rt * p_h;

        if (p_cam2.at<double>(2) <= 0)
            continue;

        // -----------------------
        // Reprojection Error
        // -----------------------
        cv::Mat proj1 = P1 * p_h;
        proj1 /= proj1.at<double>(2);

        cv::Mat proj2 = P2 * p_h;
        proj2 /= proj2.at<double>(2);

        cv::Point2d r1(proj1.at<double>(0), proj1.at<double>(1));
        cv::Point2d r2(proj2.at<double>(0), proj2.at<double>(1));

        double err1 = cv::norm(r1 - inlier1[i]);
        double err2 = cv::norm(r2 - inlier2[i]);

        if (err1 > reproj_thresh || err2 > reproj_thresh)
            continue;

        // // -----------------------
        // // Parallax 필터
        // // -----------------------
        // cv::Mat v1 = (cv::Mat_<double>(3,1) << p.x, p.y, p.z);
        // cv::Mat v2 = p_cam2.rowRange(0,3);

        // double cos_parallax = v1.dot(v2) / (cv::norm(v1) * cv::norm(v2));
        // double angle = std::acos(cos_parallax);

        // if (angle < parallax_thresh)
        //     continue;

        int match_idx = inlier_match_indices[i];
        const cv::DMatch& m = matches[match_idx];

        TriangulatedPoint tp;
        tp.pos = p;
        tp.kp1_idx = m.queryIdx;
        tp.kp2_idx = m.trainIdx;

        triangulatedPoints.push_back(tp);
    }

    std::cout << "Final triangulated points: " << triangulatedPoints.size() << std::endl;
}


namespace fs = std::filesystem;

std::vector<std::string> get_image_files(std::string folder_path)
{
    std::vector<std::string> image_files;

    // 디렉토리 내 파일 수집
    for (const auto& entry : fs::directory_iterator(folder_path))
    {
        if (entry.is_regular_file())
        {
            std::string path = entry.path().string();

            // 확장자 필터링
            if (path.find(".png") != std::string::npos ||
                path.find(".jpg") != std::string::npos ||
                path.find(".jpeg") != std::string::npos)
            {
                image_files.push_back(path);
            }
        }
    }

    printf("Reading image sequences of folder: %s, size: %ld\n", folder_path.c_str(), image_files.size());

    // 파일명 정렬 (0001.png, 0002.png 순서 보장)
    std::sort(image_files.begin(), image_files.end());

    if (image_files.empty())
    {
        std::cout << "No images found!" << std::endl;
        //return -1;
    }

    return image_files;
}

// --------------------------------------------------
// 컬러 이미지 읽기
// --------------------------------------------------
cv::Mat readColorImage(const std::string& image_path)
{
    cv::Mat image = cv::imread(image_path, cv::IMREAD_COLOR);

    if (image.empty())
    {
        std::cerr << "Failed to load image: " << image_path << std::endl;
    }

    return image;
}

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: " << std::string(argv[0]) << " <image_folder>" << std::endl;
        return -1;
    }

    std::string folder_path = argv[1];
    std::vector<std::string> image_files = get_image_files(folder_path);

    int img_width, img_height;
    if (image_files.size() != 0) {
        cv::Mat image = readColorImage(image_files[0]);
        printf("image height, width, channels: %d, %d, %d\n", image.rows, image.cols, image.channels());
        img_height = image.rows;
        img_width = image.cols;

    }
    cv::namedWindow("ORB Features", cv::WINDOW_NORMAL);
    // 3D 뷰어 생성자, 별도 쓰레드에서 뷰어 실행
    PointCloudViewer viewer("Point Cloud Viewer", 1024, 768);

    cv::Mat prev_color_image;   // 0x0 empty Mat, prev_color_image.empty()
    std::vector<cv::KeyPoint> prev_kp;  // size 0 vector
    cv::Mat prev_desc;                  // 0x0 empty Mat

    for (const auto& file : image_files)
    {
        Stopwatch timer("orbExtract", true);  // auto start

        //timer.Start();

        // 1. 컬러 이미지 읽기
        cv::Mat color_image = readColorImage(file);
        if (color_image.empty())
            return -1;

        timer.Lap("readColorImage");

        // ORB는 intensity 기반 → grayscale 변환
        cv::Mat gray;
        cv::cvtColor(color_image, gray, cv::COLOR_BGR2GRAY);
        timer.Lap("cvtColor");

        // 2. ORB 추출
        std::vector<cv::KeyPoint> kp1, kp2;
        cv::Mat desc1, desc2;

        extractORB(gray, kp2, desc2, 1000);

        timer.Lap("extractORB");

        std::cout << "Number of keypoints: " << kp2.size() << std::endl;

        if (!prev_color_image.empty()) {
            std::vector<cv::DMatch> matches, inlier_matches;
            int ransac_thred = 3.0, confidence = 0.99;

            // featureBFMatcher(prev_desc, desc2, matches, 0.75);
            // timer.Lap("featureBFMatcher");
            // ransacFilterMatches(prev_kp, kp2, matches, inlier_matches, ransac_thred, confidence);
            // timer.Lap("ransacFilterMatches");

            // featureFlannMatcher(prev_desc, desc2, matches, 0.75);
            // timer.Lap("featureFlannMatcher");
            // ransacFilterMatches(prev_kp, kp2, matches, inlier_matches, ransac_thred, confidence);
            // timer.Lap("ransacFilterMatches");

            int grid_size = 40, hamming_thred = 50;
            spatialFeatureMatcher(prev_kp, kp2, prev_desc, desc2, matches, img_width, img_height, grid_size, hamming_thred);
            timer.Lap("spatialFeatureMatcher");
            // ransacFilterMatches(prev_kp, kp2, matches, inlier_matches, ransac_thred, confidence);
            // timer.Lap("ransacFilterMatches");

            // Initialize 3d points
            // kitti sequence 00
            // Camera1.fx: 718.856
            // Camera1.fy: 718.856
            // Camera1.cx: 607.1928
            // Camera1.cy: 185.2157
            const cv::Mat K = (cv::Mat_<double>(3, 3) << 718.856,    0.0,   607.1928,
                                                          0.0,    718.856, 185.2157,
                                                          0.0,      0.0,     1.0);  // should be read from config
            cv::Mat R(3, 3, CV_64FC1), t(3, 1, CV_64FC1);
            std::vector<TriangulatedPoint> triangulatedPoints;
            estimatePoseAndTriangulate(prev_kp, kp2, matches, K, R, t, triangulatedPoints);
            timer.Lap("estimatePoseAndTriangulate");
            std::cout << "R: " << R << "\nt: " << t.t() << "\ntriangulated points size: " << triangulatedPoints.size() << std::endl;

            std::vector<PointXYZRGB> points;
            for (auto tp: triangulatedPoints) {
                PointXYZRGB point;
                point.x = tp.pos.x;
                point.y = tp.pos.y;
                point.z = tp.pos.z;
                // color
                // pick from prev image
                // cv::Point2f pt = prev_kp[tp.kp1_idx].pt;
                // int x = std::round(pt.x), y = std::round(pt.y);
                // cv::Vec3b color = prev_color_image.at<cv::Vec3b>(y, x);

                // average color of two images
                cv::Point2f pt1 = prev_kp[tp.kp1_idx].pt, pt2 = kp2[tp.kp2_idx].pt;
                int x1 = std::round(pt1.x), y1 = std::round(pt1.y);
                int x2 = std::round(pt2.x), y2 = std::round(pt2.y);

                cv::Vec3b color1 = prev_color_image.at<cv::Vec3b>(y1, x1);
                cv::Vec3b color2 = color_image.at<cv::Vec3b>(y2, x2);
                cv::Vec3b color;
                color[0] = uint8_t((int(color1[0]) + int(color2[0])) / 2);
                color[1] = uint8_t((int(color1[1]) + int(color2[1])) / 2);
                color[2] = uint8_t((int(color1[2]) + int(color2[2])) / 2);

                point.r = color[2], point.g = color[1], point.b = color[0];
                points.push_back(point);
            }
            viewer.SetPointCloud(std::move(points));

            // // 6️⃣ 결과 시각화
            // cv::Mat img_match;
            // cv::drawMatches(
            //     prev_color_image, prev_kp,
            //     color_image,  kp2,
            //     inlier_matches,
            //     img_match
            // );

            // cv::imshow("Inlier Matches", img_match);
            // //cv::waitKey(0);


            // 3. 컬러 이미지 위에 keypoint 표시
            cv::Mat output = prev_color_image.clone();
            // cv::drawKeypoints(color_image,
            //                 keypoints,
            //                 output,
            //                 cv::Scalar(0, 255, 0),  // 녹색
            //                 //cv::DrawMatchesFlags::DRAW_RICH_KEYPOINTS);
            //                 cv::DrawMatchesFlags::DEFAULT);

            for (const auto& kp : prev_kp)
            {
                cv::circle(output, kp.pt, 1, cv::Scalar(0,255,0), -1);
            }

            timer.Lap("drawKeypoints");
            timer.End();

            // 4. 화면 출력
            cv::imshow("ORB Features", output);
            //cv::waitKey(0);

            int key = cv::waitKey(3);  // 30ms delay (~33fps)
            if (key == 27)  // ESC 키 종료
                break;
        }

        prev_color_image = color_image;
        prev_kp = kp2;
        prev_desc = desc2;
    }

    cv::destroyAllWindows();
    return 0;
}

int main__(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: ./viewer <image_folder>" << std::endl;
        return -1;
    }

    std::string folder_path = argv[1];
    std::vector<std::string> image_files = get_image_files(folder_path);

    if (image_files.size() != 0) {
        cv::Mat image = readColorImage(image_files[0]);
        printf("image height, width, channels: %d, %d, %d\n", image.rows, image.cols, image.channels());

    }
    cv::namedWindow("ORB Features", cv::WINDOW_NORMAL);

    cv::Mat prev_color_image;   // 0x0 empty Mat, prev_color_image.empty()
    std::vector<cv::KeyPoint> prev_kp;  // size 0 vector
    cv::Mat prev_desc;                  // 0x0 empty Mat

    for (const auto& file : image_files)
    {
        Stopwatch timer("orbExtract");

        timer.Start();

        // 1. 컬러 이미지 읽기
        cv::Mat color_image = readColorImage(file);
        if (color_image.empty())
            return -1;

        timer.Lap("readColorImage");

        // ORB는 intensity 기반 → grayscale 변환
        cv::Mat gray;
        cv::cvtColor(color_image, gray, cv::COLOR_BGR2GRAY);
        timer.Lap("cvtColor");

        // 2. ORB 추출
        std::vector<cv::KeyPoint> kp1, kp2;
        cv::Mat desc1, desc2;

        extractORB(gray, kp2, desc2, 1000);

        timer.Lap("extractORB");

        std::cout << "Number of keypoints: " << kp2.size() << std::endl;

        if (!prev_color_image.empty()) {
            kp1 = prev_kp;
            desc1 = prev_desc;

            // 3️⃣ BFMatcher (Hamming distance)
            cv::BFMatcher matcher(cv::NORM_HAMMING, false);

            std::vector<cv::DMatch> matches;
            matcher.match(desc1, desc2, matches);

            std::cout << "Raw matches: " << matches.size() << std::endl;

            // 4️⃣ Distance 기반 1차 필터링
            double min_dist = 100.0;
            double max_dist = 0.0;

            for (auto& m : matches)
            {
                double dist = m.distance;
                if (dist < min_dist) min_dist = dist;
                if (dist > max_dist) max_dist = dist;
            }

            std::vector<cv::DMatch> good_matches;

            double threshold = std::max(2.0 * min_dist, 30.0);

            for (auto& m : matches)
            {
                if (m.distance <= threshold)
                    good_matches.push_back(m);
            }

            std::cout << "Distance filtered matches: " << good_matches.size() << std::endl;

            // 5️⃣ 기하학적 거리 기반 제거 (RANSAC)
            std::vector<cv::Point2f> pts1, pts2;

            for (auto& m : good_matches)
            {
                pts1.push_back(kp1[m.queryIdx].pt);
                pts2.push_back(kp2[m.trainIdx].pt);
            }

            std::vector<uchar> inlier_mask;
            cv::Mat F = cv::findFundamentalMat(
                pts1,
                pts2,
                cv::FM_RANSAC,
                3.0,      // reprojection threshold (pixel)
                0.99,
                inlier_mask
            );

            std::vector<cv::DMatch> inlier_matches;

            for (size_t i = 0; i < inlier_mask.size(); i++)
            {
                if (inlier_mask[i])
                    inlier_matches.push_back(good_matches[i]);
            }

            std::cout << "RANSAC inliers: " << inlier_matches.size() << std::endl;

                // 6️⃣ 결과 시각화
            cv::Mat img_match;
            cv::drawMatches(
                prev_color_image, kp1,
                color_image,  kp2,
                inlier_matches,
                img_match
            );

            cv::imshow("Inlier Matches", img_match);
            //cv::waitKey(0);
        }
        prev_color_image = color_image;
        prev_kp = kp2;
        prev_desc = desc2;
        

        // 3. 컬러 이미지 위에 keypoint 표시
        cv::Mat output = color_image.clone();
        // cv::drawKeypoints(color_image,
        //                 keypoints,
        //                 output,
        //                 cv::Scalar(0, 255, 0),  // 녹색
        //                 //cv::DrawMatchesFlags::DRAW_RICH_KEYPOINTS);
        //                 cv::DrawMatchesFlags::DEFAULT);

        for (const auto& kp : kp2)
        {
            cv::circle(output, kp.pt, 2, cv::Scalar(0,255,0), -1);
        }

        timer.Lap("drawKeypoints");
        timer.End();

        // 4. 화면 출력
        cv::imshow("ORB Features", output);
        //cv::waitKey(0);

        int key = cv::waitKey(30);  // 30ms delay (~33fps)
        if (key == 27)  // ESC 키 종료
            break;
    }

    cv::destroyAllWindows();
    return 0;
}


int main_(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: ./viewer <image_folder>" << std::endl;
        return -1;
    }

    std::string folder_path = argv[1];
    std::vector<std::string> image_files = get_image_files(folder_path);

    if (image_files.size() != 0) {
        cv::Mat image = readColorImage(image_files[0]);
        printf("image height, width, channels: %d, %d, %d\n", image.rows, image.cols, image.channels());

    }
    cv::namedWindow("ORB Features", cv::WINDOW_NORMAL);

    for (const auto& file : image_files)
    {
        Stopwatch timer("orbExtract");

        timer.Start();

        // 1. 컬러 이미지 읽기
        cv::Mat color_image = readColorImage(file);
        if (color_image.empty())
            return -1;

        timer.Lap("readColorImage");

        // ORB는 intensity 기반 → grayscale 변환
        cv::Mat gray;
        cv::cvtColor(color_image, gray, cv::COLOR_BGR2GRAY);
        timer.Lap("cvtColor");

        // 2. ORB 추출
        std::vector<cv::KeyPoint> keypoints;
        cv::Mat descriptors;

        extractORB(gray, keypoints, descriptors, 1000);

        timer.Lap("extractORB");

        std::cout << "Number of keypoints: " << keypoints.size() << std::endl;

        // 3. 컬러 이미지 위에 keypoint 표시
        cv::Mat output = color_image.clone();
        // cv::drawKeypoints(color_image,
        //                 keypoints,
        //                 output,
        //                 cv::Scalar(0, 255, 0),  // 녹색
        //                 //cv::DrawMatchesFlags::DRAW_RICH_KEYPOINTS);
        //                 cv::DrawMatchesFlags::DEFAULT);

        for (const auto& kp : keypoints)
        {
            cv::circle(output, kp.pt, 2, cv::Scalar(0,255,0), -1);
        }

        timer.Lap("drawKeypoints");
        timer.End();

        // 4. 화면 출력
        cv::imshow("ORB Features", output);
        //cv::waitKey(0);

        int key = cv::waitKey(30);  // 30ms delay (~33fps)
        if (key == 27)  // ESC 키 종료
            break;
    }

    cv::destroyAllWindows();
    return 0;
}

