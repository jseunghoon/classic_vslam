#include "pointcloud_viewer.h"
#include <pangolin/pangolin.h>
#include <mutex>
#include <thread>
#include <algorithm>
#include "timer_util.h"

PointCloudViewer::PointCloudViewer(std::string window_name, int width, int height)
    : window_name_(window_name), width_(width), height_(height), update_available_(false)
{
    // 뷰어를 별도 쓰레드에서 실행
    viewer_thread_ = std::thread(&PointCloudViewer::Run, this);
}

PointCloudViewer::~PointCloudViewer() {
    Stop(); // 객체 파괴 시 쓰레드 정리
}

void PointCloudViewer::Stop() {
    stopped_ = true; // 루프 탈출 신호
    if (viewer_thread_.joinable()) {
        viewer_thread_.join(); // 쓰레드가 끝날 때까지 대기
    }
}

// Pointcloud Copy
void PointCloudViewer::SetPointCloud(const std::vector<PointXYZRGB>& points)
{
    std::lock_guard<std::mutex> lock(mtx_);
    write_buffer_ = points;
    update_available_ = true;
}

// 데이터를 복사하는 대신 Move 시맨틱을 사용하여 비용 최소화
// points_와 swap하는 것은 Viewer Loop의 역할
void PointCloudViewer::SetPointCloud(std::vector<PointXYZRGB>&& points) {
    std::lock_guard<std::mutex> lock(mtx_);
    write_buffer_ = std::move(points); // 소유권 이전 (복사 X)
    update_available_ = true;
}

void PointCloudViewer::Run()
{
    pangolin::CreateWindowAndBind(window_name_, width_, height_);
    glEnable(GL_DEPTH_TEST);

    pangolin::OpenGlRenderState s_cam(
        pangolin::ProjectionMatrix(width_, height_, 500, 500, width_/2, height_/2, 0.1, 1000),
        pangolin::ModelViewLookAt(0, -5, -10, 0, 0, 0, pangolin::AxisY)
    );

    pangolin::View& d_cam = pangolin::CreateDisplay()
        .SetBounds(0.0, 1.0, 0.0, 1.0)
        .SetHandler(new pangolin::Handler3D(s_cam));

    // // FPS 계산용 변수
    // auto last_time = std::chrono::high_resolution_clock::now();
    // int frame_count = 0;

    while (!pangolin::ShouldQuit() && !stopped_)
    {
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
        d_cam.Activate(s_cam);

        // 새로운 데이터가 있다면 포인터 스왑 (최소한의 Critical Section)
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (update_available_) {
                points_.swap(write_buffer_);
                update_available_ = false;
            }
        }

        //Stopwatch sw(true);  // auto start

        glPointSize(3);
        glBegin(GL_POINTS);
        for (const auto& p : points_)
        {
            //glColor3f(p.r, p.g, p.b);
            glColor3ub(p.r, p.g, p.b);
            glVertex3f(p.x, p.y, p.z);
        }
        glEnd();
        //sw.Lap("glBegin - glEnd");

        pangolin::FinishFrame();

        // 약 60~100 FPS 정도로 제한 (CPU 부하 감소)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));

        // // std::this_thread::yield(); // 다른 쓰레드(Main 등)에게 CPU 자원을 양보함
        // // --- FPS 계산 로직 ---
        // frame_count++;
        // auto current_time = std::chrono::high_resolution_clock::now();
        // std::chrono::duration<double> elapsed = current_time - last_time;

        // if (elapsed.count() >= 1.0) { // 1초마다 출력
        //     std::cout << "[Viewer] FPS: " << frame_count / elapsed.count() << " | Points: " << points_.size() << std::endl;
        //     frame_count = 0;
        //     last_time = current_time;
        // }
    }

    // 루프를 빠져나왔다는 것은 사용자가 창을 닫았다는 뜻
    stopped_ = true; 
}
