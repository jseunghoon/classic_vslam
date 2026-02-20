#pragma once

#include <vector>
#include <mutex>
#include <thread>
#include <atomic>
#include <string>

// struct PointXYZRGB
// {
//     float x, y, z;
//     float r, g, b;
// };

struct PointXYZRGB
{
    float x, y, z;
    uint8_t r, g, b;
};

class PointCloudViewer
{
public:
    PointCloudViewer(std::string window_name, int width = 1024, int height = 768);
    ~PointCloudViewer(); // 소멸자 추가

    void Stop(); // 외부에서 명시적으로 종료할 때

    void SetPointCloud(const std::vector<PointXYZRGB>& points);
    void SetPointCloud(std::vector<PointXYZRGB>&& points);

    void Run();   // viewer 실행

    bool WasStopped() const { return stopped_; } // 종료 여부 확인 함수

private:
    int width_;
    int height_;
    std::atomic<bool> stopped_ = false; // 종료 상태 플래그, 여러 쓰레드에서 접근
    std::string window_name_; // 창 이름 저장용
    std::thread viewer_thread_; // viewer thread id

    // double buffering
    std::mutex mtx_; // 뮤텍스
    bool update_available_;
    std::vector<PointXYZRGB> points_;       // rendering only
    std::vector<PointXYZRGB> write_buffer_; // 데이터 수신 전용
};
