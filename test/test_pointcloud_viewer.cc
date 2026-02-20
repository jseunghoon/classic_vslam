#include "pointcloud_viewer.h"
#include <vector>
#include <cmath>
#include <thread>
#include <chrono>
#include <cstdlib>
#include <iostream>

std::vector<PointXYZRGB> GeneratePoints(float offset) {
    std::vector<PointXYZRGB> points;
    points.reserve(628); 
    for (float theta = 0; theta < 6.28f; theta += 0.01f) {
        PointXYZRGB p;
        p.x = std::cos(theta + offset);
        p.y = std::sin(theta + offset);
        p.z = offset * 0.1f;
        //p.r = 1.0f; p.g = 0.5f; p.b = 0.2f;
        p.r = 255; p.g = 128; p.b = 51;
        points.push_back(p);
    }
    return points; // 여기서 반환되는 값은 '임시 객체'입니다.
}

int main()
{
    // 뷰어 생성자, 별도 쓰레드에서 뷰어 실행
    PointCloudViewer viewer1("Point Cloud Viewer 1", 1024, 768);
    PointCloudViewer viewer2("Point Cloud Viewer 2", 1024, 768);

    // // 1. 뷰어를 별도 쓰레드에서 실행
    // std::thread viewer_thread(&PointCloudViewer::Run, &viewer);

    // for data refresh counting
    static int update_cnt = 0;
    static auto last_update_time = std::chrono::high_resolution_clock::now();

    std::srand(std::time(nullptr));     // random seed
    float offset = 0.0f;                // data update
    while (!viewer1.WasStopped() || !viewer2.WasStopped())  {
        const int num_points = 5000;
        std::vector<PointXYZRGB> points(num_points);

        // 2. 랜덤 생성
        for (int i = 0; i < num_points; ++i) {
            points[i].x = 5.0f * (float(rand()) / RAND_MAX - 0.5f);
            points[i].y = 5.0f * (float(rand()) / RAND_MAX - 0.5f);
            points[i].z = 5.0f * (float(rand()) / RAND_MAX - 0.5f);

            // points[i].r = float(rand()) / RAND_MAX;
            // points[i].g = float(rand()) / RAND_MAX;
            // points[i].b = float(rand()) / RAND_MAX;
            points[i].r = rand() % 256;
            points[i].g = rand() % 256;
            points[i].b = rand() % 256;
        }

        std::vector<PointXYZRGB> points2;
        
        // 2. 시간에 따라 변화하는 포인트 생성
        for (float theta = 0; theta < 6.28f; theta += 0.05f) {
            PointXYZRGB p;
            p.x = std::cos(theta + offset);
            p.y = std::sin(theta + offset);
            p.z = std::sin(offset);
            // p.r = std::abs(std::sin(offset));
            // p.g = 0.5f;
            // p.b = 0.2f;
            p.r = int(std::abs(std::sin(offset)) * 256) % 256;
            p.g = 128;
            p.b = 51;
            points2.push_back(p);
        }

        // 3. 실시간 업데이트 호출
        viewer1.SetPointCloud(std::move(points));    // 임시 객체(r-value)임을 선언
        //viewer.SetPointCloud(GeneratePoints());    // 임시 객체(r-value)를 리턴하여 move를 사용하도록 함
        viewer2.SetPointCloud(std::move(points2));    // 임시 객체(r-value)임을 선언
        
        offset += 0.1f;
        std::this_thread::sleep_for(std::chrono::milliseconds(30));

        // 1초마다 업데이트 횟수 출력
        update_cnt++;
        auto now = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double> diff = now - last_update_time;
        if (diff.count() >= 1.0) {
            std::cout << ">>> [Main Data Update] " << update_cnt / diff.count() << " Hz" << std::endl;
            update_cnt = 0;
            last_update_time = now;
        }

        // 사용자가 창을 닫으면 루프 종료 (선택 사항)
        // if (특정 조건) break;
    }  // <--- 여기서 viewer 소멸자가 호출되며 쓰레드가 join됩니다. 안전하게 종료됨.

    // if (viewer_thread.joinable()) 
    //     viewer_thread.join();
    
    return 0;
}
