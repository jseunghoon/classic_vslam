#ifndef TIMER_UTIL_H
#define TIMER_UTIL_H

#include <chrono>
#include <iostream>
#include <string>
#include <vector>

class ScopedTimer
{
public:
    ScopedTimer(const std::string& name)
        : name_(name),
          start_(std::chrono::high_resolution_clock::now())
    {}

    ~ScopedTimer()
    {
        auto end = std::chrono::high_resolution_clock::now();
        auto duration =
            std::chrono::duration_cast<std::chrono::microseconds>(end - start_);

        std::cout << name_
                  << " took "
                  << duration.count()
                  << " us" << std::endl;
    }

private:
    std::string name_;
    std::chrono::high_resolution_clock::time_point start_;
};


class Stopwatch {
public:
    Stopwatch() : is_running_(false) {}
    Stopwatch(bool start) : is_running_(false) {if (start == true) Start();}
    Stopwatch(const std::string& name) : name_(name), is_running_(false) {}
    Stopwatch(const std::string& name, bool start) : name_(name), is_running_(false) {if (start == true) Start();}

    // 측정 시작
    void Start() {
        start_time_ = std::chrono::high_resolution_clock::now();
        last_time_ = start_time_;
        is_running_ = true;
    }

    // 중간 지점 측정 (직전 Lap/Start 지점으로부터의 간격 반환)
    double Lap(const std::string& label = "") {
        if (!is_running_) {
            std::cerr << "Stopwatch not started!\n";
            return 0.0;
        }

        auto now = std::chrono::high_resolution_clock::now();
        std::chrono::duration<double, std::milli> delta = now - last_time_;
        last_time_ = now;
        
        double elapsed = delta.count();
        if (!label.empty()) {
            std::cout << "[Lap] " << label << ": " << elapsed << " ms" << std::endl;
        }
        return elapsed;
    }

    // 최종 종료 (시작점부터 현재까지의 전체 시간 반환)
    double End(const std::string& label = "Total") {
        if (!is_running_) {
            std::cerr << "Stopwatch not started!\n";
            return 0.0;
        }

        end_time_ = std::chrono::high_resolution_clock::now();
        is_running_ = false;
        
        std::chrono::duration<double, std::milli> total = end_time_ - start_time_;
        double elapsed = total.count();
        
        if (!label.empty()) {
            std::cout << "[End] " << label << ": " << elapsed << " ms" << std::endl;
        }
        return elapsed;
    }

    // 현재까지의 총 누적 시간 반환
    double GetTotalElapsedMs() const {
        auto current_end = is_running_ ? std::chrono::high_resolution_clock::now() : end_time_;
        return std::chrono::duration<double, std::milli>(current_end - start_time_).count();
    }

private:
    std::chrono::time_point<std::chrono::high_resolution_clock> start_time_;
    std::chrono::time_point<std::chrono::high_resolution_clock> end_time_;
    std::chrono::time_point<std::chrono::high_resolution_clock> last_time_;
    std::string name_;
    bool is_running_;
};

#endif // TIMER_UTIL_H

