#include <opencv2/opencv.hpp>
#include <iostream>
#include <vector>
#include <string>
#include <algorithm>
#include <filesystem>

namespace fs = std::filesystem;

int main(int argc, char** argv)
{
    if (argc < 2)
    {
        std::cout << "Usage: ./viewer <image_folder>" << std::endl;
        return -1;
    }

    std::string folder_path = argv[1];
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
        return -1;
    }

    cv::namedWindow("Image Sequence", cv::WINDOW_NORMAL);

    for (const auto& file : image_files)
    {
        cv::Mat image = cv::imread(file, cv::IMREAD_COLOR);

        if (image.empty())
        {
            std::cerr << "Failed to load: " << file << std::endl;
            continue;
        }

        cv::imshow("Image Sequence", image);

        int key = cv::waitKey(30);  // 30ms delay (~33fps)

        if (key == 27)  // ESC 키 종료
            break;
    }

    cv::destroyAllWindows();
    return 0;
}
