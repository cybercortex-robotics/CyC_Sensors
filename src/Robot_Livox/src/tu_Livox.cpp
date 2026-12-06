// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CyC_TYPES.h"
#include "CLivoxApi.h"
#include "os/CFileUtils.h"
#include "sensors/CLidarSensorModel.h"
#include "env/CObjectClasses.h"
#include <opencv2/imgproc.hpp>
#include <opencv2/highgui.hpp>

std::unique_ptr<CLidarSensorModel>  pLidarSensorModel;
std::shared_ptr<CLivoxApi>          m_Livox = CLivoxApi::create_instance();

void lidar_thread();

void showUsage()
{
    printf("\nUsage:\n"
        "tu_Livox calibration_file.cal\n\n"
        "eg: tu_Livox  ../etc/calibration/lidar/livox.cal\n");
    exit(1);
}

int main(CyC_INT argc, char** argv)
{
    // Do not use scientific notation
    std::cout << std::fixed;
    std::cout << std::setprecision(6);
    
    if (argc < 2)
    {
        showUsage();
        return EXIT_SUCCESS;
    }

    // Load calibration data
    std::string sCalibrationFile = argv[argc - 1];
    if (!CFileUtils::FileExist(sCalibrationFile.c_str()))
    {
        std::cout << "ERROR: Camera calibration file not found. Exiting." << std::endl;
        return EXIT_FAILURE;
    }

    // Init lidar
    pLidarSensorModel = std::make_unique<CLidarSensorModel>(sCalibrationFile);

    if (!m_Livox->start(pLidarSensorModel->config_file()))
    {
        std::cout << "ERROR: Could not start the Livox lidar. Exiting." << std::endl;
        return EXIT_FAILURE;
    }
    else
    {
        std::cout << "Started the Livox lidar." << std::endl;
    }

    std::thread m_LidarThread = std::thread(&lidar_thread);
    m_LidarThread.join();

    // Stop the realsense driver
    m_Livox->stop();

    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    std::cout << "EXIT SUCCESS" << std::endl;
    return EXIT_SUCCESS;
}

void lidar_thread()
{
    cv::Scalar m_TextColor = CV_RGB(20, 20, 255);
    CyC_INT m_nTextOffsetY = 17;
    
    while (m_Livox->isRunning())
    {
        CyC_TIME_UNIT ts; CycVoxels voxels;
		m_Livox->get_voxels(ts, voxels);

        cv::Mat dst = cv::Mat::zeros(800, 800, CV_8UC3);
        
        // Draw voxels
        cv::Vec2f center{ dst.rows / 2.f, dst.cols / 2.f };
        float scale = 60.f;
        for (auto const& vx : voxels)
        {
            cv::Vec2f pt{ vx.pt3d.x(), vx.pt3d.y() };
            const cv::Vec2f point = center + (pt * scale);
            cv::circle(dst, cv::Point{ (int)point[0], (int)point[1] }, 1, color::lidar, -1);
        }

        // Draw axes convention
        cv::Point2f ptOrg(center);
        cv::Point2f ptX = cv::Point2f(ptOrg.x + 70, ptOrg.y);
        cv::Point2f ptY = cv::Point2f(ptOrg.x, ptOrg.y - 70);
        cv::arrowedLine(dst, ptOrg, ptX, color::x_axis, 2);
        cv::arrowedLine(dst, ptOrg, ptY, color::y_axis, 2);
        cv::circle(dst, ptOrg, 5, color::z_axis, -1);

        char str[64];
        snprintf(str, sizeof(str) - 1, "No voxels: %zd", voxels.size());
        cv::putText(dst, str, cv::Point(5, m_nTextOffsetY * 3), cv::FONT_HERSHEY_PLAIN, 1.5, color::blue, 1);

        cv::imshow("Livox", dst);
        cv::waitKey(1);

        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    std::cout << "Lidar thread exiting..." << std::endl;
}
