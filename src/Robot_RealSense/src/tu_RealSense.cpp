// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CyC_TYPES.h"
#include <vector>
#include <iostream>
#include <filesystem>
#include <assert.h>
#include "sensors/CPinholeCameraSensorModel.h"
#include "CRealSense2Api.h"
#include "vision/CDepthImageProcessing.h"
#include "vision/CImageProcessing.h"
#include "env/CObjectClasses.h"

std::vector<std::pair<CyC_TIME_UNIT, CycImus>> logging_ts;

bool        bSave(false);
std::string sSaveFolder;
std::string sCam("rgb");
bool        bViewDepth(false);
bool        bViewDt(false);
int         nNumSamplesDt(0);

std::unique_ptr<CPinholeCameraSensorModel>  pCamSensorModel;
std::shared_ptr<CRealSense2Api>             m_RealSense2 = CRealSense2Api::create_instance();

CTimer timer;
cv::Point ptMouseDepth(0, 0);

void onMouse(CyC_INT event, CyC_INT x, CyC_INT y, CyC_INT, void*);
void cam_thread();

void showUsage()
{
    printf("\nUsage:\n"
        "tu_RealSense calibration_file.cal\n\n"
        "Options:\n"
        "  --save               # Save the IMU, RGB and Depth images to the specified folder (Kalibr format)\n"
        "  --cam [default: rgb] # Camera sensor [rgb, ir]\n"
        "  --depth              # View the depth image\n"
        "  --dt num_samples     # Prints the timestamps and dt for the first camera num_samples"
        "eg: tu_RealSense ../etc/calibration/cam/camera.cal\n");
    exit(1);
}

CyC_INT main(CyC_INT argc, char** argv)
{
    // Do not use scientific notation
    std::cout << std::fixed;
    std::cout << std::setprecision(6);
    
    if (argc < 2)
    {
        showUsage();
        return EXIT_SUCCESS;
    }

    for (CyC_INT i = 1; i < argc - 1; i++)
    {
        if (strcmp(argv[i], "--save") == 0)
        {
            bSave = true;
            sSaveFolder = argv[i + 1];
            ++i;
            continue;
        }
        else if (strcmp(argv[i], "--cam") == 0)
        {
            sCam = argv[i + 1];
            ++i;
            continue;
        }
        else if (strcmp(argv[i], "--depth") == 0)
        {
            bViewDepth = true;
            continue;
        }
        else if (strcmp(argv[i], "--dt") == 0)
        {
            bViewDt = true;
            nNumSamplesDt = std::atoi(argv[i + 1]);
            ++i;
            continue;
        }
    }

    // Check if folder exists
    if (bSave && !CFileUtils::FolderExist(sSaveFolder.c_str()))
    {
        std::cout << "Storage folder not found. Exiting." << std::endl;
        exit(EXIT_FAILURE);
    }

    // Check the camera sensor
    if (sCam != "rgb" && sCam != "ir")
    {
        std::cout << "ERROR: Unknown camera sensor " << sCam << ". Exiting." << std::endl;
        return EXIT_FAILURE;
    }

    // Load calibration data
    std::string sCalibrationFile = argv[argc - 1];
    if (!CFileUtils::FileExist(sCalibrationFile.c_str()))
    {
        std::cout << "ERROR: Camera calibration file not found. Exiting." << std::endl;
        return EXIT_FAILURE;
    }

    // Init camera
    pCamSensorModel = std::make_unique<CPinholeCameraSensorModel>(sCalibrationFile);

    m_RealSense2->set_image_stream(sCam == "ir" ? CRealSense2Api::ImageStream::Infrared : CRealSense2Api::ImageStream::Color);

    if (!m_RealSense2->start())
    {
        std::cout << "ERROR: Could not start RealSense2 camera. Exiting." << std::endl;
        return EXIT_FAILURE;
    }
    else
    {
        std::cout << "Started RealSense2 camera." << std::endl;
    }

    std::thread m_ImageThread = std::thread(&cam_thread);
    m_ImageThread.join();

    // Stop the realsense driver
    m_RealSense2->stop();

    return EXIT_SUCCESS;
}

void onMouse(CyC_INT event, CyC_INT x, CyC_INT y, CyC_INT, void*)
{
    ptMouseDepth.x = x;
    ptMouseDepth.y = y;
}

void cam_thread()
{
    CyC_INT idx = 0;
    char str[128];
    std::unique_ptr<std::ofstream> imu_writer;

    std::string sRgbFolder = sSaveFolder + "/cam0";
    std::string sDepthFolder = sSaveFolder + "/cam1";
    if (bSave)
    {
        for (const auto& entry : std::filesystem::directory_iterator(sSaveFolder))
            std::filesystem::remove_all(entry.path());

        if (!std::filesystem::create_directory(sRgbFolder) || !std::filesystem::create_directory(sDepthFolder))
        {
            std::cout << "ERROR: Storage subfolders could not be created. Exiting." << std::endl;
            return;
        }

        imu_writer = std::make_unique<std::ofstream>(sSaveFolder + "/imu0.csv");
        *imu_writer << "timestamp,omega_x,omega_y,omega_z,alpha_x,alpha_y,alpha_z" << std::endl;
    }

    if (bViewDepth)
        cv::namedWindow("depth");

    while (true)
    {
        timer.restart();
        CyC_TIME_UNIT ts_cam;
        cv::Mat img_rgb, img_depth_mm;
        CycImus imu_cache;

        //m_RealSense2->get_images(ts_cam, img_rgb, img_depth_mm);
        //m_RealSense2->get_imu_cache(imu_cache);
        m_RealSense2->get_rs_data(ts_cam, img_rgb, img_depth_mm, imu_cache);
        //std::cout << "[" << ts_cam << "] imus samples = " << imu_cache.size() << std::endl;
        std::cout << "Image channels: " << img_rgb.channels() << std::endl;

        // Check cam-imu synchronization
        if (bViewDt)
        {
            logging_ts.emplace_back(std::make_pair(ts_cam, imu_cache));
            if (logging_ts.size() == nNumSamplesDt)
            {
                CyC_TIME_UNIT prev_cam_ts = 0;
                CyC_TIME_UNIT prev_imu_ts = 0;
                for (const auto& ts_data : logging_ts)
                {
                    CyC_TIME_UNIT dt_cam = ts_data.first - prev_cam_ts;
                    prev_cam_ts = ts_data.first;
                    for (const auto& imu : ts_data.second)
                    {
                        CyC_TIME_UNIT dt_imu = imu.timestamp - prev_imu_ts;
                        prev_imu_ts = imu.timestamp;
                        std::cout << "[" << imu.timestamp << "] dt_imu = " << dt_imu << std::endl;
                    }
                    std::cout << "[" << ts_data.first << "] dt_cam = " << dt_cam << std::endl;
                }
                std::cout << "EXIT SUCESS - DT LOGGING" << std::endl;
                exit(EXIT_SUCCESS);
            }
        }

        if (!img_rgb.empty() && !img_depth_mm.empty())
        {
            if (bSave)
            {
                std::string str_ts_cam = std::to_string(ts_cam) + "000000";
                snprintf(str, sizeof(str) - 1, "%s/%s.png", sRgbFolder.c_str(), str_ts_cam.c_str());
                cv::imwrite(str, img_rgb);

                //snprintf(str, sizeof(str) - 1, "%s/%s.png", sDepthFolder.c_str(), str_ts_cam.c_str());
                //cv::imwrite(str, depth.clone());

                for (const auto& imu : imu_cache)
                {
                    std::string str_ts_imu = std::to_string(imu.timestamp) + "000000";
                    *imu_writer << str_ts_imu << "," << imu.gyro.x() << "," << imu.gyro.y() << "," << imu.gyro.z() << "," <<
                        imu.acc.x() << "," << imu.acc.y() << "," << imu.acc.z() << std::endl;
                }
            }

            // Show depth image
            if (bViewDepth && !img_depth_mm.empty())
            {
                cv::Mat img_depth_meter;

                img_depth_mm.convertTo(img_depth_meter, CV_32F, 0.001);

                cv::setMouseCallback("depth", onMouse, 0);
                float depth_meters = img_depth_meter.at<float>(ptMouseDepth.y, ptMouseDepth.x);

                float fDepthScaleFactor = 1000.f / 16.f;  // Factor used to convert from meters to depth in range of [0-255]
                cv::Mat imgR8UC1;
                img_depth_meter.convertTo(imgR8UC1, CV_8UC1, fDepthScaleFactor);

                snprintf(str, sizeof(str) - 1, "(%d, %d): %f", ptMouseDepth.x, ptMouseDepth.y, depth_meters);
                cv::putText(imgR8UC1, str, cv::Point(15, 20), cv::FONT_HERSHEY_SIMPLEX, 0.6, color::white, 1);

                cv::imshow("depth", imgR8UC1);
            }

            timer.stop();
            //std::cout << "Time: " << timer.getElapsedTimeMilliseconds() << "\tIMU samples: " << imu_cache.size() << std::endl;

            cv::imshow(sCam, img_rgb);
            cv::waitKey(1);
        }

        idx++;
    }
}
