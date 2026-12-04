// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// https://elcharolin.wordpress.com/2017/09/06/transforming-a-depth-map-into-a-3d-point-cloud/
//
// Coordinate system for D435i:
// https://github.com/IntelRealSense/librealsense/blob/master/doc/d435i.md#sensor-origin-and-coordinate-system

#ifndef CRealSense2API_H_
#define CRealSense2API_H_

#include "CyC_TYPES.h"
#include <fstream>
#include <opencv2/core.hpp>
#include <opencv2/highgui.hpp>
#include "os/CSingletonBase.h"
#include "os/CTimer.h"
#include "librealsense2/rs.hpp"
#include "librealsense2/rsutil.h"
#include "sensors/CPinholeCameraSensorModel.h"

class CRealSense2Api : public CSingletonBase
{
public:
	friend class CSingletonRegistry;

	// Image returned by get_images(). Infrared: left IR imager, global shutter, same pixel grid as the depth
	enum class ImageStream { Color, Infrared };

	~CRealSense2Api() {};

	// Singleton type
	static const char* getType()
	{
		return "CyC_ROBOT_TYPE_REALSENSE";
	}

	// Singleton registry function
	static std::unique_ptr<CRealSense2Api> create_instance()
	{
		return std::unique_ptr<CRealSense2Api>{new CRealSense2Api()};
	}

	bool start();
	bool stop();
	bool isRunning() { return m_bRunning; }
	void set_image_stream(const ImageStream _stream) { m_ImageStream = _stream; }	// Call before start()

	void get_rs_data(CyC_TIME_UNIT& _out_ts, cv::Mat& _out_img_rgb, cv::Mat& _out_img_depth, CycImus& _out_imu_cache);
	void get_imu_cache(CycImus& _out_imu_cache);
	void get_imu_cache(const CyC_TIME_UNIT& _image_ts, CycImus& _out_imu_cache);
	void get_images(CyC_TIME_UNIT& _out_ts, cv::Mat& _out_img_rgb, cv::Mat& _out_img_depth);

	bool imu_ready() { std::unique_lock<std::mutex> lk(m_MutexQueue_Imu); return m_imu_ready; };
	bool image_ready() { std::unique_lock<std::mutex> lk(m_MutexQueue_Image); return m_image_ready; };

private:
	CRealSense2Api() {};

	bool init_rs();
	void imu_callback(const rs2::frame& frame);
	void video_callback(const rs2::frame& frame);

	static rs2_vector interpolateMeasure(const double target_time, const rs2_vector current_data, 
		const double current_time, const rs2_vector prev_data, const double prev_time);

private:
	bool m_bRunning = false;
	ImageStream m_ImageStream = ImageStream::Color;
	
	// Sensors
	rs2::sensor m_depth_sensor;
	rs2::sensor m_color_sensor;
	rs2::sensor m_imu_sensor;

	// Frame Storage 
	rs2::frame last_color_frame;
	rs2::frame last_depth_frame;

	// Intrinsics
	int width_img = 0;
	int height_img = 0;
	float depth_scale = 0.0f;

	// Syncers and Aligners
	rs2::syncer m_syncer;
	std::unique_ptr<rs2::align> align;
	rs2_stream align_to = RS2_STREAM_COLOR;

	// Synchronization primitives
	std::mutex m_MutexQueue_Image;          // Protects access to the frameset and timestamp
	std::condition_variable cond_image_rec; // Notifies the main thread when a new image is ready

	// State variables
	bool m_image_ready = false;             // Flag to indicate new data is available
	double timestamp_image = 0;             // Stores the latest hardware timestamp

	// This stores the matched pair of Depth + Color frames
	rs2::frameset m_synced_frameset;



	// IMU Synchronization
	std::mutex m_MutexQueue_Imu;
	std::condition_variable cond_imu_rec;
	bool m_imu_ready = false;

	// IMU Buffers
	std::deque<rs2_vector> v_gyro_data_IMU;
	std::deque<double> v_gyro_timestamp_IMU;
	std::deque<rs2_vector> v_accel_data_sync_IMU;
	std::deque<double> v_accel_timestamp_sync_IMU;

	// IMU State Tracking for Interpolation
	rs2_vector current_accel_data = { 0,0,0 };
	double current_accel_timestamp = 0.0;
	rs2_vector prev_accel_data = { 0,0,0 };
	double prev_accel_timestamp = 0.0;
};

#endif /* CRealSense2API_H_ */
