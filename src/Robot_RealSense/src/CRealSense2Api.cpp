// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CRealSense2Api.h"
#include <opencv2/imgproc.hpp>

#define MAX_IMU_CACHE   100
#define DEPTH_UNITS_M   0.001f  // Z16 unit = 1 mm: CV_16U depth downstream is millimetres
#define CAM_FPS         15
#define AUTO_EXPOSURE   true
#define RGB_EXPOSURE    50.f    // UVC units of 100 us: 5 ms, short enough to freeze motion
#define RGB_GAIN        64.f    // compensates the short exposure; raise if the image is too dark
#define IR_EXPOSURE     5000.f  // stereo module units of 1 us: 5 ms, as RGB_EXPOSURE
#define IR_GAIN         64.f    // compensates the short exposure; raise if the image is too dark

bool CRealSense2Api::start()
{
    if (m_bRunning)
        return true;

    if (init_rs())
        m_bRunning = true;
    
    return m_bRunning;
}

bool CRealSense2Api::stop()
{
    if (!m_bRunning)
        return true;

    m_bRunning = false;
	return true;
}

rs2_vector CRealSense2Api::interpolateMeasure(const double target_time,
    const rs2_vector current_data, const double current_time,
    const rs2_vector prev_data, const double prev_time)
{
    // If there are not previous information, the current data is propagated
    if (prev_time == 0 || current_time == prev_time || target_time >= current_time)
        return current_data;

    if (target_time <= prev_time) 
        return prev_data;

    rs2_vector increment;
    rs2_vector value_interp;

    increment.x = current_data.x - prev_data.x;
    increment.y = current_data.y - prev_data.y;
    increment.z = current_data.z - prev_data.z;

    double factor = (target_time - prev_time) / (current_time - prev_time);

    value_interp.x = static_cast<float>(prev_data.x + increment.x * factor);
    value_interp.y = static_cast<float>(prev_data.y + increment.y * factor);
    value_interp.z = static_cast<float>(prev_data.z + increment.z * factor);

    // zero interpolation
    //value_interp = current_data;

    return value_interp;
}

bool CRealSense2Api::init_rs()
{
    rs2::context ctx;
    rs2::device_list devices = ctx.query_devices();
    if (devices.size() == 0)
    {
        spdlog::error("No device connected");
        return false;
    }
    rs2::device dev = devices[0];

    // Get the sensors by their hardware index
    std::vector<rs2::sensor> sensors = dev.query_sensors();

    if (sensors.size() < 3)
    {
        spdlog::error("This device does not have enough sensors (Missing IMU?)");
        return false;
    }

    // Assign to class members
    m_depth_sensor = sensors[0]; // Stereo Module
    m_color_sensor = sensors[1]; // RGB Camera
    m_imu_sensor = sensors[2]; // Motion Module (IMU)

    spdlog::info("Sensors identified:");
    spdlog::info("  0: {}", m_depth_sensor.get_info(RS2_CAMERA_INFO_NAME));
    spdlog::info("  1: {}", m_color_sensor.get_info(RS2_CAMERA_INFO_NAME));
    spdlog::info("  2: {}", m_imu_sensor.get_info(RS2_CAMERA_INFO_NAME));

    // Enable Global Time for all to ensure a common clock
    for (auto& s : sensors)
    {
        if (s.supports(RS2_OPTION_GLOBAL_TIME_ENABLED))
        {
            spdlog::info("Setting RS2_OPTION_GLOBAL_TIME_ENABLED to true for the {}.", s.get_info(RS2_CAMERA_INFO_NAME));
            s.set_option(RS2_OPTION_GLOBAL_TIME_ENABLED, 1.0f);
        }
    }

    // --- Step 3: Find Stream Profiles ---

    // 1. Find RGB Profile (640x360, CAM_FPS, BGR8)
    rs2::stream_profile color_profile;
    for (auto& p : m_color_sensor.get_stream_profiles())
    {
        auto v = p.as<rs2::video_stream_profile>();
        if (v && v.width() == 640 && v.height() == 360 && v.fps() == CAM_FPS && v.format() == RS2_FORMAT_BGR8)
        {
            color_profile = p;
            break;
        }
    }

    // 2. Find Depth Profile (640x360, CAM_FPS, Z16)
    rs2::stream_profile depth_profile;
    for (auto& p : m_depth_sensor.get_stream_profiles())
    {
        auto v = p.as<rs2::video_stream_profile>();
        if (v && v.width() == 640 && v.height() == 360 && v.fps() == CAM_FPS && v.format() == RS2_FORMAT_Z16)
        {
            depth_profile = p;
            break;
        }
    }

    // 3. Find left IR Profile (640x360, CAM_FPS, Y8)
    rs2::stream_profile ir_profile;
    for (auto& p : m_depth_sensor.get_stream_profiles())
    {
        auto v = p.as<rs2::video_stream_profile>();
        if (v && v.stream_type() == RS2_STREAM_INFRARED && v.stream_index() == 1 &&
            v.width() == 640 && v.height() == 360 && v.fps() == CAM_FPS && v.format() == RS2_FORMAT_Y8)
        {
            ir_profile = p;
            break;
        }
    }

    // 4. Find IMU Profiles (Accel and Gyro)
    rs2::stream_profile accel_profile;
    rs2::stream_profile gyro_profile;
    for (auto& p : m_imu_sensor.get_stream_profiles())
    {
        if (p.format() == RS2_FORMAT_MOTION_XYZ32F)
        {
            if (p.stream_type() == RS2_STREAM_ACCEL) 
                accel_profile = p;
            if (p.stream_type() == RS2_STREAM_GYRO)  
                gyro_profile = p;
        }
    }

    // The image comes from the RGB camera, or from the left IR imager of the stereo module
    const bool bInfrared = (m_ImageStream == ImageStream::Infrared);
    const rs2::stream_profile image_profile = bInfrared ? ir_profile : color_profile;
    rs2::sensor& image_sensor = bInfrared ? m_depth_sensor : m_color_sensor;
    const char* sImage = bInfrared ? "IR" : "RGB";

    // --- Verification Check ---
    if (!image_profile || !depth_profile || !accel_profile || !gyro_profile)
    {
        spdlog::error("Could not find the requested stream profiles!");
        return false;
    }

    spdlog::info("Profiles successfully matched.");

    // Depth in millimetres, so the raw Z16 frame is passed on without conversion
    if (m_depth_sensor.supports(RS2_OPTION_DEPTH_UNITS))
        m_depth_sensor.set_option(RS2_OPTION_DEPTH_UNITS, DEPTH_UNITS_M);

    // IR image: emitter off, the projector dots move with the camera and would be tracked as features. RGB image: on, for
    // the depth. Set explicitly in both modes, as the exposure below
    if (m_depth_sensor.supports(RS2_OPTION_EMITTER_ENABLED))
        m_depth_sensor.set_option(RS2_OPTION_EMITTER_ENABLED, bInfrared ? 0.f : 1.f);

    // RGB image: the stereo module only serves the depth, so it returns to auto exposure after a fixed IR run
    if (!bInfrared && m_depth_sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
        m_depth_sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, 1.f);

    // Image exposure. Auto: the camera adapts to the light, but lengthens the exposure (motion blur) when it is dark.
    // Fixed: the exposure and gain defines, no blur, but only as bright as they make it. Set explicitly in both modes:
    // the options persist on the device while it is powered, across runs.
    if (image_sensor.supports(RS2_OPTION_ENABLE_AUTO_EXPOSURE))
        image_sensor.set_option(RS2_OPTION_ENABLE_AUTO_EXPOSURE, AUTO_EXPOSURE ? 1.f : 0.f);

    // Hold CAM_FPS in both modes: with the priority on, auto exposure may lower the frame rate in low light
    if (image_sensor.supports(RS2_OPTION_AUTO_EXPOSURE_PRIORITY))
        image_sensor.set_option(RS2_OPTION_AUTO_EXPOSURE_PRIORITY, 0.f);

    if (AUTO_EXPOSURE)
    {
        spdlog::info("{} exposure: auto", sImage);
    }
    else
    {
        if (image_sensor.supports(RS2_OPTION_EXPOSURE))
        {
            const float fExposure = bInfrared ? IR_EXPOSURE : RGB_EXPOSURE;
            const rs2::option_range range = image_sensor.get_option_range(RS2_OPTION_EXPOSURE);
            image_sensor.set_option(RS2_OPTION_EXPOSURE, std::clamp(fExposure, range.min, range.max));
            spdlog::info("{} exposure: {} (range {} .. {})", sImage, image_sensor.get_option(RS2_OPTION_EXPOSURE), range.min, range.max);
        }
        if (image_sensor.supports(RS2_OPTION_GAIN))
        {
            const float fGain = bInfrared ? IR_GAIN : RGB_GAIN;
            const rs2::option_range range = image_sensor.get_option_range(RS2_OPTION_GAIN);
            image_sensor.set_option(RS2_OPTION_GAIN, std::clamp(fGain, range.min, range.max));
            spdlog::info("{} gain: {} (range {} .. {})", sImage, image_sensor.get_option(RS2_OPTION_GAIN), range.min, range.max);
        }
    }

    // --- Step 5: Start Sensors with Independent Callbacks ---

    // 1. Start IMU with its dedicated callback
    m_imu_sensor.open({ accel_profile, gyro_profile });
    m_imu_sensor.start([this](rs2::frame f) { this->imu_callback(f); });

    // 2. Start Video sensors with their dedicated callback
    if (bInfrared)
        m_depth_sensor.open({ depth_profile, ir_profile });
    else
        m_depth_sensor.open(depth_profile);
    m_depth_sensor.start([this](rs2::frame f) { this->video_callback(f); });

    if (!bInfrared)
    {
        m_color_sensor.open(color_profile);
        m_color_sensor.start([this](rs2::frame f) { this->video_callback(f); });
    }

    spdlog::info("Sensors started with independent threads.");


    // --- Step 6: Extract Hardware Parameters ---

    // 1. Get Intrinsics from the Image Profile
    auto image_video_profile = image_profile.as<rs2::video_stream_profile>();
    auto intrinsics = image_video_profile.get_intrinsics();

    this->width_img = intrinsics.width;
    this->height_img = intrinsics.height;

    spdlog::info("{} intrinsics: fx {} fy {} cx {} cy {} dist {} {} {} {} {}", sImage,
        intrinsics.fx, intrinsics.fy, intrinsics.ppx, intrinsics.ppy,
        intrinsics.coeffs[0], intrinsics.coeffs[1], intrinsics.coeffs[2], intrinsics.coeffs[3], intrinsics.coeffs[4]);

    // 2. Get Depth Scale from the Depth Sensor
    // Depth scale is used to convert the raw 16-bit integers to meters (usually 0.001)
    if (auto ds = m_depth_sensor.as<rs2::depth_sensor>())
    {
        this->depth_scale = ds.get_depth_scale();
    }
    else
    {
        spdlog::error("Selected sensor is not a depth sensor");
        return false;
    }

    spdlog::info("Hardware parameters: {}x{}, Scale: {}", width_img, height_img, depth_scale);



    // Initialize the align object. 
    // RS2_STREAM_COLOR tells the SDK to warp the depth map to match the RGB camera's field of view.
    // The left IR needs none: the depth is computed in its pixel grid.
    if (!bInfrared)
    {
        this->align_to = RS2_STREAM_COLOR;
        this->align = std::make_unique<rs2::align>(align_to);

        spdlog::info("Aligner initialized to RS2_STREAM_COLOR.");
    }

    return true;
}

void CRealSense2Api::get_images(CyC_TIME_UNIT& _out_ts, cv::Mat& _out_img_rgb, cv::Mat& _out_img_depth)
{
    rs2::frameset fs;

    // 1. Wait for a frameset from the syncer
    {
        std::unique_lock<std::mutex> lk(m_MutexQueue_Image);
        if (!cond_image_rec.wait_for(lk, std::chrono::milliseconds(100), [this] { return m_image_ready; }))
            return;
        
        fs = m_synced_frameset;
        _out_ts = static_cast<CyC_TIME_UNIT>(timestamp_image);
        m_image_ready = false;
    }

    // CRITICAL: If fs is empty for any reason, stop here
    if (!fs) 
        return;

    // 2. Align Depth to Color. The left IR is already in the depth pixel grid
    // Note: If align fails, it returns an empty frameset
    const bool bInfrared = (m_ImageStream == ImageStream::Infrared);
    rs2::frameset processed = bInfrared ? fs : align->process(fs);
    if (!processed) return;

    // 3. SAFE EXTRACTION
    // first_or_default() returns NULL if the stream is missing (prevents crash)
    rs2::video_frame image_frame = bInfrared ? processed.get_infrared_frame(1) : rs2::video_frame(processed.first_or_default(align_to));
    rs2::depth_frame depth_frame = processed.get_depth_frame();

    // 4. NULL CHECKS (The most important part for stability)
    if (!image_frame || !depth_frame)
        return;

    // 5. Dimension checks
    // Ensure the hardware frame actually matches the OpenCV buffer size
    if (image_frame.get_width() != width_img || image_frame.get_height() != height_img)
        return;

    // 6. Convert to OpenCV
    try
    {
        if (bInfrared)
        {
            // Three channels: the consumers see the same image type for both streams
            cv::Mat im_ir(cv::Size(width_img, height_img), CV_8UC1, (void*)(image_frame.get_data()), cv::Mat::AUTO_STEP);
            cv::cvtColor(im_ir, _out_img_rgb, cv::COLOR_GRAY2BGR);
        }
        else
        {
            cv::Mat im_rgb(cv::Size(width_img, height_img), CV_8UC3, (void*)(image_frame.get_data()), cv::Mat::AUTO_STEP);
            im_rgb.copyTo(_out_img_rgb);
        }

        // Raw Z16 in millimetres, read per keypoint downstream: no full-frame float conversion
        cv::Mat depth_16u(cv::Size(width_img, height_img), CV_16U, (void*)(depth_frame.get_data()), cv::Mat::AUTO_STEP);
        if (std::abs(depth_scale - DEPTH_UNITS_M) < 1e-6f)
            depth_16u.copyTo(_out_img_depth);
        else
            depth_16u.convertTo(_out_img_depth, CV_16U, depth_scale / DEPTH_UNITS_M);   // the device kept another unit

    }
    catch (const std::exception& e)
    {
        spdlog::error("{}", e.what());
        return;
    }
}

void CRealSense2Api::get_imu_cache(CycImus& _out_imu_cache)
{
    std::unique_lock<std::mutex> lock(m_MutexQueue_Imu);
    _out_imu_cache.clear();

    if (v_gyro_data_IMU.empty())
    {
        m_imu_ready = false;
        return;
    }

    for (size_t i = 0; i < v_gyro_data_IMU.size(); ++i)
    {
        Eigen::Vector3f acc(v_accel_data_sync_IMU[i].x, v_accel_data_sync_IMU[i].y, v_accel_data_sync_IMU[i].z);
        Eigen::Vector3f gyro(v_gyro_data_IMU[i].x, v_gyro_data_IMU[i].y, v_gyro_data_IMU[i].z);

        CyC_TIME_UNIT ts_ms = static_cast<CyC_TIME_UNIT>(v_gyro_timestamp_IMU[i] * SEC2MSEC);
        _out_imu_cache.emplace_back(CycImu(acc, gyro, ts_ms));
    }

    // Clear the internal vectors after the copy
    v_gyro_data_IMU.clear();
    v_gyro_timestamp_IMU.clear();
    v_accel_data_sync_IMU.clear();
    v_accel_timestamp_sync_IMU.clear();

    m_imu_ready = false;
}

void CRealSense2Api::get_imu_cache(const CyC_TIME_UNIT& _image_ts, CycImus& _out_imu_cache)
{
    std::unique_lock<std::mutex> lock(m_MutexQueue_Imu);
    _out_imu_cache.clear();

    if (v_gyro_data_IMU.empty())
    {
        m_imu_ready = false;
        return;
    }

    auto it = v_gyro_data_IMU.begin();
    auto it_ts = v_gyro_timestamp_IMU.begin();
    auto it_acc = v_accel_data_sync_IMU.begin();

    // Only take IMU data that is older than or equal to the image timestamp
    while (it_ts != v_gyro_timestamp_IMU.end())
    {
        double current_imu_ts_ms = (*it_ts) * SEC2MSEC;

        if (current_imu_ts_ms <= _image_ts)
        {
            Eigen::Vector3f acc(it_acc->x, it_acc->y, it_acc->z);
            Eigen::Vector3f gyro(it->x, it->y, it->z);

            _out_imu_cache.emplace_back(CycImu(acc, gyro, static_cast<CyC_TIME_UNIT>(current_imu_ts_ms)));

            // Remove from internal deques as we "consume" it
            it = v_gyro_data_IMU.erase(it);
            it_ts = v_gyro_timestamp_IMU.erase(it_ts);
            it_acc = v_accel_data_sync_IMU.erase(it_acc);
        }
        else
        {
            // This IMU data is "from the future" relative to the image, 
            // leave it in the deque for the next frame.
            break;
        }
    }

    // Only set to false if the buffer is empty.
    // If it's not empty, it means we have "future" IMU data ready for the next call.
    if (v_gyro_data_IMU.empty())
        m_imu_ready = false;
    else
        m_imu_ready = true;
}

void CRealSense2Api::get_rs_data(CyC_TIME_UNIT& _out_ts, cv::Mat& _out_img_rgb, cv::Mat& _out_img_depth, CycImus& _out_imu_cache)
{
    get_images(_out_ts, _out_img_rgb, _out_img_depth);
    get_imu_cache(_out_ts, _out_imu_cache);
}

void CRealSense2Api::video_callback(const rs2::frame& frame)
{
    // We only care about video frames (Color/Depth) here
    if (!frame.as<rs2::video_frame>())
        return;

    // Push the individual frame into the syncer
    m_syncer(frame);

    // Poll the syncer to see if it has successfully matched Color + Depth
    rs2::frameset fs;
    if (m_syncer.poll_for_frames(&fs))
    {
        std::unique_lock<std::mutex> lock_img(m_MutexQueue_Image);

        const rs2_timestamp_domain domain = fs.get_frame_timestamp_domain();
        if (domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME)
        {
            // Sensor hardware clock, mapped onto the PC clock (same time base as the IMU) [ms]
            timestamp_image = fs.get_timestamp();
            //spdlog::info("CRealSense2Api::video_callback(): [CAM] Uses SENSOR time");
        }
        else if (domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
        {
            // FALLBACK: System Time
            timestamp_image = fs.get_timestamp();
            static std::once_flag s_cam_pc_time_warned;
            std::call_once(s_cam_pc_time_warned, [] {
                spdlog::warn("CRealSense2Api::video_callback(): [CAM] Uses PC time");
            });
        }
        else
        {
            // Raw hardware clock (time since device boot), sent before the PC clock mapping is ready: skip
            return;
        }

        m_synced_frameset = fs;
        m_image_ready = true;

        lock_img.unlock();
        cond_image_rec.notify_one();
    }
}

void CRealSense2Api::imu_callback(const rs2::frame& frame)
{
    auto m_frame = frame.as<rs2::motion_frame>();
    if (!m_frame)
        return;

    // Stall diagnostics: no motion frames at all, vs frames arriving but dropped below for their clock domain
    static auto s_tLastFrame = std::chrono::steady_clock::now();
    const auto t_now = std::chrono::steady_clock::now();
    const auto gap_ms = std::chrono::duration_cast<std::chrono::milliseconds>(t_now - s_tLastFrame).count();
    s_tLastFrame = t_now;
    if (gap_ms > 100)
        spdlog::warn("CRealSense2Api::imu_callback(): no motion frame for {} ms (next: {}, domain {})", gap_ms,
                     m_frame.get_profile().stream_name(), rs2_timestamp_domain_to_string(m_frame.get_frame_timestamp_domain()));


    std::unique_lock<std::mutex> lock(m_MutexQueue_Imu);

    // The RSUSB backend provides no IMU metadata, so the IMU hardware clock is read through get_timestamp()
    double ts;
    const rs2_timestamp_domain domain = m_frame.get_frame_timestamp_domain();
    if (domain == RS2_TIMESTAMP_DOMAIN_GLOBAL_TIME)
    {
        // Sensor hardware clock, mapped onto the PC clock (same time base as the camera)
        ts = m_frame.get_timestamp() * 1e-3;
        //spdlog::info("CRealSense2Api::imu_callback(): [IMU] Uses SENSOR time");
    }
    else if (domain == RS2_TIMESTAMP_DOMAIN_SYSTEM_TIME)
    {
        // FALLBACK: System Time
        ts = m_frame.get_timestamp() * 1e-3;
        static std::once_flag s_imu_pc_time_warned;
        std::call_once(s_imu_pc_time_warned, [] {
            spdlog::warn("CRealSense2Api::imu_callback(): [IMU] Uses PC time");
        });
    }
    else
    {
        // Raw hardware clock (time since device boot), sent before the PC clock mapping is ready: skip
        static int s_nDropped = 0;
        if ((s_nDropped++ % 100) == 0)
            spdlog::warn("CRealSense2Api::imu_callback(): dropped motion frame #{} in domain {}", s_nDropped, rs2_timestamp_domain_to_string(domain));
        return;
    }

    rs2_vector data = m_frame.get_motion_data();

    if (m_frame.get_profile().stream_name() == "Gyro")
    {
        v_gyro_data_IMU.push_back(data);
        v_gyro_timestamp_IMU.push_back(ts);

        // Interpolate Accel to match this Gyro timestamp
        rs2_vector interp_acc = interpolateMeasure(ts,
            current_accel_data, current_accel_timestamp,
            prev_accel_data, prev_accel_timestamp);

        v_accel_data_sync_IMU.push_back(interp_acc);
        v_accel_timestamp_sync_IMU.push_back(ts);

        // Only a gyro frame adds a sample to the cache. An accel frame only updates the interpolation history:
        // flagging it as ready would make the consumer poll an empty cache until the next gyro frame
        m_imu_ready = true;
    }
    else if (m_frame.get_profile().stream_name() == "Accel")
    {
        // Update history for interpolation
        prev_accel_timestamp = current_accel_timestamp;
        prev_accel_data = current_accel_data;

        current_accel_data = data;
        current_accel_timestamp = ts;
    }

    // Keep the sliding window from growing infinitely
    while (v_gyro_data_IMU.size() > MAX_IMU_CACHE)
    {
        v_gyro_data_IMU.pop_front();
        v_gyro_timestamp_IMU.pop_front();
        v_accel_data_sync_IMU.pop_front();
        v_accel_timestamp_sync_IMU.pop_front();
    }

    if (m_imu_ready)
        cond_imu_rec.notify_one();
}
