// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CLivoxApi.h"
#include "livox_lidar_def.h"
#include "livox_lidar_api.h"
#include <iostream>
#include "os/CFileUtils.h"
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <unistd.h>
#include <arpa/inet.h>
#endif

void CLivoxApi::PointCloudStaticProxy(uint32_t handle, const uint8_t dev_type, LivoxLidarEthernetPacket* data, void* client_data)
{
    CLivoxApi* self = static_cast<CLivoxApi*>(client_data);
    if (self)
        self->PointCloudCallback(handle, dev_type, data);
}

void CLivoxApi::PointCloudCallback(uint32_t handle, uint8_t dev_type, LivoxLidarEthernetPacket* data)
{
    if (data == nullptr)
        return;
    
    CyC_TIME_UNIT ts;
    uint64_t timestamp_ns;
    memcpy(&timestamp_ns, data->timestamp, sizeof(uint64_t));
    std::chrono::nanoseconds duration_ns(timestamp_ns);
    auto duration_ms = std::chrono::duration_cast<std::chrono::milliseconds>(duration_ns);
    ts = duration_ms.count();

    //printf("PCD handle: %u, timestamp: %lu, data_num: %d, data_type: %d, length: %d, frame_counter: %d\n",
    //    handle, timestamp_ns, data->dot_num, data->data_type, data->length, data->frame_cnt);

    if (data->data_type == kLivoxLidarCartesianCoordinateHighData)
    {
        LivoxLidarCartesianHighRawPoint* p_point_data = (LivoxLidarCartesianHighRawPoint*)data->data;
        for (uint32_t i = 0; i < data->dot_num; i++)
        {
            //p_point_data[i].x;
            //p_point_data[i].y;
            //p_point_data[i].z;
            //printf("%" PRId32 ", %" PRId32 ", %" PRId32 "\n", p_point_data[i].x, p_point_data[i].y, p_point_data[i].z);
            m_GlobalPcd.emplace_back(CycVoxel(static_cast<float>(p_point_data[i].x) * 0.001f, 
                static_cast<float>(p_point_data[i].y) * 0.001f, 
                static_cast<float>(p_point_data[i].z) * 0.001f));
        }
    }
    else if (data->data_type == kLivoxLidarCartesianCoordinateLowData)
    {
        LivoxLidarCartesianLowRawPoint* p_point_data = (LivoxLidarCartesianLowRawPoint*)data->data;
    }
    else if (data->data_type == kLivoxLidarSphericalCoordinateData)
    {
        LivoxLidarSpherPoint* p_point_data = (LivoxLidarSpherPoint*)data->data;
    }

    if (m_GlobalPcd.size() >= 20000)
    {
        {
            std::lock_guard<std::mutex> lock(m_MutexLidar);
            m_TsLidar = ts;
            m_LidarVoxels = std::move(m_GlobalPcd); 
            m_VoxelsReady = true;
        }
        m_CondLidar.notify_one();
        m_GlobalPcd.clear();
    }
}

void CLivoxApi::ImuDataCallback(uint32_t handle, const uint8_t dev_type, LivoxLidarEthernetPacket* data, void* client_data)
{
    if (data == nullptr)
        return;
    
    //printf("Imu data callback handle:%u, data_num:%u, data_type:%u, length:%u, frame_counter:%u.\n",
    //    handle, data->dot_num, data->data_type, data->length, data->frame_cnt);
}

// void OnLidarSetIpCallback(livox_vehicle_status status, uint32_t handle, uint8_t ret_code, void*) {
//   if (status == kVehicleStatusSuccess) {
//     printf("lidar set ip slot: %d, ret_code: %d\n",
//       slot, ret_code);
//   } else if (status == kVehicleStatusTimeout) {
//     printf("lidar set ip number timeout\n");
//   }
// }

void CLivoxApi::WorkModeCallback(livox_status status, uint32_t handle, LivoxLidarAsyncControlResponse* response, void* client_data)
{
    if (response == nullptr)
        return;
    
    printf("WorkModeCallback, status:%u, handle:%u, ret_code:%u, error_key:%u",
        status, handle, response->ret_code, response->error_key);

}

void CLivoxApi::RebootCallback(livox_status status, uint32_t handle, LivoxLidarRebootResponse* response, void* client_data)
{
    if (response == nullptr)
        return;
    
    printf("RebootCallback, status:%u, handle:%u, ret_code:%u",
        status, handle, response->ret_code);
}

void CLivoxApi::SetIpInfoCallback(livox_status status, uint32_t handle, LivoxLidarAsyncControlResponse* response, void* client_data)
{
    if (response == nullptr)
        return;
    
    printf("LivoxLidarIpInfoCallback, status:%u, handle:%u, ret_code:%u, error_key:%u",
        status, handle, response->ret_code, response->error_key);

    if (response->ret_code == 0 && response->error_key == 0)
        LivoxLidarRequestReboot(handle, CLivoxApi::RebootCallback, nullptr);
}

void CLivoxApi::QueryInternalInfoCallback(livox_status status, uint32_t handle, LivoxLidarDiagInternalInfoResponse* response, void* client_data)
{
    if (status != kLivoxLidarStatusSuccess)
    {
        printf("Query lidar internal info failed.\n");
        QueryLivoxLidarInternalInfo(handle, CLivoxApi::QueryInternalInfoCallback, nullptr);
        return;
    }

    if (response == nullptr)
        return;

    uint8_t host_point_ipaddr[4]{ 0 };
    uint16_t host_point_port = 0;
    uint16_t lidar_point_port = 0;

    uint8_t host_imu_ipaddr[4]{ 0 };
    uint16_t host_imu_data_port = 0;
    uint16_t lidar_imu_data_port = 0;

    uint16_t off = 0;
    for (uint8_t i = 0; i < response->param_num; ++i)
    {
        LivoxLidarKeyValueParam* kv = (LivoxLidarKeyValueParam*)&response->data[off];
        if (kv->key == kKeyLidarPointDataHostIpCfg)
        {
            memcpy(host_point_ipaddr, &(kv->value[0]), sizeof(uint8_t) * 4);
            memcpy(&(host_point_port), &(kv->value[4]), sizeof(uint16_t));
            memcpy(&(lidar_point_port), &(kv->value[6]), sizeof(uint16_t));
        }
        else if (kv->key == kKeyLidarImuHostIpCfg)
        {
            memcpy(host_imu_ipaddr, &(kv->value[0]), sizeof(uint8_t) * 4);
            memcpy(&(host_imu_data_port), &(kv->value[4]), sizeof(uint16_t));
            memcpy(&(lidar_imu_data_port), &(kv->value[6]), sizeof(uint16_t));
        }
        off += sizeof(uint16_t) * 2;
        off += kv->length;
    }

    printf("Host point cloud ip addr:%u.%u.%u.%u, host point cloud port:%u, lidar point cloud port:%u.\n",
        host_point_ipaddr[0], host_point_ipaddr[1], host_point_ipaddr[2], host_point_ipaddr[3], host_point_port, lidar_point_port);

    printf("Host imu ip addr:%u.%u.%u.%u, host imu port:%u, lidar imu port:%u.\n",
        host_imu_ipaddr[0], host_imu_ipaddr[1], host_imu_ipaddr[2], host_imu_ipaddr[3], host_imu_data_port, lidar_imu_data_port);
}

void CLivoxApi::LidarInfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info, void* client_data)
{
    CLivoxApi* self = static_cast<CLivoxApi*>(client_data);

    if (!self || !info)
    {
        printf("lidar info change callback failed, the info is nullptr.\n");
        return;
    }
    printf("LidarInfoChangeCallback Lidar handle: %u SN: %s\n", handle, info->sn);

    // set the work mode to kLivoxLidarNormal, namely start the lidar
    SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, CLivoxApi::WorkModeCallback, nullptr);

    QueryLivoxLidarInternalInfo(handle, CLivoxApi::QueryInternalInfoCallback, nullptr);

    // LivoxLidarIpInfo lidar_ip_info;
    // strcpy(lidar_ip_info.ip_addr, "192.168.1.10");
    // strcpy(lidar_ip_info.net_mask, "255.255.255.0");
    // strcpy(lidar_ip_info.gw_addr, "192.168.1.1");
    // SetLivoxLidarLidarIp(handle, &lidar_ip_info, SetIpInfoCallback, nullptr);

    self->m_LidarConnected = true;
}

void CLivoxApi::LivoxLidarPushMsgCallback(const uint32_t handle, const uint8_t dev_type, const char* info, void* client_data)
{
    struct in_addr tmp_addr;
    tmp_addr.s_addr = handle;
    char ip_str[INET_ADDRSTRLEN] = { 0 };
    inet_ntop(AF_INET, &tmp_addr, ip_str, sizeof(ip_str));
    std::cout << "handle: " << handle << ", ip: " << ip_str << ", push msg info: " << std::endl;
    std::cout << info << std::endl;
    return;
}


bool CLivoxApi::start(const std::string& _config_file)
{
    if (m_bRunning)
        return true;

    if (init_livox(_config_file))
    {
        m_bRunning = true;
        return true;
    }

    return false;
}

bool CLivoxApi::stop()
{
    if (!m_bRunning)
        return true;

    shutdown_livox();
    m_bRunning = false;
    return true;
}

bool CLivoxApi::init_livox(const std::string& _config_file)
{
    if (!CFileUtils::FileExist(_config_file.c_str()))
    {
        spdlog::error("CLivoxApi::init_livox(): config_file does not exists");
        shutdown_livox();
        return false;
    }

    // If I don't disable the logger, the application crashes
    DisableLivoxSdkConsoleLogger();
    
    if (!LivoxLidarSdkInit(_config_file.c_str()))
    {
        spdlog::error("CLivoxApi::init_livox(): Livox SDK init failed");
        shutdown_livox();
        return false;
    }

    // REQUIRED, to get point cloud data via 'PointCloudCallback'
    SetLivoxLidarPointCloudCallBack(CLivoxApi::PointCloudStaticProxy, this);

    // OPTIONAL, to get imu data via 'ImuDataCallback'
    // some lidar types DO NOT contain an imu component
    SetLivoxLidarImuDataCallback(CLivoxApi::ImuDataCallback, nullptr);

    SetLivoxLidarInfoCallback(CLivoxApi::LivoxLidarPushMsgCallback, nullptr);

    // REQUIRED, to get a handle to targeted lidar and set its work mode to NORMAL
    SetLivoxLidarInfoChangeCallback(CLivoxApi::LidarInfoChangeCallback, this);

    // Wait up to 10 seconds for discovery
    int timeout = 100; // 100 * 100ms = 10 seconds
    while (!m_LidarConnected && timeout-- > 0)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

    return m_LidarConnected;
}

void CLivoxApi::shutdown_livox()
{
    LivoxLidarSdkUninit();
}

void CLivoxApi::get_voxels(CyC_TIME_UNIT& _out_ts, CycVoxels& _out_voxels)
{
    std::unique_lock<std::mutex> lk(m_MutexLidar);

    // If data is already ready, this won't even sleep. 
    // If not, it sleeps for UP TO 100ms.
    bool data_arrived = m_CondLidar.wait_for(lk, std::chrono::milliseconds(100), 
                                           [this] { return m_VoxelsReady; });

    if (!data_arrived) {
        // Log a warning: "LiDAR data timeout"
        return;
    }
    
    _out_ts = m_TsLidar;
    _out_voxels = std::move(m_LidarVoxels); // Fast pointer swap
    m_VoxelsReady = false; // Reset for next packet
}
