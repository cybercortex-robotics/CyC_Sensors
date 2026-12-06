// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#ifndef CLivoxApi_H_
#define CLivoxApi_H_

#include "CyC_TYPES.h"
#include "os/CSingletonBase.h"
#include "livox_lidar_def.h"
#include "livox_lidar_api.h"

class CLivoxApi : public CSingletonBase
{
public:
	friend class CSingletonRegistry;

	~CLivoxApi() {};

	// Singleton type
	static const char* getType()
	{
		return "CyC_ROBOT_TYPE_LIVOX";
	}

	// Singleton registry function
	static std::unique_ptr<CLivoxApi> create_instance()
	{
		return std::unique_ptr<CLivoxApi>{new CLivoxApi()};
	}

	bool start(const std::string& _config_file);
	bool stop();
	bool isRunning() { return m_bRunning; }

	void get_voxels(CyC_TIME_UNIT& _out_ts, CycVoxels& _out_voxels);

private:
	CLivoxApi() {};

	bool init_livox(const std::string& _config_file);
	void shutdown_livox();

	static void PointCloudStaticProxy(uint32_t handle, const uint8_t dev_type, LivoxLidarEthernetPacket* data, void* client_data);
	void PointCloudCallback(uint32_t handle, uint8_t dev_type, LivoxLidarEthernetPacket* data);
	static void ImuDataCallback(uint32_t handle, const uint8_t dev_type, LivoxLidarEthernetPacket* data, void* client_data);
	static void LidarInfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info, void* client_data);
	static void LivoxLidarPushMsgCallback(const uint32_t handle, const uint8_t dev_type, const char* info, void* client_data);
	static void WorkModeCallback(livox_status status, uint32_t handle, LivoxLidarAsyncControlResponse* response, void* client_data);
	static void RebootCallback(livox_status status, uint32_t handle, LivoxLidarRebootResponse* response, void* client_data);
	static void SetIpInfoCallback(livox_status status, uint32_t handle, LivoxLidarAsyncControlResponse* response, void* client_data);
	static void QueryInternalInfoCallback(livox_status status, uint32_t handle, LivoxLidarDiagInternalInfoResponse* response, void* client_data);

private:
	std::atomic<bool> m_LidarConnected{false};
	bool m_bRunning = false;
	
	CycVoxels m_GlobalPcd;
	CycVoxels m_LidarVoxels;

	bool m_VoxelsReady = false;
	CyC_TIME_UNIT m_TsLidar = 0; // Stores the latest hardware timestamp
	std::mutex m_MutexLidar;
	std::condition_variable m_CondLidar; // Notifies the main thread when new lidar voxels are ready
};

#endif /* CLivoxApi_H_ */
