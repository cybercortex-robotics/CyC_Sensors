// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

// Driver: CP210x_Universal_Windows_Driver

#ifndef CGPS_H_
#define CGPS_H_

#include <fstream>
#include <random>
#include "CCycFilterBase.h"
#include "env/CGeolocation.h"
#include "os/CSingletonRegistry.h"
//#include "interfaces/gps_bricklet_api/gps.h"
#ifdef Build_Robot_BetaFlight
#include "CBetaFlightApi.h"
#endif

class UbloxGPS;

class CGpsFilter : public CCycFilterBase
{
public:
	enum GpsInterfaceType
	{
		Gps_API_SIM = 0,
		Gps_API_RS232 = 1,
		Gps_API_BRICK = 2,
		Gps_API_UBLOX = 3,
		Gps_API_BETAFLIGHT = 4,
	};
	static int StringToEnumType(const std::string& str_ctrl_name);

public:
	explicit CGpsFilter(CycDatablockKey key);
	explicit CGpsFilter(const ConfigFilterParameters& params);
	~CGpsFilter() override;

	bool enable() override;
	bool disable() override;

private:
	bool process() override;
    void loadFromDatastream(const std::string& datastream_entry, const std::string& db_root_path) override;

	std::string						readSerialLine();
	static std::vector<std::string>	splitLine(const std::string& line);

private:
	CyC_INT m_InterfaceType = Gps_API_SIM;
	CyC_INT m_portNr = -1;

	CycGps m_InitialGPS;
	bool m_IsGPSInitialized = false;

	// GPS simulation variables
	CCycFilterBase*					m_pStateSimFilter = nullptr;
	CyC_TIME_UNIT					m_lastTsState = 0;
	std::random_device				m_RandomDevice;		// Random device class instance, source of 'true' randomness for initializing random seed
	std::unique_ptr<std::mt19937>	m_RandomGen;		// Mersenne twister PRNG, initialized with seed from previous random device instance

	//CGpsBricklet				m_gpsBricklet;
	std::unique_ptr<UbloxGPS>	m_ublox_gps;

#ifdef Build_Robot_BetaFlight
	std::shared_ptr<CBetaFlightApi>	m_pBetaFlight;
#endif
};
#endif