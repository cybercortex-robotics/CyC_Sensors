// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#include "CGpsFilter.h"
#include "api/rs232/rs232.h"
#include <os/CCsvReader.h>
#include "api/ublox_gps/UbloxGPS.h"

#define DYNALO_EXPORT_SYMBOLS
#include <dynalo/symbol_helper.hpp>

DYNALO_EXPORT CyC_FILTER_TYPE DYNALO_CALL getFilterType()
{
	CycDatablockKey key;
	return CGpsFilter(key).getFilterType();
}

DYNALO_EXPORT CCycFilterBase* DYNALO_CALL createFilter(const ConfigFilterParameters _params)
{
	return new CGpsFilter(_params);
}

CGpsFilter::CGpsFilter(CycDatablockKey key) :
    CCycFilterBase(key)
{
	// Assign the filter type, input type and output type
	setFilterType("CyC_GPS_FILTER_TYPE");
	m_OutputDataType = CyC_GPS;
}

CGpsFilter::CGpsFilter(const ConfigFilterParameters& params) :
    CCycFilterBase(params)
{
	// Assign the filter type, input type and output type
	setFilterType("CyC_GPS_FILTER_TYPE");
	m_OutputDataType = CyC_GPS;

	if (!m_CustomParameters["interface"].empty())
	{
		m_InterfaceType = StringToEnumType(m_CustomParameters["interface"]);
	}
	else
	{
		spdlog::warn("Filter [{}-{}]: CGpsFilter: No gps interface type defined. Switching to simulation.", getFilterKey().nCoreID, getFilterKey().nFilterID);
		m_InterfaceType = Gps_API_SIM;
	}

	if (m_InterfaceType == Gps_API_RS232 || m_InterfaceType == Gps_API_UBLOX)
	{
		const std::string& port = m_CustomParameters["port"];
		if (port.empty())
		{
			spdlog::error("Filter [{}-{}]: CGpsFilter: port number undefined.", getFilterKey().nCoreID, getFilterKey().nFilterID);
		}
		else
		{
			try
			{
				m_portNr = std::stoi(port);
			}
			catch (const std::exception&)
			{
				spdlog::error("Filter [{}-{}]: CGpsFilter: port must be a numeric index (Windows: COM<N+1>), got '{}'.", getFilterKey().nCoreID, getFilterKey().nFilterID, port);
			}
		}
	}

	// Register the BetaFlight robot API (shared with e.g. the barometer filter)
	if (m_InterfaceType == Gps_API_BETAFLIGHT && params.pSingletonRegistry != nullptr)
	{
#ifdef Build_Robot_BetaFlight
		if (params.pSingletonRegistry->get<CBetaFlightApi>() == nullptr)
			params.pSingletonRegistry->registerInstance<CBetaFlightApi>();
		m_pBetaFlight = params.pSingletonRegistry->get<CBetaFlightApi>();
#else
		spdlog::error("Filter [{}-{}]: CGpsFilter: betaflight interface selected but Robot_BetaFlight is not built.", getFilterKey().nCoreID, getFilterKey().nFilterID);
#endif
	}

	// Simulation params
	m_RandomGen = std::make_unique<std::mt19937>(m_RandomDevice());
}

CGpsFilter::~CGpsFilter()
{
	if (m_bIsEnabled)
		disable();
}

bool CGpsFilter::enable()
{
	if (!isNetworkFilter() && !isReplayFilter())
	{
		if (m_InterfaceType == Gps_API_SIM)
		{
			for (const CycInputSource& src : this->getInputSources())
			{
				if (src.pCycFilter->getFilterType() == CStringUtils::CyC_HashFunc("CyC_VEHICLE_STATE_ESTIMATION_FILTER_TYPE"))
					m_pStateSimFilter = src.pCycFilter;
				else if (src.pCycFilter->getFilterType() == CStringUtils::CyC_HashFunc("CyC_VEHICLE_SIMULATION_FILTER_TYPE"))
					m_pStateSimFilter = src.pCycFilter;
			}
		}
		else if (m_InterfaceType == Gps_API_RS232)
		{
			const char mode[] = { '8','N','1', 0 };
			const bool gps_connected = !RS232_OpenComport(m_portNr, 9600, mode, 0);

			if (!gps_connected)
			{
				spdlog::error("Filter [{}-{}]: CGps::Can't open port {}", getFilterKey().nCoreID, getFilterKey().nFilterID, m_portNr);
				m_bIsEnabled = false;
				return false;
			}
		}
		else if (m_InterfaceType == Gps_API_BRICK)
		{
			/*if (!m_gpsBricklet.setup(1000)) 
			{
				spdlog::error("Filter[{}-{}]: Can't setup brick imu.");
				return false;
			}

			std::this_thread::sleep_for(std::chrono::seconds(1));
			m_gpsBricklet.start();*/
		}
		else if (m_InterfaceType == Gps_API_UBLOX)
		{
			m_ublox_gps = std::make_unique<UbloxGPS>();
			if (!m_ublox_gps->begin(m_portNr))
			{
				spdlog::error("Filter [{}-{}]: CGpsFilter: Can't start u-blox GPS on port index {}", getFilterKey().nCoreID, getFilterKey().nFilterID, m_portNr);
				m_ublox_gps.reset();
				m_bIsEnabled = false;
				return false;
			}
		}
		else if (m_InterfaceType == Gps_API_BETAFLIGHT)
		{
#ifdef Build_Robot_BetaFlight
			if (m_pBetaFlight == nullptr)
			{
				spdlog::error("Filter [{}-{}]: CGpsFilter: BetaFlight API not available.", getFilterKey().nCoreID, getFilterKey().nFilterID);
				m_bIsEnabled = false;
				return false;
			}

			const std::string port = m_CustomParameters["port"];
			if (port.empty())
			{
				spdlog::error("Filter [{}-{}]: CGpsFilter: No BetaFlight port defined.", getFilterKey().nCoreID, getFilterKey().nFilterID);
				m_bIsEnabled = false;
				return false;
			}

			// init() is idempotent, so it is safe even if another filter (e.g. barometer) already connected
			if (!m_pBetaFlight->init(port.c_str()))
			{
				spdlog::error("Filter [{}-{}]: CGpsFilter: Can't open BetaFlight port {}", getFilterKey().nCoreID, getFilterKey().nFilterID, port);
				m_bIsEnabled = false;
				return false;
			}
#else
			spdlog::error("Filter [{}-{}]: CGpsFilter: betaflight interface selected but Robot_BetaFlight is not built.", getFilterKey().nCoreID, getFilterKey().nFilterID);
			m_bIsEnabled = false;
			return false;
#endif
		}
	}

	spdlog::info("Filter [{}-{}]: CGps::enable() successful", getFilterKey().nCoreID, getFilterKey().nFilterID);

	m_bIsEnabled = true;
	return true;
}


bool CGpsFilter::disable()
{
	if (isRunning())
		stop();

	if (!isNetworkFilter() && m_InterfaceType == Gps_API_RS232 && m_portNr >= 0)
		RS232_CloseComport(m_portNr);

	m_bIsEnabled = false;
	return true;
}


bool CGpsFilter::process()
{
	bool bReturn(false);
	CycGps gps;
	
	if (m_InterfaceType == Gps_API_SIM)
	{
		// Simulate GPS
		if (m_pStateSimFilter == nullptr)
		{
			gps.latitude = 45.f;
			gps.longitude = 25.f;
			gps.altitude = 0.f;
			bReturn = true;
		}
		else
		{
			const auto tsState = m_pStateSimFilter->getTimestampStop();
			
			if (tsState > m_lastTsState)
			{
				CycState state;
				if (m_pStateSimFilter->getData(state))
				{
					// instance of class std::normal_distribution with specific mean and stddev
					std::normal_distribution<float> p_lat(0.f, 1.5f);
					std::normal_distribution<float> p_lon(0.f, 1.5f);

					// The offset is added because the UTM coordinates
					// can't be negative.
					const float x_offset = 10000.F;
					const float y_offset = 10000.F;

					state.x_hat[0] += p_lat(*m_RandomGen);
					state.x_hat[1] += p_lon(*m_RandomGen);

					Eigen::Vector2f sim_gps = CGeolocation::utm2gps(state.x_hat[0] + x_offset, state.x_hat[1] + y_offset, 0.F);
					gps.latitude = sim_gps.x();
					gps.longitude = sim_gps.y();
					gps.altitude = 0.f;
					bReturn = true;
				}
			}
		}
	}
	else if (m_InterfaceType == Gps_API_RS232)
	{
		std::this_thread::sleep_for(std::chrono::microseconds(10));
		std::string line = readSerialLine();

		if (line.find("$GNGGA") != std::string::npos)
		{
			std::vector<std::string> vec = splitLine(line);

			if (isdigit(vec[2][0]) && isdigit(vec[4][0]) && isdigit(vec[9][0])) // lat, lng and altitude sit at positions 2,4 and 9 in $GNGGA sentence
			{
				gps.latitude = CGeolocation::nmea2Deg(stof(vec[2]));
				gps.longitude = CGeolocation::nmea2Deg(stof(vec[4]));
				gps.altitude = stof(vec[9]);

				bReturn = true;
			}
		}

		//else if (line.find("$GNRMC") != std::string::npos) {
		//	std::vector<std::string> vec = splitLine(line);
		//	if (isdigit(vec[7][0])) {  // speeds sits at positions 7 in $GNRMC sentence
		//		m_GpsData.speed = stof(vec[7]) * 1.852; //knots to kmh
		//	}
		//}
	}
	else if (m_InterfaceType == Gps_API_BRICK)
	{
		/*const auto ts = std::chrono::duration_cast<std::chrono::milliseconds>(
			std::chrono::high_resolution_clock::now().time_since_epoch()).count();

		if ((ts - m_lastTsState) > 10)
		{
			m_lastTsState = ts;

			m_gpsBricklet.lock();
			const CGpsBricklet::gps_data gpsData = m_gpsBricklet.getData();
			m_gpsBricklet.unlock();

			gps.lat = gpsData.lat;
			gps.lng = gpsData.lng;
			gps.alt = gpsData.alt;

			bReturn = true;
		}*/
	}
	else if (m_InterfaceType == Gps_API_UBLOX && m_ublox_gps != nullptr)
	{
		auto data = m_ublox_gps->getData();
		if (data)
		{
			//gps.timestamp = data->date;
			gps.latitude = data->lat;
			gps.longitude = data->lng;
			gps.altitude = data->alt;
			gps.num_satellites = data->num_sat;
			gps.fix_type = static_cast<int>(data->fix_type);

			bReturn = true;
		}
	}
	else if (m_InterfaceType == Gps_API_BETAFLIGHT)
	{
#ifdef Build_Robot_BetaFlight
		const CycGps data = m_pBetaFlight->get_latest_gps();
		if (data.timestamp >= 0 && data.fix_type > 0)
		{
			gps = data;
			bReturn = true;
		}
#endif
	}

	if (bReturn)
	{
		if (!m_IsGPSInitialized)
		{
			m_IsGPSInitialized = true;
			m_InitialGPS = gps;
		}

		// gps.baseLat = m_InitialGPS.lat;
		// gps.baseLng = m_InitialGPS.lng;
		// gps.baseAlt = m_InitialGPS.alt;

		//spdlog::info("Latitude, longitude: {}, {}", gps.lat, gps.lng);
		//spdlog::info("Altitude: {}", gps.alt);

		updateData(gps);
	}

    return bReturn;
}

void CGpsFilter::loadFromDatastream(const std::string& datastream_entry, const std::string& db_root_path)
{
	// Set the processing flag
	m_bIsProcessing = true;

	csv::reader::row row;
	row.parse_line(datastream_entry, ',');

	//timestamp_start,timestamp_stop,sampling_time,lat,lng,alt
	enum { TS_STOP, SAMPLING_TIME, TS_GPS, LAT, LNG, ALT, NUM_SATELLITES, FIX_TYPE, NUM };
	if (row.size() < NUM)
	{
		spdlog::error("Filter [{}-{}]: Wrong number of columns. {} provided, but expected {}", getFilterKey().nCoreID, getFilterKey().nFilterID, row.size(), NUM + 1);
		return;
	}

	CycGps gps;

	const auto tTimestampStop  = row.get<CyC_TIME_UNIT>(TS_STOP);
    const auto tSamplingTime   = row.get<CyC_TIME_UNIT>(SAMPLING_TIME);
    const auto tTimestampStart = tTimestampStop - tSamplingTime;
    
	gps.timestamp = row.get<CyC_TIME_UNIT>(TS_GPS);
	gps.latitude = row.get<double>(LAT);
	gps.longitude = row.get<double>(LNG);
	gps.altitude = row.get<double>(ALT);
	gps.num_satellites = row.get<int>(NUM_SATELLITES);
	gps.fix_type = row.get<int>(FIX_TYPE);

	if (!m_IsGPSInitialized)
	{
		m_IsGPSInitialized = true;
		m_InitialGPS = gps;
	}

	updateData(gps, std::unordered_map<CycDatablockKey, CyC_TIME_UNIT>(), tTimestampStart, tTimestampStop, tSamplingTime);

	// Unset the processing flag
	m_bIsProcessing = false;
}

std::string CGpsFilter::readSerialLine()
{
	unsigned char ch = 0;
	std::string line;

	while (ch != 10)
		if (RS232_PollComport(m_portNr, &ch, 1))
			line += ch;

	return line;
}

std::vector<std::string> CGpsFilter::splitLine(const std::string& line)
{
	std::stringstream sstream(line);
	std::vector<std::string> vec;
	std::string temp;
	while (getline(sstream, temp, ','))
		vec.push_back(temp);
	return vec;
}

int CGpsFilter::StringToEnumType(const std::string& str_ctrl_name)
{
	if (str_ctrl_name.compare("sim") == 0)
		return Gps_API_SIM;
	else if (str_ctrl_name.compare("rs232") == 0)
		return Gps_API_RS232;
	else if (str_ctrl_name.compare("brick") == 0)
		return Gps_API_BRICK;
	else if (str_ctrl_name == "ublox")
		return Gps_API_UBLOX;
	else if (str_ctrl_name == "betaflight")
		return Gps_API_BETAFLIGHT;

	return Gps_API_SIM;
}
