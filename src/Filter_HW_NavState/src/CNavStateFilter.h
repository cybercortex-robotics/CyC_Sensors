// Copyright (c) 2026 CyberCortex Robotics SRL. All rights reserved
// Author: Sorin Mihai Grigorescu

#ifndef CNavStateFilter_H_
#define CNavStateFilter_H_

#include "CyC_TYPES.h"
#include "CCycFilterBase.h"
#include "os/CSingletonRegistry.h"
#ifdef Build_Robot_BetaFlight
#include "CBetaFlightApi.h"
#endif

// Publishes the flight controller's own state estimate as a CycStateNavigation, read as it is (no filtering here).
// Only what the flight controller estimates is filled:
//   Body_W rotation         : INAV attitude estimator (MSP_ATTITUDE), roll, pitch, yaw [rad] in INAV's convention,
//                             not converted to the slam world
//   Body_W z, Velocity_W z  : INAV position estimator (MSP_ALTITUDE), baro + acc fused [m], [m/s]; z relative to INAV's zero
// Body_W x, y and Velocity_W x, y are not estimated and stay 0. tracking_state stays CyC_TRACKING_NO_IMAGES and
// EnuOrigin_LLA.fix_type stays -1, so the state is not taken for a tracked or GNSS driven pose.
class CNavStateFilter : public CCycFilterBase
{
public:
    enum NavStateApiType
    {
        NavState_API_UNDEFINED = -1,
        NavState_API_BETAFLIGHT = 0,
    };

public:
    explicit CNavStateFilter(CycDatablockKey _key);
    explicit CNavStateFilter(ConfigFilterParameters _params);
    ~CNavStateFilter() override;

    bool enable() override;
    bool disable() override;

private:
    bool        process() override;
    void        loadFromDatastream(const std::string& _datastream_entry, const std::string& _db_root_path) override;
    static int  StringToEnumType(const std::string& _str_type);

private:
    CyC_INT m_ApiType = NavState_API_UNDEFINED;

#ifdef Build_Robot_BetaFlight
    std::shared_ptr<CBetaFlightApi> m_pBetaFlight;
#endif
};

#endif /* CNavStateFilter_H_ */
