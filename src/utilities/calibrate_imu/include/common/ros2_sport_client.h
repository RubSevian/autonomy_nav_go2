/**
 * @file ros2_sport_client.h
 * @brief Ros2 sport client interfaces, state and value helpers.
 */
#ifndef COMMON__ROS2_SPORT_CLIENT_H_
#define COMMON__ROS2_SPORT_CLIENT_H_
#include <iostream>
#include <vector>
#include "nlohmann/json.hpp"
#include "unitree_api/msg/request.hpp"


#pragma pack(1)
const int32_t ROBOT_SPORT_API_ID_DAMP = 1001;
const int32_t ROBOT_SPORT_API_ID_BALANCESTAND = 1002;
const int32_t ROBOT_SPORT_API_ID_STOPMOVE = 1003;
const int32_t ROBOT_SPORT_API_ID_STANDUP = 1004;
const int32_t ROBOT_SPORT_API_ID_STANDDOWN = 1005;
const int32_t ROBOT_SPORT_API_ID_RECOVERYSTAND = 1006;
const int32_t ROBOT_SPORT_API_ID_EULER = 1007;
const int32_t ROBOT_SPORT_API_ID_MOVE = 1008;
const int32_t ROBOT_SPORT_API_ID_SIT = 1009;
const int32_t ROBOT_SPORT_API_ID_RISESIT = 1010;
const int32_t ROBOT_SPORT_API_ID_SWITCHGAIT = 1011;
const int32_t ROBOT_SPORT_API_ID_TRIGGER = 1012;
const int32_t ROBOT_SPORT_API_ID_BODYHEIGHT = 1013;
const int32_t ROBOT_SPORT_API_ID_FOOTRAISEHEIGHT = 1014;
const int32_t ROBOT_SPORT_API_ID_SPEEDLEVEL = 1015;
const int32_t ROBOT_SPORT_API_ID_HELLO = 1016;
const int32_t ROBOT_SPORT_API_ID_STRETCH = 1017;
const int32_t ROBOT_SPORT_API_ID_TRAJECTORYFOLLOW = 1018;
const int32_t ROBOT_SPORT_API_ID_CONTINUOUSGAIT = 1019;
const int32_t ROBOT_SPORT_API_ID_CONTENT = 1020;
const int32_t ROBOT_SPORT_API_ID_WALLOW = 1021;
const int32_t ROBOT_SPORT_API_ID_DANCE1 = 1022;
const int32_t ROBOT_SPORT_API_ID_DANCE2 = 1023;
const int32_t ROBOT_SPORT_API_ID_GETBODYHEIGHT = 1024;
const int32_t ROBOT_SPORT_API_ID_GETFOOTRAISEHEIGHT = 1025;
const int32_t ROBOT_SPORT_API_ID_GETSPEEDLEVEL = 1026;
const int32_t ROBOT_SPORT_API_ID_SWITCHJOYSTICK = 1027;
const int32_t ROBOT_SPORT_API_ID_POSE = 1028;
const int32_t ROBOT_SPORT_API_ID_SCRAPE = 1029;
const int32_t ROBOT_SPORT_API_ID_FRONTFLIP = 1030;
const int32_t ROBOT_SPORT_API_ID_FRONTJUMP = 1031;
const int32_t ROBOT_SPORT_API_ID_FRONTPOUNCE = 1032;

typedef struct
{
  float timeFromStart;
  float x;
  float y;
  float yaw;
  float vx;
  float vy;
  float vyaw;
} PathPoint;

/**
 * @brief Sport API request encoder; publication remains the caller responsibility.
 */
class SportClient
{
public:
    /**
     * @brief Encode the Damp Sport API request for publication by the caller.
     * @details Sport API identifier: 1001.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Damp(unitree_api::msg::Request & req);

    /**
     * @brief Encode the BalanceStand Sport API request for publication by the caller.
     * @details Sport API identifier: 1002.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void BalanceStand(unitree_api::msg::Request & req);

    /**
     * @brief Encode the StopMove Sport API request for publication by the caller.
     * @details Sport API identifier: 1003.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void StopMove(unitree_api::msg::Request & req);

    /**
     * @brief Encode the StandUp Sport API request for publication by the caller.
     * @details Sport API identifier: 1004.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void StandUp(unitree_api::msg::Request & req);

    /**
     * @brief Encode the StandDown Sport API request for publication by the caller.
     * @details Sport API identifier: 1005.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void StandDown(unitree_api::msg::Request & req);

    /**
     * @brief Encode the RecoveryStand Sport API request for publication by the caller.
     * @details Sport API identifier: 1006.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void RecoveryStand(unitree_api::msg::Request & req);

    /**
     * @brief Encode the Euler Sport API request for publication by the caller.
     * @details Sport API identifier: 1007.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] roll Requested body roll in radians.
     * @param[in] pitch Requested body pitch in radians.
     * @param[in] yaw Requested body yaw in radians.
     */
  void Euler(unitree_api::msg::Request & req, float roll, float pitch, float yaw);

    /**
     * @brief Encode the Move Sport API request for publication by the caller.
     * @details Sport API identifier: 1008.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] vx Requested forward velocity in m/s.
     * @param[in] vy Requested lateral velocity in m/s.
     * @param[in] vyaw Requested yaw rate in rad/s.
     */
  void Move(unitree_api::msg::Request & req, float vx, float vy, float vyaw);

    /**
     * @brief Encode the Sit Sport API request for publication by the caller.
     * @details Sport API identifier: 1009.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Sit(unitree_api::msg::Request & req);

    /**
     * @brief Encode the RiseSit Sport API request for publication by the caller.
     * @details Sport API identifier: 1010.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void RiseSit(unitree_api::msg::Request & req);

    /**
     * @brief Encode the SwitchGait Sport API request for publication by the caller.
     * @details Sport API identifier: 1011.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] d Sport gait selector encoded into the request JSON.
     */
  void SwitchGait(unitree_api::msg::Request & req, int d);

    /**
     * @brief Encode the Trigger Sport API request for publication by the caller.
     * @details Sport API identifier: 1012.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Trigger(unitree_api::msg::Request & req);

    /**
     * @brief Encode the BodyHeight Sport API request for publication by the caller.
     * @details Sport API identifier: 1013.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] height Physical height used by the supplied geometry; units follow the surrounding coordinate values.
     */
  void BodyHeight(unitree_api::msg::Request & req, float height);

    /**
     * @brief Encode the FootRaiseHeight Sport API request for publication by the caller.
     * @details Sport API identifier: 1014.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] height Physical height used by the supplied geometry; units follow the surrounding coordinate values.
     */
  void FootRaiseHeight(unitree_api::msg::Request & req, float height);

    /**
     * @brief Encode the SpeedLevel Sport API request for publication by the caller.
     * @details Sport API identifier: 1015.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] level Sport speed-level selector encoded into the request JSON.
     */
  void SpeedLevel(unitree_api::msg::Request & req, int level);

    /**
     * @brief Encode the Hello Sport API request for publication by the caller.
     * @details Sport API identifier: 1016.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Hello(unitree_api::msg::Request & req);

    /**
     * @brief Encode the Stretch Sport API request for publication by the caller.
     * @details Sport API identifier: 1017.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Stretch(unitree_api::msg::Request & req);

    /**
     * @brief Encode the TrajectoryFollow Sport API request for publication by the caller.
     * @details Sport API identifier: 1018.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param path Ordered Sport trajectory samples serialized into the request JSON.
     */
  void TrajectoryFollow(unitree_api::msg::Request & req, std::vector < PathPoint > &path);

    /**
     * @brief Encode the SwitchJoystick Sport API request for publication by the caller.
     * @details Sport API identifier: 1027.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] flag Whether the selected Sport feature is requested enabled.
     */
  void SwitchJoystick(unitree_api::msg::Request & req, bool flag);

    /**
     * @brief Encode the ContinuousGait Sport API request for publication by the caller.
     * @details Sport API identifier: 1019.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] flag Whether the selected Sport feature is requested enabled.
     */
  void ContinuousGait(unitree_api::msg::Request & req, bool flag);

    /**
     * @brief Encode the Wallow Sport API request for publication by the caller.
     * @details Sport API identifier: 1021.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Wallow(unitree_api::msg::Request & req);

    /**
     * @brief Encode the Content Sport API request for publication by the caller.
     * @details Sport API identifier: 1020.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Content(unitree_api::msg::Request & req);

    /**
     * @brief Encode the Pose Sport API request for publication by the caller.
     * @details Sport API identifier: 1028.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     * @param[in] flag Whether the selected Sport feature is requested enabled.
     */
  void Pose(unitree_api::msg::Request & req, bool flag);

    /**
     * @brief Encode the Scrape Sport API request for publication by the caller.
     * @details Sport API identifier: 1029.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Scrape(unitree_api::msg::Request & req);

    /**
     * @brief Encode the FrontFlip Sport API request for publication by the caller.
     * @details Sport API identifier: 1030.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void FrontFlip(unitree_api::msg::Request & req);

    /**
     * @brief Encode the FrontJump Sport API request for publication by the caller.
     * @details Sport API identifier: 1031.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void FrontJump(unitree_api::msg::Request & req);

    /**
     * @brief Encode the FrontPounce Sport API request for publication by the caller.
     * @details Sport API identifier: 1032.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void FrontPounce(unitree_api::msg::Request & req);

    /**
     * @brief Encode the Dance1 Sport API request for publication by the caller.
     * @details Sport API identifier: 1022.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Dance1(unitree_api::msg::Request & req);

    /**
     * @brief Encode the Dance2 Sport API request for publication by the caller.
     * @details Sport API identifier: 1023.
     * @param[out] req Output request populated with the Sport API identifier and JSON payload; the caller owns transmission.
     */
  void Dance2(unitree_api::msg::Request & req);
};

#endif  // COMMON__ROS2_SPORT_CLIENT_H_
