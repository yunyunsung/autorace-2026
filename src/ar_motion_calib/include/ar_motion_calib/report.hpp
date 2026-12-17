#pragma once

#include <string>

#include "ar_motion_calib/calib_sequencer.hpp"
#include "ar_motion_calib/parking_plan.hpp"

namespace ar_motion_calib
{

// 시험 결과를 YAML 문자열로 (콘솔 출력·파일 저장용, ROS 없음). 시험 종류에 맞는 항목만 적는다.
// plan 이 있으면 parking_plan 항목을 붙인다 (오른쪽 전진 원 주행에서 잰 R로 계산한 주차 계획)
std::string to_yaml(const TestParams & p, const CalibResult & r, const ParkingPlan * plan = nullptr);

}  // namespace ar_motion_calib
