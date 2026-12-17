// Orbbec 컬러 카메라 노출 속성 (ROS 드라이버가 노출하지 않는 것). 카메라 드라이버가 꺼져 있을 때만 열린다.
//   cam_ae              노출 관련 속성 지원 여부·범위·현재값 출력
//   cam_ae <id> <값>    정수 속성 하나 쓰기
//   cam_ae lane         주행 설정: 자동 노출 켬(2000=1) + 자동 노출 우선순위 끔(2012=0)
//                       우선순위가 켜져 있으면 어두울 때 자동 노출이 노출 시간을 늘려 fps 가 12.5 까지 떨어진다.
//                       끄면 30fps 를 지키고 밝기는 자동 노출이 맞춘다 (2026-11-06 실측: 12.5→31.2fps, 밝기 65→49)
// 빌드: tools/cam_ae/build.sh
#include "libobsensor/ObSensor.hpp"
#include <cstdio>
#include <cstdlib>
#include <string>
static const struct { OBPropertyID id; const char* name; } P[] = {
  {OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, "COLOR_AUTO_EXPOSURE"},
  {OB_PROP_COLOR_EXPOSURE_INT, "COLOR_EXPOSURE"},
  {OB_PROP_COLOR_GAIN_INT, "COLOR_GAIN"},
  {OB_PROP_COLOR_AE_MAX_EXPOSURE_INT, "COLOR_AE_MAX_EXPOSURE"},
  {OB_PROP_COLOR_AUTO_EXPOSURE_PRIORITY_INT, "COLOR_AUTO_EXPOSURE_PRIORITY"},
  {OB_PROP_COLOR_BRIGHTNESS_INT, "COLOR_BRIGHTNESS"},
  {OB_PROP_COLOR_BACKLIGHT_COMPENSATION_INT, "COLOR_BACKLIGHT_COMPENSATION"},
  {OB_PROP_COLOR_POWER_LINE_FREQUENCY_INT, "COLOR_POWER_LINE_FREQUENCY"},
};
int main(int argc, char** argv) {
  ob::Context::setLoggerSeverity(OB_LOG_SEVERITY_ERROR);
  ob::Context ctx;
  auto list = ctx.queryDeviceList();
  if (list->deviceCount() == 0) { printf("카메라를 찾지 못함 (USB 연결, 또는 다른 프로세스가 카메라 사용 중)\n"); return 1; }
  for (uint32_t d = 0; d < list->deviceCount(); d++) {
    auto dev = list->getDevice(d);
    printf("== %s\n", dev->getDeviceInfo()->name());
    if (argc == 2 && std::string(argv[1]) == "lane") {
      try {
        dev->setBoolProperty(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL, true);
        dev->setIntProperty(OB_PROP_COLOR_AUTO_EXPOSURE_PRIORITY_INT, 0);
        printf("  자동 노출 %d, 자동 노출 우선순위 %d (0 이면 30fps 고정)\n",
               (int)dev->getBoolProperty(OB_PROP_COLOR_AUTO_EXPOSURE_BOOL),
               dev->getIntProperty(OB_PROP_COLOR_AUTO_EXPOSURE_PRIORITY_INT));
      } catch (ob::Error& e) { printf("  설정 실패: %s\n", e.getMessage()); return 1; }
      continue;
    }
    if (argc == 3) {
      auto id = (OBPropertyID)atoi(argv[1]);
      if (!dev->isPropertySupported(id, OB_PERMISSION_WRITE)) { printf("  %d 쓰기 미지원\n", id); continue; }
      try { dev->setIntProperty(id, atoi(argv[2])); printf("  %d = %d 설정, 읽기 %d\n", id, atoi(argv[2]), dev->getIntProperty(id)); }
      catch (ob::Error& e) { printf("  설정 실패: %s\n", e.getMessage()); }
      continue;
    }
    for (auto& p : P) {
      bool r = dev->isPropertySupported(p.id, OB_PERMISSION_READ), w = dev->isPropertySupported(p.id, OB_PERMISSION_WRITE);
      if (!r && !w) { printf("  %-30s 미지원\n", p.name); continue; }
      try { auto rg = dev->getIntPropertyRange(p.id);
        printf("  %-30s 읽기%d 쓰기%d 현재 %d 범위 %d~%d 기본 %d\n", p.name, r, w, dev->getIntProperty(p.id), rg.min, rg.max, rg.def); }
      catch (ob::Error& e) { printf("  %-30s 읽기%d 쓰기%d (값 읽기 실패: %s)\n", p.name, r, w, e.getMessage()); }
    }
  }
}
