#!/bin/bash
# cam_ae 빌드 (Orbbec SDK 는 wego_ws 의 orbbec_camera 설치본을 쓴다)
I=/home/wego/wego_ws/install/orbbec_camera
cd "$(dirname "$(realpath "$0")")" && g++ -O1 -o cam_ae cam_ae.cpp -I$I/include -L$I/lib -lOrbbecSDK -Wl,-rpath,$I/lib
