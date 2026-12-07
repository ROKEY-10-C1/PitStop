# CN7 셀 PC의 ~/.bashrc에 넣는 설정(수업용 기본 설정과 같다). bash setup.sh ros가 빠졌으면 알려 준다.
#   bash setup.sh ros 가 ~/.bashrc에 한 번 추가한다. ROS_DOMAIN_ID는 셀·시퀀서·판별·비전이 모두 같아야 한다(기본 103)
export ROS_DOMAIN_ID=103
export CN7_ROS_DOMAIN=103   # 셀 실행 스크립트가 우선해서 읽는 도메인
export ROS_DISTRO=jazzy   # Isaac Sim ROS2 Bridge가 쓸 ROS 버전
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.ros/fastdds_whitelist.xml"   # docs/env/fastdds_whitelist.xml
export ISAAC_SIM="$HOME/isaacsim"   # Isaac Sim 5.1 설치 위치(isaac/run.sh, common/paths.py가 읽는다)

alias ros_set='source /opt/ros/jazzy/setup.bash'          # 시스템 ROS 2 Jazzy
alias isaac='"$ISAAC_SIM/isaac-sim.sh"'                    # Isaac Sim GUI
alias isaac_python='"$ISAAC_SIM/python.sh"'                # Isaac Standalone Python
isaac_ros() {                                              # Isaac 내장 Jazzy 라이브러리 경로(Isaac 쪽 터미널에서만)
    local lib="$ISAAC_SIM/exts/isaacsim.ros2.bridge/jazzy/lib"
    case ":$LD_LIBRARY_PATH:" in *":$lib:"*) echo "이미 등록됨: $lib" ;; *) export LD_LIBRARY_PATH="$LD_LIBRARY_PATH:$lib"; echo "등록 완료: $lib" ;; esac
}
