#!/usr/bin/env bash
# Chạy cả hệ thống trên ROBOT THẬT với đủ tham số, để không phải nhớ từng đuôi lệnh.
# Map và file trạm nằm trong repo, mỗi map 3 file TEN.yaml, TEN.pgm, TEN_tram.yaml:
#   maps/thuc_te/  map của chỗ robot thật chạy      maps/sim/  map mô phỏng
#
#   bash chay_robot.sh update            # git pull main + build (chạy lần đầu và khi có code / map mới)
#   bash chay_robot.sh                   # chạy, robot nằm trên dock (maps/thuc_te có một map thì tự chọn)
#   bash chay_robot.sh lab               # chọn map tên lab
#   START=A bash chay_robot.sh lab       # robot đang đứng ở trạm A
#   bash chay_robot.sh lab rviz:=true    # thêm / đổi tham số bất kỳ của demo.launch.py
#   DRY=1 bash chay_robot.sh lab         # chỉ in lệnh, không chạy
#   bash chay_robot.sh check             # đang chạy: kiểm tra costmap, mic, cloud (terminal khác)
#   bash chay_robot.sh ve_map lab        # vẽ map mới / đánh dấu trạm, lưu thẳng vào maps/thuc_te
#   bash chay_robot.sh sim nha           # mô phỏng Gazebo trên map trong maps/sim
#   bash chay_robot.sh thu nha           # map sim hoặc thực tế, không cần robot: robot giả chạy theo file trạm, xem trên web
# File ở chỗ khác: MAP=... DEST=... bash chay_robot.sh
set -eo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WS=${WS:-$REPO}            # repo tự nó là workspace: build/ install/ log/ nằm ngay ở đây
MAPS=$REPO/maps
REAL=$MAPS/thuc_te
SIM=$MAPS/sim
CLOUD_ENV=${CLOUD_ENV:-$HOME/.tb4_mission/cloud.env}
START=${START:-S}
PKGS="voice_person_perception navigation_client mission_manager robot_bringup tb4_sim_classic"

stop() { echo "DỪNG: $*" >&2; exit 1; }
warn() { echo "CHÚ Ý: $*" >&2; }

load_ros() {
  if [ -f /opt/ros/humble/setup.bash ]; then source /opt/ros/humble/setup.bash; fi
  if [ "${1:-}" != ros_only ]; then
    [ -f "$WS/install/setup.bash" ] || stop "chưa build ở $WS. Chạy: bash chay_robot.sh update"
    source "$WS/install/setup.bash"
  fi
  command -v ros2 >/dev/null || stop "không thấy lệnh ros2 (cần ROS 2 Humble)"
}

names() {      # tên các map trong một thư mục (bỏ file trạm)
  find "$@" -maxdepth 1 -name '*.yaml' ! -name '*_tram.yaml' ! -name '*_3d.yaml' \
    -exec basename {} .yaml \; | sort | tr '\n' ' '
}

pick_map() {   # tên map + các thư mục được tìm -> đặt MAP, DEST. Trống tên thì tự chọn khi chỉ có một
  [ -z "${MAP:-}" ] || { [ -n "${DEST:-}" ] || stop "có MAP=... thì phải có DEST=... (file trạm của map đó)"; return 0; }
  local name=$1 all dir; shift
  all=$(names "$@")
  if [ -z "$name" ]; then
    [ -n "$all" ] || stop "chưa có map nào trong $*. Xem maps/README.md"
    [ "$(wc -w <<<"$all")" = 1 ] || stop "có nhiều map: ${all}- chọn một bằng cách ghi tên map vào cuối lệnh"
    name=${all% }
  fi
  for dir in "$@"; do
    if [ -f "$dir/$name.yaml" ]; then
      MAP=$dir/$name.yaml; DEST=$dir/${name}_tram.yaml   # $DEST cũ trong ~/.bashrc không được lẫn vào
      return 0
    fi
  done
  if [ -f "$SIM/$name.yaml" ]; then
    stop "$name là map mô phỏng, không cho robot thật chạy. Chạy: bash chay_robot.sh sim $name"
  fi
  stop "không thấy map $name. Đang có: ${all:-chưa có map nào}"
}

nodes() { ros2 node list --no-daemon --spin-time 3 2>/dev/null || true; }

case "${1:-}" in
update)
  git -C "$REPO" switch main
  git -C "$REPO" pull --ff-only
  load_ros ros_only
  cd "$WS"
  # shellcheck disable=SC2086
  colcon build --base-paths "$REPO/src" --symlink-install --packages-up-to $PKGS
  echo "Xong: đã build $(git -C "$REPO" log -1 --format='%h %s') vào $WS/install"
  echo "Chạy: bash chay_robot.sh"
  exit 0 ;;
check)
  load_ros
  python3 - <<'EOF'
import time

import rclpy

# (what, end of the topic name, what to do when nobody PUBLISHES it: mission_manager
# subscribes to most of them, so the name alone says nothing)
WANT = (
    ('mission_manager', '/delivery/status', 'mission chưa chạy, hoặc khác ROS_DOMAIN_ID'),
    ('costmap của Nav2', '/global_costmap/costmap',
     'Nav2 chưa chạy, hoặc khác ROS_DOMAIN_ID / namespace: web không có màu quanh tường'),
    ('đường đi của Nav2', '/plan', 'Nav2 chưa chạy'),
    ('vùng tránh người', '/proxemics_grid', 'proxemics_node chưa chạy (proxemics:=false?)'),
    ('nghe giọng nói', '/asr_status', 'asr_node chưa chạy, xem lỗi trong terminal chạy mission'),
    ('mic/loa trên robot', '/audio/status', 'robot_audio chưa chạy trên Pi: '
     'bash robot_setup/robot_audio.sh setup ubuntu@<IP robot>'),
)
rclpy.init()
node = rclpy.create_node('chay_robot_check')
end = time.monotonic() + 4.0
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.2)
live = [t for t, _ in node.get_topic_names_and_types() if node.count_publishers(t)]
for what, topic, hint in WANT:
    ok = any(t.endswith(topic) for t in live)
    print(f'CÓ     {what}' if ok else f'THIẾU  {what}: {hint}')
rclpy.shutdown()
EOF
  if [ -f "$CLOUD_ENV" ]; then echo "CÓ     file cloud.env"; else echo "THIẾU  $CLOUD_ENV: không nhận đơn từ web khách"; fi
  exit 0 ;;
esac

mode=run
case "${1:-}" in ve_map|thu|sim) mode=$1; shift ;; esac
name=
case "${1:-}" in ''|*:=*) ;; *) name=$1; shift ;; esac

if [ "$mode" = ve_map ]; then
  [ -n "$name" ] || stop "thiếu tên map. Ví dụ: bash chay_robot.sh ve_map lab"
  [[ "$name" =~ ^[A-Za-z0-9_-]+$ ]] || stop "tên map chỉ dùng chữ không dấu, số, _ và -"
  DEST=$REAL/${name}_tram.yaml
  [ -f "$DEST" ] || cp "$MAPS/mau_tram.yaml" "$DEST"
  load_ros
  exec ros2 run voice_person_perception station_marker_gui --ros-args \
    -p file:="$DEST" -p map_name:="$name" -p maps_dir:="$REAL"
fi

case "$mode" in
  sim) pick_map "$name" "$SIM" ;;
  thu) pick_map "$name" "$SIM" "$REAL" ;;
  *) pick_map "$name" "$REAL" ;;
esac
[ -f "$MAP" ] || stop "không thấy map $MAP"
[ -f "$DEST" ] || stop "không thấy file trạm $DEST (phải đi cùng cặp với map)"
python3 "$MAPS/kiem_tra.py" "$MAP" "$DEST" || stop "map / file trạm có lỗi ở trên, sửa rồi chạy lại"

if [ "$mode" = sim ]; then
  export ROS_DOMAIN_ID=${SIM_DOMAIN_ID:-77}     # khác robot thật, để lệnh mô phỏng không tới robot thật
  extra=()
  [ "$(basename "$MAP" .yaml)" = nha ] || extra=(boxes:=none)      # thùng lạ chỉ đặt cho map nha
  if [ -n "${DRY:-}" ]; then
    echo ros2 launch tb4_sim_classic sim_classic.launch.py map:="$MAP" stations_file:="$DEST" "${extra[@]}" "$@"; exit 0
  fi
  load_ros
  ros2 pkg prefix irobot_create_gazebo_bringup >/dev/null 2>&1 ||
    stop "chưa cài Gazebo cho TurtleBot 4. Xem mục \"Mô phỏng Gazebo\" trong README.md"
  if [ -f /usr/share/gazebo/setup.sh ]; then source /usr/share/gazebo/setup.sh; fi
  echo "Mô phỏng dùng ROS_DOMAIN_ID=$ROS_DOMAIN_ID (terminal khác muốn xem topic thì export số này)"
  exec ros2 launch tb4_sim_classic sim_classic.launch.py map:="$MAP" stations_file:="$DEST" \
    "${extra[@]}" "$@"
fi

if [ "$mode" = thu ]; then
  load_ros
  exec ros2 launch mission_manager mission.launch.py sim:=true stations_file:="$DEST" \
    voice_policy:=trust open_browser:=true "$@"
fi
for a in "$@"; do
  case "$a" in
    push_to_talk:=true) warn "push_to_talk:=true làm robot chỉ nghe khi bấm nút. Bỏ đi để mic tự mở ở trạm." ;;
    *:=*) ;;
    *) stop "không hiểu \"$a\" (tham số phải có dạng ten:=gia_tri)" ;;
  esac
done

args=(map:="$MAP" stations_file:="$DEST" initial_station:="$START"
      robot_audio:=robot     # mic + loa cắm trên robot; mic tắt khi robot chạy, tự mở ở trạm
      voice_policy:=voice    # xác nhận hàng bằng lời được
      inspect:=true          # kiểm tra vật cấm ở trạm lấy hàng
      verify:=true           # mã QR / PIN ở trạm giao: đúng mã là xong đơn
      gesture:=true)         # 👍 sau khi bấm nút 4 ở trạm lấy hàng (cần mediapipe)
if [ -f "$CLOUD_ENV" ]; then
  args+=(cloud_env:="$CLOUD_ENV")
else
  warn "không có $CLOUD_ENV: web khách sẽ KHÔNG đặt đơn được. Mẫu: robot_setup/cloud.env.example (không đưa file thật lên GitHub)."
fi

if [ -n "${DRY:-}" ]; then
  echo ros2 launch mission_manager demo.launch.py "${args[@]}" "$@"; exit 0
fi

load_ros
python3 -c 'from mediapipe.tasks.python import vision' 2>/dev/null ||
  warn "máy này chưa cài mediapipe: robot không đọc được 👍. Cài theo README.md; chưa cài thì xác nhận bằng lời hoặc trên web."
running=$(nodes)
if grep -q '/mission_manager$' <<<"$running"; then
  stop "đã có một mission_manager đang chạy (máy này hoặc máy khác cùng ROS_DOMAIN_ID). Tắt nó trước."
fi
if grep -q '/bt_navigator$' <<<"$running"; then
  warn "Nav2 đang chạy sẵn, nên dùng nav:=false. Nav2 đó không có vùng tránh người; muốn có thì tắt nó rồi chạy lại."
  args+=(nav:=false)
fi
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  RMW=${RMW_IMPLEMENTATION:-mặc định}  map=$MAP  trạm=$DEST"
exec ros2 launch mission_manager demo.launch.py "${args[@]}" "$@"
