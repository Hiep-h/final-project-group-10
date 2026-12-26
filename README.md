# Cuối kỳ nhóm 10: Robot giao hàng TurtleBot 4

Robot nhận đơn bằng giọng nói tiếng Việt hoặc trên web, tới trạm lấy hàng, kiểm tra vật cấm, mang tới
trạm giao, xác nhận người nhận bằng mã QR / PIN rồi tự về dock sạc.

Dùng ở chỗ khác thì **chỉ cần đưa map và file trạm vào thư mục [`maps/`](maps/README.md)**, không phải sửa code.

Cần: TurtleBot 4 Standard, laptop Ubuntu 22.04 + ROS 2 Humble, cùng wifi với robot.

## Cài một lần trên laptop

```bash
sudo apt update
sudo apt install ros-humble-turtlebot4-navigation ros-humble-turtlebot4-msgs ros-humble-turtlebot4-viz \
    ros-humble-irobot-create-msgs ros-humble-teleop-twist-keyboard ros-humble-nav2-map-server \
    ros-humble-map-msgs ros-humble-vision-msgs ros-humble-rmw-cyclonedds-cpp \
    portaudio19-dev mpg123 espeak-ng

git clone https://github.com/Hiep-h/final-project-group-10 ~/final-project-group-10
cd ~/final-project-group-10
pip install -r requirements.txt
bash chay_robot.sh update          # build
```

Nhận 👍 trước camera cần thêm MediaPipe (không cài thẳng, vì nó kéo numpy 2 làm hỏng ROS Humble):

```bash
pip install --no-deps "mediapipe==0.10.21"
pip install absl-py attrs "flatbuffers>=2.0" matplotlib "protobuf>=4.25.3,<5" sentencepiece
```

Thêm vào `~/.bashrc`, hai giá trị phải **giống robot**:

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

Micro và loa USB cắm trên robot, cài một lần cho mỗi robot:
`bash robot_setup/robot_audio.sh setup ubuntu@<IP robot>`.

## Chạy

```bash
bash chay_robot.sh lab             # robot nằm trên dock; lab là tên map trong maps/thuc_te
bash chay_robot.sh check           # terminal khác, sau khoảng 1 phút: kiểm tra đủ chưa
```

Mở http://localhost:8080, bấm **Rời dock**, rồi đặt đơn trên web hoặc nói "giao hàng từ trạm A tới trạm B".

| Tình huống | Lệnh |
|---|---|
| Có code hoặc map mới trên GitHub | `bash chay_robot.sh update` |
| Robot đứng ở trạm A, không ở dock | `START=A bash chay_robot.sh lab` |
| Map mô phỏng, hoặc xem trước file trạm: robot giả, không cần robot | `bash chay_robot.sh thu nha` |
| Thêm tham số của `demo.launch.py` | `bash chay_robot.sh lab rviz:=true` |

Ở trạm lấy hàng: đưa hàng trước camera, bấm **nút 3** để kiểm tra vật cấm; bấm **nút 4** rồi giơ 👍 để robot đi.
Ở trạm giao: đưa mã QR trước camera, hoặc đọc / nhập PIN.

## Vẽ map mới và đánh dấu trạm

```bash
bash chay_robot.sh ve_map lab                                  # cửa sổ vẽ map
ros2 run teleop_twist_keyboard teleop_twist_keyboard            # terminal khác: lái robot
```

1. Robot **nằm trên dock**. Bấm **1** trong cửa sổ để bắt đầu vẽ.
2. Cho robot rời dock: `ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}"`. Cửa sổ tự lưu
   trạm sạc **S**. Phải bấm 1 trước rồi mới rời dock.
3. Lái chậm hết một vòng rồi quay về gần chỗ xuất phát.
4. Tới từng trạm, dừng hẳn, bấm **A**…**D** rồi **Space** để lưu vị trí. Trạm cách tường ít nhất 0,4 m.
5. Bấm **M** để lưu map.
6. Bấm **2** (chạy Nav2), chọn trạm, bấm **G** để thử cho robot tự đi tới.
7. Đưa 3 file `lab.yaml`, `lab.pgm`, `lab_tram.yaml` trong `maps/thuc_te/` lên GitHub ([cách làm](maps/README.md)).

Phím khác: **K** lưu chỗ robot đang đứng thành S · **I** báo robot đang ở trạm đã chọn · **R** chỉ vị trí robot
trên map · **L** robot tự dò vị trí · **0** dừng.

## Lỗi hay gặp

| Thấy | Làm |
|---|---|
| `ros2 run robot_bringup robot_check` báo ✗ ở `/scan`, `/odom` | Khác wifi, `ROS_DOMAIN_ID` hoặc RMW; robot chưa bật xong |
| Lệnh `ros2 run` báo không thấy package | `source ~/final-project-group-10/install/setup.bash` |
| Robot sai chỗ trên map | Dock bị dời so với lúc vẽ. Đặt lại vị trí trên web, hoặc bấm **R** / **L** trong cửa sổ vẽ map |
| Dải đỏ "NAV2 KHÔNG HOẠT ĐỘNG" | Có hai Nav2 cùng chạy. Tắt hết rồi chạy lại một lần |
| "Numpy is not available", camera mất khung người | `pip install "numpy<2" "opencv-python<4.12"` |
| Topic của robot có dạng `/robot2/scan` | Thêm `robot_ns:=robot2` |
| Điện thoại không mở được web | `sudo ufw allow 8080` |

## Trong repo có gì

| Thư mục | Việc |
|---|---|
| `maps/thuc_te/`, `maps/sim/` | Map và file trạm, chia theo robot thật và mô phỏng. Người khác chỉ cần đưa file vào đây |
| `src/voice_person_perception` | Nghe / nói tiếng Việt, nhận diện người, vật cấm, QR, cử chỉ tay, cửa sổ vẽ map |
| `src/mission_manager` | Nhận đơn, điều phối, web `localhost:8080` |
| `src/navigation_client` | Mã trạm → lệnh đi của Nav2; robot giả để thử |
| `src/robot_bringup` | SLAM, AMCL, Nav2 chỉnh cho robot chở hàng, tự định vị trên dock |
| `robot_setup/` | Cài một lần lên robot: micro + loa, nhận diện người trên chip camera (tuỳ chọn) |

Nhận đơn từ web khách trên Internet là phần tuỳ chọn: điền `robot_setup/cloud.env.example`, lưu thành
`~/.tb4_mission/cloud.env`. Không có file này thì đặt đơn bằng web trên laptop và giọng nói vẫn dùng bình thường.
