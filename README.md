# TurtleBot 4 — Robot giao hàng tự hành có tương tác người–robot

Đồ án cuối kỳ, nhóm 10.

> ## 🌐 Web gửi hàng cho khách: **https://robot-giao-hang.pages.dev**
> Khách đăng nhập, chọn trạm lấy và trạm giao rồi gửi đơn; nhân viên duyệt đơn trên web laptop của mission trước khi robot đi.

## Mục tiêu

Xây dựng hệ thống cho phép TurtleBot 4 nhận nhiệm vụ vận chuyển hàng giữa các trạm cố định, tự điều hướng, xử lý vật cản và tương tác với con người. Các yêu cầu thay đổi nhiệm vụ phải được kiểm tra quyền trước khi thực hiện.

## Chức năng

- Nhận đơn giao hàng từ giao diện web và bằng giọng nói tiếng Việt.
- Di chuyển giữa các trạm A, B, C, D bằng Nav2, giao xong tự về dock sạc (trạm S).
- Dừng khi có người chắn đường, xin nhường đường, tự đi vòng nếu người đứng chắn lâu.
- Kiểm tra vật cấm ở trạm lấy hàng; xác nhận người nhận bằng mã QR / PIN ở trạm giao.
- Tạm dừng, tiếp tục, đổi đích hoặc hủy đơn theo quyền phù hợp.
- Ghi nhận trạng thái, sự kiện và kết quả giao hàng.

> Giới hạn: Người sử dụng tự đặt hàng lên khay và lấy hàng xuống. Hệ thống không tự gắp hàng; không xác thực danh tính chỉ từ giọng nói. Nhận lệnh thoại không đồng nghĩa với xác thực quyền điều khiển.

## Thành viên và phạm vi phụ trách

| Vai trò | Phạm vi chính | Phụ trách |
|---|---|---|
| System Architect / Mission Management | Thiết kế kiến trúc, hợp đồng giao tiếp, điều phối nhiệm vụ, phân quyền, web | Hùng |
| Software / HRI | Nhận lệnh thoại, phân tích ý định, phản hồi thoại, Navigation Client | Hiệp |
| Hardware / Robot Deployment | Kết nối robot, SLAM, AMCL, Nav2, cấu hình cảm biến, kiểm thử robot thật | Đức |

## Mốc triển khai

| Tuần | Kết quả cần đạt |
|---|---|
| 1 | Robot khởi động, điều hướng A → B; thống nhất kiến trúc và giao tiếp |
| 2 | Nhận đơn từ web và hoàn thành giao hàng A → B trên robot thật |
| 3 | Tích hợp lệnh thoại, phân quyền và xử lý tình huống |
| 4 | Kiểm thử, thu thập số liệu, sửa lỗi và hoàn thiện báo cáo/demo |

## Map và file trạm

Dùng ở chỗ khác thì **chỉ cần đưa map và file trạm vào `maps/`**, không phải sửa code. Cách làm: [`maps/README.md`](maps/README.md).

| Thư mục | Loại map | Chạy bằng |
|---|---|---|
| [`maps/thuc_te/`](maps/thuc_te) | Map của chỗ robot thật chạy | `bash chay_robot.sh lab` |
| [`maps/sim/`](maps/sim) | Map mô phỏng Gazebo, có sẵn `nha` | `bash chay_robot.sh sim nha` |

## Mã nguồn và hướng dẫn chạy

### Các package

| Package | Thư mục | Làm gì |
|---|---|---|
| `voice_person_perception` | `src/voice_person_perception/` | Lệnh thoại tiếng Việt → `/voice/intent`; nhận diện người (YOLOv8 + depth OAK-D) → `/person_detections`; vật cấm, mã QR, cử chỉ tay; vẽ map và đánh dấu trạm (`station_marker_gui`); robot nói (`tts_node`) |
| `navigation_client` | `src/navigation_client/` | Mã trạm → Nav2 `/navigate_to_pose`; nhận lệnh trên `/navigation/command`, trả `/navigation/response` và `/navigation/status`; có Nav2 giả (`fake_nav2_server`) để thử |
| `mission_manager` | `src/mission_manager/` | Điều phối đơn giao và hàng đợi, phân quyền 3 vai trò, trang web cổng 8080, dừng khi có người, dừng khẩn, pin/dock, thống kê và CSV; `demo.launch.py` chạy cả hệ thống |
| `robot_bringup` | `src/robot_bringup/` | SLAM, AMCL, Nav2 giới hạn 0,15 m/s cho robot chở hàng, vùng tránh người, tự định vị khi nằm trên dock |
| `tb4_sim_classic` | `src/tb4_sim_classic/` | Mô phỏng TurtleBot 4 trong Gazebo Classic: nhà 3D, người đi lại, người gửi / nhận, thùng lạ, dock |

`robot_setup/` là phần cài một lần lên robot: micro + loa USB, nhận diện người trên chip camera (tuỳ chọn).

Cần TurtleBot 4 Standard và laptop Ubuntu 22.04, ROS 2 Humble, cùng mạng với robot.

### 1. Cài một lần trên laptop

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

### 2. Chạy

```bash
bash chay_robot.sh lab             # robot nằm trên dock; lab là tên map trong maps/thuc_te
bash chay_robot.sh check           # terminal khác, sau khoảng 1 phút: kiểm tra đủ chưa
```

Mở http://localhost:8080, bấm **Rời dock**, rồi đặt đơn trên web hoặc nói "giao hàng từ trạm A tới trạm B".

| Tình huống | Lệnh |
|---|---|
| Có code hoặc map mới trên GitHub | `bash chay_robot.sh update` |
| Robot đứng ở trạm A, không ở dock | `START=A bash chay_robot.sh lab` |
| Mô phỏng 3D trong Gazebo | `bash chay_robot.sh sim nha` |
| Xem nhanh file trạm bằng robot giả, không cần robot hay Gazebo | `bash chay_robot.sh thu nha` |
| Thêm tham số của `demo.launch.py` | `bash chay_robot.sh lab rviz:=true` |

Ở trạm lấy hàng: đưa hàng trước camera, bấm **nút 3** để kiểm tra vật cấm; bấm **nút 4** rồi giơ 👍 để robot đi.
Ở trạm giao: đưa mã QR trước camera, hoặc đọc / nhập PIN.

### Mô phỏng Gazebo

Cài một lần, ngoài các gói ở mục 1:

```bash
sudo apt install ros-humble-gazebo-ros-pkgs ros-humble-gazebo-ros2-control \
    ros-humble-irobot-create-gazebo-bringup ros-humble-turtlebot4-description \
    ros-humble-joint-state-publisher
```

```bash
bash chay_robot.sh sim nha                       # Gazebo + RViz + web http://localhost:8080
bash chay_robot.sh sim nha gazebo_gui:=false     # máy yếu: tắt cửa sổ Gazebo, vẫn có RViz và web
```

Chờ dòng `AMCL đã định vị robot`, thêm vài giây cho Nav2 sẵn sàng rồi đặt đơn trên web. Hai nút **Đã bỏ hàng lên** và
**Đã nhận hàng** vẫn phải bấm.

| Tham số thêm vào cuối lệnh | Ý nghĩa |
|---|---|
| `block:=true` / `stay` / `dock` | Có người bước ra chắn đường: xin đường thì tránh / đứng mãi để robot tự đi vòng / chắn lúc robot về dock |
| `people:=none`, `customers:=false`, `boxes:=none` | Bỏ người đi lại / người gửi, nhận / thùng lạ |
| `house:=false`, `scan_rate:=7.0` | Nhẹ máy hơn |
| `voice:=true` | Ra lệnh bằng micro laptop |
| `proxemics:=false` | Không đi vòng quanh người, chỉ dừng (để so sánh) |

Trong mô phỏng không có camera, nên YOLO, vật cấm, QR và cử chỉ tay không chạy; vị trí người lấy thẳng từ Gazebo.
Gazebo thoát ngay với lỗi `Address already in use`: `killall -9 gzserver gzclient` rồi chạy lại.

### Vẽ map mới và đánh dấu trạm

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

### Lỗi hay gặp

| Thấy | Làm |
|---|---|
| `ros2 run robot_bringup robot_check` báo ✗ ở `/scan`, `/odom` | Khác wifi, `ROS_DOMAIN_ID` hoặc RMW; robot chưa bật xong |
| Lệnh `ros2 run` báo không thấy package | `source ~/final-project-group-10/install/setup.bash` |
| Robot sai chỗ trên map | Dock bị dời so với lúc vẽ. Đặt lại vị trí trên web, hoặc bấm **R** / **L** trong cửa sổ vẽ map |
| Dải đỏ "NAV2 KHÔNG HOẠT ĐỘNG" | Có hai Nav2 cùng chạy. Tắt hết rồi chạy lại một lần |
| "Numpy is not available", camera mất khung người | `pip install "numpy<2" "opencv-python<4.12"` |
| Topic của robot có dạng `/robot2/scan` | Thêm `robot_ns:=robot2` |
| Điện thoại không mở được web | `sudo ufw allow 8080` |

### Web khách trên Internet (tuỳ chọn)

Nhận đơn từ web khách trên Internet là phần tuỳ chọn: điền `robot_setup/cloud.env.example`, lưu thành
`~/.tb4_mission/cloud.env`. Không có file này thì đặt đơn bằng web trên laptop và giọng nói vẫn dùng bình thường.
