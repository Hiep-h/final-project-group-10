# Đưa map và file trạm lên đây

Có hai loại map, để ở hai thư mục:

| Thư mục | Loại map | Chạy bằng |
|---|---|---|
| [`thuc_te/`](thuc_te) | Map của chỗ robot thật chạy | `bash chay_robot.sh lab` |
| [`sim/`](sim) | Map mô phỏng. Có sẵn `nha` | `bash chay_robot.sh sim nha` |

World 3D trong Gazebo tự dựng từ map 2D, nên map sim cũng chỉ cần 3 file như dưới; trạm S phải để dock sát tường.
(`nha_3d.yaml` là phần nhà có đồ đạc riêng của map `nha`, map khác không cần.)

Robot thật không chạy được map trong `sim/`: script sẽ dừng và báo. Hai map không được trùng tên.

Mỗi map là **3 file cùng tên**. Ví dụ map tên `lab`:

| File | Là gì |
|---|---|
| `lab.yaml` | File map do `map_saver` / cửa sổ vẽ map ghi ra |
| `lab.pgm` | Ảnh map, đúng tên ghi ở dòng `image:` trong `lab.yaml` |
| `lab_tram.yaml` | Vị trí các trạm A, B, C, D và trạm sạc S trên map đó |

Tên map chỉ dùng chữ không dấu, số, `_`, `-`. **Map và file trạm luôn đi theo cặp**: vẽ map mới thì
phải đánh dấu lại trạm.

## Đưa lên bằng trình duyệt

1. Mở thư mục `maps/thuc_te` (hoặc `maps/sim`) trên GitHub, bấm **Add file → Upload files**.
2. Kéo cả 3 file vào, bấm **Commit changes**.
3. Xem dấu cạnh commit: ✓ xanh là dùng được, ✗ đỏ thì bấm vào để đọc file nào sai.

Báo không có quyền thì nhờ chủ repo mời làm collaborator, rồi bấm nhận lời mời trong email.

## Đưa lên bằng git

Chỉ thêm file trong `maps/`, không sửa file khác. Tên map đã có thì đặt tên khác, trừ khi muốn ghi đè.

```bash
git switch main && git pull --ff-only
python3 maps/kiem_tra.py                                   # có dòng LỖI thì sửa trước
git add maps/thuc_te/lab.yaml maps/thuc_te/lab.pgm maps/thuc_te/lab_tram.yaml
git commit -m "Thêm map lab" && git push
```

## Dùng map vừa đưa lên

Máy chạy robot lấy về bằng `bash chay_robot.sh update`, rồi `bash chay_robot.sh lab`.

## Chưa có map

Chạy `bash chay_robot.sh ve_map lab` (robot bật, nằm trên dock). Cửa sổ lưu cả 3 file thẳng vào `maps/thuc_te`.
Các bước vẽ nằm trong [README](../README.md#vẽ-map-mới-và-đánh-dấu-trạm).

## Viết file trạm bằng tay

Chép `mau_tram.yaml` thành `<tên map>_tram.yaml` để cạnh map, thêm dòng `pose` cho từng trạm (mét, radian, hệ `map`):

```yaml
destinations:
- id: S                       # trạm sạc: chỗ robot đứng ngay trước dock, quay lưng về dock
  name: trạm sạc
  aliases: [chỗ sạc, dock]
  pose: {x: 0.0, y: 0.0, yaw: 0.0}
- id: A
  name: trạm A
  aliases: [phòng lab, điểm A]   # các cách gọi khi ra lệnh bằng giọng nói
  pose: {x: 3.2, y: -1.5, yaw: 1.57}
```

Kiểm tra trên máy mình: `python3 maps/kiem_tra.py`.
