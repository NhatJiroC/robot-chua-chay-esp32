# Lịch sử phiên bản

`V5.x` là firmware `FIRE_CORE` của ESP32 chính, `V2.x` là app điều khiển trên laptop. Ngày ghi theo ngày đóng gói bản đó. Mỗi gói thường đi kèm một cặp firmware và app.

## Đang dùng: V5.28 · App V2.26 (05/12/2026)

Sửa theo hai video chạy xe lúc 18:06 và 18:23 ngày 05/12/2026.

- **Tâm vòi.** Nước rơi lệch sang trái tâm ảnh. Ảnh camera có thêm dấu chữ thập màu cam "tâm vòi" (x −0,23; y +0,03, đo ở khoảng 46 cm). Ở chế độ Tự động, xe xoay thân cho lửa nằm vào dấu này rồi mới phun. Có thể chỉnh bằng `aim_point` trong `app/robot_profile.json`.
- **Tầm phun 46–60 cm.** Lửa gần hơn 46 cm thì xe lùi về khoảng 50 cm rồi phun.
- **Lùi liền một mạch** ở PWM 190 tới khi siêu âm báo đủ tầm, tối đa 4 giây mỗi lượt. Nếu 0,9 giây mà khoảng cách không tăng thêm 2 cm, xe dừng chờ người. Trên mô phỏng, lùi từ 18 cm mất 2,2 giây thay vì 4,6 giây. Lửa quá gần mà lệch sang bên thì xe lùi ra trước rồi mới xoay căn.
- **Tuần tra khi không có lửa.** Sau 3 giây không có dấu hiệu, xe xoay từng nhịp khoảng 40° cho đủ một vòng. Sau đó xe đi từng đoạn 2,5 giây. Gặp tường trong 45 cm thì xe lùi 0,4 giây rồi xoay tìm hướng trống. Thấy dấu hiệu là xe dừng ngay. Mất camera thì xe đứng yên. Có 3 mức `patrol_mode`: 0 = đứng yên, 1 = chỉ xoay nhìn, 2 = xoay và đi.
- Lệnh mới `H AIM` và `H PATROL`. Thêm bộ test `test_real_car_20261205b.cpp` (G1–G9).

Trạng thái: cả 18 bộ test C++ đều đạt trên mô phỏng. Đã nạp lên ESP32 chính ngày 06/12/2026. **Chưa chạy thử AUTO trên xe thật.**

## 06/12/2026: sau khi sửa phần cứng

- Hai bên bánh đổi chỗ trên TB6612 (kênh A ↔ B): tiến, lùi vẫn đúng nhưng quay trái/phải ngược tay cầm. Sửa bằng `"swap": 1` trong `app/hw_config.json`, app gửi `H MAP 1 1 1` khi kết nối. Không cần đấu lại dây hay nạp lại firmware.
- Nạp V5.28 lên ESP32 chính qua USB, đã đối chiếu dữ liệu sau khi ghi. Bo báo `FIRE_CORE_HIL_V5.28`.

## 05/12/2026: theo xe thật trong ngày

- **V5.27 · App V2.25.** Vòi gắn cố định trên đế. Servo trên chỉ nghiêng camera và là loại quay liên tục.
  - Bỏ yêu cầu mốc camera–vòi (`H MOUNT`). Các bản trước đòi mốc này nên AUTO không bao giờ bơm.
  - Phun ở 40–50 cm. Gần hơn thì lùi, quỹ 3 giây.
  - Lệnh `H SPRAY <min> <max>` để đổi tầm phun từ `robot_profile.json`.
  - Video 18:06 và 18:23 quay với bản này. Xe đã tự dập tắt lửa thật.
- **V5.26 · App V2.24.**
  - Lệnh `H JOGWIN` giới hạn vùng nhích servo quanh tâm, phù hợp servo quay liên tục.
  - App đảo chiều cần ngang mặc định, vì gạt sang trái mà đế lại quay sang phải.

## 03/12/2026

- **V5.25 · App V2.23.** Lửa ở 25–40 cm và xe không đủ chỗ xoay: xe dừng lấy 3 ảnh và số đo siêu âm mới, tiến thẳng tối đa 0,32 giây rồi đo lại. Video ngoài trời 15:42 quay với bản này.
- **V5.24 · App V2.22.** Phun ở 15–25 cm, vì module lửa 3 chân chỉ báo chắc khi lửa cách 25 cm trở xuống. Lửa quá gần thì xe lùi từng nhịp 0,25 giây, tối đa 1,5 giây.
- **App V2.21.** Điểm phát Android đổi dải IP mỗi lần bật lại, nên app tự dò lại địa chỉ xe và camera.

## 01/12/2026: sửa theo ba video chạy xe thật

- **V5.23 · App V2.20.** Thấy lửa thì tiến.
  - Hồng ngoại không phải chờ camera nữa.
  - Camera đang "nghi" mà hồng ngoại đúng hướng thấy lửa thì được tính một phiếu.
  - Lửa ngay trước mặt không còn bị coi là vật chắn. Ngưỡng `H NEAR` lấy từ `robot_profile.json`.
  - Xe giữ phiếu thêm 1,5 giây khi một nguồn chớp mất.
  - Sau khi dừng vì vật chắn, xe tự thử lại.
- **V5.22 · App V2.19.**
  - Xe vừa tiến vừa chỉnh hướng khi lửa ở khoảng 70–100 cm.
  - Mất echo HC-SR04 thì xe dừng chờ số đo mới.
  - App kiểm tra lại vùng ảnh khi hộp lửa biến mất.
- **V5.21 · App V2.17–V2.18.**
  - Tăng PWM từ từ để đỡ giật lúc khởi động.
  - Mất nhận diện tạm thời thì xe giữ bước tiếp cận tối đa 5 giây.
  - Ngưỡng khói là nền +10 mV, có lọc trung vị.
- **V5.20 · App V2.16.** Bơm chạy liền tới khi các ảnh mới xác nhận hết lửa ít nhất 3 giây. Giữ nút là bơm tay liên tục.
- **V5.18–V5.19 · App V2.14–V2.15.** Thêm bơm tay có nước và mồi ống. App hiện thời gian cấp điện thực từ ESP32. Mồi và phun dùng chung quỹ 20 giây.
- **App V2.12–V2.13.** Đổi lại kênh bánh theo phép thử trên xe. PWM tối đa 200. Trên tay cầm, nút Y/X đổi cấp tốc độ.

## 27–29/11/2026: AUTO trên xe bốn bánh

- **V5.17 · App V2.11 (29/11).** Gói đầy đủ cho Windows 64-bit, kèm Python và model nhận diện. Firmware ESP32-CAM V18.7.
  - Gặp vật cản, xe chờ tối đa 30 giây rồi bàn giao quyền lái.
  - Mồi ống: mỗi lần giữ tối đa 6 giây.
- **V5.16 · App V2.10.**
  - Xe nhớ bên tránh khi vòng qua vật cản, rồi tìm lại lửa.
  - App phân biệt các trạng thái HC-SR04: ngoài tầm, xung lỗi, mất echo.
- **V5.15 · App V2.9.**
  - ESP32 chính ra quyết định mỗi 20 ms và đo HC-SR04 ngay trên bo.
  - Lửa được xác minh bằng nhiều ảnh.
  - Chỉ có khói thì xe dò từng hướng.

## 25–26/11/2026: app điều khiển qua Wi-Fi

- **V5.10–V5.14 · App V2.2–V2.7.** Gói cài sẵn cho laptop.
  - Servo đế dùng GPIO13, servo trên dùng GPIO14.
  - Ngưỡng vật cản là 10 cm.
  - Mất phản hồi thì app tự gửi lại cấu hình.
  - Còi báo theo cảnh báo của lõi.

## 11–15/11/2026: mô phỏng HIL và nhận diện lửa

- 11/11: thiết kế lại giao diện. MQ-2 đọc theo mV. Thử trên xe với tải tắt.
- 12/11: điều khiển qua Wi-Fi bằng UDP có khóa ghép đôi.
- 14/11: nhận diện lửa KẾT HỢP (YOLO `lua_v2` + màu) chạy trên xe thật.
- 15/11: HIL V5.8 đi vòng vật chắn. HIL V5.9: chỉ có khói thì xoay tìm tại chỗ.

## 18–30/10/2026: khởi đầu

- Thử bơm RS365 qua MOSFET và driver TB6612FNG.
- Thử ESP32-CAM AI Thinker (OV2640).
- 27/10: [sơ đồ mạch tổng](docs/hardware/so_do_mach_tong.svg).
  - XL4016 6 V cấp bơm và 4 motor.
  - XL4015 #1 5 V cấp ESP32, servo và cảm biến.
  - XL4015 #2 5 V chỉ cấp camera.
- 30/10: bắt đầu `fire_core`. Máy trạng thái được viết và kiểm thử trên máy tính trước khi lắp xong xe.
