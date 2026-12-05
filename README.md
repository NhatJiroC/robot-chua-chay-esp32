<p align="center">
  <img src="docs/assets/banner.jpg" alt="Robot chữa cháy ESP32" width="100%">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ESP32-DOIT%20DevKit%20V1-E7352C?logo=espressif&logoColor=white" alt="ESP32">
  <img src="https://img.shields.io/badge/firmware-FIRE__CORE%20V5.28-ff8a1f" alt="Firmware V5.28">
  <img src="https://img.shields.io/badge/app-V2.26-5aa2ff" alt="App V2.26">
  <img src="https://img.shields.io/badge/Python-3.11-3776AB?logo=python&logoColor=white" alt="Python 3.11">
  <img src="https://img.shields.io/badge/test%20C%2B%2B-18%2F18%20%C4%91%E1%BA%A1t-2ea043" alt="18/18 bộ test đạt">
  <img src="https://img.shields.io/badge/tr%E1%BA%A1ng%20th%C3%A1i-th%E1%BB%AD%20nghi%E1%BB%87m-orange" alt="Đang thử nghiệm">
  <a href="LICENSE"><img src="https://img.shields.io/badge/gi%E1%BA%A5y%20ph%C3%A9p-MIT-blue" alt="Giấy phép MIT"></a>
</p>

<p align="center">
  <b>Xe robot tự tìm lửa, căn tâm vòi, lùi ra đúng tầm phun rồi dập lửa.</b><br>
  ESP32 chính chạy máy trạng thái <code>fire_core</code>. ESP32-CAM gửi hình về app trên laptop.<br>
  App nhận diện lửa bằng YOLO kết hợp màu và điều khiển xe qua Wi-Fi.
</p>

---

## 🎬 Xe chạy thật

<table>
  <tr>
    <td width="50%" align="center">
      <a href="docs/media/app_dap_tat_lua.mp4"><img src="docs/media/gif/dap_tat_lua.gif" alt="Tự động phát hiện và dập tắt lửa"></a><br>
      <sub><b>Tự động:</b> thấy lửa → căn vòi → phun → ảnh xác nhận đã hết lửa</sub>
    </td>
    <td width="50%" align="center">
      <a href="docs/media/app_ngam_va_phun.mp4"><img src="docs/media/gif/ngam_va_phun.gif" alt="Căn thân xe và phun nước"></a><br>
      <sub><b>Căn và phun:</b> xoay thân xe theo lửa, phun, báo lửa quá gần</sub>
    </td>
  </tr>
</table>

| Video | Nội dung | Thời lượng |
|---|---|---|
| [`app_dap_tat_lua.mp4`](docs/media/app_dap_tat_lua.mp4) | Một lượt AUTO trọn vẹn tới lúc dập tắt lửa | 22 giây |
| [`app_ngam_va_phun.mp4`](docs/media/app_ngam_va_phun.mp4) | Căn thân xe, phun, lửa áp sát 17 cm | 18 giây |
| [`app_tua_nhanh_x8.mp4`](docs/media/app_tua_nhanh_x8.mp4) | Gần 5 phút chạy AUTO trong phòng, tua nhanh 8 lần | 35 giây |
| [`ngoai_troi_v525_x8.mp4`](docs/media/ngoai_troi_v525_x8.mp4) | Thử ngoài trời với khói và nắng (V5.25), tua nhanh 8 lần | 44 giây |
| [`xe_thuc_te.mp4`](docs/media/xe_thuc_te.mp4) | Xe nhìn từ phía trước | 46 giây |

> [!NOTE]
> Đây là các video thử nghiệm tạm thời, quay ngày 05/12/2026 với firmware V5.25 đến V5.27. Bản V5.28 trong repo sửa các lỗi thấy trong chính những video này. V5.28 mới chạy đạt trên mô phỏng, **chưa thử trên xe thật**. Các video đã bỏ tiếng và làm mờ địa chỉ mạng.

## ✨ Có gì mới trong V5.28 · App V2.26

| | Thay đổi | Lý do (từ video thử) |
|---|---|---|
| 🎯 | **Tâm vòi riêng.** Trên ảnh có dấu chữ thập màu cam (x −0,23; y +0,03). Xe xoay cho lửa nằm vào dấu này rồi mới phun. | Nước rơi lệch sang trái tâm ảnh |
| 📏 | **Tầm phun 46–60 cm.** Lửa gần hơn 46 cm thì xe lùi về khoảng 50 cm. | Đo trên xe: tầm bắn hiệu quả là 46–60 cm |
| ⏪ | **Lùi liền một mạch** ở PWM 190, tối đa 4 giây. Nếu 0,9 giây mà khoảng cách không tăng, xe dừng chờ người. | Lùi từng nhịp 0,25 giây rất chậm: từ 18 cm mất 4,6 giây, nay còn 2,2 giây trên mô phỏng |
| 🔄 | **Tuần tra khi không có lửa.** Sau 3 giây xe xoay nhìn quanh 360°, rồi đi từng đoạn. Gặp tường trong 45 cm thì lùi một chút và xoay tìm hướng trống. | Trước đây xe chỉ đứng yên chờ |

Có thể chỉnh các số trên trong `app/robot_profile.json` mà không cần nạp lại firmware: `aim_point`, `spray_range_cm`, `patrol_mode` (0 = đứng yên, 1 = chỉ xoay nhìn, 2 = xoay và đi).

## 🧠 Cách xe ra quyết định

Xe cần **ít nhất hai nguồn bằng chứng** (camera, hồng ngoại, khói) mới lăn bánh tới lửa. Bơm chỉ chạy khi xe đã đứng yên, tâm vòi trùng lửa và siêu âm báo đúng tầm phun.

```mermaid
stateDiagram-v2
    direction LR
    [*] --> IDLE
    IDLE --> PATROL: 3 giây không có dấu hiệu
    PATROL --> SUSPECT: thấy dấu hiệu
    IDLE --> SUSPECT: 1 nguồn báo lửa
    SUSPECT --> ALIGN: đủ 2 nguồn
    ALIGN --> APPROACH: lửa nằm ở tâm vòi
    APPROACH --> AIM: vào tầm 46–60 cm
    AIM --> BACKOFF: lửa gần hơn 46 cm
    BACKOFF --> AIM: lùi đủ tầm
    AIM --> SPRAY: đứng yên, ngắm trúng
    SPRAY --> REST: hết nhịp phun
    REST --> AIM: còn lửa
    REST --> IDLE: ảnh xác nhận hết lửa
    APPROACH --> DETOUR: vật chắn trên đường
    ALIGN --> WAIT_CLEARANCE: phía trước bị chắn
    WAIT_CLEARANCE --> SUSPECT: lối đã trống
```

```mermaid
flowchart LR
    CAM["📷 ESP32-CAM<br/>OV2640"] -- "MJPEG qua Wi-Fi" --> APP
    subgraph APP["💻 App trên laptop · Python"]
        direction TB
        ND["Nhận diện lửa<br/>YOLO + màu"] --> UI["Giao diện web<br/>tay cầm / bàn phím"]
    end
    APP -- "UDP 4210, có khóa ghép đôi<br/>hoặc USB" --> CORE
    subgraph CORE["🧠 ESP32 chính · fire_core V5.28"]
        direction TB
        SM["Máy trạng thái"] --> ACT["Bánh · bơm · servo"]
    end
    SEN["🔥 3 mắt hồng ngoại<br/>💨 MQ-2<br/>📡 HC-SR04"] --> CORE
```

Một số cơ chế an toàn:

- Mất liên lạc với app quá 200 ms thì xe tắt hết tải.
- Nút **DỪNG KHẨN** (phím Space hoặc nút B trên tay cầm) có tác dụng ở mọi trạng thái.
- Bơm có giới hạn thời gian cho mỗi nhịp và cho cả lượt.
- Mất ảnh camera thì xe đứng yên, kể cả khi đang tuần tra.

## 🔧 Phần cứng

<img src="docs/assets/xe.jpg" alt="Xe robot chữa cháy" width="300" align="right">

| Bộ phận | Chân ESP32 chính |
|---|---|
| Driver bánh TB6612FNG | PWMA 18 · AIN1 21 · AIN2 22 · PWMB 19 · BIN1 23 · BIN2 25 · STBY 26 |
| Bơm nước (qua MOSFET) | GPIO 17 |
| Servo đế / servo nghiêng | GPIO 13 / GPIO 14 |
| Hồng ngoại lửa trái · giữa · phải | GPIO 39 · 36 · 34 |
| Cảm biến khói MQ-2 (chia áp) | GPIO 35 |
| Siêu âm HC-SR04 | TRIG 32 · ECHO 33 (chia áp) |
| Còi | GPIO 27 |
| Camera | ESP32-CAM AI Thinker, gửi hình riêng qua Wi-Fi |

Vòi gắn cố định trên thân xe. Camera đặt ở góc trước bên phải. Xe chỉ có một cảm biến siêu âm phía trước, không có encoder và không có cảm biến phía sau.

<br clear="right">

## 📁 Cấu trúc thư mục

```text
robot-chua-chay-esp32/
├── firmware/
│   ├── fire_core/            # Sketch Arduino cho ESP32 chính (V5.28)
│   │   ├── fire_core.ino     #   vòng lặp chính, đọc cảm biến thật
│   │   ├── fire_core.h       #   máy trạng thái, logic quyết định
│   │   ├── robot_config.h    #   thông số xe (tầm phun, tâm vòi, tuần tra…)
│   │   ├── hil_node.h        #   giao thức lệnh với app
│   │   ├── wifi_link.h       #   UDP Wi-Fi có khóa ghép đôi
│   │   └── test/             #   18 bộ test C++ chạy trên máy tính
│   └── file_nap/             # Bản build sẵn: app .bin, partitions, bootloader
├── app/                      # App điều khiển V2.26 (Python + giao diện web)
│   ├── khoi_dong.py          #   menu khởi động
│   ├── app_dieu_khien.py     #   máy chủ app, cầu nối Wi-Fi/USB
│   ├── giao_dien/            #   giao diện web
│   ├── cau_hinh_wifi_xe.py   #   ghép Wi-Fi cho xe qua USB
│   └── robot_profile.json    #   hồ sơ xe: tâm vòi, tầm phun, servo…
├── nhan_dien/                # Nhận diện lửa: YOLO, màu, kết hợp nhiều nguồn
│   └── huan_luyen/runs/      #   trọng số YOLO đã huấn luyện
└── docs/
    ├── HUONG_DAN.txt         # Hướng dẫn sử dụng và ghi chú từng phiên bản
    ├── QUY_TRINH_AUTO.md     # Quy trình chạy AUTO
    ├── assets/               # Ảnh bìa, logo, ảnh xe
    └── media/                # Video thử nghiệm và ảnh GIF
```

## 🚀 Bắt đầu nhanh

### 1. Nạp firmware cho ESP32 chính

**Cách A, Arduino IDE.** Cài gói board *esp32 by Espressif*, chọn **DOIT ESP32 DEVKIT V1**. Mở `firmware/fire_core/fire_core.ino` rồi bấm Upload.

**Cách B, dùng bản build sẵn.** Cách này chỉ ghi phần chương trình và dùng cho bo đã từng nạp `fire_core`. Bo mới thì dùng cách A.

```bash
pip install esptool
python -m esptool --chip esp32 --port COM9 --baud 115200 write_flash 0x10000 firmware/file_nap/ESP32_chinh_V5.28_app.bin
```

> [!WARNING]
> Trước khi nạp, đóng app và ngắt nguồn bánh, bơm và servo. Chỉ cắm USB của ESP32 chính.

### 2. Cài app trên laptop

```bash
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

### 3. Thử app bằng mô phỏng (không cần xe)

```bash
python app/khoi_dong.py --che-do mo-phong
```

### 4. Ghép xe qua Wi-Fi rồi lái

```bash
python app/cau_hinh_wifi_xe.py COM9   # gõ tên + mật khẩu Wi-Fi 2,4 GHz, chỉ gửi qua dây USB
python app/khoi_dong.py               # chọn 1 (xem) hoặc 2 (lái)
```

Bước ghép tạo tệp `app/wifi_xe.json` chứa khóa ghép đôi và địa chỉ của xe. Tệp này **không được đưa lên Git**. Mẫu định dạng nằm ở [`app/wifi_xe.example.json`](app/wifi_xe.example.json). Mật khẩu Wi-Fi chỉ lưu trong chip ESP32, không lưu trên máy tính.

## 🧪 Kiểm thử

Logic của xe được kiểm thử trên máy tính bằng Arduino giả lập và xe mô phỏng 2D. Các tình huống lấy theo những lần chạy xe thật.

```bash
cd firmware/fire_core/test
g++ -std=c++11 -O2 -I.. -Imock_arduino -o t test_real_car_20261205b.cpp && ./t
```

Bộ `test_real_car_20261205b.cpp` kiểm tra các thay đổi của V5.28:

- lệch tâm vòi;
- phun ở 52 cm và 60 cm;
- lùi từ 18 cm;
- bánh trượt khi lùi;
- tuần tra 3 phút trong phòng không đâm tường;
- dừng ngay khi thấy lửa;
- mất camera thì đứng yên.

Hiện cả 18 bộ đều đạt.

## 📚 Tài liệu thêm

- [`docs/HUONG_DAN.txt`](docs/HUONG_DAN.txt): hướng dẫn đầy đủ và ghi chú từng phiên bản.
- [`docs/QUY_TRINH_AUTO.md`](docs/QUY_TRINH_AUTO.md): quy trình chạy chế độ Tự động.
- [`app/APP_DIEU_KHIEN.md`](app/APP_DIEU_KHIEN.md): chi tiết app và lịch sử thay đổi.

## ⚠️ Lưu ý

Đây là dự án học tập và thử nghiệm, **không phải thiết bị phòng cháy chữa cháy**. Xe dùng nước gần mạch điện và pin, nên phải có người giám sát. Để trống phía sau xe khi thử vì xe không có cảm biến phía sau. Luôn để tay gần nút DỪNG KHẨN.

## 📄 Giấy phép

Mã nguồn phát hành theo [giấy phép MIT](LICENSE). Bạn được dùng, sửa và chia sẻ lại, chỉ cần giữ nguyên dòng bản quyền và nội dung giấy phép.
