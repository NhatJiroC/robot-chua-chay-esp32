<p align="center">
  <img src="docs/assets/banner.jpg" alt="Robot chữa cháy ESP32" width="100%">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ESP32-DOIT%20DevKit%20V1-E7352C?logo=espressif&logoColor=white" alt="ESP32">
  <img src="https://img.shields.io/badge/firmware-FIRE__CORE%20V5.29-ff8a1f" alt="Firmware V5.29">
  <img src="https://img.shields.io/badge/app-V2.27-5aa2ff" alt="App V2.27">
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

<p align="center">
  <a href="https://nhatjiroc.github.io/robot-chua-chay-esp32/"><b>🕹️ Mở mô phỏng 3D ngay trên trình duyệt</b></a>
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
> Đây là các video thử nghiệm tạm thời, quay ngày 05/12/2026 với firmware V5.25 đến V5.27. Bản V5.28 trong repo sửa các lỗi thấy trong chính những video này, đã nạp lên xe ngày 06/12/2026. Bản V5.29 sửa tiếp theo hai lần chạy ngày 06/12/2026, đạt trên mô phỏng, **chưa nạp lên xe**. Các video đã bỏ tiếng và làm mờ địa chỉ mạng.

## 🕹️ Mô phỏng 3D

<table>
  <tr>
    <td width="50%" align="center">
      <a href="https://nhatjiroc.github.io/robot-chua-chay-esp32/"><img src="docs/assets/sim_phun.jpg" alt="Mô phỏng 3D: xe căn tâm vòi và phun nước dập lửa"></a><br>
      <sub><b>Chạy tự động:</b> lùi ra 53 cm, lửa nằm đúng dấu tâm vòi, bơm nước</sub>
    </td>
    <td width="50%" align="center">
      <a href="https://nhatjiroc.github.io/robot-chua-chay-esp32/?view=devices"><img src="docs/assets/sim_thiet_bi.jpg" alt="Mô phỏng 3D: xem từng thiết bị trên xe"></a><br>
      <sub><b>Xem thiết bị:</b> bấm vào linh kiện để xem chân nối và vai trò</sub>
    </td>
  </tr>
</table>

**[▶ Mở mô phỏng 3D](https://nhatjiroc.github.io/robot-chua-chay-esp32/)** chạy ngay trên trình duyệt, không cần cài gì. GitHub không chạy được mã trong README, nên mô phỏng nằm ở trang GitHub Pages của repo. Toàn bộ là một file [`docs/index.html`](docs/index.html) dùng three.js.

- **Xe và thiết bị.** Mô hình dựng theo xe thật và [sơ đồ mạch tổng](docs/hardware/so_do_mach_tong.svg):
  - 3 mạch hạ áp có màn LED: XL4016 6 V, XL4015 #1 và #2 5 V.
  - 3 cảm biến lửa LM393 ở mũi xe, cảm biến khói MQ-2 ở góc trước bên phải, siêu âm HC-SR04.
  - ESP32 chính, ESP32-CAM trên khung pan-tilt 2 servo, TB6612FNG, MOSFET, bơm RS365, bình nước và vòi cố định.
  - Bấm nút **Thiết bị** để mô phỏng tạm dừng và xem chân nối của từng linh kiện.
- **Lõi rút gọn theo V5.28.**
  - Xe cần đủ 2 phiếu bằng chứng (camera, hồng ngoại, khói).
  - Xe căn lửa vào dấu "tâm vòi" x −0,23 và chỉ phun ở 46–60 cm.
  - Lửa gần hơn thì xe lùi liền một mạch.
  - Mỗi nhịp phun tối đa 3 giây.
  - Không có lửa thì xe tuần tra.
- **Kịch bản:** lửa ở xa, lửa sát 18 cm, lửa sau lưng xe, không có lửa. Có thể tự đặt lửa ở bất kỳ đâu trong phòng.
- **Camera trên xe:** khung nhìn từ ESP32-CAM, có hộp lửa và dấu tâm vòi như trong app.
- **Thủ công:** W A S D để chạy, giữ P để bơm, Space để dừng khẩn.

> [!NOTE]
> Mô phỏng này để minh hoạ. Cảm biến chỉ là mô hình gần đúng. Phép kiểm chính thức của firmware là 19 bộ test C++ trong [`firmware/fire_core/test`](firmware/fire_core/test).

## ✨ Có gì mới trong V5.29 · App V2.27

| | Thay đổi | Lý do (từ video thử 06/12) |
|---|---|---|
| 🔁 | **Phát hiện bánh quay ngược lệnh.** Xoay về phía lửa mà đo được ảnh trôi ra xa (2 lần, hoặc 1 lần rồi mất lửa ngay nhịp sau): xe dừng, không phun, báo chờ người. App chỉ cách sửa. Lửa chỉ lụi hay chớp thì không báo. | Hai bên bánh đổi chỗ, app cũ vẫn gửi sơ đồ bánh cũ: xe "né lửa", phun trượt |
| 🧭 | **Tuần tra kiểu robot hút bụi.** Bị ngắt thì đi tiếp, không xoay lại 360°. Xong vòng nhìn thì đi về hướng thoáng nhất. Gặp vật thì xoay góc ngẫu nhiên, ưu tiên hướng trống xa. | Xe gần như chỉ xoay tại chỗ |
| 💧 | **Không ngắt bơm vì một số đo siêu âm xa.** Đang phun có nước thì phải xa liền khoảng 1 giây mới ngắt. | Đang phun ở 44 cm thì siêu âm nhảy 125 cm một nhịp |
| 🖥️ | **App tự đọc lại `hw_config.json`** khi nối lại xe nếu tệp đã đổi, và ghi sơ đồ bánh vào nhật ký. | Sửa `swap` lúc app đang mở mà app không biết |

Trên mô phỏng phòng 4 × 3 m có 2 hộp (6 điểm xuất phát, 5 phút), xe đi qua 15% sàn thay vì 8%, camera nhìn 92% sàn thay vì 88%, không va chạm, không lượt nào đứng chờ người.

Bản trước, V5.28 · App V2.26, thêm:
- tâm vòi lệch (x −0,23; y +0,03);
- tầm phun 46–60 cm;
- lùi liền một mạch;
- tuần tra khi không có lửa.

Chi tiết trong [CHANGELOG.md](CHANGELOG.md).

Có thể chỉnh các số trên trong `app/robot_profile.json` mà không cần nạp lại firmware: `aim_point`, `spray_range_cm`, `patrol_mode` (0 = đứng yên, 1 = chỉ xoay nhìn, 2 = xoay và đi).

## 📈 Tiến độ

*Cập nhật 06/12/2026 · firmware V5.29 · app V2.27*

| Hạng mục | Trạng thái |
|---|---|
| Lái tay qua Wi-Fi bằng bàn phím hoặc tay cầm, xem camera trực tiếp | ✅ Chạy trên xe thật |
| Nhận diện lửa: YOLO + màu, 3 mắt hồng ngoại, cảm biến khói MQ-2 | ✅ Chạy trên xe thật |
| Bơm tay, mồi ống, dừng khẩn, tắt tải khi mất kết nối | ✅ Chạy trên xe thật |
| AUTO: căn thân, tiến, phun, ảnh xác nhận hết lửa | ✅ Đã tự dập tắt lửa trên xe thật (V5.27, 05/12) |
| Tâm vòi lệch, tầm phun 46–60 cm, lùi liền một mạch | 🧪 V5.28 đạt mô phỏng, đã nạp lên xe, chưa chạy thử |
| Tuần tra khi không có lửa | 🧪 V5.28 thử trên xe 06/12: chỉ xoay tại chỗ. V5.29 đạt mô phỏng, chưa nạp |
| Phát hiện bánh quay ngược lệnh, không ngắt bơm vì siêu âm nhảy | 🧪 V5.29 đạt mô phỏng, chưa nạp |
| Mất Wi-Fi giữa chừng (video 18:23, khoảng phút 4:45) | 🔍 Chưa rõ nguyên nhân. Chỉ nối lại được sau khi ESP32 khởi động lại, nghi do nguồn |

```mermaid
timeline
    title Hành trình phát triển
    Cuối 10/2026 : Thử bơm, motor, ESP32-CAM : Sơ đồ mạch tổng : Bắt đầu lõi fire_core
    11/2026 : Wi-Fi và nhận diện YOLO + màu : Mô phỏng HIL V5.8–V5.9 : AUTO V5.15–V5.17 trên xe bốn bánh
    01–03/12/2026 : V5.18–V5.25 sửa theo video xe thật
    05/12/2026 : V5.27 tự dập tắt lửa thật : V5.28 tâm vòi, lùi liền mạch, tuần tra
    06/12/2026 : V5.29 phát hiện bánh quay ngược, tuần tra kiểu robot hút bụi
```

**Việc tiếp theo**

1. Đóng hẳn app cũ, mở app V2.27. Ở Thủ công bấm phím D: xe phải quay sang phải.
2. Nạp V5.29, thử lại tâm vòi, tầm phun 46–60 cm và tuần tra ở chỗ rộng. Đứng gần để bấm DỪNG KHẨN.
3. Đo điện áp nguồn lúc bơm và motor chạy để tìm nguyên nhân mất Wi-Fi.

Chi tiết từng phiên bản, từ V5.10 / V2.2 tới bản hiện tại, nằm trong [CHANGELOG.md](CHANGELOG.md).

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
    subgraph CORE["🧠 ESP32 chính · fire_core V5.29"]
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
| Driver TB6612FNG cho 4 motor (mỗi kênh 2 motor cùng bên) | PWMA 18 · AIN1 21 · AIN2 22 · PWMB 19 · BIN1 23 · BIN2 25 · STBY 26 |
| Bơm RS365 (qua module MOSFET) | GPIO 17 |
| Servo MG90 quay ngang / nâng hạ | GPIO 13 / GPIO 14 |
| Hồng ngoại lửa LM393 trái · giữa · phải | GPIO 39 · 36 · 34 |
| Cảm biến khói MQ-2 (chia áp) | GPIO 35 |
| Siêu âm HC-SR04 | TRIG 32 · ECHO 33 (chia áp) |
| Còi MH-FMD | GPIO 27 |
| Camera | ESP32-CAM AI Thinker, gửi hình riêng qua Wi-Fi |

Vòi gắn cố định trên thân xe. Camera đặt ở góc trước bên phải. Xe chỉ có một cảm biến siêu âm phía trước, không có encoder và không có cảm biến phía sau.

<br clear="right">

### Nguồn điện và sơ đồ mạch tổng

Pin 3S (9–12,6 V) đi qua cầu chì F1 và công tắc SW1, rồi chia ra ba bộ hạ áp:

| Bộ hạ áp | Điện áp | Cấp cho |
|---|---|---|
| XL4016 | 6,0 V | Bơm RS365 và 4 motor (VM của TB6612FNG) |
| XL4015 #1 | 5,0 V | ESP32 chính (qua J1), servo, cảm biến |
| XL4015 #2 | 5,0 V | Chỉ ESP32-CAM, kèm tụ 2200 µF + 104 sát camera |

<p align="center">
  <a href="docs/hardware/so_do_mach_tong.svg"><img src="docs/hardware/so_do_mach_tong.jpg" alt="Sơ đồ mạch tổng ESP32 + ESP32-CAM + bơm + 4 motor + cảm biến" width="100%"></a><br>
  <sub>Bấm vào hình để xem bản SVG nét. Bản HTML có thể phóng to nằm ở <a href="docs/hardware/so_do_mach_tong.html"><code>docs/hardware/so_do_mach_tong.html</code></a>.</sub>
</p>

> [!CAUTION]
> Đo và chỉnh XL4016 = 6,0 V và cả hai XL4015 = 5,0 V trước khi nối tải. Không nối chung hai đầu OUT+ 5 V. Không nối đầu 6 V vào camera. Khi cắm USB vào ESP32 chính thì tháo J1, khi chạy bằng pin thì rút USB rồi nối lại J1.

## 📁 Cấu trúc thư mục

```text
robot-chua-chay-esp32/
├── firmware/
│   ├── fire_core/            # Sketch Arduino cho ESP32 chính (V5.29)
│   │   ├── fire_core.ino     #   vòng lặp chính, đọc cảm biến thật
│   │   ├── fire_core.h       #   máy trạng thái, logic quyết định
│   │   ├── robot_config.h    #   thông số xe (tầm phun, tâm vòi, tuần tra…)
│   │   ├── hil_node.h        #   giao thức lệnh với app
│   │   ├── wifi_link.h       #   UDP Wi-Fi có khóa ghép đôi
│   │   └── test/             #   19 bộ test C++ chạy trên máy tính
│   └── file_nap/             # Bản build sẵn: app .bin, partitions, bootloader
├── app/                      # App điều khiển V2.27 (Python + giao diện web)
│   ├── khoi_dong.py          #   menu khởi động
│   ├── app_dieu_khien.py     #   máy chủ app, cầu nối Wi-Fi/USB
│   ├── giao_dien/            #   giao diện web
│   ├── cau_hinh_wifi_xe.py   #   ghép Wi-Fi cho xe qua USB
│   └── robot_profile.json    #   hồ sơ xe: tâm vòi, tầm phun, servo…
├── nhan_dien/                # Nhận diện lửa: YOLO, màu, kết hợp nhiều nguồn
│   └── huan_luyen/runs/      #   trọng số YOLO đã huấn luyện
├── docs/
│   ├── HUONG_DAN.txt         # Hướng dẫn sử dụng và ghi chú từng phiên bản
│   ├── QUY_TRINH_AUTO.md     # Quy trình chạy AUTO
│   ├── index.html            # Mô phỏng 3D (three.js), trang GitHub Pages
│   ├── hardware/             # Sơ đồ mạch tổng (SVG, HTML, ảnh xem nhanh)
│   ├── assets/               # Ảnh bìa, logo, ảnh xe, ảnh mô phỏng
│   └── media/                # Video thử nghiệm và ảnh GIF
└── CHANGELOG.md              # Lịch sử phiên bản V5.10 → V5.29
```

## 🚀 Bắt đầu nhanh

### 1. Nạp firmware cho ESP32 chính

**Cách A, Arduino IDE.** Cài gói board *esp32 by Espressif*, chọn **DOIT ESP32 DEVKIT V1**. Mở `firmware/fire_core/fire_core.ino` rồi bấm Upload.

**Cách B, dùng bản build sẵn.** Cách này chỉ ghi phần chương trình và dùng cho bo đã từng nạp `fire_core`. Bo mới thì dùng cách A.

```bash
pip install esptool
python -m esptool --chip esp32 --port COM9 --baud 115200 write_flash 0x10000 firmware/file_nap/ESP32_chinh_V5.29_app.bin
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
g++ -std=c++11 -O2 -I.. -Imock_arduino -o t test_real_car_20261206.cpp && ./t
```

Bộ `test_real_car_20261206.cpp` kiểm tra các thay đổi của V5.29, dựng từ hai video ngày 06/12:

- bánh quay ngược thì dừng chờ người, không phun (V5.28 xoay mãi);
- bánh đúng chiều thì không báo nhầm, kể cả khi lửa trôi chậm, xe quay nhanh hoặc chậm hơn số đoán, lửa lụi hay camera chớp mất lửa sau mỗi nhịp xoay;
- siêu âm nhảy xa một nhịp lúc phun thì vẫn phun tới khi tắt lửa, xa kéo dài thì vẫn ngắt bơm;
- camera nghi nhầm mỗi 20 giây thì xe vẫn đi tuần tiếp;
- độ phủ phòng 4 × 3 m có vật cản, không va chạm, không kẹt góc.

Bộ `test_real_car_20261205b.cpp` kiểm tra các thay đổi của V5.28 (tâm vòi, tầm phun, lùi, tuần tra, mất camera).

Hiện cả 19 bộ đều đạt.

## 📚 Tài liệu thêm

- [`CHANGELOG.md`](CHANGELOG.md): lịch sử phiên bản từ lúc bắt đầu tới V5.29.
- [`docs/hardware/so_do_mach_tong.svg`](docs/hardware/so_do_mach_tong.svg): sơ đồ mạch tổng đầy đủ.
- [`docs/HUONG_DAN.txt`](docs/HUONG_DAN.txt): hướng dẫn đầy đủ và ghi chú từng phiên bản.
- [`docs/QUY_TRINH_AUTO.md`](docs/QUY_TRINH_AUTO.md): quy trình chạy chế độ Tự động.
- [`app/APP_DIEU_KHIEN.md`](app/APP_DIEU_KHIEN.md): chi tiết app và lịch sử thay đổi.

## ⚠️ Lưu ý

Đây là dự án học tập và thử nghiệm, **không phải thiết bị phòng cháy chữa cháy**. Xe dùng nước gần mạch điện và pin, nên phải có người giám sát. Để trống phía sau xe khi thử vì xe không có cảm biến phía sau. Luôn để tay gần nút DỪNG KHẨN.

## 📄 Giấy phép

Mã nguồn phát hành theo [giấy phép MIT](LICENSE). Bạn được dùng, sửa và chia sẻ lại, chỉ cần giữ nguyên dòng bản quyền và nội dung giấy phép.
