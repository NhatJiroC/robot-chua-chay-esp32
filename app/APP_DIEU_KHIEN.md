# App điều khiển xe chữa cháy

## App V2.23 và ESP32 V5.25

Ở khoảng trên 25 đến 40 cm, xe có thể thiếu chỗ xoay dù ngọn lửa ở ngay phía trước. Khi camera và hồng ngoại giữa cùng thấy mục tiêu, xe dừng lấy ba ảnh và các số đo siêu âm mới, rồi tiến thẳng tối đa 0,32 giây và đo lại. Nếu hai nhịp không thu hẹp được khoảng cách, xe dừng. Phía trước còn 25 cm mà hồng ngoại giữa vẫn chưa xác nhận lửa gần, xe dừng bánh và giữ bơm tắt.

Nếu giao diện báo **Bơm AUTO đang khóa · chưa nhận mốc camera–vòi**, kiểm tra mục **Mốc camera–vòi**. Chép lại hồ sơ đã đo của chính xe nếu cách lắp còn nguyên, hoặc dùng `PROMPT_MO_KHOA_BOM_LAPTOP.md` để đo ở 20 cm.

## App V2.22 và ESP32 V5.24

AUTO phun khi xe đã đứng yên, ngắm đúng lửa và sonar báo trong khoảng 15–25 cm. Cự ly cũng phải nằm trong ±5 cm quanh mốc camera–vòi đã đo. Đo mốc ở 20 cm để dùng toàn bộ dải. Hướng dẫn trên laptop nằm trong `PROMPT_MO_KHOA_BOM_LAPTOP.md`.

Khi lửa ở gần hơn cự ly phun, camera và cảm biến giữa phải cùng thấy lửa phía trước. Xe lùi thẳng từng nhịp khoảng 0,25 giây, dừng để lấy ảnh và số đo mới. Nếu lùi hai nhịp mà khoảng cách tăng dưới 2 cm hoặc đã dùng hết 1,5 giây lùi, xe dừng chờ người. Bơm tắt suốt lúc di chuyển. Xe chỉ đo được khoảng cách phía trước.

## App V2.20 và ESP32 chính V5.23: thấy lửa thì tiến (01/12/2026)

Sửa theo ba video chạy xe thật ngày 01/12/2026. Trong cả ba lần AUTO không phun:

- **Hồng ngoại không còn phải chờ camera.** V2.19 gửi 4095 cho cả ba cảm biến lửa tới khi camera xác nhận trong 1 s,
  nên IR giữa đọc 82 trước mũi xe mà lõi vẫn 0 phiếu. V2.20 gửi ngay số thật của kênh đang **chập chờn** như lửa
  (ít nhất 2 lần đổi chiều ≥ 150 ADC trong 1 s), hoặc **vừa chuyển** từ "chưa báo" (≥ 3800) sang báo trong 10 s gần
  nhất. Module lửa trên xe chỉ có 3 chân (DO, GND, VCC): ESP32 đọc ngõ ra số của LM393, lửa mạnh làm DO nằm im ở mức
  thấp (ví dụ 82) chứ không chập chờn. Kênh báo liên tục quá 10 s mà không chập chờn (nắng, 73–150 ở video ban ngày)
  bị giữ ở 4095, trừ khi camera vừa xác nhận lửa trong 3 s.
- **Module 3 chân không có AO:** tầm xa do **biến trở xanh** quyết định, không chỉnh bằng phần mềm được. Số ở giữa
  (1200–1650…) là trung bình của ngõ ra đang bật tắt sát ngưỡng.
- **Camera "nghi" + IR đúng hướng = phiếu camera.** Khi bộ nhận diện còn "nghi" (chưa đủ 2 s / 6 mẫu / 60 %) nhưng có
  hộp lửa, và cảm biến IR ở đúng hướng hộp đó (đã qua lọc nắng) đọc ≤ 3000, app tính như camera thấy lửa. Ô Camera
  hiện "có phiếu · nghi + IR".
- **Lửa không còn bị coi là vật chắn.** Lõi coi tiếng dội ≤ 55 cm là lửa khi cảm biến giữa ≤ `fireNearAdc`. Số cũ
  1000 là giả định mô phỏng; lửa giấy thật ở 23–27 cm chỉ đọc 1200–1650. App gửi `H NEAR <adc> <ms>` lấy từ
  `robot_profile.json` → `flame_sensors` (tạm **2500**, giữ đỉnh **1000 ms**). Đo lại rồi sửa số trong tệp đó,
  không cần nạp lại firmware: đặt đám lửa nhỏ nhất ở 30 cm và 35 cm, ghi số **cao nhất** của cột giữa trong 10 s,
  đặt `fire_near_adc` cao hơn số đó khoảng 200.
- **Giữ phiếu 1,5 s.** Đã đủ 2 phiếu thì khi còn 1 phiếu, xe không dừng xác nhận lại trong 1,5 s (ảnh chớp mất).
  Mất hết phiếu thì vẫn dừng chờ tối đa 5 s như cũ.
- **Tự thử lại sau khi dừng vì vật chắn.** Khi siêu âm ổn định cho thấy phía trước đã trống, hoặc tiếng dội nay là
  chính đám lửa (camera + IR giữa), xe tự đánh giá lại. Trước đây phải chuyển Thủ công rồi Tự động.

Chưa đổi: AUTO vẫn **không phun** khi chưa đo mốc camera–vòi; một nguồn bằng chứng vẫn không cho lăn bánh tới.
Kiểm thử: `fire_core/test/test_real_car_20261201.cpp` dựng lại các cảnh trong video, chạy trên cả V5.22 và V5.23.

## Bám mục tiêu với app V2.19 và ESP32 chính V5.22

Khi đã xác nhận một ngọn lửa, app ưu tiên vùng ảnh vừa thấy. Nếu mất hộp ở toàn khung,
app chạy lại YOLO trên vùng lân cận của ảnh hiện tại. Hai ảnh khác nhau phải có hộp
lửa cùng vị trí, đủ điểm và màu phù hợp trước khi chuyển vào bộ xác nhận. Vùng tìm
lại hết hạn sau 2,5 giây kể từ lần thấy lửa đã xác nhận trên toàn khung.

Ở khoảng trên 70 đến 100 cm, nếu xoay một nhịp mà ảnh mới vẫn cho thấy mục tiêu
chỉ lệch nhẹ, V5.22 có thể tiến và chỉnh hướng bằng chênh lệch tốc độ hai bên bánh.
Xe cần ba phép đo siêu âm riêng, hướng IR phù hợp và hình lửa mới sau khi dừng xoay.
Khi mất echo trong lúc tiếp cận, hai bánh dừng. Có thể thử số đo riêng ở chế độ
xem bằng cách đặt một tấm phẳng thẳng trước HC-SR04 ở 30 cm rồi 80 cm.
Dòng siêu âm hiện khoảng cách đến vật phản xạ phía trước. Để phun tự động cần đo
mốc camera và vòi theo hướng dẫn trong gói.

Lập 10/11/2026, cập nhật 11/11/2026. Thay bản V1 (sao lưu: `backups/app_dieu_khien_before_v2_20261110/`).

## Vì sao phải có V2

V1 chỉ **xem** được khi nối COM thật: nó không gửi dòng `S`, nên firmware coi là mất liên lạc
sau 200 ms và không bao giờ bật tải; trong Tự động lõi cũng không có số cảm biến nào. V2 là cầu nối đầy đủ:

```
ESP32 (3 lửa, MQ-2, HC-SR04 thật) --R--> app --S--> fire_core      mỗi 20 ms
ESP32-CAM --ảnh--> app --/api/cam--> cầu nối KẾT HỢP (YOLO + MÀU)
                       app <--UDP 5005-- cầu nối;  app --C--> fire_core   xe thật (mặc định --camera auto)
ESP32-CAM --ảnh--> app: nhan_dien_lua.py (HSV) --C--> fire_core    giả lập (--camera noi-bo)
bộ nhận diện ngoài (UDP 5005)     ------> app --C--> fire_core      tuỳ chọn --camera udp
tay cầm / trình duyệt             ------> app --M--> fire_core      chế độ Thủ công
fire_core --O/P/K/V/E--> app --> giao diện web + nhật ký logs/app/app_*.log
```

Cần firmware **FIRE_CORE_HIL_V5.1+** có `sensors_real.h` (bản V5.7 hiện tại đạt).

## Chạy

Nháy đúp **`Robot chua chay.lnk`** (hoặc `APP_DIEU_KHIEN.cmd`) rồi chọn trong menu:

| Số | Chế độ | Ghi chú |
| --- | --- | --- |
| 1 | Giả lập | Không cần phần cứng, có nút **Lửa giả** để tập |
| 2 | Xe thật — chỉ xem | Tải TẮT, đọc cảm biến thật |
| 3 | Xe thật — bánh | Cho phép motor; servo, bơm khoá |
| 4 | Xe thật — đầy đủ | Bánh + servo tilt + bơm **chạy khô 300 ms** + còi |
| 5 | Lõi thật trên PC | `pc_core`, cảm biến giả |
| 6 | Xe qua Wi-Fi — chỉ xem | Tải TẮT + tự nối camera `esp32cam.local` + nhận diện lửa |
| 7 | Xe qua Wi-Fi — đầy đủ | Như 4, qua Wi-Fi, tự nối camera + nhận diện lửa |

Xe thật tự tìm cổng USB của ESP32 chính (CP210x/CH34x; bỏ qua FTDI của ESP32-CAM), tìm lại mỗi lần cắm lại USB.
Gọi trực tiếp vẫn được: `APP_DIEU_KHIEN.cmd COM10 --tai motor`, thêm:

- `--camera auto` (**mặc định**, 14/11/2026): xe thật (`--cong` / `--wifi`) → **`ket-hop`** nếu tìm thấy thư mục
  nhận diện, không thấy thì **`khong`** (in cảnh báo; Tự động không phun vì lõi cần camera); giả lập / `pc_core` →
  `noi-bo`. Xem mục "Nhận diện lửa KẾT HỢP" dưới;
- `--camera ket-hop`: bộ nhận diện của thư mục `thu-nhan-dien-lua` (cây KẾT HỢP YOLO + MÀU, xác nhận 2 s / 6 mẫu /
  60 %), chạy **nguyên vẹn** trong tiến trình riêng `cau_noi_nhan_dien.py`. Thêm `--nhan-dien-thu-muc <đường dẫn>`,
  `--nhan-dien-python <python có torch + ultralytics>`, `--nhan-dien-che-do KET-HOP|YOLO|MAU` khi cần;
- `--camera noi-bo`: bộ HSV `nhan_dien_lua.py` chạy trong app — **chỉ hợp ảnh mô phỏng** (camera thật không có kính
  lọc IR, ảnh gần như xám nên mặt nạ màu cam gần như không bắt được lửa thật);
- `--camera udp`: chương trình khác tự gửi JSON `{"ok","fire","x","y","age_ms"}` tới UDP 127.0.0.1:5005;
  `--camera khong`: tắt nhận diện;
- `--xem-camera http://esp32cam.local:81/stream`: nối sẵn ảnh ESP32-CAM khi mở app (menu 6/7 tự thêm; hoặc bấm
  **Nối camera** trên giao diện);
- `--lan`: mở trên điện thoại cùng Wi-Fi bằng đúng đường dẫn có `?t=…` in trên cửa sổ.

Chọn nhóm tải chỉ là **cho phép**. Tải thật chỉ bật khi bấm **Bật tải thật** (có hộp xác nhận) hoặc **A** trên tay cầm.

## Giao diện (thiết kế lại 11/11/2026)

App mở thành **cửa sổ riêng** (Edge chế độ app: không thanh địa chỉ, không tab, icon riêng trên thanh tác vụ), không
phải một trang trong trình duyệt. **Đóng cửa sổ = thoát app**: app dừng khẩn, tắt tải, ghi tóm tắt rồi mới thoát.
Lối tắt có icon: `fire_core\sim\Robot chua chay.lnk` (kéo ra màn hình hoặc ghim vào Start). Chạy tay: thêm `--cua-so`.

Bản v3 lấy linh vật trong icon làm "gương mặt" của app: nền đen ấm, màu nhấn cam lửa, thẻ bo tròn. Màn hình rộng
(≥ 1180 px) vừa khít cửa sổ, không cuộn:

| Vùng | Nội dung |
| --- | --- |
| Thanh trên | trạng thái kết nối · nút **Sẵn sàng** (bấm mở danh sách kiểm tra: mục lỗi/cần để ý ghi đủ, mục đạt gom thành thẻ) · **Thủ công / Tự động** · công tắc **Tải thật** · tối/sáng · âm báo · phím tắt · **DỪNG KHẨN** |
| Cột trái | **robot đang làm gì**: gương mặt robot đổi nét theo lõi (mắt nhìn về phía lửa, cười khi phun, mắt X khi dừng khẩn, nhắm khi mất kết nối), một câu dễ hiểu + mã lõi nhỏ, 7 bước, 3 ô bằng chứng **Lửa / Khói / Camera** (cần 2 trong 3), bơm còn (thời gian, không phải mực nước) |
| Giữa | **Camera trên xe** (khung lớn, luôn có): ảnh ESP32-CAM trực tiếp + số khung/s, tâm ngắm, khung **lửa** theo x/y của bộ nhận diện, dòng nhận diện (KẾT HỢP: đang nạp model / đang nghi / đã xác nhận lửa / không thấy), nút **Màu** (gốc / cân màu — mặc định / đen trắng: chỉ đổi ảnh hiển thị, xem mục "Màu ảnh camera"), pan/tilt, báo "đang phun". **Ảnh đứng hình > 1 s hoặc mất camera: ảnh chuyển xám kèm chữ đỏ "không lái theo ảnh này"** |
| Cột phải | **Quanh xe**: sơ đồ xe thật nhìn từ trên (vẽ phóng to) — 4 bánh TT (gai lốp chạy theo chiều quay: cam tiến, xanh lùi, số PWM hai bên), cản trước có 3 cảm biến lửa (sáng cam khi thấy lửa) + HC-SR04, cụm pan/tilt camera + vòi xoay theo pan, ESP32 · TB6612 · bơm · MQ-2 (vòng cam khi có khói), pin 2×18650, bình nước (vẽ theo thời gian bơm còn, không đo mực nước), vòng 40/80/120 cm từ mũi xe, quạt siêu âm tới vật cản, ngọn lửa theo hướng lõi chọn, ống + tia nước khi bơm · **Tay cầm**: hình tay cầm vẽ đúng trạng thái đọc được (LB đang giữ, vị trí cần trái, A đã bật, nút đang nhấn), câu hướng dẫn bước tiếp theo, tốc độ, hàng phím LB / A / B / X·Y. Nút lái trên màn hình chỉ hiện ở điện thoại |
| Dải dưới | 3 biểu đồ 60 s chung vạch rê chuột: lửa (ngưỡng 3000), MQ-2 (nền + ngưỡng khói, nút Lấy nền), siêu âm |
| Ngăn đáy | Nhật ký · Tải thật · Phiên · Bảng số (phím **L** mở/thu) |

- **Số đo thật và số lõi tự tính** (sửa 12/11/2026): đo thật trên xe là 3 cảm biến lửa, MQ-2 (mV), siêu âm, sóng
  Wi-Fi, trạng thái lõi, PWM bánh. **Không có cảm biến** cho góc servo và mực nước: "lệnh pan/tilt" là góc lõi ra lệnh,
  **Bơm còn** (trước gọi "Nước còn") là đồng hồ đếm lùi thời gian bơm, bình nước trên hình xe vẽ theo đồng hồ đó.
  Xe thật mà nhóm tải không gồm servo (`H MASK` thiếu 2/8) → camera ghi "servo khoá · chưa có góc", cụm pan/tilt
  trên hình xe mờ và không xoay; không gồm bơm (thiếu 4) → "Bơm còn: khoá", bơm + ống + bình mờ, nút Nạp tắt.
  Giả lập / lõi trên PC vẫn vẽ đủ để thử giao diện.
- Mặc định **nền tối**; nút ☾/☀ đổi tối → sáng → theo máy (nhớ theo máy).
- Hộp xác nhận tự thiết kế khi **bật tải thật**, **chuyển Tự động** khi còn mục chưa đạt, **lấy lại nền MQ-2**.
- Cửa sổ hẹp (< 1180 px): trạng thái + camera một hàng, Quanh xe + Tay cầm hàng dưới, rồi cuộn; màn thấp (≤ 820 px, vd 1366×768) tự thu gọn để không cuộn; điện thoại (`--lan`): một cột, nút **DỪNG KHẨN** nổi cố định ở đáy.
- **Camera**: app là nơi đọc **duy nhất** luồng ESP32-CAM (camera thường chỉ phát cho một nơi) rồi phát lại cho giao diện ở `/api/cam`, nhờ vậy đo được tuổi từng khung hình. Bấm **Nối camera**, nhập địa chỉ (gợi ý `http://192.168.4.1:81/stream`, Wi-Fi `ESP32-CAM-Test`); app nhớ địa chỉ cho lần sau và tự thử lại mỗi 1 s khi mất. Chỉ nhận địa chỉ trong mạng cục bộ (192.168.x.x, 10.x.x.x, 172.16–31.x.x, *.local).
  - **Nên cho camera vào mạng có router** (Wi-Fi nhà, điểm phát điện thoại, hoặc Mobile Hotspot 2,4 GHz của laptop) qua trang `http://192.168.4.1/net`, rồi nối app tới `http://esp32cam.local:81/stream` (hoặc IP router cấp). Đo 12/11/2026: qua router 10,9 khung/s, 1 lần đứng > 1 s/phút; qua Wi-Fi riêng `ESP32-CAM-Test` chỉ 0–4,8 khung/s, kẹt nhiều giây và bị cắt luồng (xem `logs/camera_session_2026-11-12.md`).
  - Firmware V18 chỉ có **một luồng phát** ở cổng 81: khi dùng app, **đóng trang 192.168.4.1 trên trình duyệt/điện thoại**, nếu không app phải chờ và gần như không có khung.
  - App chờ một khung tới **12 s** (firmware cho một khung gửi tối đa 8 s). Bản trước chỉ chờ 3 s nên cứ gặp một lần kẹt là bỏ kết nối, rồi lần nối lại phải xếp hàng sau luồng cũ còn treo trên camera → nối/hết giờ liên tục (sửa 12/11/2026). Rê chuột lên nhãn trạng thái camera để xem số khung đã nhận và số lần mở kết nối.
  - Đo 27/10: tắt cảm biến (bench) 458 khung/32 s không kẹt; bật cảm biến 34 khung/36 s, kẹt tới 7,6 s. Hai lần đo **khác cấu hình** (bench 480×320 q24 TX 15 dBm) nên mới là gợi ý lỗi ở bo khi cảm biến chạy (nguồn qua FTDI / nhiễu), chưa phải kết luận.
- **Tay cầm** (pygame trong `.venv`, mở app bằng `APP_DIEU_KHIEN.cmd`): **A** gỡ dừng khẩn, về Thủ công và **bật tải thật được phép** (hai cần, LB và RB phải ở giữa / nhả); **giữ LB** + cần trái để lái, thả là bánh về 0; **B** dừng khẩn; **X / Y** chậm / nhanh (45 / 70 / 100 %). Mất tay cầm khi đang lái → dừng khẩn.
  - **Servo bằng tay** (thêm 12/11/2026, chạy cả USB lẫn Wi-Fi, không cần nạp lại ESP32 — firmware ≥ V5.6): **giữ LB + cần phải**: ngang = đế (pan), dọc = servo trên (tilt), chỉ trục lệch nhiều hơn có tác dụng. Kiểu **nhấn–nhả** như công cụ USB cũ (đã bỏ 13/11/2026): còn giữ cần thì servo quay (xung 1500 ± 46…56 µs qua `H PTAP` / `H TTAP`, app gia hạn mỗi 50 ms, ESP32 tự ngắt sau 200 ms nếu không được gia hạn), thả cần / thả LB / mất sóng là ngắt. Vừa được phép thì phải đưa cần về giữa một lần. Không có cảm biến góc. Servo lắp ngược: `--pan-dao-chieu`, `--tilt-dao-chieu`. Pan giữ góc (hồ sơ đã xác minh + `--cho-pan`) thì đi bằng `panRate` trong dòng M thay vì nhấn–nhả.
  - **Bơm bằng tay**: **giữ LB + bấm RB** → **một nhịp tối đa 0,3 s** (firmware còn cắt theo `H DRY`, mặc định chạy khô 300 ms), giữ nút không lặp, nghỉ ≥ 1 s giữa hai lần, chỉ khi bánh và servo đứng yên; lái bánh hay gạt servo giữa nhịp → tắt bơm ngay. Trừ vào ngân sách bơm của lõi.
  - Cả hai chỉ chạy khi nhóm tải có servo / bơm (menu **4** hoặc **7**, `--tai day-du`), tải đang **BẬT**, Thủ công, đã bấm A. Nhóm chỉ bánh → thẻ Tay cầm ghi "khoá". Trình duyệt / bàn phím vẫn **chỉ lái bánh**.
- Icon (robot béo tròn rình đốm lửa cam): `giao_dien/icon.svg` (gốc), `icon.ico` (Windows, 16–256 px), `icon-32/180/192/512.png`.
- Mỗi phiên có nhật ký `logs/app/app_*.log` và tóm tắt `app_*_tomtat.json` (ghi mỗi 10 s và khi thoát).
- Bản cũ của giao diện: `testesp32\backups\giao_dien_before_redesign_20261111\` (`index.html` bản đầu nền sáng, `index_v2_sang.html`, `index_v3_toi_xanh.html` bản tối xanh ngay trước v3).

| Phím | Tác dụng |
| --- | --- |
| Space | **Dừng khẩn** (kể cả khi đang mở hộp thoại) |
| T / M | Tự động / Thủ công |
| C | Gỡ dừng khẩn |
| giữ W A S D | Lái (Thủ công, tải đã bật); thả là dừng |
| L | Mở / thu ngăn nhật ký |
| ? | Phím tắt |

## Trình tự trên xe

1. Kê bánh khỏi mặt đất lần đầu. Cấp nguồn, chờ MQ-2 làm nóng **120 s**.
2. Chọn menu **2** (chỉ xem). Bảng **Kiểm tra trước khi chạy** không còn mục đỏ; xem biểu đồ cảm biến có hợp lý.
3. Nếu nền MQ-2 lấy lúc nguồn chưa ổn, bấm **Lấy lại nền MQ-2** khi không khí sạch.
4. Thoát, chọn menu **3**. **Bật tải thật** → giữ W/▲ hoặc LB + cần trái để thử bánh.
5. Chỉ khi bánh, siêu âm, lửa đều đúng mới chọn menu **4** và thử **Tự động**.
6. Dừng khẩn: nút đỏ, **SPACE**, nút **B** tay cầm. Gỡ bằng **Gỡ dừng khẩn**; tải phải bật lại có ý.

## Khoá an toàn (trong mã nguồn, không có nút gỡ)

- Trình duyệt / bàn phím không bao giờ mở bơm và không quay servo (`M … 0 0 0`). Servo và bơm tay chỉ từ tay cầm,
  phải giữ LB, theo các giới hạn ở mục Tay cầm (nhịp bơm ≤ 0,3 s, lệnh servo hết hạn 200 ms trên ESP32).
- Cảm biến thật cũ quá 300 ms → app gửi "cảm biến không hợp lệ", không tự điền số. MQ-2 đọc dưới 20 → khói không hợp lệ.
- Tải đang bật mà **không còn ai giám sát** (trình duyệt không hỏi trạng thái 2 s và tay cầm chưa bật) → dừng khẩn.
- Mất USB, ESP32 tự khởi động lại (hiện lý do, ví dụ **BROWNOUT**) → tải coi như tắt, app tự nối lại và cấu hình lại, **không** tự bật tải.
- Dừng khẩn gửi lại mỗi 200 ms cho tới khi lõi xác nhận; nếu không xác nhận, giao diện báo ngắt nguồn.
- Đổi Tự động/Thủ công không tự gỡ dừng khẩn.
- Servo đế (pan) chỉ mở khi hồ sơ ghi đã xác minh giữ góc **và** có `--cho-pan`. Hồ sơ mặc định `robot_profile.json` đang khoá.
- Bơm có nước: `--bom-co-nuoc` nâng trần mỗi nhịp thật lên 2,5 s (lõi phun 2 s). Mặc định vẫn chạy khô 300 ms.
- Giao diện có mã truy cập ngẫu nhiên mỗi lần chạy, kiểm tra Host (chống DNS rebinding); trang web lạ không gửi lệnh được.

## Cảm biến khói MQ-2 (firmware sửa 11/11/2026, cần nạp lại ESP32)

Trên xe, module MQ-2 này cho AO rất thấp trong không khí sạch (GPIO35 khoảng 0,1–0,2 V). Ở thang 11 dB, ADC
ESP32 không thấy dưới ~0,1 V nên đọc ra 0: firmware cũ không lấy được nền và lõi coi khói là không hợp lệ.
`sensors_real.h` mới:

- đọc **millivolt** ở **0 dB** (phân giải tốt ở vùng thấp), tự đổi sang 11 dB khi tín hiệu lên cao;
- **không đọc MQ-2 khi siêu âm đang chờ echo** (trên xe đã thấy xung trùng nhịp siêu âm 300 ms);
- làm nóng 120 s tính từ lúc ESP32 khởi động; nền ở **đáy thang** (~75 mV, chân ~0 V) được chấp nhận;
- dòng R thêm 4 trường: `<mqMv=1> <thang dB> <giây làm nóng còn> <dưới ngưỡng đo>`. Bản cũ vẫn đọc được.

**Đo trên xe 11/11/2026 (firmware mới, tải tắt):** không khí sạch = đáy thang 75 mV (chân ~0 V, thấp hơn ngưỡng đo
của ESP32 — bình thường với module này); xả gas bật lửa gần lưới MQ-2 → **lên ~230–246 mV** trong 4 s, giảm dần sau đó.
Vì nền ở đáy thang, ESP32 **không phân biệt được không khí sạch với hở dây AO**: giao diện báo vàng
"dưới ngưỡng đo" — nên thử bằng gas bật lửa (không bật lửa) trước mỗi buổi chạy.

App V2.18 mặc định **báo khói khi vượt nền ≥ 10 mV**, mức thấp nhất app hỗ trợ (đổi bằng `--nguong-khoi-mv`), lấy **trung vị 20 mẫu (1 s)** ở chu kỳ 50 ms
để một xung đơn lẻ không thành khói. `virtual_env.py` vẫn đọc được dòng R mới nhưng tính khói theo +150 (giờ là mV).

Kiểm tra: `test\test_sensors_real_mq.cpp` (ESP32 giả trên PC, 17 bước) và `test_app_dieu_khien.py khoi`
(lõi thật `pc_core`, 13 bước, gồm kiểm tra ngưỡng mới +10 mV và các mẫu gas đã ghi).

```
tmp\cpp_toolchain\ziglang\zig.exe c++ -std=c++17 -I fire_core\test\mock_arduino -I fire_core fire_core\test\test_sensors_real_mq.cpp -o test_mq.exe
```

## Điều khiển qua Wi-Fi (thêm 12/11/2026, cần nạp firmware mới cho ESP32 chính)

Không cần Internet, chỉ cần **một điểm phát Wi-Fi 2,4 GHz** (điện thoại hoặc router mini). Xe có 2 ESP32 và cả hai là
**máy khách** của điểm phát đó; không ESP32 nào tự phát Wi-Fi (đo 12/11 cho thấy ESP32 tự phát rất tệ khi đang bận):

```
ESP32-CAM ──Wi-Fi──► điện thoại (điểm phát) ◄──Wi-Fi── laptop (app)
ESP32 điều khiển ◄──Wi-Fi (UDP 4210, lệnh S/C/M/A/H, báo O/P/R/K/N)──► laptop
```

1. **Một lần, qua dây USB:** đóng app, chạy `.venv\Scripts\python cau_hinh_wifi_xe.py COM10`, tự gõ tên và mật khẩu
   điểm phát. Mật khẩu chỉ đi qua USB vào chip (NVS), **không lưu trên máy tính**. Công cụ tạo khoá ngẫu nhiên cho
   gói UDP và ghi `wifi_xe.json` (khoá + `firecore.local:4210`, đã có trong `.gitignore`). `... COM10 xem` để xem
   trạng thái, `... COM10 tat` để xoá Wi-Fi trên xe.
2. **Chạy:** menu 6/7 của `APP_DIEU_KHIEN.cmd`, hoặc `app_dieu_khien.py --wifi [--tai ...]`. Dòng kết nối trên giao
   diện hiện `Wi-Fi firecore.local (IP) · sóng −xx dBm`.

An toàn (giống USB, thêm phần cho Wi-Fi; đã sửa theo soát của Codex 12/11/2026):
- Cùng dòng lệnh, cùng mã kiểm tra `*XX` (giờ bắt buộc đúng 2 chữ số hex).
- **Mất dòng S quá 200 ms → firmware CHỐT tải tắt** (`actuators.h apply()`), báo `E link tai tat …`; app ghi
  "ESP32 tự tắt tải". Trước đây chỉ tắt chân ra nên khi S quay lại tải tự chạy tiếp — áp dụng cho cả USB.
- **Dừng khẩn cắt chân ra ngay** khi nhận lệnh (không chờ chu kỳ 20 ms) và chốt tải tắt.
- Gói UDP `#<mac16> <seq> <dòng>…`: **ký HMAC-SHA256** bằng khoá (khoá không bao giờ gửi đi), `seq` tăng dần
  (mili-giây) → gói cũ bị **phát lại** không lái được xe (chỉ còn quyền dừng khẩn / tắt tải, để máy có đồng hồ
  chậm vẫn dừng được xe). Gói sai chữ ký, sai địa chỉ/cổng bị bỏ ở cả hai phía.
- **Một nguồn lái:** nguồn đang gửi S (USB hoặc một app Wi-Fi) giữ quyền; nguồn khác chỉ giành được sau 0,5 s im lặng.
  Máy Wi-Fi thứ hai (dù đúng khoá) chỉ được `V`, **`A ESTOP`, `H OFF`** — ai cũng dừng được xe, không ai lái chen được
  (`fire_core/link_mux.h`).
- Firmware xử lý tối đa 4 gói / 8 dòng / 3 ms mỗi vòng, 512 byte USB mỗi vòng; gói quá cỡ bị xả bỏ (core 2.0.17 kẹt
  `parsePacket()` nếu để sót); dòng USB quá dài bị bỏ cả dòng.
- Đổi Wi-Fi/khoá (`H WIFI`) **chỉ qua USB và khi tải đang tắt**.
- App: không nhận được gói nào **2 s → coi như mất đường truyền**: tắt tải, thử nối lại, **không tự bật tải lại**.
  Nút **Tắt tải** gửi lại `H OFF` mỗi 200 ms tới khi ESP32 báo `hw=0` (gói Wi-Fi có thể lạc).
  Nếu ESP32 khởi động lại, nó gửi `V … boot` khi app nối lại → app coi là reset, kể cả khi reset xảy ra đúng
  lúc mất sóng (sửa 12/11: trước đó app chỉ báo "mất đường truyền", không báo reset và lý do). Mọi dòng `V`
  được ghi vào nhật ký nên lý do (`reset=BROWNOUT`…) luôn còn trong `logs/app/`.
- Chưa cấu hình Wi-Fi thì firmware tắt Wi-Fi, chạy như bản cũ (chỉ USB).
- Điểm phát điện thoại không phân giải được `firecore.local` (mDNS) → app dùng IP xe đã lưu trong `wifi_xe.json`
  (`tao_duong_wifi`, thêm 14/11/2026). IP đó cập nhật mỗi lần chạy `cau_hinh_wifi_xe.py` với Wi-Fi mới.
- Còn lại (chấp nhận được cho xe thử trong một phòng): ngay sau khi ESP32 khởi động lại, bộ đếm chống phát lại về 0.

## Nhận diện lửa KẾT HỢP trên xe thật (ghép 14/11/2026)

Bộ nhận diện đã chỉnh trên camera thật là của thư mục `thu-nhan-dien-lua` (laptop `D:\loc\thu-nhan-dien-lua`, bản
chép máy bàn `D:\files\thu-nhan-dien-lua\thu-nhan-dien-lua`). App **không sửa** mã của thư mục đó, chỉ chạy nó:

```
ESP32-CAM --MJPEG--> app (CamTiepSong, người xem DUY NHẤT) --/api/cam?t=<mã>--> cau_noi_nhan_dien.py
cau_noi_nhan_dien.py: app_xe.nhan_dien.BoNhanDien (KẾT HỢP: YOLO best.pt + MÀU, xác nhận 2 s / 6 mẫu / 60 %)
   --UDP 127.0.0.1:5005 JSON--> app --dòng C--> fire_core
```

- **Tìm thư mục**: `--nhan-dien-thu-muc` → biến môi trường `FIRE_NHAN_DIEN` → `D:\loc\thu-nhan-dien-lua` →
  `D:\files\thu-nhan-dien-lua\thu-nhan-dien-lua` (cần có `app_xe\nhan_dien.py`). **Python**: `--nhan-dien-python` →
  `.venv-train` / `.venv` của thư mục đó → Python của app. Python không có torch + ultralytics (như máy bàn) mà không
  ép `--nhan-dien-che-do`: cầu nối **tạm dùng MÀU** của chính bộ nhận diện; giao diện ghi "MÀU (dự phòng, chưa có
  YOLO)", bảng kiểm tra để vàng kèm lý do. Ép `--nhan-dien-che-do KET-HOP` thì không dự phòng (báo lỗi nạp).
- **Đổi kết quả sang dòng C**: đã xác nhận (trạng thái 2) → `ok=1 fire=1`, x/y = tâm hộp (x phải +, y lên +);
  đang nghi (1) → `ok=0` (trung tính: không phiếu, không phủ quyết); không thấy (0) → `ok=1 fire=0`; camera đang quay /
  đổi sáng mạnh / vừa dừng → `ok=0`; chưa nạp xong / mất ảnh → không gửi gì (lõi tự coi ảnh quá hạn sau 1,5 s).
- **Không đếm khung cũ**: app ghi `X-Khung-Ms` (tuổi thật của khung) vào mỗi phần luồng ảnh; khung app gửi lại khi
  camera im bị bỏ (trùng nội dung). Camera đứng hình → không có kết quả mới → không có phiếu camera.
- **Vòng đời**: app tự bật cầu nối khi mở, giữ ống stdin; app thoát (kể cả bị tắt đột ngột) → cầu nối tự thoát, không
  để YOLO chạy ngầm. Nhật ký: `logs/nhan_dien/cau_noi_*.log` và CSV `app_nhan_dien_*.csv` của bộ nhận diện.
- **Bảng kiểm tra** dòng "Camera nhận diện": chưa chạy / lỗi nạp / đang nạp / sẵn sàng nhưng chưa có ảnh / đạt
  (chế độ · trạng thái · khung/s · ms/khung).
- **Máy bàn** (14/11/2026): đã tạo `D:\files\thu-nhan-dien-lua\thu-nhan-dien-lua\.venv-train` (Python 3.11, đúng
  `requirements-installed.txt` của laptop: torch 2.14.1+cpu, ultralytics 8.4.185; 1,1 GB) — app tự dùng nó.
- **Đã thử** (máy bàn, phát lại khung 1100–1451 ghi từ camera thật `ghi/20261025_133157_305` qua app, đúng nhịp ghi):

  | Chế độ | Đoạn có lửa (190 khung) | Đoạn không lửa (97 khung) | Xác nhận sau | Tốc độ |
  |---|---|---|---|---|
  | KẾT HỢP (YOLO `lua_nho_v1` + MÀU) | 121 đã xác nhận · 68 đang nghi · 0 "không thấy" | 0 báo nhầm | ≈ 2,5 s | 11,8 khung/s, 32 ms/khung (CPU) |
  | MÀU | 132 đã xác nhận · 58 đang nghi · 0 "không thấy" | 0 báo nhầm | ≈ 1,6 s | 12 khung/s, 4 ms/khung |

  Tâm hộp x ≈ 0,05, y ≈ 0,17 (hộp gán nhãn x ≈ 0,03, y ≈ 0,18). Model `lua_nho_v1` train trên 1.098 ảnh lấy từ mạng,
  không có ảnh của bản ghi này (nhưng ngưỡng từng chọn trên nó), nên đây gần với bài kiểm tra độc lập. Một đoạn ghi,
  một bật lửa trong phòng — **chưa phải** đánh giá đủ: còn thiếu lửa xa, nắng, đèn sợi đốt, xe đang chạy.
- Cảnh `moving` / `exposure_jump` / `settling` (cây KẾT HỢP tạm dừng) → `ok=0`, không phủ quyết nhầm lúc camera vừa quay.
- **Model `lua_v2`** (train thêm 14/11/2026, đang dùng; `lua_nho_v1` làm dự phòng). `lua_nho_v1` chỉ quen nến / bật
  lửa / que diêm: trên ảnh cháy nhà, xe, rác chỉ bắt 12,5 %. `lua_v2` thêm 6.174 ảnh lửa bất thường, một nửa giả camera
  không lọc IR: bắt 44,8 % (mAP50 0,045 → 0,509), giả camera 0,498. Đoạn bật lửa qua app: 108/190 khung xác nhận (v1:
  121), 0 báo nhầm, chậm hơn ≈ 0,2 s. Chi tiết, cách quay về model cũ và chép sang laptop: README của thư mục nhận diện.
  Thử model khác mà không sửa cấu hình: `cau_noi_nhan_dien.py --model <tệp .pt>`.
- Góc mở camera: `cau_hinh_app.json` ghi 65°, lõi `fire_core` đang tính `camHfovDeg` 60° (đổi phải nạp lại firmware).

## Màu ảnh camera (14/11/2026)

Ảnh ám hồng và nhạt vì ESP32-CAM là OV5640 bản nhìn đêm, **không có kính lọc IR-cut**: hồng ngoại gần lọt vào cảm
biến, vào kênh đỏ và xanh dương nhiều hơn xanh lá. Đo trên ảnh đã ghi: tường / trần sáng vẫn gần trung tính
(R ≈ G ≈ B), phần ám hồng nằm ở vùng tối / trung bình (da, áo xanh hắt hồng ngoại mạnh thành tím) — nên phần mềm
chỉ sửa được một phần.

- Nút **Màu** trên khung camera, đổi vòng: **cân màu** (mặc định) → **đen trắng** → **gốc**. Cân màu lấy vùng sáng
  chưa cháy sáng (phân vị 70–97 % độ sáng) làm chuẩn trắng → hệ số từng kênh (0,75–1,3, làm mượt, cập nhật 0,7 s/lần,
  bám theo ánh đèn), rồi bão hoà ×1,4. Cân bằng xám kiểu trung bình cả ảnh đã thử và bỏ: làm tường ngả xanh lá.
- **Chỉ đổi ảnh hiển thị** (bộ lọc CSS/SVG trên `<img>`). Bộ nhận diện vẫn nhận ảnh gốc: YOLO `lua_nho_v1` và bộ MÀU
  được chỉnh trên chính ảnh ám hồng này, và bộ MÀU còn dùng dấu hồng ngoại quanh ngọn lửa (`ir_vanh`).
- **Đừng** chỉnh cân bằng trắng / màu của camera qua `/control` khi chưa thử lại bộ nhận diện: ảnh nó nhận sẽ khác ảnh
  đã chỉnh. Gắn kính lọc IR-cut thì màu đúng hẳn nhưng mất nhìn tối + dấu `ir_vanh`, và phải train lại YOLO.

## Nhận diện HSV trong app — chỉ cho mô phỏng (14/11/2026)

Một thuật toán (`nhan_dien_lua.py` + `nhan_dien_lua.json`) cho mô phỏng (`virtual_env.BuiltinDetector`), phần train
(`learning/sim_env.candidates`, `LearnedVision` cắt ảnh theo nó) và `--camera noi-bo`. **Không dùng cho camera thật.**

- `ok` = ảnh đủ sáng (TB xám ≥ 12) và đủ nét (Laplacian trên 160×120 > 11; mờ = nước che ống kính). `ok=0` là trung
  tính với lõi; `ok=1, fire=0` mới được phủ quyết.
- Mặt nạ: H ≤ 35 hoặc ≥ 170, S ≥ 110, V ≥ max(110, min(200, 1,6 × trung vị V của khung)) — ngưỡng sáng bám theo nền
  nên vẫn bắt được lửa khi camera tự giảm phơi sáng; lõi trắng-nóng (V ≥ 240) chỉ tính khi dính vùng màu lửa (đèn
  trắng đứng riêng không phải lửa); đóng 3×3; bỏ vùng < max(3 px, 4·10⁻⁵ diện tích ảnh); giữ đích bằng `ImageTargetLock`.
- Chọn trên 250 cảnh mô phỏng ở 160×120 và 640×480, cả cảnh tối ×0,7: bắt 100 % lửa, 79–82 % ảnh đích lệch ≤ 0,12
  so với lửa thật (bộ cũ của phần train chỉ 33 %). Mô hình đã train (`output/learning_runs/20261101_v2`) với bộ mới:
  bắt 98,0 % (cũ 97,1 %), báo giả 1,2 % (như cũ) → **không cần train lại**.
- Chỉ dùng màu nên **vật màu cam bị bắt nhầm** (cảnh mô phỏng có mồi nhử: ~35–40 % ảnh không lửa). Lõi vẫn cần ≥ 2
  phiếu (lửa / khói / camera) và có phủ quyết, nên camera bắt nhầm một mình không làm phun. Mô hình học
  (`LearnedVision`, báo giả 1,2 %) cần torch — chưa cài trong `.venv` của app.
- **Không hợp camera thật**: ESP32-CAM (OV5640 nhìn đêm) không có kính lọc IR-cut, độ bão hòa trung bình ~38/255,
  nên mặt nạ S ≥ 110 gần như không bắt được lửa thật. Xe thật dùng bộ KẾT HỢP ở trên.

Cần đo khi thử thật (tải tắt trước): độ trễ lệnh qua điện thoại, số lần trễ > 200 ms, tắt điểm phát giữa chừng,
tắt màn hình điện thoại. Nên có công tắc ngắt nguồn bằng tay trên xe.

## Firmware HIL V5.8: đi vòng vật chắn (15/11/2026, CHƯA NẠP lên xe)

Lõi `fire_core.h` thêm trạng thái **DETOUR** (số 9) và các lý do `PATH_BLOCKED`, `DETOUR_CLEAR`, `DETOUR_DONE`,
`NEED_OPERATOR`. App đã cập nhật bảng tên, hai bit chặn mới, và giao diện: "Có vật chắn — đang đi vòng", "Bị chắn — đang
chờ người" (đổi Thủ công → Tự động để thử lại). App vẫn chạy được với xe đang nạp V5.7 (không gửi các số mới).
Chi tiết hành vi, số liệu mô phỏng, giới hạn và **cách đo `fireNearAdc` trước khi dùng**: `fire_core/README.md`.

- `pc_core/pc_core_visual.exe` đã build lại bằng V5.8 (zig c++); bản V5.7: `backups/fire_core_truoc_di_vong_20261115/`.
- Chế độ `pc`, nút **Lửa giả** nay gửi cảm biến lửa giữa M = 400 (trước 1500): lửa giả cách 30 cm phải là lửa gần, nếu
  không V5.8 coi tiếng dội 30 cm là vật chắn.

## Firmware HIL V5.9: chỉ có khói → xoay tìm tại chỗ (15/11/2026, CHƯA NẠP lên xe)

Thêm trạng thái **SEARCH** (số 10), lý do `SMOKE_ONLY`, `SMOKE_NO_FIRE`, `DENSE_SMOKE`, bit chặn "Khói rất dày" và "Có khói
nhưng không thấy lửa". Giao diện: "Chỉ có khói — xoay tìm lửa" (bước 1), "Có khói nhưng không thấy lửa — cần người",
"Khói rất dày — cần người".

- **Hướng khói trên ảnh camera**: cầu nối `cau_noi_nhan_dien.py` gửi thêm trường `khoi` (tối đa 3 khung khói của lua_v2,
  toạ độ 0…1, điểm cao trước). App đổi sang hướng: `pan + atan((tâm_x·2−1)·tan 30°)` (camera ~60° ngang). Giao diện vẽ khung
  "khói" nét đứt trên ảnh và thêm "khói ở 25° bên phải" vào dòng nhận diện. Chỉ để người xem — firmware không dùng.
- `pc_core/pc_core_visual.exe` build lại bằng V5.9; bản V5.8 (lõi, sim2d, test, app, giao diện, cầu nối):
  `backups/fire_core_V5.8_truoc_xoay_tim_20261115/`.
- Trước khi nạp: đo `smokeDenseDelta` bằng MQ-2 thật (mặc định 600 mV trên nền), cùng `fireNearAdc` như V5.8.

## Kiểm tra tự động

```
.venv\Scripts\python test_app_dieu_khien.py        giả lập: 30 bước
.venv\Scripts\python test_app_dieu_khien.py pc     lõi thật pc_core: 14 bước
.venv\Scripts\python test_app_dieu_khien.py khoi   ngưỡng khói mV với lõi thật: 13 bước
.venv\Scripts\python test_app_dieu_khien.py wifi   app qua UDP tới ESP32 giả (gia_esp32_wifi.py): 32 bước
                                                   (mất/nối lại Wi-Fi, ESP32 reset lúc mất sóng, sai chữ ký,
                                                   máy thứ hai, tắt tải xác nhận)
.venv\Scripts\python test_tay_servo_bom.py         servo + bơm bằng tay cầm (tay cầm giả, ESP32 giả): 18 bước
.venv\Scripts\python -m unittest test_nhan_dien_lua  nhận diện lửa + luồng camera giả → dòng C + dự phòng IP: 18 bước
.venv\Scripts\python -m unittest test_cau_noi_nhan_dien  cầu nối KẾT HỢP: đổi kết quả → dòng C, bỏ khung gửi lại,
                                                   chọn --camera auto, dự phòng MÀU, ảnh camera thật → app → cầu nối
                                                   (MÀU và KẾT HỢP nếu có .venv-train) → C: 15 bước
tmp\cpp_toolchain\ziglang\zig.exe c++ -std=c++17 -I fire_core fire_core\test\test_link_mux.cpp -o tmp\test_link_mux.exe
                                                   chọn nguồn lái USB/Wi-Fi/máy khác: 30 bước
```

Không mở COM, không chạm phần cứng. Kết quả 11/11/2026: **30/30**, **14/14**, **10/10** đạt; 12/11/2026: giả lập
**30/30**, `wifi` **32/32**, `test_tay_servo_bom.py` **18/18**, `test_operator_input` **28/28** đạt; 14/11/2026:
`test_nhan_dien_lua` **18/18**, 20 bộ unittest mô phỏng và `learning.check_learning` **8/8** đạt; sau khi ghép KẾT
HỢP: `test_cau_noi_nhan_dien` **15/15** (kể cả KẾT HỢP thật qua app), giả lập **30/30**, `wifi` **32/32**, 21 bộ unittest và `check_learning` **8/8**
đạt (bài `wifi` nay chạy ESP32 giả với UTF-8 — không thì nó chết vì in tiếng Việt khi stdout không phải console). Servo và bơm tay
**chưa thử trên xe** (xe chưa lắp servo và bơm). Bài `pc` chạy theo
thời gian thực: đừng chạy khi máy đang bận (biên dịch firmware) — lúc đó từng hỏng 1 bước, chạy lại đạt.

## Đã thử trên xe (11/11/2026, tải TẮT, COM10)

- Đường truyền sạch (0 dòng hỏng), firmware nhận dòng S (`link=1`), mở cổng không làm reset ESP32,
  cấp nguồn tải không làm ESP32 reset.
- Siêu âm đo đều ~16 cm sau khi cấp nguồn tải. 3 cảm biến lửa 4095 (không có lửa).
- **MQ-2 đọc 0 sau khi cấp nguồn tải** (đèn nguồn module sáng). Nghi lỏng/hở dây AO → 10k → GPIO35 hoặc lấy nhầm chân;
  cần đo theo bảng 6 bước Codex đề xuất. Nền 1088 lấy lúc chưa cấp nguồn tải có thể không hợp lệ: lấy lại sau khi sửa.
- **Chưa** bật tải thật, **chưa** thử tay cầm thật, **chưa** thử camera.
