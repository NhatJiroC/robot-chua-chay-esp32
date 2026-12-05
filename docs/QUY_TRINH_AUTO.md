# AUTO V5.25 trên ESP32 chính và app V2.23
Ở khoảng trên 25 đến 40 cm, xe có thể thiếu chỗ xoay dù ngọn lửa ở ngay phía trước. Khi camera và hồng ngoại giữa cùng thấy mục tiêu, xe dừng lấy ba ảnh và các số đo siêu âm mới, rồi tiến thẳng tối đa 0,32 giây và đo lại. Nếu hai nhịp không thu hẹp được khoảng cách, xe dừng. Phía trước còn 25 cm mà hồng ngoại giữa vẫn chưa xác nhận lửa gần, xe dừng bánh và giữ bơm tắt.

Nếu giao diện báo **Bơm AUTO đang khóa · chưa nhận mốc camera–vòi**, kiểm tra mục **Mốc camera–vòi**. Chép lại hồ sơ đã đo của chính xe nếu cách lắp còn nguyên, hoặc dùng `PROMPT_MO_KHOA_BOM_LAPTOP.md` để đo ở 20 cm.

AUTO phun khi xe đã đứng yên, ngắm đúng lửa và sonar báo trong khoảng 15–25 cm. Cự ly cũng phải nằm trong ±5 cm quanh mốc camera–vòi đã đo. Đo mốc ở 20 cm để dùng toàn bộ dải. Hướng dẫn trên laptop nằm trong `PROMPT_MO_KHOA_BOM_LAPTOP.md`.

Khi lửa ở gần hơn cự ly phun, camera và cảm biến giữa phải cùng thấy lửa phía trước. Xe lùi thẳng từng nhịp khoảng 0,25 giây, dừng để lấy ảnh và số đo mới. Nếu lùi hai nhịp mà khoảng cách tăng dưới 2 cm hoặc đã dùng hết 1,5 giây lùi, xe dừng chờ người. Bơm tắt suốt lúc di chuyển. Xe chỉ đo được khoảng cách phía trước.

## Tự tìm lại xe khi điểm phát đổi địa chỉ (V2.21)

App V2.21 tự tìm lại xe và camera khi điểm phát Wi-Fi của điện thoại đổi địa chỉ (03/12/2026).
Mỗi lần bật lại điểm phát, Android đổi dải địa chỉ (ví dụ 10.A.B.x thành 10.C.D.x), nên địa chỉ cũ trong app/wifi_xe.json không tới được xe. Nay địa chỉ trong tệp chỉ là gợi ý: app hỏi xe ở đó trước, không trả lời thì tự dò cả mạng Wi-Fi bằng câu hỏi phiên bản có chữ ký khoá riêng của xe (chỉ xe thật trả lời được, không bật tải), tìm thấy thì tự ghi địa chỉ mới vào app/wifi_xe.json.
Lúc mở app, nếu camera không trả lời ở địa chỉ cũ, app tự dò ESP32-CAM qua trang /status và ghi địa chỉ mới.
Không cần nạp lại firmware: app V2.21 chạy được với ESP32 chính V5.22 lẫn V5.23. Máy tính phải nối vào cùng điểm phát Wi-Fi với xe.
Nếu thư mục cũ có app/wifi_xe.json với "khoa" khác tệp mới, chép tệp cũ sang thay thế.


## Thấy lửa thì tiến ở V2.20 và V5.23

App V2.20 và ESP32 chính V5.23 sửa theo ba video chạy xe thật ngày 01/12/2026, khi AUTO thấy lửa mà không tiến hoặc không phun.
Hồng ngoại không còn phải chờ camera: kênh nào chập chờn như lửa, hoặc vừa chuyển sang báo lửa trong 10 giây, được gửi cho lõi ngay; kênh báo liên tục mà đứng yên như nắng vẫn bị giữ lại. Module lửa 3 chân không có chân AO: tầm xa chỉnh bằng biến trở xanh.
Camera đang "nghi" mà cảm biến hồng ngoại đúng hướng thấy lửa mạnh thì được tính là một phiếu camera.
Đám lửa ngay trước mặt không còn bị coi là vật chắn. Ngưỡng nằm ở app/robot_profile.json, mục flame_sensors (tạm 2500). Đặt đám lửa nhỏ nhất ở 20 và 25 cm, ghi số cao nhất của cột giữa trong 10 giây, rồi đặt cao hơn số đó khoảng 200. Không cần nạp lại firmware.
Khi một nguồn chớp mất, xe giữ bằng chứng thêm 1,5 giây thay vì dừng ngay. Sau khi dừng vì vật chắn, xe tự thử lại khi phía trước đã trống hoặc tiếng dội là chính đám lửa.
Để AUTO phun được vẫn cần mốc ngắm camera–vòi đã đo, xem QUY_TRINH_AUTO.md.


## Bám mục tiêu ở V2.19 và V5.22

App V2.19 kiểm tra lại vùng ảnh vừa xác nhận khi hộp lửa biến mất. Mục tiêu xuất hiện ở vị trí khác phải được xác nhận lại.
V5.22 cho phép xe vừa tiến vừa chỉnh hướng khi đã thử xoay, lửa vẫn lệch nhẹ, các số đo ổn định ở khoảng trên 70 đến 100 cm và đường đi phù hợp.
Khi HC-SR04 mất echo, xe dừng chờ số đo mới. Muốn kiểm tra, mở chế độ xem và đặt một tấm bìa phẳng ngay trước cảm biến ở 30 rồi 80 cm.
Để AUTO phun được còn cần mốc ngắm camera–vòi đã đo. Xem mục Đo quan hệ giữa camera và vòi trong QUY_TRINH_AUTO.md.


Mở MO_ROBOT_WIFI.cmd và chọn mục 2 để điều khiển. Mục này khởi động với chế độ bơm có nước.

### Tiếp cận khi xe làm rung camera

AUTO tăng dần PWM tiến từ lúc khởi động. Khi mất nhận diện, xe dừng và giữ bước
đang thực hiện tối đa 5 giây. Xe chờ ảnh lửa được chụp sau khi thân ổn định và
đủ tín hiệu xác nhận rồi tiếp tục. Đồng hồ tiếp cận dừng trong lúc chờ ảnh.
Ảnh cũ và gói lặp tiếp tục được kiểm tra hạn dùng.

Khi mục tiêu còn ngoài tầm phun và gần ngưỡng xoay 40 cm, lõi đánh giá khoảng hở
cho tiến chậm. Cần camera cùng IR giữa xác nhận mục tiêu phía trước, hướng phù hợp
và ít nhất ba phép đo siêu âm riêng sau khi dừng. Xe dùng chênh lệch tốc độ hai bên
bánh để giữ hướng khi tiến. Bơm chỉ bắt đầu khi xe đã đứng đúng cự ly phun và căn vòi.
Trường hợp thiếu mốc vòi, cần hoàn tất mục hiệu chuẩn bên dưới.

### Bơm tay chạy liên tục

Cho đầu hút ngập nước, hướng vòi vào chậu, chọn Thủ công và bật tải.
Giữ **Giữ để bơm** trên app hoặc **LB + RB** trên tay cầm khi xe đứng yên.
Bơm được cấp tín hiệu ON hết mức liên tục tới khi thả nút. Màn hình hiện **Liên tục**.
Thời gian lần giữ có thể vượt 20 giây. Thả rồi nhấn lại sẽ bơm tiếp ngay.
Đồng hồ **Đã cấp điện** lấy từ phản hồi ESP32 để đo thời gian nước đi hết ống.
Áp lực nước còn phụ thuộc nguồn điện, bơm và đường ống thực tế.

### AUTO phun tới khi xác nhận hết lửa

Sau khi bật tải ở Thủ công, chọn Tự động. Xe vẫn cần tín hiệu xác nhận lửa,
khoảng cách hợp lệ, hướng ngắm và mốc camera–vòi đã đo trước khi bắt đầu phun.
Khi phun, xe đứng yên và bơm ON liên tục. AUTO ngắt bơm khi có ít nhất năm ảnh mới
cùng xác nhận hết lửa trong ít nhất 3 giây. Một ảnh hụt lửa làm AUTO kiểm tra tiếp.

Khi đang đứng yên phun, lần mất echo ngắn được chờ tối đa 1 giây tính từ số đo
trong tầm gần nhất. Số đo quá gần làm bơm ngắt ngay. Mất ảnh mới 5 giây, mục tiêu
ra khỏi hướng vòi kéo dài, mất đường điều khiển, đổi chế độ và dừng khẩn đều ngắt bơm.
Các cửa sổ xác nhận 3 giây, 1 giây và 5 giây là ngưỡng phần mềm, cần thử trên xe.

### Thử khô

Ở Thủ công, tắt tải rồi bấm **Thử khô 0,3 s**. Chế độ này giới hạn một nhịp 0,3 giây.
Chọn lại **Chọn bơm có nước** để trở về bơm liên tục trước khi bật tải.

### Đo quan hệ giữa camera và vòi trên V5.24

Camera quay theo đế ngang và đứng yên khi vòi nghiêng. Hồ sơ xe hiện chưa có số đo vật lý của trục trên. Với V5.17, AUTO ngắt xung servo nghiêng và khóa bơm cho tới khi có mốc đã đo. App hiển thị bước còn thiếu trong **Mốc camera–vòi**. Người lái vẫn có thể thử servo và mồi ống ở Thủ công.

1. Chọn bia giấy, bơm tắt, đánh dấu tâm ảnh và một điểm phía trên ở cùng mặt phẳng. Đặt bia cách siêu âm **20 cm** để dùng trọn khoảng **15–25 cm**. Quy ước góc vòi so với phương ngang, ngẩng lên là dương. Nếu dùng công cụ đo qua USB, đóng app Wi-Fi và dùng đúng cổng của bo chính. Khi có số đo sẵn có thể nhập ngoại tuyến.
2. Sao chép `app/servo_measurements_template.json` thành `so_do.json`. Chỉ giữ `axes.tilt` khi đo trục trên. Ghi ít nhất ba cặp xung và góc thực, xác nhận servo dừng giữ vị trí trong lúc phát xung và cơ cấu chạy thông thoáng ở từng điểm. Nếu servo quay liên tục thì giữ trạng thái chưa hiệu chuẩn. Trong thư mục `Robot_WiFi`, lệnh sau nhập số đo và tạo bản sao lưu hồ sơ.

```powershell
.\runtime\python.exe -X utf8 app\hieu_chuan_servo.py --apply .\so_do.json
```

3. Đo góc vòi hướng vào tâm ảnh và góc vòi hướng vào điểm phía trên bia, ở cùng cự ly. Từ thư mục `Robot_WiFi`, trình hướng dẫn USB `.\runtime\python.exe -X utf8 app\hieu_chuan_servo.py --wizard tilt` tìm cổng bo chính và cho nhập cả ba giá trị cuối lượt đo. Nếu có nhiều cổng phù hợp, công cụ liệt kê để bạn chọn bằng `--port COMx`. Với số đo đã có, dùng lệnh ngoại tuyến dưới đây. Thay cả ba trường trong dấu ngoặc bằng số đã đo. Hai góc phải nằm trong hành trình đã đo và phân biệt được ít nhất 2°.

```text
.\runtime\python.exe -X utf8 app\hieu_chuan_servo.py --mount <góc_tại_tâm> <góc_tại_điểm_phía_trên> <cự_ly_cm>
```

4. Mở lại app ở mục điều khiển. Khi tải tắt, app tự gửi mốc và kiểm tra phản hồi từ bo. Hành trình tự động giới hạn theo khoảng xung đã đo. Bơm AUTO còn cần ngắm ổn định, đủ nguồn xác nhận và cự ly thuộc cả hai khoảng **15–25 cm** và **±5 cm quanh mốc đã đo**. Thử với bia và chậu để kiểm tra điểm nước thực sự chạm. Sau khi thay vị trí camera, vòi hoặc đo lại trục trên, cần đo lại mốc.

### Hồi phục sau khi mất echo

V5.21 tiếp tục kiểm tra cảm biến khi đã dừng vì thiếu số đo siêu âm quá 10 giây.
Để AUTO quay lại đánh giá đường đi, cần ít nhất ba lần phát siêu âm riêng, liên tục
ít nhất 0,6 giây, với độ chênh giữa các khoảng cách không quá 8 cm. Khoảng hở phải
đủ cho thao tác tiếp theo. Cần ảnh lửa chụp sau khi chuỗi số đo bắt đầu cùng đủ
hai nguồn xác nhận. Mẫu quá hạn, lặp lại, ngắt quãng và bước nhảy khoảng cách
làm chuỗi chờ được đếm lại. Xe trở lại quan sát trước khi tính lệnh bánh.

Khi ngọn lửa đã ở trong tầm, xe chỉ có thể căn vòi đứng yên khi hướng và số đo phù hợp.
Để phun cần mốc camera–vòi đã đo và chế độ bơm có nước. Thời gian 0,6 giây và độ
chênh 8 cm là ngưỡng phần mềm cho bản này, cần kiểm tra cùng cách lắp HC-SR04 trên xe.



### Độ nhạy khói trong app V2.18

Mở MO_ROBOT_WIFI.cmd để dùng ngưỡng khói mặc định mới. App báo khói khi tín hiệu
MQ-2 cao hơn nền 10 mV, sau bộ lọc trung vị 20 mẫu. Ở chu kỳ 50 ms, tín hiệu cần
chiếm hơn khoảng nửa giây trong cửa sổ một giây. Một xung tăng đơn lẻ được lọc.
Màn hình và bản tin gửi sang ESP32 đều áp dụng ngưỡng này khi dùng số đo mV.
Ngưỡng khói dày tối thiểu 120 mV trên nền được giữ để phân biệt với tín hiệu khói yếu.

Đợi cảm biến làm nóng xong. Khi quanh xe đã sạch khói và tải đang tắt, nút
Lấy nền cho phép cập nhật nền MQ-2. Khói phải tới cảm biến để làm thay đổi số đo.
Khoảng cách phát hiện thực tế phụ thuộc nguồn khói và luồng khí, cần đo trên xe.
Độ nhạy này được app gửi sang ESP32 chính V5.21 khi kết nối.
