#pragma once
#include "fire_core.h"

namespace fc {

// Cấu hình của xe bốn bánh, camera gắn trên đế pan độc lập với servo nghiêng vòi.
inline Config robotConfig() {
  Config config;
  config.flameOnAdc = 3500;
  config.flameOffAdc = 3800;
  config.cameraFollowsTilt = false;
  config.fixedCameraPitchSign = -1;
  config.fixedCameraPreviewDeg = 5.f;
  config.visualVerification = true;
  config.monitorWheelClearance = true;
  config.evidencePauseMs = 5000;
  // V5.23 (video xe thật 01/12/2026): bộ nhận diện chớp giữa "thấy lửa" và "nghi" làm xe dừng xác nhận lại liên tục.
  // Đã đủ 2 phiếu thì còn 1 phiếu vẫn giữ đủ bằng chứng 1,5 s. Mất hết phiếu thì vẫn dừng chờ như cũ.
  config.evidenceHoldMs = 1500;
  config.sonarRecoveryHoldMs = 600;
  config.operatorAutoRecover = true;
  config.smoothApproachStart = true;
  config.nearTargetApproach = true;
  config.curveEntryMaxCm = 100.f;
  // V5.23: giữ đỉnh cảm biến lửa giữa 1 s (lửa giấy chập chờn). Ngưỡng fireNearAdc của xe thật do app gửi bằng
  // "H NEAR" từ robot_profile.json (flame_sensors.fire_near_adc), để chỉnh sau khi đo mà không phải nạp lại.
  config.fireNearHoldMs = 1000;
  // V5.24 (video xe thật 03/12/2026): module lửa 3 chân chỉ báo chắc khi lửa cách <= ~25 cm, nên phun ở 15..25 cm.
  // Mốc vòi (H MOUNT) đo ở khoảng 20 cm; dung sai 5 cm phủ cả 15..25. Lửa đã xác nhận mà gần hơn 15 cm: lùi ngắn.
  config.sprayMaxCm = 25.f;
  config.sprayMinCm = 15.f;
  config.fixedCameraRangeToleranceCm = 5.f;
  config.nearBackoff = true;
  config.targetStepMs = 320;
  // V5.27 (xe thật 05/12/2026): vòi cố định trên đế, servo chỉ nghiêng camera và là loại quay liên tục -> không ngắm
  // bằng servo, không cần mốc H MOUNT. Người dùng: "50 cm là đã trúng trọn", "tầm 40 đến 50, 15 quá gần phải lùi lại"
  // -> phun ở 40..50 cm, gần hơn 40 cm thì lùi về ~43 cm (app đổi được bằng "H SPRAY <min> <max>" từ robot_profile.json).
  // Lùi xa hơn trước (tới ~28 cm) nên quỹ lùi mỗi lượt 3 s. Ngoài 30 cm IR giữa chỉ cần còn thấy lửa (nearIrMaxCm).
  config.fixedNozzle = true;
  config.sprayMinCm = 40.f;
  config.sprayMaxCm = 50.f;
  config.backoffMaxMs = 3000;
  config.nearIrMaxCm = 30.f;
  // V5.28 (video xe thật 05/12/2026 18:06 và 18:23):
  //  * Người dùng tính tầm phun hiệu quả 46..60 cm -> phun trong 46..60, gần hơn thì lùi về ~50 cm.
  //  * Lùi cũ (130 PWM, nhịp 250 ms rồi dừng chờ ảnh) quá yếu và giật cục: lửa ở 18 cm mất rất lâu mới ra tầm.
  //    Nay lùi MỘT MẠCH 190 PWM, siêu âm canh từng mẫu, quỹ 4 s mỗi lượt, kẹt 0,9 s không ra thêm 2 cm thì dừng.
  //  * Nước rơi lệch trái tâm ảnh (đo ở ~46 cm: x = -0.23, y = +0.03): căn lửa vào chỗ đó (app gửi H AIM để chỉnh).
  //  * Không có lửa: xoay cả thân nhìn quanh (camera không quay ngang) rồi đi tuần, gặp tường lùi một chút rồi quay.
  config.sprayMinCm = 46.f;
  config.sprayMaxCm = 60.f;
  config.aimX = -0.23f;
  config.aimY = 0.03f;
  config.backoffContinuous = true;
  config.backoffPwm = 190;
  config.backoffMaxMs = 4000;
  config.backoffMarginCm = 4.f;
  config.patrolMode = 2;
  // V5.29 (video xe thật 06/12/2026 14:29 và 14:33):
  //  * Tuần tra "chỉ thấy quay": tuần tiếp sau khi bị ngắt thay vì xoay lại vòng, chọn hướng thoáng nhất sau vòng nhìn,
  //    gặp tường xoay bên/góc ngẫu nhiên ưu tiên hướng thoáng, đoạn đi dài hơn khi trước mặt trống; 4 đoạn mới nhìn
  //    quanh một vòng (cũ: 3).
  //  * Bánh quay ngược lệnh (lệnh quay phải mà ảnh trôi như quay trái) 2 lần -> dừng, chờ người, không "né lửa" mãi.
  //  * Siêu âm nhảy xa một nhịp lúc đang phun có nước không ngắt bơm ngay (chờ 1 s như phun liên tục đã định).
  config.patrolSmart = true;
  config.patrolSpinEveryLegs = 4;
  config.wrongTurnLimit = 2;
  config.sprayFarGrace = true;
  return config;
}

// Cấu hình xe V5.28 (tuần tra luôn bắt đầu bằng vòng 360°, gặp tường đổi bên luân phiên; không kiểm chiều xoay; số đo
// xa một nhịp lúc phun ngắt bơm ngay). Chỉ để bộ kiểm thử 06/12 so sánh và tái hiện video.
inline Config robotConfigV528() {
  Config c = robotConfig();
  c.patrolSmart = false; c.patrolSpinEveryLegs = 3; c.wrongTurnLimit = 0; c.sprayFarGrace = false;
  return c;
}

// Cấu hình xe V5.27 (phun 40..50 cm, lùi từng nhịp 130 PWM, quỹ 3 s, nước coi như rơi đúng tâm ảnh, không tuần tra).
// Chỉ để bộ kiểm thử 05/12 lúc 17:00 tái hiện đúng hành vi đã ghi lại.
inline Config robotConfigV527() {
  Config c = robotConfigV528();
  c.sprayMinCm = 40.f; c.sprayMaxCm = 50.f; c.aimX = 0; c.aimY = 0;
  c.backoffContinuous = false; c.backoffPwm = 130; c.backoffMaxMs = 3000; c.backoffMarginCm = 3.f;
  c.patrolMode = 0;
  return c;
}

// Cấu hình xe TRƯỚC V5.27 (coi vòi nằm trên servo dọc, cần mốc H MOUNT, phun 15..25 cm, quỹ lùi 1,5 s).
// Chỉ để các bộ kiểm thử cũ tái hiện đúng hành vi đã ghi lại; firmware dùng robotConfig().
inline Config robotConfigV526() {
  Config c = robotConfigV527();
  c.fixedNozzle = false; c.sprayMinCm = 15.f; c.sprayMaxCm = 25.f; c.backoffMaxMs = 1500; c.nearIrMaxCm = 0;
  return c;
}

}  // namespace fc
