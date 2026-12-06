#pragma once
// fire_core.h — Lõi quyết định robot chữa cháy.
//
// Dùng chung cho PC (test, mô phỏng) và ESP32 (Arduino). Không gọi GPIO, PWM,
// millis(), Serial hay Wi-Fi: chương trình bên ngoài đọc cảm biến, gọi on*(),
// rồi gọi step(now) và tự đổi Output thành PWM/servo/bơm.
//
// Quy ước:
//   - Thời gian: ms kiểu uint32_t (millis()), chịu được tràn số sau ~49 ngày.
//   - Góc: độ, so với thân xe. Dương = lệch PHẢI. pan=0 là nhìn thẳng.
//   - Bánh: -255..255. Muốn quay phải tại chỗ: trái +, phải -.
//   - Cảm biến lửa LM393: ADC THẤP = lửa MẠNH (đúng với các sketch hiện có).
//   - Ba cảm biến lửa gắn CỐ ĐỊNH trên thân (trái/giữa/phải).
//   - Camera dùng chung đế pan. Hình học theo trục tilt do cameraFollowsTilt quyết định.
//
// Chính sách phun (đã chốt với người dùng 30/10/2026):
//   Đủ >= 2 phương thức báo lửa + thẳng hướng + siêu âm báo trong tầm phun
//   + xe đã đứng >= settleMs  => phun. Phun có nước giữ vòi và yêu cầu ảnh
//   mới cùng khoảng cách an toàn. Chế độ mô phỏng cũ dùng nhịp pulseMs.
//   Sau khi phun, đo lại trước khi cho phép chạy bánh hoặc phun tiếp.

#include <stdint.h>
#include <stdio.h>
#include <math.h>

namespace fc {

// ---------------------------------------------------------------- tiện ích
inline uint32_t since(uint32_t now, uint32_t t) { return now - t; }
// a ở cùng lúc hoặc sau b (an toàn khi millis tràn).
inline bool atOrAfter(uint32_t a, uint32_t b) { return (int32_t)(a - b) >= 0; }
inline float absf(float v) { return v < 0 ? -v : v; }
inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
inline int16_t clamp16(int32_t v, int32_t lo, int32_t hi) {
  return (int16_t)(v < lo ? lo : (v > hi ? hi : v));
}
inline bool finitef(float v) { return v == v && v < 1e30f && v > -1e30f; }

enum Mode : uint8_t { MODE_MANUAL = 0, MODE_AUTO = 1 };

enum State : uint8_t {
  ST_MANUAL,   // lái tay
  ST_IDLE,     // tự động, không có bằng chứng
  ST_SUSPECT,  // 1 phương thức hoặc camera phủ quyết: đứng yên, quay camera nhìn
  ST_ALIGN,    // >= 2 phương thức: xoay thân theo nhịp "xoay ngắn - dừng - nhìn"
  ST_APPROACH, // tiến tới khi siêu âm vào tầm phun
  ST_AIM,      // đứng yên, servo ngắm, chờ xe hết trôi
  ST_SPRAY,    // đang phun một nhịp
  ST_REST,     // nghỉ giữa hai nhịp
  ST_ESTOP,    // dừng khẩn
  ST_DETOUR,   // vật chắn đường tới lửa: xoay từng nhịp tìm hướng trống, tiến ngắn, nhìn lại (thêm cuối để giữ số cũ)
  ST_SEARCH,   // chỉ có khói: xoay tại chỗ theo nhịp, tổng góc thực chưa đo
  ST_WAIT_CLEARANCE,  // dừng, đợi các phép đo khoảng hở mới trước khi đánh giá lại
  ST_WATCH_CLEARANCE, // một lượt quan sát kéo dài khi đã đo được vật chắn
  ST_BACKOFF,         // V5.24: lửa đã xác nhận ngay trước mặt nhưng quá gần: lùi thẳng từng nhịp ngắn vào lại tầm phun
  ST_PATROL           // V5.28: không có dấu hiệu lửa: xoay thân nhìn quanh, đi tuần, gặp tường thì lùi một chút rồi quay
};

// Lý do đang CHẶN bơm / chuyển động (bitmask, có thể nhiều cái cùng lúc).
enum Block : uint32_t {
  B_ESTOP        = 1u << 0,
  B_NOT_AUTO     = 1u << 1,
  B_VOTES        = 1u << 2,   // chưa đủ số phương thức
  B_CAM_VETO     = 1u << 3,   // camera nhìn đúng hướng, ảnh tốt, không thấy lửa
  B_SONAR        = 1u << 4,   // siêu âm mất echo / quá hạn
  B_OUT_OF_RANGE = 1u << 5,   // chưa vào tầm phun
  B_NOT_ALIGNED  = 1u << 6,
  B_NOT_SETTLED  = 1u << 7,   // chưa đủ thời gian chờ xe hết trôi
  B_NOT_AIMED    = 1u << 8,
  B_BUDGET       = 1u << 9,   // hết ngân sách bơm
  B_RESTING      = 1u << 10,
  B_SMOKE_UNKNOWN= 1u << 11,  // MQ-2 chưa sấy / chưa lấy nền (thông tin)
  B_CAM_STALE    = 1u << 12,  // không có ảnh hợp lệ còn hạn (thông tin)
  B_MANUAL_LINK  = 1u << 13,  // mất tay cầm / chưa về trung tính
  B_TILT_LIMIT   = 1u << 14,  // mục tiêu ngoài tầm ngắm dọc đã cấu hình
  B_PATH_BLOCKED = 1u << 15,  // tiếng dội phía trước không phải lửa: vật chắn đường
  B_NEED_OPERATOR= 1u << 16,  // hết lượt đi vòng / thiếu thông tin: đứng yên chờ người
  B_DENSE_SMOKE  = 1u << 17,  // khói rất dày: không xoay tìm (camera bị che, có thể cháy lớn) — báo người
  B_SMOKE_NO_FIRE= 1u << 18,  // có khói, xoay hết vòng vẫn không thấy lửa (khuất sau vật cao?) — báo người
  B_CAMERA_MOUNT = 1u << 19,  // camera cố định chưa đo mốc ngắm của vòi
  B_MOUNT_RANGE  = 1u << 20,  // ở gần hơn khoảng cách đã hiệu chuẩn
  B_AUTO_PUMP_OFF = 1u << 21,
  B_TURN_REVERSED = 1u << 22  // V5.29: ảnh cho thấy thân xoay NGƯỢC lệnh (bánh đổi bên / hw_config sai) — chờ người
};

enum Reason : uint8_t {
  R_NONE, R_BOOT, R_ESTOP, R_ESTOP_CLEARED, R_MODE_MANUAL, R_MODE_AUTO,
  R_EVIDENCE_1, R_EVIDENCE_2, R_EVIDENCE_LOST, R_NO_EVIDENCE, R_ALIGNED,
  R_MISALIGNED, R_IN_RANGE, R_OUT_OF_RANGE, R_SONAR_INVALID, R_APPROACH_TIMEOUT,
  R_PAN_LIMIT, R_AIM_TIMEOUT, R_PULSE_START, R_PULSE_END, R_REST_DONE,
  R_EPISODE_DONE, R_BUDGET_EMPTY, R_MANUAL_TIMEOUT, R_MANUAL_ARMED, R_NO_PROGRESS,
  R_TILT_LIMIT, R_PATH_BLOCKED, R_DETOUR_CLEAR, R_DETOUR_DONE, R_NEED_OPERATOR,
  R_SMOKE_ONLY, R_SMOKE_NO_FIRE, R_DENSE_SMOKE,
  R_OBSERVE_PAN, R_VISUAL_REPEAT, R_VISUAL_LIMIT, R_CHECK_CLEARANCE,
  R_RECHECK_EVIDENCE, R_SPRAY_TARGET_LOST, R_SONAR_RECOVERY,
  R_FIRE_EXTINGUISHED, R_SPRAY_CAMERA_LOST,
  R_TOO_NEAR,         // V5.24: gần hơn tầm phun dưới -> lùi
  R_CHECK_TARGET,
  R_PATROL_SPIN, R_PATROL_DRIVE, R_PATROL_WALL   // V5.28: xoay nhìn quanh / đi tuần / gặp tường
};

inline const char* stateName(State s) {
  switch (s) {
    case ST_MANUAL: return "MANUAL";   case ST_IDLE: return "IDLE";
    case ST_SUSPECT: return "SUSPECT"; case ST_ALIGN: return "ALIGN";
    case ST_APPROACH: return "APPROACH"; case ST_AIM: return "AIM";
    case ST_SPRAY: return "SPRAY";     case ST_REST: return "REST";
    case ST_ESTOP: return "ESTOP";     case ST_DETOUR: return "DETOUR";
    case ST_SEARCH: return "SEARCH";
    case ST_WAIT_CLEARANCE: return "WAIT_CLEARANCE";
    case ST_WATCH_CLEARANCE: return "WATCH_CLEARANCE";
    case ST_BACKOFF: return "BACKOFF";
    case ST_PATROL: return "PATROL";
  }
  return "?";
}

inline const char* reasonName(Reason r) {
  static const char* const n[] = {
    "NONE", "BOOT", "ESTOP", "ESTOP_CLEARED", "MODE_MANUAL", "MODE_AUTO",
    "EVIDENCE_1", "EVIDENCE_2", "EVIDENCE_LOST", "NO_EVIDENCE", "ALIGNED",
    "MISALIGNED", "IN_RANGE", "OUT_OF_RANGE", "SONAR_INVALID", "APPROACH_TIMEOUT",
    "PAN_LIMIT", "AIM_TIMEOUT", "PULSE_START", "PULSE_END", "REST_DONE",
    "EPISODE_DONE", "BUDGET_EMPTY", "MANUAL_TIMEOUT", "MANUAL_ARMED", "NO_PROGRESS", "TILT_LIMIT",
    "PATH_BLOCKED", "DETOUR_CLEAR", "DETOUR_DONE", "NEED_OPERATOR", "SMOKE_ONLY", "SMOKE_NO_FIRE", "DENSE_SMOKE",
    "OBSERVE_PAN", "VISUAL_REPEAT", "VISUAL_LIMIT", "CHECK_CLEARANCE",
    "RECHECK_EVIDENCE", "SPRAY_TARGET_LOST", "SONAR_RECOVERY",
    "FIRE_EXTINGUISHED", "SPRAY_CAMERA_LOST", "TOO_NEAR", "CHECK_TARGET",
    "PATROL_SPIN", "PATROL_DRIVE", "PATROL_WALL"};
  return r <= R_PATROL_WALL ? n[r] : "?";
}

// ---------------------------------------------------------------- cấu hình
// Mọi số dưới đây là GIẢ ĐỊNH ban đầu, phải thay bằng số đo trên xe thật.
struct Config {
  // Cảm biến lửa (ngưỡng lấy từ robot_all_test: ON <= 3000, OFF >= 3300)
  uint16_t flameOnAdc = 3000, flameOffAdc = 3300;
  uint32_t flameOnMs = 200, flameOffMs = 1000, flameStaleMs = 300;
  uint16_t sectorTieAdc = 100;     // chênh ít hơn mức này thì ưu tiên cảm biến giữa
  uint16_t flameSatAdc = 150;      // >= 2 cảm biến cùng dưới mức này = bão hòa, không rõ hướng
  float    sensorAngleDeg = 35;    // hướng cảm biến trái/phải so với thân
  // MQ-2
  int16_t  smokeDelta = 150;       // ADC trên nền thì tính là có khói
  uint32_t smokeStaleMs = 1000;
  // Camera (gói từ laptop)
  uint32_t camTtlMs = 1500;        // tuổi ảnh tối đa (theo kiến trúc gốc)
  uint32_t camTransitMaxMs = 100;  // trễ mạng tối đa giả định, cộng vào tuổi ảnh
  uint32_t camBlindAfterMs = 500;  // ảnh chụp trong lúc phun + chừng này sau đó bị bỏ
  float    camHfovDeg = 60, camVfovDeg = 45;
  // Camera chỉ được phủ quyết khi nhìn đúng vùng: cảm biến lửa GIỮA mạnh nhất
  // (lửa ở trước mặt) và camera đang nhìn gần thẳng. Cảm biến trái/phải chỉ cho
  // biết "lệch về một bên" (có thể 20°..90°), không đủ để camera kết luận âm tính.
  float    vetoPanTolDeg = 20;
  uint32_t scanPeriodMs = 6000;    // SUSPECT: servo quét tìm lửa bằng camera
  uint8_t  votesNeeded = 2;
  uint32_t evidencePauseMs = 0;
  // V5.23: đã đủ votesNeeded phiếu thì, khi còn ít nhất 1 phiếu, vẫn coi là đủ bằng chứng thêm chừng này
  // (một ảnh chớp mất / bộ nhận diện tụt về "nghi" không làm xe dừng xác nhận lại). 0 = tắt như V5.22.
  uint32_t evidenceHoldMs = 0;
  // Bánh xe
  int16_t  turnPwm = 160, approachPwm = 170, slowPwm = 130;
  float    alignTolDeg = 8, realignTolDeg = 10;  // realign nên < nửa góc nhìn siêu âm (~15°)
  float    steerPwmPerDeg = 2; int16_t steerMaxPwm = 50;
  // Bù lệch motor tự học khi tiến (không có encoder): tích lũy sai lệch hướng.
  float    steerKi = 3; int16_t steerIMaxPwm = 80;
  // Không có encoder: nếu đang tiến mà siêu âm không giảm thì coi là kẹt.
  float    progressCm = 4; uint32_t noProgressMs = 2500;
  // Nhịp xoay: thời lượng = góc / tốc độ xoay ước lượng (tự hiệu chỉnh theo camera).
  // burstMaxMs giữ nhỏ để một nhịp không quay quá nửa góc nhìn camera.
  float    turnRateInit = 0.12f;   // độ/ms ban đầu (đoán)
  uint32_t burstMinMs = 50, burstMaxMs = 200, burstFlameMs = 150;
  // Camera đang thấy lửa thì chờ ảnh mới tới camWaitAfterBurstMs rồi mới tạm tin cảm biến lửa
  // (bài B14: camera trễ 600 ms làm ALIGN/APPROACH đẩy qua lại khi chờ quá ngắn).
  uint32_t camWaitAfterBurstMs = 1300, lookTimeoutMs = 1500, flameSettleMs = 100;
  float    sprayMaxCm = 35, sonarMinCm = 2, approachSlowCm = 70;
  // V5.24 (video xe thật 03/12/2026): tầm phun DƯỚI cho lửa đã xác nhận. 0 = dùng detourLegStopCm như V5.23.
  // Chỉ áp cho chính đám lửa (cảm biến lửa giữa + camera); vật chắn vẫn dừng ở detourLegStopCm.
  float    sprayMinCm = 0;
  // V5.24: lùi ngắn khi ĐÃ XÁC NHẬN lửa ngay trước mặt (camera + cảm biến lửa giữa) mà xe gần hơn tầm phun dưới.
  // Phía sau không có cảm biến: chỉ lùi THẲNG, chậm, từng nhịp backoffBurstMs, đo lại siêu âm sau mỗi nhịp; tổng thời
  // gian lùi mỗi lượt chữa cháy tối đa backoffMaxMs. Sau 2 nhịp mà khoảng cách không tăng được backoffProgressCm (bánh kẹt
  // hoặc vướng phía sau) thì dừng chờ người. false = không bao giờ lùi (như V5.23).
  bool     nearBackoff = false;
  int16_t  backoffPwm = 130;
  uint32_t backoffBurstMs = 250, backoffMaxMs = 1500;
  float    backoffMarginCm = 3, backoffProgressCm = 2;
  uint32_t sonarStaleMs = 300, approachMaxMs = 20000;
  // Servo (SG90S, giả định loại điều khiển GÓC)
  float    panLimitDeg = 60, tiltMinDeg = -30, tiltMaxDeg = 30, tiltHomeDeg = -10;
  float    panMinDeg = -90, panMaxDeg = 90;  // asymmetric calibrated travel; legacy panLimitDeg still applies
  float    servoRateDegPerS = 120; uint32_t servoSettleMs = 250;
  // Ngắm bù trễ ảnh (Claude 01/11): lõi tự nhớ góc servo theo thời gian, mỗi ảnh được tính
  // theo góc servo LÚC CHỤP (chỉ nhận ảnh chụp khi servo đứng yên), nên đặt thẳng đích tuyệt đối
  // thay vì nhích 6° rồi chờ. Gain < 1 vẫn chừa sai số tỉ lệ us/độ chưa đo của servo thật.
  float    aimGain = 0.9f, aimTol = 0.12f;   // aimTol: sai số ảnh chuẩn hóa (-1..1)
  float    aimMaxStepDeg = 20;      // giới hạn một lần chỉnh (đích tính từ góc lúc chụp, không cộng dồn)
  uint32_t bodySettleMs = 200;      // thân xe còn trôi sau khi tắt bánh: ảnh chụp trong lúc này không dùng
  // Servo phải đứng yên (theo mô hình lõi) thêm chừng này trước lúc chụp. Mô hình quay 120°/s chậm hơn SG90 thật
  // (~600°/s không tải), nên khi mô hình dừng thì servo thật đã dừng trước đó; phần này chừa rung cơ khí.
  uint32_t poseSettleMs = 150;
  // SUSPECT: nhớ chỗ camera vừa thấy lửa; mất dấu thì nhìn lại đó trước, rồi quét liên tục từ vị trí hiện tại
  float    scanDegPerS = 40; uint32_t recallMs = 1200, seenMemoryMs = 4000;
  // Lửa trôi ngang (B07): ước lượng tốc độ góc mục tiêu từ các ảnh liên tiếp, đặt đế camera ĐÓN trước
  // (bù trễ ảnh + aimLeadMs), và trong lúc phun (camera mù) cho đế đi theo dự đoán, tối đa sprayFollowDeg.
  float    trackMinDegPerS = 3, trackMaxDegPerS = 30, aimMaxLeadDeg = 10, sprayFollowDeg = 12;
  uint32_t aimLeadMs = 450;
  uint8_t  aimStableFrames = 3;     // không phun chỉ vì một ảnh tình cờ nằm giữa
  bool     requireCameraForSpray = true;
  uint32_t aimMaxMs = 8000;
  float    sweepDeg = 4; uint32_t sweepPeriodMs = 1000;
  // Bơm
  uint32_t settleMs = 500, pulseMs = 2000, restMinMs = 1000, restMaxMs = 4000;
  uint32_t budgetMs = 20000;       // tổng thời gian bơm cho tới khi nạp lại
  uint32_t wetSpraySightTimeoutMs = 0;
  uint32_t wetSprayClearMs = 3000, wetSprayRangeGraceMs = 1000;
  bool     continuousWetPump = false;
  bool     permitAutoPump = true;  // bo thật xác nhận tải, liên lạc và chế độ nước mỗi vòng
  uint32_t suspectIdleMs = 3000;
  // Lái tay
  uint32_t manualTimeoutMs = 500, manualPumpMaxMs = 3000;
  float    manualServoRateDegPerS = 90;
  // Vật chắn đường (thêm 15/11/2026, theo bộ lái mẫu SituationExpert trong mô phỏng học).
  // Chỉ có MỘT siêu âm phía trước và không có encoder: tiếng dội trong tầm phun chỉ được coi là LỬA khi
  // cảm biến lửa GIỮA đang thấy lửa (ADC <= fireNearAdc). Lửa thật trong ~55 cm ngay trước mặt mà cảm biến
  // giữa không thấy gì nghĩa là có vật chắn giữa xe và lửa. Khi đó: xoay từng nhịp về một bên, chỉ chọn
  // hướng siêu âm ĐO ĐƯỢC là trống (thêm biên cho thân xe), tiến một đoạn ngắn, dừng, nhìn lại.
  // Không bao giờ lùi (không có cảm biến sau). Hết lượt / thiếu số đo thì đứng yên chờ người.
  // fireNearAdc: GIẢ ĐỊNH theo mô hình mô phỏng (cảm biến giữa bão hòa trong ~85 cm). PHẢI ĐO TRÊN XE: ADC cảm
  // biến giữa (cột M trên giao diện) với đám lửa nhỏ nhất cần dập đặt ở sprayMaxCm, rồi đặt fireNearAdc cao hơn
  // số đó một chút. Đặt quá thấp: xe coi chính đám lửa là vật chắn, đi vòng rồi dừng chờ người (an toàn, không
  // phun). Đặt quá cao (3000 = chỉ cần thấy lửa): không phân biệt được vật chắn khi lửa phía sau vẫn chiếu tới.
  uint16_t fireNearAdc = 1000;
  // V5.23 (01/12/2026, video xe thật): lửa giấy chập chờn làm cảm biến giữa nhảy 500..4000 từng mẫu, nên một mẫu yếu
  // làm chính đám lửa thành "vật chắn". Dùng số MẠNH NHẤT (ADC nhỏ nhất) của cảm biến giữa trong khoảng
  // fireNearHoldMs gần nhất (giữ đỉnh 2 ngăn: phủ từ nửa tới cả khoảng này). 0 = từng mẫu như V5.22.
  // Xe thật: app gửi "H NEAR <adc> <ms>" lấy từ robot_profile.json (đo trên xe, đổi không cần nạp lại firmware).
  // Số mặc định 1000 chỉ hợp với lửa mô phỏng (sim2d flameK 1300, mạnh hơn lửa giấy thật khoảng 13 lần).
  uint32_t fireNearHoldMs = 0;
  bool     obstacleCheck = true;      // false: bỏ phép kiểm tra (tin siêu âm như V5.7) — chỉ khi cảm biến lửa gắn không nhìn được phía trước
  float    blockCm = 55;              // tiếng dội gần hơn mức này mà không phải lửa = đường bị chắn
  float    clearCm = 70;              // hướng "trống" khi siêu âm đo được xa hơn mức này (hợp lệ)
  float    detourStepDeg = 12;        // mỗi nhịp xoay khi tìm hướng trống
  // Xoay thêm sau khi siêu âm vừa hết thấy vật (thân xe rộng hơn búp sóng, vật ở bên hông không thấy được):
  // góc = asin(detourClearanceCm / khoảng cách echo cuối của vật) + 10°, kẹp [detourMarginMinDeg, detourMarginMaxDeg].
  // Vật gần cần tránh rộng, vật xa (tường) chỉ cần ít — góc cố định 55° làm tường xa vượt giới hạn quét.
  float    detourClearanceCm = 34, detourMarginMinDeg = 20, detourMarginMaxDeg = 60;  // 34: chọn trên 3 x 200 cảnh sim2d
  float    detourMarginDeg = 24;      // chỉ dùng khi chưa có echo nào của vật trong lần đi vòng này
  float    detourMaxScanDeg = 110;    // mỗi bên tối đa
  uint32_t detourLegMs = 2000;        // một đoạn tiến (không encoder: theo thời gian, có siêu âm canh)
  float    detourLegStopCm = 25;      // trong đoạn tiến, siêu âm gần hơn mức này thì dừng ngay
  int16_t  detourPwm = 170;
  uint8_t  detourMax = 6;             // ngân sách tương đương số đoạn đủ dài cho mỗi lượt chữa cháy
  uint8_t  detourInvalidMax = 6;      // số lần nhìn liền nhau siêu âm im lặng (cảm biến coi như hỏng) thì bỏ
  // Cửa sổ nhớ vật vừa đo. Hồ sơ xe còn yêu cầu xung ngoài tầm hoàn chỉnh và mới khi tiếp tục đi vòng.
  uint32_t sonarAliveMs = 4000;
  uint32_t noTargetFreshMs = 160;      // HC-SR04 phát mỗi 60 ms, chừa trễ một chu kỳ
  uint32_t blindLegMs = 2000;         // đoạn tiến khi không echo (phía trước trống ~4 m) đi chậm slowPwm, tối đa chừng này
  uint32_t sonarDeadMs = 10000;       // đang tiến / ngắm mà siêu âm im lặng liên tục chừng này: dừng chờ người
  // Làm mượt bánh ở chế độ TỰ ĐỘNG: tăng dần (bắt đầu từ wheelKickPwm để không kẹt dưới vùng chết motor),
  // giảm/dừng NGAY (không bao giờ làm chậm việc dừng), đổi chiều thì qua 0 trước. 0 = tắt.
  float    wheelSlewPwmPerS = 1000; int16_t wheelKickPwm = 110;
  // Chỉ có khói (V5.9). MQ-2 không cho biết hướng; camera chỉ quay pan ±60° nên lửa ở SAU LƯNG xe không bao giờ được
  // thấy. Khói (chỉ khói) kéo dài smokeScanAfterMs mà camera quét chưa thấy lửa -> XOAY THÂN TẠI CHỖ từng nhịp
  // ~smokeScanStepDeg (KHÔNG tiến: chính sách "1 phương thức thì không lăn bánh tới" giữ nguyên), mỗi nhịp đứng nhìn
  // smokeScanLookMs. Thấy lửa (đủ 2 phương thức) -> căn hướng như thường. Hết một vòng không thấy -> đứng yên, báo
  // B_SMOKE_NO_FIRE (lửa có thể khuất sau vật cao), chờ smokeScanCooldownMs mới xoay lại. Vừa dập xong lửa (khói còn
  // bay) cũng chờ chừng đó. Khói rất dày (MQ-2 vượt nền >= smokeDenseDelta) -> không xoay tìm, báo B_DENSE_SMOKE.
  bool     smokeScan = true;
  uint32_t smokeScanAfterMs = 8000, smokeScanLookMs = 2500, smokeScanCooldownMs = 60000;
  float    smokeScanStepDeg = 45;
  // Tổng góc xoay theo ƯỚC LƯỢNG (thời gian x tốc độ xoay, không encoder; nhịp ngắn thường quay thật ít hơn ước lượng):
  // 540 là ngân sách góc ra lệnh; không xác nhận được góc quay thật.
  float    smokeScanTotalDeg = 540;
  uint32_t smokeScanBurstMaxMs = 450;
  int16_t  smokeDenseDelta = 600;     // = 4 x smokeDelta. PHẢI chỉnh theo MQ-2 thật (cùng đơn vị với smokeDelta)
  // Thử nghiệm trong mô phỏng. Siêu âm trước chỉ kiểm tra được vùng nó nhìn thấy.
  bool     guardedNavigation = false;
  bool     visualVerification = false;   // quan sát khi rảnh, xác minh bằng nhiều ảnh trước khi quay thân
  bool     monitorWheelClearance = false; // giám sát mọi lệnh bánh AUTO bằng siêu âm trước
  float    pivotMinCm = 40;
  float    clearanceResumeMarginCm = 3; // biên mở lại sau khi vừa phải dừng
  uint32_t wallWatchMs = 30000, wallClearHoldMs = 600;
  uint32_t sonarRecoveryHoldMs = 0; // 0 giữ chính sách chờ người sau khi hết hạn echo
  // V5.23: chờ người vì VẬT CHẮN cũng được tự thử lại (cùng điều kiện ổn định như mất echo) khi đủ bằng chứng, camera
  // thấy lửa, và siêu âm ổn định cho thấy phía trước đã trống hoặc tiếng dội nay được xác định là chính đám lửa.
  bool     operatorAutoRecover = false;
  float    sonarRecoverySpanCm = 8;
  bool     smoothApproachStart = false, nearTargetApproach = false;
  uint32_t targetStepMs = 0;      // Nhịp tiến thẳng tối đa khi ảnh và IR giữa đồng ý nhưng chưa xác nhận lửa gần.
  float    curveEntryMaxCm = 0;  // 0 disables early steering on an otherwise clear approach.
  uint32_t visualHoldMs = 900, guardedLegMs = 600;
  uint8_t  visualFrames = 3, visualMaxPivots = 3;
  // Khi camera không đi theo servo trên: góc vòi trùng tâm ảnh là mốc cố định.
  // Mốc này phải đo tại tầm phun trước khi cho phép bơm tự động.
  bool     cameraFollowsTilt = true, fixedCameraPitchCalibrated = false;
  float    fixedCameraCenterTiltDeg = -10.f;
  float    fixedCameraRangeCm = 0, fixedCameraRangeToleranceCm = 2.f;
  int8_t   fixedCameraPitchSign = 1;
  float    fixedCameraPreviewDeg = 180.f;
  uint32_t fixedCameraTargetHoldMs = 1200;
  // V5.27 (xe thật 05/12/2026): vòi gắn CỐ ĐỊNH trên đế, servo trên chỉ nghiêng camera, cả hai servo là loại quay
  // liên tục (không giữ góc). Không ngắm dọc bằng servo, không cần mốc H MOUNT: ngắm ngang bằng THÂN xe (lửa ở giữa
  // ảnh), cự ly bằng siêu âm trong sprayMinCm..sprayMaxCm. Tư thế servo (pan_/tilt_) không đổi trong lúc ngắm/phun.
  bool     fixedNozzle = false;
  // V5.27: module lửa 3 chân chỉ cho số "gần" chắc chắn trong ~25-30 cm. Tiếng dội xa hơn nearIrMaxCm (0 = tắt) được
  // coi là chính đám lửa khi cảm biến GIỮA còn THẤY lửa (<= flameOnAdc); camera vẫn phải thấy lửa thẳng trước mặt
  // ở các bước ngắm/phun như cũ.
  float    nearIrMaxCm = 0;
  // V5.28 (video xe thật 05/12/2026, 18:06): vòi gắn lệch sang trái camera, nước rơi vào điểm (aimX, aimY) trên ảnh chứ
  // không phải tâm ảnh (đo ở ~46 cm: x = -0.23, y = +0.03; cùng thang -1..1 với gói C, x dương = phải, y dương = trên).
  // Lõi trừ điểm này khỏi tọa độ lửa ngay khi nhận gói ảnh, nên mọi bước căn hướng/ngắm đưa lửa về CHỖ NƯỚC RƠI.
  // App đổi bằng "H AIM <x> <y>" (robot_profile.json "aim_point"), không cần nạp lại.
  float    aimX = 0, aimY = 0;
  // V5.28: lùi LIÊN TỤC (không ngắt nhịp chờ ảnh) khi lửa đã xác nhận ở quá gần: lệnh lùi giữ tới khi siêu âm >= đích,
  // hết quỹ backoffMaxMs, mất echo, hoặc backoffStallMs mà khoảng cách không tăng được backoffProgressCm (kẹt/vướng sau).
  // false = từng nhịp backoffBurstMs như V5.24..V5.27.
  bool     backoffContinuous = false;
  uint32_t backoffStallMs = 900;
  // V5.28 tuần tra khi KHÔNG có dấu hiệu lửa (không phiếu nào) trong patrolAfterMs. Camera không quay ngang được (pan
  // tắt) nên xoay CẢ THÂN: nhịp ~patrolStepDeg, dừng nhìn patrolLookMs, tới khi đủ ~patrolSpinDeg (ước lượng theo tốc độ
  // xoay, không encoder). patrolMode 2: sau đó đi thẳng chậm từng đoạn patrolLegMs; siêu âm <= patrolWallCm (hoặc đứng
  // yên không tiến được) thì dừng, lùi một chút (patrolBackMs; lùi thêm, tối đa patrolBackMax lần, chỉ khi trước mặt
  // còn gần hơn patrolPivotCm) rồi xoay từng nhịp, nhìn, tới khi đã quay ít nhất patrolTurnDeg VÀ siêu âm thấy hướng
  // trống (> patrolWallCm, hoặc "ngoài tầm"); quay quá patrolSeekMaxDeg vẫn không có hướng trống thì đứng chờ người.
  // Cứ patrolSpinEveryLegs đoạn lại xoay nhìn một vòng. Có bất kỳ phiếu nào (camera/IR/khói) là dừng ngay, trả cho
  // luồng xác minh thường. Mất ảnh camera: đứng yên. 0 = tắt (như V5.27), 1 = chỉ xoay nhìn (nghỉ patrolRestMs giữa
  // hai vòng), 2 = xoay nhìn + đi tuần.
  uint8_t  patrolMode = 0;
  uint32_t patrolAfterMs = 3000, patrolLookMs = 1200, patrolLegMs = 2500, patrolBackMs = 400, patrolRestMs = 15000;
  uint32_t patrolBurstMaxMs = 400;
  float    patrolStepDeg = 40, patrolSpinDeg = 360, patrolTurnDeg = 60, patrolSeekMaxDeg = 420;
  float    patrolWallCm = 45, patrolPivotCm = 30;
  int16_t  patrolPwm = 140;
  uint8_t  patrolBackMax = 3, patrolSpinEveryLegs = 3;
  // V5.29 (video xe thật 06/12/2026 14:29, 14:33): tuần tra "chỉ thấy quay". Mỗi lần bị ngắt (camera "nghi" người, đồ
  // đỏ...) V5.28 tuần lại từ đầu bằng một vòng 360°, gặp tường thì luân phiên trái/phải và đi ngay hướng trống đầu tiên.
  // patrolSmart:
  //  * Đã nhìn quanh một vòng trong patrolSpinFreshMs thì tuần tiếp bằng đoạn đi, không xoay lại vòng.
  //  * Hết vòng nhìn quanh: xoay tiếp (cùng chiều) tới hướng có khoảng trống >= patrolPickRatio * hướng thoáng nhất vừa
  //    đo (siêu âm sau khi đứng yên), rồi mới đi — "chọn lối thoáng nhất" thay vì đi theo hướng đang đứng.
  //  * Gặp tường: chọn bên xoay ngẫu nhiên, xoay ít nhất patrolTurnDeg + ngẫu nhiên 0..patrolTurnRandDeg, ưu tiên hướng
  //    thoáng (>= patrolGoodCm hoặc ngoài tầm); quá nửa vòng mới nhận hướng chỉ vừa đủ chỗ đi. Kiểu "dội tường ngẫu
  //    nhiên" của robot hút bụi không có bản đồ: phủ phòng tốt hơn đi qua đi lại một đường.
  //  * Trước mặt thoáng xa (>= patrolLongCm hoặc ngoài tầm): đoạn đi dài patrolLegLongMs thay cho patrolLegMs.
  bool     patrolSmart = false;
  uint32_t patrolSpinFreshMs = 60000, patrolLegLongMs = 4000;
  float    patrolPickRatio = 0.8f, patrolTurnRandDeg = 90, patrolGoodCm = 100, patrolLongCm = 150;
  // V5.29: cùng video: lệnh "quay phải" làm ảnh trôi như xe quay TRÁI (hai bên bánh đổi chỗ sau khi sửa phần cứng, app
  // đang chạy vẫn gửi H MAP cũ) -> AUTO căn hướng đẩy ngọn lửa ra mép ảnh ("né lửa"), phun trượt. Mỗi nhịp xoay tại chỗ
  // chiều d phải làm góc của một vật đứng yên đổi khoảng -d * (góc xoay). Ảnh đã ổn định sau nhịp cho thấy góc lửa đổi
  // CÙNG chiều d ít nhất max(wrongTurnMinDeg, nửa góc dự kiến) -> một lần "xoay ngược". wrongTurnLimit lần trong
  // wrongTurnWindowMs (không xen lần xoay đúng) -> dừng bánh, chờ người (B_TURN_REVERSED). 0 = tắt.
  uint8_t  wrongTurnLimit = 0;
  float    wrongTurnMinDeg = 3;
  uint32_t wrongTurnWindowMs = 30000;
  // V5.29: cùng video: đang phun ở 44 cm thì siêu âm nhảy 125 cm (búp sóng lọt qua đế nến nhỏ, trúng tường sau) -> bơm
  // ngắt ngay "vì khoảng cách". Phun có nước: số đo XA hơn tầm phun chỉ ngắt bơm khi kéo dài wetSprayRangeGraceMs
  // (camera vẫn phải thấy lửa đúng chỗ như cũ). Gần hơn tầm phun vẫn ngắt ngay.
  bool     sprayFarGrace = false;
};

// V5.24: khoảng cách gần nhất được phép tới CHÍNH đám lửa (tầm phun dưới, cũng là cận dưới của mốc vòi H MOUNT).
inline float fireStopCm(const Config& c) { return c.sprayMinCm > 0 ? c.sprayMinCm : c.detourLegStopCm; }

// ---------------------------------------------------------------- đầu vào
struct FlameSample { uint16_t adc[3]; bool valid; };              // trái, giữa, phải
struct SmokeSample { int16_t raw; int16_t baseline; bool ready; bool valid; };
struct SonarSample {
  float cm;
  bool valid;
  bool noTargetPulse;  // có cả hai cạnh xung báo ngoài tầm, chưa có khoảng cách tính bằng cm
  SonarSample(float distance = 0, bool measured = false, bool noTarget = false)
      : cm(distance), valid(measured), noTargetPulse(noTarget) {}
};
// Gói từ laptop. frameAgeMs = (giờ laptop lúc gửi) - (giờ laptop lúc chụp):
// chỉ trừ hai mốc CÙNG đồng hồ laptop, ESP32 không cần đồng bộ giờ.
// session: số ngẫu nhiên mỗi lần app laptop khởi động. seq tăng dần.
struct CameraPacket {
  uint32_t session, seq;
  bool imageOk;      // ảnh dùng được (không đen, không đứng hình)
  bool fire;         // bộ nhận diện thấy lửa
  float xErr, yErr;  // vị trí lửa trong ảnh, -1..1; x dương = phải, y dương = trên
  uint32_t frameAgeMs;
};
struct ManualPacket {
  uint32_t seq;
  int16_t left, right;      // -255..255
  int8_t panRate, tiltRate; // -100..100
  bool pump;
};

// ---------------------------------------------------------------- đầu ra
struct Output {
  int16_t left = 0, right = 0;  // lệnh SAU khóa an toàn
  float panDeg = 0, tiltDeg = 0;
  bool pump = false;
  int16_t wantLeft = 0, wantRight = 0; bool wantPump = false;  // TRƯỚC khóa an toàn
  State state = ST_MANUAL; Reason reason = R_BOOT; uint32_t stateMs = 0;
  uint32_t block = 0;
  uint32_t operatorCause = 0;
  uint8_t votes = 0; bool flameVote = false, smokeVote = false, camVote = false, camVeto = false;
  int8_t flameSector = -1;      // 0 trái, 1 giữa, 2 phải
  uint32_t camAgeMs = 0xFFFFFFFFu;
  bool bearingValid = false; float bearingDeg = 0;
  bool sonarValid = false; float sonarCm = 0;
  uint32_t budgetLeftMs = 0;
  uint8_t aimFrames = 0;
  bool cameraCentered = false, tiltLimited = false;
};

// ---------------------------------------------------------------- lõi
class Core {
 public:
  explicit Core(const Config& c = Config(), uint32_t budgetUsedMs = 0)
      : cfg(c), budgetUsed_(budgetUsedMs) { panT_ = 0; tiltT_ = tilt_ = c.tiltHomeDeg; turnRate_ = c.turnRateInit; }

  Config cfg;

  void configureServos(float panLo, float panHi, float tiltLo, float tiltHi, float tiltHome, uint32_t now) {
    // H ON/OFF, cảm biến và các lệnh không đổi hình học không được xóa kết quả ngắm.
    if (absf(cfg.panMinDeg-panLo) < .0001f && absf(cfg.panMaxDeg-panHi) < .0001f &&
        absf(cfg.tiltMinDeg-tiltLo) < .0001f && absf(cfg.tiltMaxDeg-tiltHi) < .0001f &&
        absf(cfg.tiltHomeDeg-tiltHome) < .0001f &&
        absf(cfg.panLimitDeg-fmaxf(absf(panLo),absf(panHi))) < .0001f) return;
    cfg.panMinDeg = panLo; cfg.panMaxDeg = panHi;
    cfg.panLimitDeg = fmaxf(absf(panLo), absf(panHi));
    cfg.tiltMinDeg = tiltLo; cfg.tiltMaxDeg = tiltHi; cfg.tiltHomeDeg = clampf(tiltHome, tiltLo, tiltHi);
    pan_ = clampf(pan_, panLo, panHi); panT_ = clampf(panT_, panLo, panHi);
    tilt_ = clampf(tilt_, tiltLo, tiltHi); tiltT_ = clampf(tiltT_, tiltLo, tiltHi);
    resetAim(); bearingValid_ = false; fixedTargetValid_ = false;
    servoStableSince_ = now + cfg.servoSettleMs;
  }

  // ---- cảm biến
  void onFlame(const FlameSample& s, uint32_t now) {
    flame_ = s; tFlame_ = now; haveFlame_ = true;
    if (!s.valid) return;
    if (cfg.fireNearHoldMs) {   // giữ đỉnh cảm biến giữa theo 2 ngăn nửa khoảng
      const uint32_t half = cfg.fireNearHoldMs / 2 ? cfg.fireNearHoldMs / 2 : 1;
      if (!nearBucketInit_ || since(now, tNearBucket_) >= half) {
        nearMinPrev_ = nearBucketInit_ && since(now, tNearBucket_) < 2 * half ? nearMinCur_ : (uint16_t)4095;
        nearMinCur_ = s.adc[1]; tNearBucket_ = now; nearBucketInit_ = true;
      } else if (s.adc[1] < nearMinCur_) nearMinCur_ = s.adc[1];
    }
    uint16_t mn = s.adc[0];
    if (s.adc[1] < mn) mn = s.adc[1];
    if (s.adc[2] < mn) mn = s.adc[2];
    const bool wanted = flameOn_ ? (mn < cfg.flameOffAdc) : (mn <= cfg.flameOnAdc);
    if (wanted == flameOn_) { flamePending_ = false; }
    else {
      if (!flamePending_) { flamePending_ = true; tFlamePend_ = now; }
      if (since(now, tFlamePend_) >= (wanted ? cfg.flameOnMs : cfg.flameOffMs)) {
        flameOn_ = wanted; flamePending_ = false;
      }
    }
    int best = 1;
    if (s.adc[0] + cfg.sectorTieAdc < s.adc[best]) best = 0;
    if (s.adc[2] + cfg.sectorTieAdc < s.adc[best]) best = 2;
    // Gần lửa, LM393 bão hòa cả loạt -> không còn biết hướng.
    int sat = 0; for (int i = 0; i < 3; ++i) if (s.adc[i] <= cfg.flameSatAdc) ++sat;
    sector_ = sat >= 2 ? (int8_t)-1 : (int8_t)best;
  }
  void onSmoke(const SmokeSample& s, uint32_t now) { smoke_ = s; tSmoke_ = now; haveSmoke_ = true; }
  void onSonar(const SonarSample& s, uint32_t sampleMs, bool measuredTime = true) {
    if (haveSonar_ && measuredTime && sonarMeasuredTime_ && (int32_t)(sampleMs - tSonar_) < 0) return;
    if (cfg.curveEntryMaxCm > 0) {
      const bool clear = measuredTime && s.valid && finitef(s.cm) && s.cm > cfg.approachSlowCm &&
                         s.cm <= cfg.curveEntryMaxCm && !out_.left && !out_.right &&
                         atOrAfter(sampleMs, tDriveStop_);
      if (!clear) farEchoes_ = 0;
      else if (!haveSonar_ || !sonarMeasuredTime_ || sampleMs != tSonar_) {
        if (since(sampleMs, tSonar_) > cfg.noTargetFreshMs || absf(s.cm - sonar_.cm) > cfg.sonarRecoverySpanCm)
          farEchoes_ = 0;
        if (farEchoes_ < 3) ++farEchoes_;
      }
    }
    if (!measuredTime || !s.noTargetPulse || s.valid) noTargetCount_ = 0;
    else if (!haveSonar_ || sampleMs != tSonar_) {
      const bool consecutive = noTargetCount_ && since(sampleMs, tSonar_) <= cfg.noTargetFreshMs;
      noTargetCount_ = consecutive ? 2 : 1;
    }
    sonar_ = s; tSonar_ = sampleMs; sonarMeasuredTime_ = measuredTime; haveSonar_ = true;
  }

  // Trả về false nếu gói bị bỏ (trùng, cũ, đảo thứ tự, phiên cũ, dữ liệu hỏng).
  bool onCamera(const CameraPacket& p, uint32_t now) {
    if (!finitef(p.xErr) || !finitef(p.yErr) || p.frameAgeMs > 60000u) return false;
    if (haveSession_) {
      if (p.session == session_) {
        if ((int32_t)(p.seq - camSeq_) <= 0) return false;
      } else if (havePrevSession_ && p.session == prevSession_) {
        return false;  // gói trễ của phiên laptop trước
      } else {
        prevSession_ = session_; havePrevSession_ = true; session_ = p.session;
      }
    } else { haveSession_ = true; session_ = p.session; }
    if (!haveCam_ || p.session != cam_.session) { resetAim(); fixedTargetValid_ = false; }
    camSeq_ = p.seq; cam_ = p; tCam_ = now; haveCam_ = true;
    // V5.28: tọa độ so với CHỖ NƯỚC RƠI (aimX, aimY), không phải tâm ảnh.
    if (cam_.fire) { cam_.xErr -= cfg.aimX; cam_.yErr -= cfg.aimY; }
    return true;
  }

  bool onManual(const ManualPacket& p, uint32_t now) {
    const bool neutral = !p.left && !p.right && !p.panRate && !p.tiltRate && !p.pump;
    const bool expired = haveMan_ && since(now, tMan_) > cfg.manualTimeoutMs;
    // An app restart starts its counter at zero. Only a neutral sample may
    // establish a new counter after the old manual input has expired.
    if (haveManualSeq_ && (int32_t)(p.seq - manualSeq_) <= 0 && (!expired || !neutral)) return false;
    if (expired) { manualArmed_ = false; manPumpActive_ = false; }
    haveManualSeq_ = true; manualSeq_ = p.seq; man_ = p; tMan_ = now; haveMan_ = true;
    if (!manualArmed_ && neutral) { manualArmed_ = true; if (mode_ == MODE_MANUAL) reason_ = R_MANUAL_ARMED; }
    return true;
  }

  // ---- lệnh hệ thống (luôn được xử lý, kể cả ở chế độ tự động)
  bool requestMode(Mode m, uint32_t now) {
    if (estop_) return false;
    if (m == mode_) return true;
    mode_ = m; tModeChange_ = now;
    resetMotion(now);
    needOperator_ = false; resetDetour();   // người đã can thiệp (đổi chế độ): được thử đi vòng lại từ đầu
    smokeNoFire_ = false; haveSearchEnd_ = false;   // và được xoay tìm lại ngay
    havePatrolEnd_ = false;                          // V5.28: tuần tra lại từ đầu
    haveFullSpin_ = false; pLegs_ = 0;               // V5.29: bật lại AUTO thì nhìn quanh lại một vòng
    pInterrupted_ = false; pSeek_ = false; pFullSpin_ = false; pPicking_ = false;
    resetWrongTurns(); turnFault_ = false; wtRefValid_ = false;   // V5.29: người đã đổi chế độ
    wtPivMs_ = 0; wtPivDir_ = 0; wtPivMixed_ = false; wtFwd_ = false;
    visualCount_ = visualPivots_ = 0;
    wallWatchUsed_ = false;
    haveVisualFrame_ = false;
    if (cfg.monitorWheelClearance || cfg.visualVerification) {
      tDriveStop_ = burstEnd_ = now;
      seenValid_ = false;
    }
    enter(m == MODE_AUTO ? ST_IDLE : ST_MANUAL, m == MODE_AUTO ? R_MODE_AUTO : R_MODE_MANUAL, now);
    return true;
  }
  // Sau estop()/requestMode() output() đã an toàn ngay, không cần chờ step().
  void estop(uint32_t now) {
    estop_ = true; resetMotion(now); enter(ST_ESTOP, R_ESTOP, now);
    out_.block = B_ESTOP; out_.operatorCause = 0;
  }
  void clearEstop(uint32_t now) {
    if (!estop_) return;
    estop_ = false; mode_ = MODE_MANUAL; resetMotion(now); enter(ST_MANUAL, R_ESTOP_CLEARED, now);
    needOperator_ = false; resetDetour();
  }
  // Nạp lại ngân sách bơm (sau khi đổ thêm nước). Chỉ ở chế độ tay, bơm tắt.
  bool refillBudget() {
    if (estop_ || mode_ != MODE_MANUAL || pump_) return false;
    budgetUsed_ = 0; return true;
  }
  uint32_t budgetUsedMs() const { return budgetUsed_; }  // để lưu NVS/RTC
  Mode mode() const { return mode_; }

  // ---- vòng điều khiển, gọi đều đặn (vd 20 ms)
  const Output& step(uint32_t now) {
    const uint32_t dt = started_ ? since(now, lastStep_) : 0;
    started_ = true; lastStep_ = now;
    if (state_ == ST_BACKOFF && bkDriving_) {
      // Count time the previous wheel command was active, including the final partial tick of each burst.
      const uint32_t leftMs = cfg.backoffMaxMs - backoffUsedMs_;
      backoffUsedMs_ += dt < leftMs ? dt : leftMs;
    }
    if (pump_ && !cfg.continuousWetPump)
      budgetUsed_ = dt > UINT32_MAX - budgetUsed_ ? UINT32_MAX : budgetUsed_ + dt;
    const bool budgetOk = cfg.continuousWetPump || budgetUsed_ < cfg.budgetMs;
    if (wtPivLast_) wtPivMs_ += dt;   // V5.29: thời gian lệnh xoay của vòng trước thật sự chạy

    evaluate(now);
    int16_t L = 0, R = 0; bool P = false;
    block_ = 0;
    if (!budgetOk) block_ |= B_BUDGET;
    if (!smokeKnown_) block_ |= B_SMOKE_UNKNOWN;
    if (!camUsable_) block_ |= B_CAM_STALE;

    if (estop_) { block_ |= B_ESTOP; state_ = ST_ESTOP; }
    else if (mode_ == MODE_MANUAL) { block_ |= B_NOT_AUTO; runManual(now, dt, budgetOk, L, R, P); }
    else runAuto(now, budgetOk, L, R, P);
    out_.wantLeft = L; out_.wantRight = R; out_.wantPump = P;
    // Siêu âm chỉ nhìn phía trước: lệnh lùi thẳng của BACKOFF (có giới hạn riêng) không bị chặn vì vật phía trước.
    const bool backingOff = state_ == ST_BACKOFF && L < 0 && L == R;
    // V5.28: tuần tra tự kiểm siêu âm ở MỖI vòng trước khi ra lệnh (tiến: > patrolWallCm hoặc đo được "ngoài tầm" liền
    // nhau; xoay: >= pivotMinCm; lùi: ngắn, có giới hạn) nên không qua bước chờ khoảng hở chung.
    const bool patrolling = state_ == ST_PATROL;
    if (mode_ == MODE_AUTO && cfg.monitorWheelClearance && (L || R) && !backingOff && !patrolling) {
      const bool approachingFire = cfg.nearBackoff && state_ == ST_APPROACH && L > 0 && R > 0 &&
          fireInFront() && freshMeasuredEcho(now);
      const float minCm = (int32_t)L * R < 0 ? cfg.pivotMinCm :
          (approachingFire ? sprayLowerRange() : cfg.detourLegStopCm);
      const uint32_t cause = clearanceBlock(minCm);
      if (cause && (cause != B_SONAR || !detourNoTargetReady(now))) {
        waitForClearance(now, minCm);
        L = R = 0;
      }
    }
    if (needOperator_ && !estop_ && mode_ == MODE_AUTO) block_ |= B_NEED_OPERATOR | operatorBlock_;
    if (pathBlocked_ && reason_ != R_CHECK_TARGET && !estop_ && mode_ == MODE_AUTO) block_ |= B_PATH_BLOCKED;
    if (smokeDense_ && !estop_ && mode_ == MODE_AUTO) block_ |= B_DENSE_SMOKE;
    if (smokeNoFire_ && !estop_ && mode_ == MODE_AUTO) block_ |= B_SMOKE_NO_FIRE;

    slewServos(now, dt);
    recordPose(now);

    // Khóa an toàn cuối cùng
    if (estop_) { L = R = 0; P = false; }
    if (!budgetOk) P = false;
    if (mode_ == MODE_AUTO && P) { L = R = 0; }  // tự động: không chạy bánh khi phun
    // Làm mượt bánh (chỉ tự động): tăng dần, dừng / giảm ngay. Đặt SAU mọi khóa an toàn nên không thể
    // làm chậm dừng khẩn hay lệnh dừng; lái tay giữ nguyên (app đã làm mượt tay cầm).
    if (mode_ == MODE_AUTO && !estop_ && cfg.wheelSlewPwmPerS > 0) {
      const int32_t stepPwm = (int32_t)(cfg.wheelSlewPwmPerS * dt / 1000.f + 0.5f);
      const int16_t kick = cfg.smoothApproachStart && state_ == ST_APPROACH ? 0 : cfg.wheelKickPwm;
      L = slewWheel(L, out_.left, stepPwm, kick); R = slewWheel(R, out_.right, stepPwm, kick);
    }
    if (P && !pump_) tPumpOn_ = now;
    if (!P && pump_) { hasBlind_ = true; blindUntil_ = now + cfg.camBlindAfterMs; }
    if (P) { hasBlind_ = true; blindUntil_ = now + cfg.camBlindAfterMs; }
    pump_ = P;
    if (L || R) {
      tDriveStop_ = now;  // thời điểm cuối cùng còn lệnh bánh
      fixedTargetValid_ = false;  // tọa độ ảnh cũ không còn cùng tư thế với thân xe
    }
    // V5.29: ghi lại nhịp xoay tại chỗ đã xuất (để so với ảnh ổn định kế tiếp); tiến/lùi/rẽ cung xen vào thì bỏ so.
    wtPivLast_ = 0;
    if (L && R && (L > 0) != (R > 0)) {
      wtPivLast_ = L > 0 ? 1 : -1;
      if (!wtPivDir_) wtPivDir_ = wtPivLast_; else if (wtPivDir_ != wtPivLast_) wtPivMixed_ = true;
    } else if (L || R) wtFwd_ = true;

    out_.left = clamp16(L, -255, 255); out_.right = clamp16(R, -255, 255);
    out_.pump = P; out_.panDeg = pan_; out_.tiltDeg = tilt_;
    out_.state = state_; out_.reason = reason_; out_.stateMs = since(now, tState_);
    out_.block = block_;
    out_.operatorCause = (block_ & B_NEED_OPERATOR) ? operatorBlock_ : 0;
    out_.votes = votes_; out_.flameVote = flameVote_; out_.smokeVote = smokeVote_;
    out_.camVote = camPos_; out_.camVeto = veto_;
    out_.flameSector = flameVote_ ? sector_ : (int8_t)-1;
    out_.camAgeMs = haveCam_ ? camAge(now) : 0xFFFFFFFFu;
    out_.bearingValid = bearingValid_; out_.bearingDeg = bearing_;
    out_.sonarValid = sonarOk_; out_.sonarCm = sonar_.cm;
    out_.budgetLeftMs = cfg.continuousWetPump ? UINT32_MAX : budgetOk ? cfg.budgetMs - budgetUsed_ : 0;
    out_.aimFrames = aimFrames_; out_.cameraCentered = aimed_; out_.tiltLimited = aimTiltLimited_;
    return out_;
  }

  const Output& output() const { return out_; }

  // Một dòng telemetry gọn để in Serial / ghi log.
  int format(char* buf, unsigned n) const {
    const Output& o = out_;
    return snprintf(buf, n,
      "st=%s why=%s t=%lu L=%d R=%d pan=%.1f tilt=%.1f pump=%d votes=%u f=%d s=%d c=%d veto=%d "
      "sec=%d cam_age=%ld brg=%s%.1f sonar=%s%.1f budget=%lu block=0x%04lx",
      stateName(o.state), reasonName(o.reason), (unsigned long)o.stateMs, o.left, o.right,
      (double)o.panDeg, (double)o.tiltDeg, o.pump, o.votes, o.flameVote, o.smokeVote, o.camVote,
      o.camVeto, o.flameSector, o.camAgeMs == 0xFFFFFFFFu ? -1L : (long)o.camAgeMs,
      o.bearingValid ? "" : "!", (double)o.bearingDeg, o.sonarValid ? "" : "!", (double)o.sonarCm,
      (unsigned long)o.budgetLeftMs, (unsigned long)o.block);
  }

 private:
  // ---- trạng thái nội bộ
  Mode mode_ = MODE_MANUAL; State state_ = ST_MANUAL; Reason reason_ = R_BOOT;
  bool estop_ = false, started_ = false;
  uint32_t lastStep_ = 0, tState_ = 0;
  Output out_;
  uint32_t block_ = 0;
  // cảm biến
  FlameSample flame_ = {{4095, 4095, 4095}, false}; uint32_t tFlame_ = 0; bool haveFlame_ = false;
  bool flameOn_ = false, flamePending_ = false; uint32_t tFlamePend_ = 0; int8_t sector_ = 1;
  SmokeSample smoke_ = {0, 0, false, false}; uint32_t tSmoke_ = 0; bool haveSmoke_ = false;
  SonarSample sonar_ = {0, false}; uint32_t tSonar_ = 0; bool haveSonar_ = false;
  bool sonarMeasuredTime_ = false;
  uint8_t farEchoes_ = 0;
  uint8_t noTargetCount_ = 0;
  CameraPacket cam_ = {0, 0, false, false, 0, 0, 0}; uint32_t tCam_ = 0; bool haveCam_ = false;
  uint32_t session_ = 0, prevSession_ = 0, camSeq_ = 0; bool haveSession_ = false, havePrevSession_ = false;
  ManualPacket man_ = {0, 0, 0, 0, 0, false}; uint32_t tMan_ = 0; bool haveMan_ = false;
  uint32_t manualSeq_ = 0; bool haveManualSeq_ = false, manualArmed_ = false;
  bool manualPumpLatch_ = false; uint32_t tManPump_ = 0; bool manPumpActive_ = false;
  // kết quả đánh giá
  bool flameVote_ = false, smokeVote_ = false, smokeKnown_ = false, camUsable_ = false;
  bool camPos_ = false, camNeg_ = false, veto_ = false, vetoLatch_ = false, evidence2_ = false, sonarOk_ = false, inRange_ = false;
  uint8_t votes_ = 0; uint32_t tLastEvidence_ = 0;
  bool evidencePaused_ = false; uint32_t tEvidencePause_ = 0;
  bool bearingValid_ = false; float bearing_ = 0;
  // servo
  float pan_ = 0, tilt_ = 0, panT_ = 0, tiltT_ = 0; uint32_t servoStableSince_ = 0;
  // bánh, bơm
  bool burst_ = false; int8_t burstDir_ = 0; uint32_t burstUntil_ = 0, burstEnd_ = 0;
  uint32_t tDriveStop_ = 0, tApproach_ = 0, tSonarWait_ = 0;
  bool waitingForSonar_ = false;
  float waitingClearanceCm_ = 0;
  uint32_t lastClearSample_ = 0;
  uint8_t clearSamples_ = 0;
  bool measuredWall_ = false, wallWatchUsed_ = false;
  uint32_t firstClearSample_ = 0;
  float recoveryMinCm_ = 0, recoveryMaxCm_ = 0;
  uint32_t nearLastSample_ = 0, nearFirstSample_ = 0;
  uint8_t nearSamples_ = 0;
  uint32_t targetRest_ = 0, targetStepEnd_ = 0, targetSeq_ = 0, targetSession_ = 0;
  uint8_t targetFrames_ = 0, targetSteps_ = 0;
  bool targetMoving_ = false;
  float targetPairStartCm_ = 0;
  static constexpr uint8_t maxTargetSteps = 12;
  float turnRate_ = 0.12f, prevB_ = 0; bool havePrevB_ = false; uint32_t lastBurstMs_ = 0; int8_t lastBurstDir_ = 0;
  float steerI_ = 0; float progressRef_ = 0; uint32_t tProgress_ = 0; uint32_t lastApproachStep_ = 0;
  bool pump_ = false; uint32_t tPumpOn_ = 0; uint32_t budgetUsed_ = 0;
  uint32_t sprayLastSeen_ = 0, spraySession_ = 0;
  uint32_t sprayLastImage_ = 0, sprayLastRange_ = 0, sprayFrameSeq_ = 0;
  uint32_t sprayClearSince_ = 0, sprayOffAimSince_ = 0;
  uint8_t sprayClearFrames_ = 0;
  bool sprayOffAim_ = false;
  float sprayImageX_ = 0, sprayImageY_ = 0;
  bool hasBlind_ = false; uint32_t blindUntil_ = 0;
  uint32_t lastAimSeq_ = 0; bool aimSeqValid_ = false, aimed_ = false; float sprayTilt_ = 0;
  uint8_t aimFrames_ = 0; bool aimTiltLimited_ = false;
  // Lịch sử góc servo (mô hình lõi, ghi mỗi bước) để biết góc lúc chụp ảnh. 128 x 20 ms ≈ 2,5 s > camTtl.
  struct Pose { uint32_t t; float pan, tilt; };
  static const uint8_t POSE_N = 128;
  Pose poses_[POSE_N]; uint8_t poseHead_ = 0, poseCount_ = 0;
  // Nhớ mục tiêu camera (góc so với thân xe) + quét liên tục
  bool seenValid_ = false; float seenPan_ = 0, seenTilt_ = 0; uint32_t tSeen_ = 0;
  bool fixedTargetValid_ = false;
  uint32_t tFixedTarget_ = 0;
  float fixedTargetPan_ = 0, fixedTargetTilt_ = 0;
  uint32_t tModeChange_ = 0;
  // Tốc độ góc mục tiêu (độ/s, so với thân xe), từ hai ảnh liên tiếp có tư thế servo hợp lệ
  float tgtV_ = 0, lastCapB_ = 0; bool tgtVValid_ = false, lastCapValid_ = false; uint8_t tgtVN_ = 0;
  uint32_t lastCapT_ = 0, lastCapSeq_ = 0; float sprayPan_ = 0;  // ảnh chụp trước khi đổi chế độ (vd. cảnh/xe vừa đổi) không dùng để ngắm
  uint32_t tScanCall_ = 0, tScanStart_ = 0; float scanPos_ = 0; int8_t scanDir_ = 1; bool scanSweeping_ = false, scanRow_ = false;
  // Vật chắn đường / đi vòng
  enum : uint8_t { DP_SETTLE, DP_LOOK, DP_TURN, DP_LEG, DP_END, DP_RETURN };
  uint8_t dPhase_ = DP_SETTLE, dInvalid_ = 0; int8_t dSide_ = 1;
  uint16_t detourCost_ = 0;  // mỗi lần đi vòng tính 2, đoạn chậm hoàn thành trong 600 ms tính 1
  bool dShortLeg_ = false;
  float dTurned_ = 0, dClearAt_ = 0, dFireB0_ = 0; bool dClearValid_ = false, dTriedOther_ = false, needOperator_ = false;
  uint32_t operatorBlock_ = 0;
  uint8_t dReturnBursts_ = 0; int8_t dSidePref_ = 0;   // bên đi vòng giữ qua các đoạn (men theo vật chắn); 0 = chưa chọn
  bool dEchoSeen_ = false; uint32_t tLegStart_ = 0, tDetourWall_ = 0;
  float dLastEchoCm_ = 0;                             // echo gần nhất của VẬT CHẮN trong lần đi vòng này (0 = chưa có)
  float detourMargin() const {
    if (dLastEchoCm_ < 1.f) return cfg.detourMarginDeg;
    const float s = cfg.detourClearanceCm / dLastEchoCm_;
    return clampf((s >= 1.f ? 90.f : asinf(s) * 57.2957795f) + 10.f, cfg.detourMarginMinDeg, cfg.detourMarginMaxDeg);
  }
  // "Im lặng = trống" chỉ khi chính lần đi vòng này đã đo được vật (echo) rồi mới im khi xoay đi, và cảm biến còn sống.
  bool silenceIsClear(uint32_t now) const { return dEchoSeen_ && sonarAlive(now); }
  bool detourNoTargetRecent(uint32_t now) const {
    // Sau đoạn tiến chỉ còn quay tại chỗ để lấy lại ảnh và khoảng cách. Giới hạn riêng cho đoạn quay về.
    const bool returning = dPhase_ == DP_END || dReturnBursts_ > 0;
    return cfg.monitorWheelClearance && !cfg.guardedNavigation && state_ == ST_DETOUR &&
           dEchoSeen_ && dLastEchoCm_ >= cfg.pivotMinCm && (dTurned_ != 0.f || returning) &&
           since(now, tDetourWall_) <= (returning ? cfg.sonarDeadMs : cfg.sonarAliveMs) &&
           sonarMeasuredTime_ && sonar_.noTargetPulse && noTargetCount_ && since(now, tSonar_) <= cfg.noTargetFreshMs &&
           camUsable_ && !smokeDense_ && votes_;
  }
  bool detourNoTargetReady(uint32_t now) const {
    return noTargetCount_ >= 2 && detourNoTargetRecent(now);
  }
  void resetDetour() { detourCost_ = 0; dSidePref_ = 0; }
  uint32_t tDPhase_ = 0, dLegUntil_ = 0;
  bool flameNear_ = false, echoFire_ = true, pathBlocked_ = false;
  uint16_t nearMinCur_ = 4095, nearMinPrev_ = 4095; uint32_t tNearBucket_ = 0; bool nearBucketInit_ = false;  // V5.23
  uint32_t tEvidence2_ = 0; bool haveEvidence2_ = false;                                                       // V5.23
  // V5.24 lùi ngắn: thời gian lùi đã dùng trong lượt, hết nhịp lùi hiện tại, khoảng cách lúc bắt đầu, số nhịp.
  uint32_t backoffUsedMs_ = 0, bkUntil_ = 0; float bkStartCm_ = 0; uint8_t bkBursts_ = 0; bool bkDriving_ = false;
  // V5.28 tuần tra: pha (nhìn / xoay / tiến / lùi), góc đã xoay theo ước lượng và đích của lượt xoay, bên xoay, số lần
  // lùi liền nhau, số đoạn đã đi, cờ cần lùi / đang xoay tìm hướng trống, mốc chống kẹt khi tiến.
  enum : uint8_t { PP_LOOK, PP_TURN, PP_DRIVE, PP_BACK };
  uint8_t pPhase_ = PP_LOOK, pBacks_ = 0, pLegs_ = 0; int8_t pDir_ = 1; bool pNeedBack_ = false, pSeek_ = false;
  uint32_t tPPhase_ = 0, pUntil_ = 0, tPRef_ = 0, tPatrolEnd_ = 0; bool havePatrolEnd_ = false;
  float pSpun_ = 0, pGoal_ = 0, pRefCm_ = 0;
  // V5.29 tuần tra: hướng thoáng nhất trong vòng nhìn đang làm, đang xoay tới hướng đó, góc tối thiểu của lượt tìm lối,
  // lần nhìn quanh trọn vòng gần nhất, bộ số ngẫu nhiên.
  float pBestCm_ = 0, pPickSpun_ = 0, pSeekMin_ = 0; bool pPicking_ = false, pFullSpin_ = false, pSeekFlipped_ = false;
  uint32_t tFullSpin_ = 0; bool haveFullSpin_ = false; uint32_t rng_ = 0x2545F491u;
  // V5.29 phát hiện xoay ngược: góc lửa ở ảnh ổn định trước nhịp xoay, mốc nhịp lúc đó, số lần ngược, lần gần nhất.
  // Nhịp xoay tính theo lệnh bánh THẬT đã xuất (mọi trạng thái): chiều, tổng ms, có đổi chiều / có tiến lùi xen vào.
  float wtRefB_ = 0; bool wtRefValid_ = false, turnFault_ = false, wtPivMixed_ = false, wtFwd_ = false;
  uint32_t tWtRef_ = 0, tWrongTurn_ = 0, wtPivMs_ = 0, wtLostSeq_ = 0; int8_t wtPivDir_ = 0, wtPivLast_ = 0;
  uint8_t wrongTurns_ = 0, wrongMeasured_ = 0, wtLostN_ = 0; bool wtLastMeasured_ = false, wtLostAfter_ = false;
  // V5.29 tuần tra bị ngắt (có phiếu): nhớ để tuần TIẾP (vòng nhìn đang dở, lượt tìm lối) thay vì làm lại từ đầu.
  bool pInterrupted_ = false; uint32_t tPatrolLeft_ = 0;
  bool sonarSeen_ = false; uint32_t tSonarValid_ = 0;   // lần cuối siêu âm đo được (để biết cảm biến còn sống)
  // Xoay tìm khi chỉ có khói
  bool smokeDense_ = false, smokeOnly_ = false, smokeNoFire_ = false, haveSearchEnd_ = false;
  uint32_t tSmokeOnly_ = 0, tSearchEnd_ = 0, tSPhase_ = 0;
  float sTurned_ = 0; bool sTurning_ = false; int8_t sDir_ = 1;
  uint32_t visualSeq_ = 0, visualSession_ = 0, tVisual_ = 0;
  uint8_t visualCount_ = 0, visualPivots_ = 0;
  bool haveVisualFrame_ = false;
  float visualBearing_ = 0, visualPitch_ = 0;
  int8_t visualDir_ = 0;
  bool sonarAlive(uint32_t now) const { return sonarSeen_ && since(now, tSonarValid_) <= cfg.sonarAliveMs; }

  void resetAim() { aimed_ = false; aimSeqValid_ = false; aimFrames_ = 0; aimTiltLimited_ = false; }

  // Một bánh: muốn `want`, chu kỳ trước đã ra `prev`. Về 0 / giảm độ lớn: ngay. Đổi chiều: về 0 trước.
  // Tăng: từ 0 nhảy thẳng lên wheelKickPwm (không kẹt dưới vùng chết motor), sau đó tăng tối đa stepPwm mỗi chu kỳ.
  int16_t slewWheel(int32_t want, int32_t prev, int32_t stepPwm, int16_t kick) const {
    if (want == 0) return 0;
    if (prev != 0 && ((want > 0) != (prev > 0))) return 0;
    const int32_t a = want < 0 ? -want : want, b = prev < 0 ? -prev : prev;
    if (a <= b) return (int16_t)want;
    const int32_t increase = stepPwm < 1 ? 1 : stepPwm;
    int32_t m = b == 0 && kick > 0 ? (a < kick ? a : kick) : b + increase;
    if (m > a) m = a;
    return (int16_t)(want < 0 ? -m : m);
  }

  void recordPose(uint32_t now) {
    poses_[poseHead_].t = now; poses_[poseHead_].pan = pan_; poses_[poseHead_].tilt = tilt_;
    poseHead_ = (uint8_t)((poseHead_ + 1) % POSE_N);
    if (poseCount_ < POSE_N) ++poseCount_;
  }
  // Góc servo lúc chụp ảnh hiện tại. false nếu servo có chuyển động trong cả khoảng
  // [sớm nhất có thể chụp - poseSettleMs, muộn nhất có thể chụp] hoặc lịch sử không đủ xa.
  bool poseAtCapture(float& pan, float& tilt) const {
    if (!haveCam_ || !poseCount_) return false;
    const uint32_t latest = tCam_ - cam_.frameAgeMs;
    const uint32_t earliest = latest - cfg.camTransitMaxMs - cfg.poseSettleMs;
    float pLo = 1e9f, pHi = -1e9f, tLo = 1e9f, tHi = -1e9f;
    bool covered = false, any = false;
    for (uint8_t k = 0; k < poseCount_; ++k) {
      const Pose& s = poses_[(poseHead_ + POSE_N - 1 - k) % POSE_N];  // mới -> cũ
      if (!atOrAfter(latest, s.t)) continue;                          // ghi sau lúc chụp
      if (!any) { pan = s.pan; tilt = s.tilt; any = true; }           // góc lúc "muộn nhất"
      pLo = fminf(pLo, s.pan); pHi = fmaxf(pHi, s.pan); tLo = fminf(tLo, s.tilt); tHi = fmaxf(tHi, s.tilt);
      if (!atOrAfter(s.t, earliest)) { covered = true; break; }       // mẫu này là góc tại "sớm nhất"
    }
    return covered && pHi - pLo < 0.25f && (!cfg.cameraFollowsTilt || tHi - tLo < 0.25f);
  }
  // Góc servo gần đúng lúc chụp (giữa khoảng có thể chụp), kể cả khi servo đang quay: chỉ để GHI NHỚ
  // chỗ vừa thấy lửa (sai số = tốc độ quay x ~50 ms), không dùng để ngắm hay phun.
  bool poseNear(float& pan, float& tilt) const {
    if (!haveCam_ || !poseCount_) return false;
    const uint32_t t = tCam_ - cam_.frameAgeMs - cfg.camTransitMaxMs / 2;
    for (uint8_t k = 0; k < poseCount_; ++k) {
      const Pose& s = poses_[(poseHead_ + POSE_N - 1 - k) % POSE_N];
      if (atOrAfter(t, s.t)) { pan = s.pan; tilt = s.tilt; return true; }
    }
    return false;
  }
  bool camBearingAtCapture(float& b) const {
    float p, t; if (!poseAtCapture(p, t)) return false;
    b = p + imageAngle(cam_.xErr, cfg.camHfovDeg); return true;
  }

  void enter(State s, Reason r, uint32_t now) {
    out_.state = state_ = s; out_.reason = reason_ = r;
    tState_ = now; out_.stateMs = 0;
  }
  void resetMotion(uint32_t now) {
    burst_ = false; manualArmed_ = false; manPumpActive_ = false; manualPumpLatch_ = false;
    panT_ = pan_; tiltT_ = tilt_; resetAim();
    fixedTargetValid_ = false;
    evidencePaused_ = false;
    haveEvidence2_ = false;
    nearSamples_ = 0;
    farEchoes_ = 0;
    targetMoving_ = false; targetSteps_ = 0;
    waitingForSonar_ = false;
    bkDriving_ = false; backoffUsedMs_ = 0;   // V5.24: người đổi chế độ / dừng khẩn = lượt mới, được lùi lại từ đầu
    if (pump_) { hasBlind_ = true; blindUntil_ = now + cfg.camBlindAfterMs; }
    pump_ = false;
    out_.pump = out_.wantPump = false;
    out_.left = out_.right = out_.wantLeft = out_.wantRight = 0;
  }

  uint32_t camAge(uint32_t now) const { return cam_.frameAgeMs + since(now, tCam_) + cfg.camTransitMaxMs; }
  // Mốc sớm nhất có thể đã chụp ảnh (theo đồng hồ ESP32).
  uint32_t camCaptureEarliest() const { return tCam_ - cam_.frameAgeMs - cfg.camTransitMaxMs; }
  bool frameAfter(uint32_t t) const { return haveCam_ && atOrAfter(camCaptureEarliest(), t); }
  float sectorAngle(int8_t s) const { return s == 0 ? -cfg.sensorAngleDeg : (s == 2 ? cfg.sensorAngleDeg : 0.f); }
  bool flameDir() const { return flameVote_ && sector_ >= 0; }  // có phiếu lửa VÀ biết hướng
  bool camServoStable() const { return frameAfter(servoStableSince_); }
  static float imageAngle(float error, float fov) {
    return atanf(error * tanf(fov * 0.00872664626f)) * 57.2957795f;
  }
  float targetPitch(float tiltAtCapture) const {
    const float imagePitch = imageAngle(cam_.yErr, cfg.camVfovDeg);
    if (cfg.cameraFollowsTilt) return tiltAtCapture + imagePitch;
    return fixedPitchCenter() + cfg.fixedCameraPitchSign * imagePitch;
  }
  float fixedPitchCenter() const {
    return cfg.fixedCameraPitchCalibrated ? cfg.fixedCameraCenterTiltDeg : cfg.tiltHomeDeg;
  }
  float boundedFixedPitch(float pitch) const {
    if (!cfg.fixedCameraPitchCalibrated) {
      pitch = clampf(pitch, fixedPitchCenter() - cfg.fixedCameraPreviewDeg,
                            fixedPitchCenter() + cfg.fixedCameraPreviewDeg);
    }
    return clampf(pitch, cfg.tiltMinDeg, cfg.tiltMaxDeg);
  }
  bool holdFixedTarget(uint32_t now) {
    // Giữ tọa độ đã nhận, tuyệt đối không tạo thêm phiếu camera hoặc khung ngắm mới.
    if (cfg.cameraFollowsTilt || !fixedTargetValid_ || since(now, tFixedTarget_) > cfg.fixedCameraTargetHoldMs) return false;
    panT_ = fixedTargetPan_;
    tiltT_ = fixedTargetTilt_;
    return true;
  }
  float camBearing() const { return pan_ + imageAngle(cam_.xErr, cfg.camHfovDeg); }
  float bodyAlignTolerance() const {
    return panHigh()-panLow() < 1.f ? fminf(cfg.alignTolDeg, imageAngle(cfg.aimTol,cfg.camHfovDeg)) : cfg.alignTolDeg;
  }
  bool beforePivotLimit() const {
    // Căn chính xác hơn khi còn đủ chỗ xoay. Xe bốn bánh dễ lệch thêm lúc tới gần.
    return cfg.monitorWheelClearance && panHigh() - panLow() < 1.f &&
        sonarOk_ && echoFire_ && sonar_.cm <= cfg.approachSlowCm &&
        sonar_.cm > cfg.pivotMinCm + cfg.clearanceResumeMarginCm;
  }
  float approachAlignTolerance() const { return 0.6f * bodyAlignTolerance(); }

  void evaluate(uint32_t now) {
    flameVote_ = haveFlame_ && flame_.valid && since(now, tFlame_) <= cfg.flameStaleMs && flameOn_;
    smokeKnown_ = haveSmoke_ && smoke_.valid && smoke_.ready && since(now, tSmoke_) <= cfg.smokeStaleMs;
    smokeVote_ = smokeKnown_ && (int32_t)smoke_.raw - smoke_.baseline >= cfg.smokeDelta;
    smokeDense_ = smokeKnown_ && (int32_t)smoke_.raw - smoke_.baseline >= cfg.smokeDenseDelta;
    camUsable_ = haveCam_ && camAge(now) <= cfg.camTtlMs && cam_.imageOk &&
                 (!hasBlind_ || frameAfter(blindUntil_)) && !pump_;
    camPos_ = camUsable_ && cam_.fire;
    if (!camPos_) { aimed_ = false; aimFrames_ = 0; }
    camNeg_ = camUsable_ && !cam_.fire;
    // Phủ quyết được "chốt" để không bật/tắt liên tục khi servo quét; tự bỏ khi
    // camera thấy lửa, mất ảnh hợp lệ, hoặc cảm biến lửa không còn chỉ phía trước.
    if (camNeg_ && camServoStable() && flameVote_ && sector_ == 1 && absf(pan_) <= cfg.vetoPanTolDeg) vetoLatch_ = true;
    if (!camUsable_ || camPos_ || !flameVote_ || sector_ != 1) vetoLatch_ = false;
    veto_ = vetoLatch_;
    votes_ = (uint8_t)(flameVote_ + smokeVote_ + camPos_);
    const bool ev2 = votes_ >= cfg.votesNeeded && !veto_;
    if (ev2) { tEvidence2_ = now; haveEvidence2_ = true; }
    // V5.23: giữ "đủ bằng chứng" thêm evidenceHoldMs khi còn ít nhất 1 phiếu (không bao giờ vượt qua phủ quyết).
    evidence2_ = ev2 || (cfg.evidenceHoldMs && haveEvidence2_ && votes_ >= 1 && !veto_ &&
                         since(now, tEvidence2_) <= cfg.evidenceHoldMs);
    // Chỉ có khói: không cảm biến lửa, không camera thấy lửa. Đồng hồ bắt đầu khi tình trạng này bắt đầu.
    const bool chiKhoi = smokeVote_ && !flameVote_ && !camPos_;
    if (chiKhoi && !smokeOnly_) tSmokeOnly_ = now;
    smokeOnly_ = chiKhoi;
    if (evidence2_ || !smokeVote_) smokeNoFire_ = false;
    if (votes_) tLastEvidence_ = now;
    sonarOk_ = haveSonar_ && sonar_.valid && since(now, tSonar_) <= cfg.sonarStaleMs &&
               finitef(sonar_.cm) && sonar_.cm >= cfg.sonarMinCm;
    if (sonarOk_) { sonarSeen_ = true; tSonarValid_ = tSonar_; waitingForSonar_ = false; }
    // Tiếng dội phía trước có phải LỬA không: lửa trong tầm phun ngay trước mặt thì cảm biến lửa GIỮA phải thấy.
    // Trong tầm phun gần của xe, cảm biến giữa phải còn trả số đo để phân biệt lửa với vật chắn.
    const bool flameFresh = haveFlame_ && flame_.valid && since(now, tFlame_) <= cfg.flameStaleMs;
    uint16_t nearAdc = flame_.adc[1];
    if (cfg.fireNearHoldMs && nearBucketInit_ && since(now, tNearBucket_) < cfg.fireNearHoldMs) {
      if (nearMinCur_ < nearAdc) nearAdc = nearMinCur_;
      if (nearMinPrev_ < nearAdc) nearAdc = nearMinPrev_;
    }
    const bool farEcho = cfg.nearIrMaxCm > 0 && sonarOk_ && sonar_.cm > cfg.nearIrMaxCm;
    const uint16_t nearThr = farEcho && cfg.flameOnAdc > cfg.fireNearAdc ? cfg.flameOnAdc : cfg.fireNearAdc;
    flameNear_ = flameFresh && nearAdc <= nearThr;
    const bool requireNearIr = cfg.nearBackoff && sonarOk_ && sonar_.cm <= cfg.sprayMaxCm;
    echoFire_ = !cfg.obstacleCheck || flameNear_ || (!flameFresh && !requireNearIr);
    inRange_ = sonarOk_ && sonar_.cm <= sprayUpperRange() && echoFire_;
    pathBlocked_ = sonarOk_ && sonar_.cm <= cfg.blockCm && !echoFire_;
    float cp, ct, cb;
    if (camPos_ && poseAtCapture(cp, ct)) {
      cb = cp + imageAngle(cam_.xErr, cfg.camHfovDeg);
      bearingValid_ = true; bearing_ = cb;
      checkTurnDirection(now, cb);
      // Thân xe đang xoay thì góc so với thân chưa ổn định: không ghi nhớ.
      if (!burst_ && frameAfter(burstEnd_ + cfg.bodySettleMs) && frameAfter(tModeChange_)) {
        seenValid_ = true; seenPan_ = cb; seenTilt_ = targetPitch(ct); tSeen_ = now;
        if (!lastCapValid_ || cam_.seq != lastCapSeq_) {
          const uint32_t tc = tCam_ - cam_.frameAgeMs, dtc = tc - lastCapT_;
          if (lastCapValid_ && dtc >= 60 && dtc <= 1000) {
            const float v = (cb - lastCapB_) * 1000.f / dtc;
            // Nhảy quá nhanh = bộ nhận diện đổi sang đám lửa khác / nhiễu: bỏ, làm lại từ đầu.
            // Chỉ dùng khi hai lần đo liên tiếp khớp nhau (tgtVN_ >= 2).
            if (absf(v) > cfg.trackMaxDegPerS || (tgtVN_ && absf(v - tgtV_) > 8.f)) { tgtVN_ = 0; tgtVValid_ = false; }
            else { tgtV_ = tgtVN_ ? 0.5f * tgtV_ + 0.5f * v : v; if (tgtVN_ < 255) ++tgtVN_; tgtVValid_ = tgtVN_ >= 2; }
          }
          lastCapB_ = cb; lastCapT_ = tc; lastCapSeq_ = cam_.seq; lastCapValid_ = true;
        }
      } else { tgtVValid_ = false; lastCapValid_ = false; tgtVN_ = 0; }  // thân đang/vừa xoay: góc so với thân nhảy
    }
    else if (flameDir()) { bearingValid_ = true; bearing_ = sectorAngle(sector_); }
    else bearingValid_ = false;
    checkTurnLost(now);
    // Camera thấy lửa trong lúc servo đang quét: vẫn ghi nhớ gần đúng để mất dấu thì quay lại đúng chỗ
    // (cũ/bản trước: quét tiếp đi nơi khác, B05 lửa ở mép khung bị bỏ qua 3 lần).
    if (camPos_ && !burst_ && frameAfter(burstEnd_ + cfg.bodySettleMs) && frameAfter(tModeChange_) &&
        !poseAtCapture(cp, ct) && poseNear(cp, ct)) {
      seenValid_ = true; seenPan_ = cp + imageAngle(cam_.xErr, cfg.camHfovDeg);
      seenTilt_ = targetPitch(ct); tSeen_ = now;
    }
    // Mất dấu (không tính lúc phun/nghỉ: camera bị nước che, lửa vẫn trôi như cũ) thì bỏ tốc độ cũ.
    if (!camPos_ && since(now, tSeen_) > 600 && state_ != ST_SPRAY && state_ != ST_REST) { tgtVValid_ = false; lastCapValid_ = false; tgtVN_ = 0; }
  }
  // V5.29: ảnh chụp khi thân đã đứng yên (hết lệnh bánh + bodySettleMs) so với ảnh ổn định trước nhịp xoay. Xoay tại chỗ
  // chiều d (d = +1: trái tiến, phải lùi = quay phải) làm góc vật đứng yên giảm d * góc xoay. Góc lửa lại đổi CÙNG chiều
  // d -> bánh quay ngược lệnh. Tiến/lùi xen giữa (thị sai), đổi chiều giữa chừng, ảnh tham chiếu cũ quá 4 s: không so.
  void checkTurnDirection(uint32_t now, float cb) {
    if (!cfg.wrongTurnLimit || mode_ != MODE_AUTO || estop_) { wtRefValid_ = false; return; }
    if (!turnSettled()) return;
    wtLostN_ = 0;
    if (wtRefValid_ && wtPivMs_ > 0 && !wtPivMixed_ && !wtFwd_ && since(now, tWtRef_) <= 4000) {
      const float moved = (cb - wtRefB_) * wtPivDir_;          // > 0: trôi cùng chiều lệnh xoay
      const float expect = turnRate_ * wtPivMs_;
      // Xe thật quay chậm hơn số đoán (video 06/12: 5..11° mỗi nhịp) nên chỉ đòi 1/4 góc dự kiến.
      if (moved >= fmaxf(cfg.wrongTurnMinDeg, 0.25f * expect)) wrongTurnStrike(now, true);
      else if (moved <= -fmaxf(1.f, 0.25f * expect)) resetWrongTurns();   // đã thấy xoay đúng chiều
    }
    wtRefB_ = cb; wtRefValid_ = true; tWtRef_ = now;
    wtPivMs_ = 0; wtPivDir_ = 0; wtPivMixed_ = false; wtFwd_ = false;
  }
  bool turnSettled() const {
    return out_.left == 0 && out_.right == 0 && frameAfter(tDriveStop_ + cfg.bodySettleMs) && frameAfter(tModeChange_);
  }
  // Dừng khi ĐO được góc lửa trôi ngược wrongTurnLimit lần, hoặc đo được (limit - 1) lần mà nhịp xoay NGAY SAU lần đo
  // đó làm mất lửa (bánh ngược thật: nhịp đầu lửa trôi xa thêm, nhịp sau ra khỏi khung). "Mất lửa sau nhịp xoay" một mình
  // có thể chỉ là lửa lụi / bộ nhận diện chớp: mô phỏng lửa lụi 1,2 s sau mỗi nhịp đếm được tới 46 lần như vậy.
  void resetWrongTurns() { wrongTurns_ = wrongMeasured_ = 0; wtLastMeasured_ = wtLostAfter_ = false; }
  void wrongTurnStrike(uint32_t now, bool measured) {
    if (wrongTurns_ && since(now, tWrongTurn_) > cfg.wrongTurnWindowMs) resetWrongTurns();
    ++wrongTurns_; tWrongTurn_ = now;
    if (measured) ++wrongMeasured_;
    else if (wtLastMeasured_) wtLostAfter_ = true;
    wtLastMeasured_ = measured;
    if (wrongMeasured_ >= cfg.wrongTurnLimit || (wrongMeasured_ && wtLostAfter_ && wrongMeasured_ + 1u >= cfg.wrongTurnLimit))
      turnFault_ = true;
  }
  // Xoay VỀ PHÍA lửa (chiều nhịp = bên của góc lửa trước nhịp) mà sau đó 5 ảnh ổn định liền không còn lửa, cảm biến
  // lửa cũng không thấy nó ở bên kia (xoay lố) -> lửa đã bị đẩy ra ngoài khung: tính một lần xoay ngược.
  void checkTurnLost(uint32_t now) {
    if (!cfg.wrongTurnLimit || mode_ != MODE_AUTO || estop_ || camPos_ || !camUsable_ || !wtRefValid_) return;
    if (!wtPivMs_ || wtPivMixed_ || wtFwd_ || since(now, tWtRef_) > 6000) return;
    if (absf(wtRefB_) < 2.f || (wtRefB_ > 0 ? 1 : -1) != wtPivDir_ || !turnSettled()) return;
    if (cam_.seq == wtLostSeq_) return;
    wtLostSeq_ = cam_.seq;
    const int8_t otherSide = wtPivDir_ > 0 ? 0 : 2;
    if (++wtLostN_ >= 5 && !(flameDir() && (sector_ == otherSide || sector_ == 1))) {
      wrongTurnStrike(now, false); wtRefValid_ = false; wtLostN_ = 0;
    }
  }
  // Độ dịch đón trước (độ) cho mục tiêu đang trôi, tính tới lúc dự kiến chụp ảnh kiểm tra tiếp theo.
  float trackLead() const {
    if (!tgtVValid_ || absf(tgtV_) < cfg.trackMinDegPerS) return 0;
    const uint32_t tc = tCam_ - cam_.frameAgeMs;
    return clampf(tgtV_ * (since(lastStep_, tc) + cfg.aimLeadMs) / 1000.f, -cfg.aimMaxLeadDeg, cfg.aimMaxLeadDeg);
  }

  float panLow() const { return fmaxf(-cfg.panLimitDeg, cfg.panMinDeg); }
  float panHigh() const { return fminf(cfg.panLimitDeg, cfg.panMaxDeg); }
  void slewServos(uint32_t now, uint32_t dt) {
    panT_ = clampf(panT_, panLow(), panHigh());
    tiltT_ = clampf(tiltT_, cfg.tiltMinDeg, cfg.tiltMaxDeg);
    const float maxStep = cfg.servoRateDegPerS * dt / 1000.f;
    bool moved = false;
    float* cur[2] = {&pan_, &tilt_}; const float tgt[2] = {panT_, tiltT_};
    for (int i = 0; i < 2; ++i) {
      const float d = tgt[i] - *cur[i];
      if (absf(d) < 0.01f) continue;
      *cur[i] += clampf(d, -maxStep, maxStep); moved = true;
    }
    if (moved) servoStableSince_ = now + cfg.servoSettleMs;
  }

  // ------------------------------------------------------------ lái tay
  void runManual(uint32_t now, uint32_t dt, bool budgetOk, int16_t& L, int16_t& R, bool& P) {
    if (state_ != ST_MANUAL) enter(ST_MANUAL, R_MODE_MANUAL, now);
    const bool fresh = haveMan_ && since(now, tMan_) <= cfg.manualTimeoutMs;
    if (!fresh && manualArmed_) { manualArmed_ = false; reason_ = R_MANUAL_TIMEOUT; }
    if (!fresh || !manualArmed_) { block_ |= B_MANUAL_LINK; manPumpActive_ = false; return; }
    L = clamp16(man_.left, -255, 255); R = clamp16(man_.right, -255, 255);
    const float k = cfg.manualServoRateDegPerS * dt / 1000.f / 100.f;
    panT_ = pan_ + man_.panRate * k; tiltT_ = tilt_ + man_.tiltRate * k;
    if (!man_.pump) { manualPumpLatch_ = false; manPumpActive_ = false; return; }
    if (manualPumpLatch_ || !budgetOk) return;
    if (!manPumpActive_) { manPumpActive_ = true; tManPump_ = now; }
    if (cfg.manualPumpMaxMs && since(now, tManPump_) >= cfg.manualPumpMaxMs) {
      manualPumpLatch_ = true; manPumpActive_ = false; return;
    }
    P = true;
  }

  // ------------------------------------------------------------ tự động
  bool pauseForEvidence(uint32_t now) {
    if (!cfg.evidencePauseMs || (state_ != ST_ALIGN && state_ != ST_APPROACH && state_ != ST_AIM)) return false;
    if (!evidencePaused_) {
      if (evidence2_) return false;
      evidencePaused_ = true;
      tEvidencePause_ = now;
      if (burst_) burstEnd_ = now;
      burst_ = false;
      panT_ = pan_; tiltT_ = tilt_;
      resetAim();
    }
    const bool observedAfterStop = camPos_ && frameAfter(tEvidencePause_ + cfg.bodySettleMs);
    if (evidence2_ && (cfg.visualVerification ? observedAfterStop : !camPos_ || frameAfter(tEvidencePause_))) {
      evidencePaused_ = false;
      if (state_ == ST_APPROACH) {
        tApproach_ += since(now, tEvidencePause_);
        lastApproachStep_ = tProgress_ = now;
        if (sonarOk_) progressRef_ = sonar_.cm;
      }
      reason_ = state_ == ST_AIM ? R_IN_RANGE : R_ALIGNED;
      return false;
    }
    reason_ = R_RECHECK_EVIDENCE;
    if (since(now, tEvidencePause_) >= cfg.evidencePauseMs) {
      evidencePaused_ = false;
      enter(ST_SUSPECT, R_EVIDENCE_LOST, now);
    }
    return true;
  }

  float sprayUpperRange() const {
    return cfg.fixedCameraPitchCalibrated && cfg.fixedCameraRangeCm > 0
        ? fminf(cfg.sprayMaxCm, cfg.fixedCameraRangeCm + cfg.fixedCameraRangeToleranceCm) : cfg.sprayMaxCm;
  }

  bool sprayTooNear() const {
    return cfg.fixedCameraPitchCalibrated && cfg.fixedCameraRangeCm > 0 &&
        sonar_.cm < cfg.fixedCameraRangeCm - cfg.fixedCameraRangeToleranceCm;
  }
  // V5.24: cận dưới tầm phun = max(tầm phun dưới, mốc vòi - dung sai).
  float sprayLowerRange() const {
    float lo = fireStopCm(cfg);
    if (cfg.fixedCameraPitchCalibrated && cfg.fixedCameraRangeCm > 0)
      lo = fmaxf(lo, cfg.fixedCameraRangeCm - cfg.fixedCameraRangeToleranceCm);
    return lo;
  }
  bool nearerThanSpray() const {
    return sonarOk_ && (sprayTooNear() || (cfg.sprayMinCm > 0 && sonar_.cm < cfg.sprayMinCm));
  }
  bool fireInFront() const {
    float bearing;
    return evidence2_ && camPos_ && flameNear_ && !smokeDense_ &&
        camBearingAtCapture(bearing) && absf(bearing) <= bodyAlignTolerance();
  }
  bool freshMeasuredEcho(uint32_t now) const {
    return sonarOk_ && sonarMeasuredTime_ && since(now, tSonar_) <= cfg.noTargetFreshMs;
  }
  bool backoffReady(uint32_t now) const {
    return fireInFront() && freshMeasuredEcho(now) && sonarAfterStop(now) &&
        frameAfter(tDriveStop_ + cfg.bodySettleMs);
  }
  void startBackoff(uint32_t now) {
    burst_ = false; bkDriving_ = false; bkBursts_ = 0; bkStartCm_ = sonar_.cm;
    seenValid_ = fixedTargetValid_ = false;
    panT_ = pan_; resetAim();
    enter(ST_BACKOFF, R_TOO_NEAR, now);
  }
  // V5.28: lùi một mạch. Trước khi lùi (và mỗi lần dừng) vẫn đòi đủ điều kiện như V5.24 (lửa ngay trước mặt, echo
  // đo sau khi dừng, ảnh sau khi thân hết trôi); trong lúc lùi chỉ cần còn đủ bằng chứng và echo phía trước còn hạn.
  void runBackoffContinuous(uint32_t now, int16_t& L, int16_t& R) {
    const float goal = fminf(sprayUpperRange(), sprayLowerRange() + cfg.backoffMarginCm);
    if (bkDriving_) {
      if (sonarOk_ && sonar_.cm >= bkStartCm_ + cfg.backoffProgressCm) {
        bkStartCm_ = sonar_.cm; bkUntil_ = now + cfg.backoffStallMs;     // còn lùi ra được: gia hạn
      }
      if (!evidence2_ || !sonarOk_ || sonar_.cm >= goal || backoffUsedMs_ >= cfg.backoffMaxMs) {
        bkDriving_ = false; return;
      }
      if (atOrAfter(now, bkUntil_)) { bkDriving_ = false; bkBursts_ = 1; return; }   // kẹt: không ra thêm được
      L = R = (int16_t)-cfg.backoffPwm;
      return;
    }
    // Lùi thẳng không cần lửa đã nằm giữa ảnh (chỉ cần đủ bằng chứng + camera thấy lửa): lùi xong mới có chỗ xoay căn.
    if (!evidence2_ || !camPos_ || smokeDense_) { enter(ST_SUSPECT, R_EVIDENCE_LOST, now); return; }
    if (!freshMeasuredEcho(now) || !sonarAfterStop(now)) {
      block_ |= B_SONAR;
      if (since(now, tDriveStop_) >= cfg.sonarDeadMs) giveUp(now, B_SONAR);
      return;
    }
    if (!frameAfter(tDriveStop_ + cfg.bodySettleMs)) return;
    if (sonar_.cm >= goal) { resetAim(); enter(ST_AIM, R_IN_RANGE, now); return; }
    if (bkBursts_ || backoffUsedMs_ >= cfg.backoffMaxMs) { giveUp(now, B_MOUNT_RANGE); return; }
    bkStartCm_ = sonar_.cm; bkUntil_ = now + cfg.backoffStallMs; bkDriving_ = true;
    L = R = (int16_t)-cfg.backoffPwm;
  }
  void runBackoff(uint32_t now, int16_t& L, int16_t& R) {
    block_ |= B_MOUNT_RANGE;
    if (cfg.backoffContinuous) { runBackoffContinuous(now, L, R); return; }
    if (!fireInFront()) { bkDriving_ = false; enter(ST_SUSPECT, R_EVIDENCE_LOST, now); return; }
    const float goal = fminf(sprayUpperRange(), sprayLowerRange() + cfg.backoffMarginCm);
    if (bkDriving_) {
      if (atOrAfter(now, bkUntil_) || backoffUsedMs_ >= cfg.backoffMaxMs ||
          !freshMeasuredEcho(now) || sonar_.cm >= goal) { bkDriving_ = false; return; }
      L = R = (int16_t)-cfg.backoffPwm;
      return;
    }
    if (!freshMeasuredEcho(now) || !sonarAfterStop(now)) {
      block_ |= B_SONAR;
      if (since(now, tDriveStop_) >= cfg.sonarDeadMs) giveUp(now, B_SONAR);
      return;
    }
    if (!frameAfter(tDriveStop_ + cfg.bodySettleMs)) return;
    if (sonar_.cm >= goal) {
      resetAim(); enter(ST_AIM, R_IN_RANGE, now); return;
    }
    if (bkBursts_ >= 2) {
      if (sonar_.cm < bkStartCm_ + cfg.backoffProgressCm) { giveUp(now, B_MOUNT_RANGE); return; }
      bkStartCm_ = sonar_.cm; bkBursts_ = 0;
    }
    if (backoffUsedMs_ >= cfg.backoffMaxMs) { giveUp(now, B_MOUNT_RANGE); return; }
    uint32_t dur = cfg.backoffBurstMs;
    if (dur > cfg.backoffMaxMs - backoffUsedMs_) dur = cfg.backoffMaxMs - backoffUsedMs_;
    bkUntil_ = now + dur; bkDriving_ = true; ++bkBursts_;
    L = R = (int16_t)-cfg.backoffPwm;
  }

  // ------------------------------------------------------------ V5.28 tuần tra khi không có lửa
  bool patrolReady(uint32_t now, bool budgetOk) const {
    return cfg.patrolMode && budgetOk && !needOperator_ && camUsable_ && !votes_ && !smokeDense_ &&
        since(now, tLastEvidence_) >= cfg.patrolAfterMs && since(now, tState_) >= cfg.patrolAfterMs &&
        (!havePatrolEnd_ || since(now, tPatrolEnd_) >= cfg.patrolRestMs);
  }
  // Siêu âm đo "ngoài tầm" hai lần liền (phía trước trống xa) và còn mới.
  bool patrolNoTarget(uint32_t now) const {
    return sonarMeasuredTime_ && sonar_.noTargetPulse && noTargetCount_ >= 2 && since(now, tSonar_) <= cfg.noTargetFreshMs;
  }
  void startPatrol(uint32_t now) {
    burst_ = false; pBacks_ = 0; pNeedBack_ = false; pPicking_ = false;
    patrolPhase(PP_LOOK, now);
    if (!cfg.patrolSmart) pLegs_ = 0;
    // V5.29: bị ngắt vì nghi lửa (xác minh không có) chưa lâu: làm TIẾP — vòng nhìn đang dở xoay nốt phần còn lại,
    // đang tìm lối thì tìm tiếp, đang đi thì đi tiếp. Thân có thể đã xoay lúc xác minh: các góc chỉ là gần đúng.
    const bool resume = cfg.patrolSmart && cfg.patrolMode >= 2 && pInterrupted_ &&
                        since(now, tPatrolLeft_) <= cfg.patrolSpinFreshMs;
    pInterrupted_ = false;
    if (resume && (pSeek_ || (pFullSpin_ && pSpun_ < pGoal_))) {
      enter(ST_PATROL, pSeek_ ? R_PATROL_WALL : R_PATROL_SPIN, now);
      return;
    }
    pSeek_ = false;
    // Vừa nhìn quanh trọn vòng: tuần tiếp bằng đoạn đi.
    const bool fresh = resume || (cfg.patrolSmart && cfg.patrolMode >= 2 && haveFullSpin_ &&
                                  since(now, tFullSpin_) <= cfg.patrolSpinFreshMs);
    pSpun_ = 0; pGoal_ = fresh ? 0.f : cfg.patrolSpinDeg; pFullSpin_ = !fresh; pBestCm_ = 0;
    enter(ST_PATROL, fresh ? R_PATROL_DRIVE : R_PATROL_SPIN, now);
  }
  uint32_t nextRand(uint32_t now) { rng_ = rng_ * 1664525u + 1013904223u + now; return rng_ >> 8; }
  // Bắt đầu xoay tìm lối. V5.28: đổi bên ở mỗi bức tường mới (flip), đủ patrolTurnDeg là nhận hướng trống đầu tiên.
  // V5.29 (patrolSmart): bên xoay và góc tối thiểu ngẫu nhiên.
  void startSeek(uint32_t now, bool flip) {
    pSeek_ = true; pPicking_ = false; pFullSpin_ = false; pSeekFlipped_ = false; pSpun_ = 0; pGoal_ = cfg.patrolSeekMaxDeg;
    if (cfg.patrolSmart) {
      const uint32_t r = nextRand(now);
      pDir_ = (r & 1u) ? 1 : -1;
      pSeekMin_ = cfg.patrolTurnDeg + cfg.patrolTurnRandDeg * (float)((r >> 1) % 1001u) / 1000.f;
    } else {
      if (flip) pDir_ = (int8_t)-pDir_;
      pSeekMin_ = cfg.patrolTurnDeg;
    }
  }
  void patrolPhase(uint8_t p, uint32_t now) { pPhase_ = p; tPPhase_ = now; }
  void patrolTurnBurst(uint32_t now, int16_t& L, int16_t& R) {
    uint32_t dur = (uint32_t)(cfg.patrolStepDeg / turnRate_);
    if (dur < cfg.burstMinMs) dur = cfg.burstMinMs;
    if (dur > cfg.patrolBurstMaxMs) dur = cfg.patrolBurstMaxMs;
    pSpun_ += turnRate_ * dur;
    burst_ = true; burstDir_ = pDir_; burstUntil_ = pUntil_ = now + dur; lastBurstMs_ = dur; lastBurstDir_ = pDir_;
    patrolPhase(PP_TURN, now);
    commandPivot(pDir_, L, R);
  }
  void endPatrol(uint32_t now, State s, Reason r) {
    burst_ = false; havePatrolEnd_ = true; tPatrolEnd_ = now;
    enter(s, r, now);
  }
  void runPatrol(uint32_t now, int16_t& L, int16_t& R) {
    // Có dấu hiệu bất kỳ: dừng ngay, trả cho luồng xác minh / căn hướng thường.
    if (votes_) {
      burst_ = false; burstEnd_ = now;
      pInterrupted_ = true; tPatrolLeft_ = now;   // V5.29: nhớ chỗ đang tuần để làm tiếp nếu chỉ là nghi nhầm
      if (evidence2_) startAlign(now, R_EVIDENCE_2); else enter(ST_SUSPECT, R_EVIDENCE_1, now);
      return;
    }
    if (needOperator_ || smokeDense_) { endPatrol(now, ST_IDLE, R_NO_EVIDENCE); return; }
    if (!camUsable_) {           // không có ảnh thì đi tìm cũng vô ích: đứng yên
      block_ |= B_CAM_STALE;
      if (pPhase_ != PP_LOOK) { burst_ = false; burstEnd_ = now; patrolPhase(PP_LOOK, now); }
      if (since(now, tPPhase_) >= cfg.sonarDeadMs) endPatrol(now, ST_IDLE, R_NO_EVIDENCE);
      return;
    }
    const bool echo = freshMeasuredEcho(now);
    switch (pPhase_) {
      case PP_TURN:
        // Góc trước của thân quét gần tường khi xoay: quá gần thì dừng, lùi rồi mới xoay tiếp.
        if (echo && sonar_.cm < cfg.patrolPivotCm) {
          pNeedBack_ = true; burst_ = false; burstEnd_ = now; patrolPhase(PP_LOOK, now);
          // V5.29: đang xoay tìm lối mà mũi xe quét sát vật = đang xoay VÀO vật (bên ngẫu nhiên chọn trúng phía có vật):
          // đổi sang xoay chiều kia một lần, đếm góc lại từ đầu, thay vì xoay tiếp và lùi tới hết lượt.
          if (cfg.patrolSmart && pSeek_ && !pSeekFlipped_) { pSeekFlipped_ = true; pDir_ = (int8_t)-pDir_; pSpun_ = 0; }
          return;
        }
        if (!atOrAfter(now, pUntil_)) { commandPivot(pDir_, L, R); return; }
        burst_ = false; burstEnd_ = now; patrolPhase(PP_LOOK, now);
        return;
      case PP_BACK:
        // Lùi thẳng ngắn (không có cảm biến sau), hết patrolBackMs thì dừng nhìn lại.
        if (atOrAfter(now, pUntil_)) { patrolPhase(PP_LOOK, now); return; }
        L = R = (int16_t)-cfg.backoffPwm;
        return;
      case PP_DRIVE: {
        const bool wall = echo && sonar_.cm <= cfg.patrolWallCm;
        const bool clear = (sonarOk_ && since(now, tSonar_) <= cfg.noTargetFreshMs && sonar_.cm > cfg.patrolWallCm) ||
                           patrolNoTarget(now);
        if (sonarOk_ && sonar_.cm <= pRefCm_ - cfg.progressCm) { pRefCm_ = sonar_.cm; tPRef_ = now; }
        const bool stuck = sonarOk_ && since(now, tPRef_) >= cfg.noProgressMs;   // lệnh tiến mà tường không lại gần
        if (wall || stuck) {
          // Gặp tường: lùi một chút rồi xoay tìm hướng trống. V5.28 đổi bên ở mỗi bức tường mới; V5.29 bên ngẫu nhiên.
          pNeedBack_ = true; startSeek(now, true);
          reason_ = R_PATROL_WALL; patrolPhase(PP_LOOK, now); return;
        }
        if (!clear || atOrAfter(now, pUntil_)) {
          ++pLegs_;
          if (cfg.patrolSpinEveryLegs && pLegs_ % cfg.patrolSpinEveryLegs == 0) {
            pSpun_ = 0; pGoal_ = cfg.patrolSpinDeg; pFullSpin_ = true; pBestCm_ = 0;
          }
          patrolPhase(PP_LOOK, now); return;
        }
        L = R = cfg.patrolPwm;
        return;
      }
      default: break;   // PP_LOOK
    }
    // Đứng nhìn: thân hết trôi, thời gian nhìn, ảnh chụp sau khi dừng, số đo siêu âm sau khi dừng.
    if (since(now, tPPhase_) < cfg.bodySettleMs + cfg.patrolLookMs) return;
    if (!frameAfter(tPPhase_ + cfg.bodySettleMs)) { block_ |= B_CAM_STALE; return; }
    const bool noTarget = patrolNoTarget(now);
    if (!(echo && sonarAfterStop(now)) && !(noTarget && atOrAfter(tSonar_, tPPhase_ + cfg.bodySettleMs))) {
      block_ |= B_SONAR;
      if (since(now, tPPhase_) >= cfg.sonarDeadMs) endPatrol(now, ST_IDLE, R_SONAR_INVALID);
      return;
    }
    const bool roomToTurn = noTarget || sonar_.cm >= cfg.patrolPivotCm;
    const bool driveRoom = noTarget || (echo && sonar_.cm > cfg.patrolWallCm + cfg.clearanceResumeMarginCm);
    if (pNeedBack_ || !roomToTurn) {   // lùi một chút rồi nhìn lại
      reason_ = R_PATROL_WALL;
      if (pBacks_ >= cfg.patrolBackMax) { giveUp(now, B_PATH_BLOCKED); return; }
      ++pBacks_; pNeedBack_ = false;
      pUntil_ = now + cfg.patrolBackMs; patrolPhase(PP_BACK, now);
      L = R = (int16_t)-cfg.backoffPwm;
      return;
    }
    const float lookCm = noTarget ? 400.f : sonar_.cm;   // khoảng trống trước mặt ở hướng đang đứng
    if (pSeek_) {                      // xoay tìm hướng trống sau khi gặp tường
      reason_ = R_PATROL_WALL;
      // V5.29: ưu tiên hướng thoáng; quá nửa vòng sau góc tối thiểu mới nhận hướng chỉ vừa đủ chỗ đi.
      // Chỗ chật (đã phải lùi thêm vì mũi xe quét sát vật khi xoay): xoay thêm để chọn hướng thoáng chỉ làm lùi tiếp
      // tới hết lượt rồi đứng chờ người -> nhận ngay hướng đi được đầu tiên sau patrolTurnDeg như V5.28.
      const bool good = noTarget || sonar_.cm >= cfg.patrolGoodCm;
      const bool tight = pBacks_ >= 2;
      const bool done = cfg.patrolSmart && !tight
                            ? pSpun_ >= pSeekMin_ && (good || (driveRoom && pSpun_ >= pSeekMin_ + 180.f))
                            : pSpun_ >= cfg.patrolTurnDeg && driveRoom;
      if (done) pSeek_ = false;
      else if (pSpun_ >= pGoal_) {
        if (cfg.patrolSmart && driveRoom) pSeek_ = false;
        else { giveUp(now, B_PATH_BLOCKED); return; }   // quay hết vòng vẫn không có lối
      }
      else { patrolTurnBurst(now, L, R); return; }
    } else if (pSpun_ < pGoal_) {      // xoay nhìn quanh
      reason_ = R_PATROL_SPIN;
      if (cfg.patrolSmart) pBestCm_ = fmaxf(pBestCm_, lookCm);
      patrolTurnBurst(now, L, R);
      return;
    } else if (cfg.patrolSmart && pFullSpin_ && cfg.patrolMode >= 2) {
      // V5.29: hết vòng nhìn quanh: xoay tiếp cùng chiều tới hướng thoáng (>= patrolPickRatio * thoáng nhất đã đo).
      if (!pPicking_) {
        pBestCm_ = fmaxf(pBestCm_, lookCm);
        haveFullSpin_ = true; tFullSpin_ = now; pPicking_ = true; pPickSpun_ = pSpun_;
      }
      const float want = fmaxf(cfg.patrolWallCm + cfg.clearanceResumeMarginCm, cfg.patrolPickRatio * pBestCm_);
      if (!(noTarget || sonar_.cm >= want) && pSpun_ - pPickSpun_ < cfg.patrolSpinDeg) {
        reason_ = R_PATROL_SPIN;
        patrolTurnBurst(now, L, R);
        return;
      }
      pPicking_ = false; pFullSpin_ = false;
    }
    if (cfg.patrolMode < 2) { endPatrol(now, ST_IDLE, R_NO_EVIDENCE); return; }   // chỉ xoay nhìn: nghỉ rồi xoay lại
    // Đi một đoạn: phía trước phải trống quá patrolWallCm (đo được) hoặc "ngoài tầm" liền nhau.
    if (!driveRoom) { startSeek(now, false); return; }
    pBacks_ = 0;
    pRefCm_ = echo ? sonar_.cm : 1e6f; tPRef_ = now;
    pUntil_ = now + (cfg.patrolSmart && lookCm >= cfg.patrolLongCm ? cfg.patrolLegLongMs : cfg.patrolLegMs);
    reason_ = R_PATROL_DRIVE;
    patrolPhase(PP_DRIVE, now);
    L = R = cfg.patrolPwm;
  }

  void runAuto(uint32_t now, bool budgetOk, int16_t& L, int16_t& R, bool& P) {
    // V5.29: ảnh cho thấy bánh quay ngược lệnh: không xoay, không tiến, không phun nữa; người kiểm tra dây / hw_config.
    if (turnFault_) {
      turnFault_ = false; resetWrongTurns(); wtRefValid_ = false;
      resetDetour(); giveUp(now, B_TURN_REVERSED); return;
    }
    if (!evidence2_) block_ |= veto_ ? B_CAM_VETO : B_VOTES;
    if (state_ == ST_APPROACH && reason_ == R_CHECK_TARGET) {
      checkTargetApproach(now, L, R);
      return;
    }
    if (cfg.targetStepMs && targetSteps_ < maxTargetSteps && canCheckTarget() &&
        freshMeasuredEcho(now) && sonar_.cm > targetStopCm() && sonar_.cm <= cfg.pivotMinCm &&
        pathBlocked_ && forwardTarget(now)) {
      burst_ = false; evidencePaused_ = false; steerI_ = 0;
      needOperator_ = false; operatorBlock_ = 0;
      enter(ST_APPROACH, R_CHECK_TARGET, now);
      waitForTargetSamples(now);
      return;
    }
    if (pauseForEvidence(now)) return;
    switch (state_) {
      case ST_IDLE:
        panT_ = 0; tiltT_ = cfg.tiltHomeDeg;
        waitingForSonar_ = false;
        // Sau lỗi echo, chỉ đánh giá lại khi số đo vật lý đã ổn định và có ảnh lửa mới.
        if (needOperator_) { reason_ = R_NEED_OPERATOR; recoverSonar(now); break; }
        if (!votes_) {
          backoffUsedMs_ = 0;
          if (since(now, tLastEvidence_) >= cfg.suspectIdleMs) targetSteps_ = 0;
        }
        if (votes_ >= 1) enter(ST_SUSPECT, R_EVIDENCE_1, now);
        else if (patrolReady(now, budgetOk)) startPatrol(now);
        else if (cfg.visualVerification && camUsable_ && panHigh() - panLow() >= 1.f) {
          scan(now);
          reason_ = R_OBSERVE_PAN;
        } else if (reason_ == R_OBSERVE_PAN) reason_ = R_NO_EVIDENCE;
        break;

      case ST_SUSPECT:
        if (evidence2_) { startAlign(now, R_EVIDENCE_2); break; }
        if (!votes_ && since(now, tLastEvidence_) >= cfg.suspectIdleMs) {
          resetDetour(); enter(ST_IDLE, R_NO_EVIDENCE, now); break;
        }
        // Chỉ dùng servo để nhìn, không lăn bánh TỚI khi mới có 1 phương thức.
        if ((cfg.visualVerification || cfg.guardedNavigation) && verifyVisual(now, L, R)) break;
        if (camPos_) aimStep();
        else if (!holdFixedTarget(now)) scan(now);
        if (smokeOnly_ && smokeDense_) { reason_ = R_DENSE_SMOKE; break; }   // khói dày: không xoay tìm, chờ người
        // Chỉ có khói đủ lâu mà camera quét (±pan) chưa thấy lửa: xoay thân tại chỗ để nhìn phía sau.
        if (cfg.smokeScan && smokeOnly_ && !needOperator_ && since(now, tSmokeOnly_) >= cfg.smokeScanAfterMs &&
            since(now, tState_) >= cfg.smokeScanAfterMs &&
            (!haveSearchEnd_ || since(now, tSearchEnd_) >= cfg.smokeScanCooldownMs)) startSearch(now);
        break;

      case ST_SEARCH:
        runSearch(now, L, R);
        break;

      case ST_ALIGN: {
        // "Cổ trước, thân sau": camera (trên pan) nhìn thẳng vào lửa, thân xoay
        // từng nhịp ngắn về phía đó, dừng, chờ ảnh mới rồi mới xoay tiếp.
        block_ |= B_NOT_ALIGNED;
        if (!evidence2_) { burst_ = false; enter(ST_SUSPECT, R_EVIDENCE_LOST, now); break; }
        if (sonarWaitExpired(now)) { giveUp(now, B_SONAR); break; }
        if (burst_) {
          if (atOrAfter(now, burstUntil_)) { burst_ = false; burstEnd_ = now; }
          else { if (!cfg.guardedNavigation || pivotClear()) commandPivot(burstDir_, L, R); else giveUp(now); break; }
        }
        // Chỉ tin ảnh chụp SAU khi thân xe đã dừng hẳn (tắt bánh + bodySettleMs) và chụp lúc
        // servo đứng yên; góc tính theo servo LÚC CHỤP nên không cần đợi servo yên lần nữa.
        // Vào ALIGN từ SUSPECT (bánh vốn đứng yên) dùng được ngay ảnh đang có.
        float camB = 0;
        const uint32_t bodyRef = atOrAfter(tDriveStop_ + cfg.bodySettleMs, tModeChange_) ? tDriveStop_ + cfg.bodySettleMs : tModeChange_;
        const bool camFresh = camPos_ && frameAfter(bodyRef) && camBearingAtCapture(camB);
        const bool flameFresh = flameDir() && atOrAfter(tFlame_, burstEnd_ + cfg.flameSettleMs) &&
                                atOrAfter(now, servoStableSince_);
        const uint32_t waited = since(now, burstEnd_);
        float b; bool fromCam;
        if (camFresh) { b = camB; fromCam = true; aimStep(); }
        else if (flameFresh && (!camPos_ || waited >= cfg.camWaitAfterBurstMs)) { b = sectorAngle(sector_); fromCam = false; }
        else if (waited >= cfg.lookTimeoutMs && flameDir()) { b = sectorAngle(sector_); fromCam = false; }
        else if (waited >= cfg.lookTimeoutMs) { enter(ST_SUSPECT, R_EVIDENCE_LOST, now); break; }  // không rõ hướng: quét lại
        else {  // đứng yên chờ ảnh / mẫu mới
          // Camera không thấy gì: không đứng đơ nhìn chỗ trống (cũ: B35 kẹt ALIGN<->SUSPECT 10+ s với pan cố định).
          // scan() nhìn lại chỗ vừa thấy trước, rồi mới quét; gọi liên tục nên không reset khi ALIGN<->SUSPECT.
          // Có hướng từ cảm biến lửa thì nhìn yên về hướng đó (để camera kịp xác nhận / phủ quyết).
          if (!camPos_) { if (flameDir()) panT_ = clampf(sectorAngle(sector_), panLow(), panHigh()); else scan(now); }
          break;
        }
        const bool pivotMadeLittleProgress = fromCam && havePrevB_ && lastBurstMs_ &&
            b * prevB_ > 0 && absf(b - prevB_) <= 2.f;
        if (fromCam) {
          // Tự ước lượng tốc độ xoay thật (không có encoder): so hướng trước/sau nhịp.
          if (havePrevB_ && lastBurstMs_) {
            const float turned = (prevB_ - b) * lastBurstDir_;
            if (turned > 1.f) turnRate_ = clampf(0.5f * turnRate_ + 0.5f * turned / lastBurstMs_, 0.02f, 0.5f);
          }
          prevB_ = b; havePrevB_ = true;
        } else havePrevB_ = false;
        // A short pivot can stall on rubber tires. After a settled image confirms
        // nearly the same small error, use the approach controller to steer.
        const bool irAgrees = flameVote_ && flame_.adc[1] <= cfg.flameOnAdc &&
            (sector_ == 1 || sector_ == (b < 0 ? 0 : 2));
        const bool canSteer = cfg.curveEntryMaxCm > 0 && pivotMadeLittleProgress && irAgrees && !smokeDense_ && detourCost_ == 0 &&
            panHigh() - panLow() < 1.f && sonarOk_ && farEchoes_ >= 3 &&
            sonarAfterStop(now) && since(now, tSonar_) <= cfg.noTargetFreshMs &&
            absf(b) <= cfg.realignTolDeg;
        const float tolerance = beforePivotLimit() ? approachAlignTolerance() : bodyAlignTolerance();
        const bool ok = canSteer || (fromCam ? absf(b) <= tolerance : sector_ == 1);
        if (!ok && resumeNearApproach(now)) break;
        if (ok) {
          if (!fromCam) panT_ = clampf(sectorAngle(sector_),panLow(),panHigh());
          startApproach(now); break;
        }
        if (cfg.guardedNavigation && (!sonarAfterStop(now) || !pivotClear())) {
          if (waited >= cfg.lookTimeoutMs) giveUp(now);
          break;
        }
        uint32_t dur = (uint32_t)(absf(b) * 0.8f / turnRate_);
        if (!fromCam) dur = cfg.burstFlameMs;
        if (dur < cfg.burstMinMs) dur = cfg.burstMinMs;
        if (dur > cfg.burstMaxMs) dur = cfg.burstMaxMs;
        burstDir_ = b > 0 ? 1 : -1;
        // Giữ ánh nhìn (như mắt bù khi quay đầu): thân sắp xoay khoảng turnRate_*dur về phía mục tiêu,
        // nên đế camera đặt sẵn tới hướng mục tiêu SAU nhịp xoay, không phải hướng hiện tại
        // (cũ: đặt pan = b rồi thân xoay thêm -> camera vọt qua lửa, mất dấu, quét lại).
        const float turn = burstDir_ * turnRate_ * dur;
        panT_ = clampf(b - turn, panLow(), panHigh());
        if (seenValid_) seenPan_ -= turn;
        burst_ = true; burstUntil_ = now + dur;
        lastBurstMs_ = dur; lastBurstDir_ = burstDir_;
        commandPivot(burstDir_, L, R);
        break;
      }

      case ST_APPROACH: {
        if (!evidence2_) { enter(ST_SUSPECT, R_EVIDENCE_LOST, now); break; }
        const uint32_t dtA = since(now, lastApproachStep_); lastApproachStep_ = now;
        if (!rangeReady(now)) {
          tProgress_ = now;  // đứng yên vì thiếu siêu âm không tính là kẹt
          break;
        }
        if (reason_ == R_SONAR_INVALID) reason_ = R_ALIGNED;
        if (since(now, tApproach_) >= cfg.approachMaxMs) { enter(ST_SUSPECT, R_APPROACH_TIMEOUT, now); break; }
        // Tiếng dội gần mà cảm biến lửa giữa không thấy lửa: vật chắn, không phải lửa -> đi vòng (không phun vào vật).
        if (pathBlocked_) { startDetour(now, R_PATH_BLOCKED); break; }
        if (inRange_) { enter(ST_AIM, R_IN_RANGE, now); resetAim(); break; }
        block_ |= B_OUT_OF_RANGE;
        // Kẹt: lệnh tiến nhưng khoảng cách không giảm (thường là chạm vật ở bên hông, ngoài búp siêu âm).
        if (sonar_.cm <= progressRef_ - cfg.progressCm) { progressRef_ = sonar_.cm; tProgress_ = now; }
        if (since(now, tProgress_) >= cfg.noProgressMs) { startDetour(now, R_NO_PROGRESS); break; }
        // At short range the same lateral error moves faster across the image. Reduce speed and
        // use the current bearing instead of steering accumulated during the long approach.
        const bool finalApproach = cfg.nearBackoff && echoFire_ && sonar_.cm <= cfg.pivotMinCm;
        if (finalApproach) steerI_ = 0;
        float trim = 0;
        // Chỉ dùng ảnh chụp SAU lần xoay thân cuối cùng (ảnh cũ mang hướng trước khi xoay).
        float b = 0;
        if (camPos_ && frameAfter(burstEnd_) && camBearingAtCapture(b)) {
          if (absf(b) > cfg.realignTolDeg ||
              (beforePivotLimit() && absf(b) > approachAlignTolerance())) {
            startAlign(now, R_MISALIGNED); break;
          }
          if (!aimStep() && !(cfg.nearTargetApproach && panHigh() - panLow() < 1.f)) {
            startAlign(now, R_PAN_LIMIT); break;
          }
          if (!finalApproach)
            steerI_ = clampf(steerI_ + cfg.steerKi * b * dtA / 1000.f, -cfg.steerIMaxPwm, cfg.steerIMaxPwm);
          trim = clampf(b * cfg.steerPwmPerDeg, -cfg.steerMaxPwm, cfg.steerMaxPwm);
        } else if (flameVote_ && (sector_ == 0 || sector_ == 2)) { startAlign(now, R_MISALIGNED); break; }
        trim += steerI_;
        const int32_t base = finalApproach && cfg.wheelKickPwm > 0 && cfg.wheelKickPwm < cfg.slowPwm
            ? cfg.wheelKickPwm : (sonar_.cm <= cfg.approachSlowCm ? cfg.slowPwm : cfg.approachPwm);
        L = clamp16(base + (int32_t)trim, -255, 255); R = clamp16(base - (int32_t)trim, -255, 255);
        break;
      }

      case ST_AIM: {
        if (!evidence2_) { enter(ST_SUSPECT, R_EVIDENCE_LOST, now); break; }
        if (!rangeReady(now)) break;
        if (reason_ == R_SONAR_INVALID) reason_ = R_IN_RANGE;
        if (pathBlocked_) { startDetour(now, R_PATH_BLOCKED); break; }
        if (!inRange_) { startAlign(now, R_OUT_OF_RANGE); break; }
        // V5.24: gần hơn tầm phun dưới mà chính đám lửa ở ngay trước mặt: lùi ngắn rồi ngắm lại.
        if (cfg.nearBackoff && nearerThanSpray()) {
          block_ |= B_MOUNT_RANGE;
          if (backoffReady(now)) {
            if (backoffUsedMs_ >= cfg.backoffMaxMs) giveUp(now, B_MOUNT_RANGE);
            else startBackoff(now);
            break;
          }
        }
        if (cfg.nearBackoff && camPos_ && !frameAfter(tDriveStop_ + cfg.bodySettleMs)) {
          block_ |= B_NOT_SETTLED; break;
        }
        if (camPos_) { if (!aimStep()) { startAlign(now, R_PAN_LIMIT); break; } }
        else aimed_ = !cfg.requireCameraForSpray && atOrAfter(now, servoStableSince_);
        const bool settled = since(now, tDriveStop_) >= cfg.settleMs;
        if (!settled) block_ |= B_NOT_SETTLED;
        if (!aimed_) block_ |= B_NOT_AIMED;
        if (camPos_ && aimTiltLimited_) {
          block_ |= B_TILT_LIMIT; reason_ = R_TILT_LIMIT;
          // Không xoay thân liên tục để chữa một mục tiêu ngoài tầm ngắm dọc.
          break;
        }
        if (!cfg.cameraFollowsTilt && !cfg.fixedCameraPitchCalibrated && !cfg.fixedNozzle) { block_ |= B_CAMERA_MOUNT; break; }
        if (nearerThanSpray()) { block_ |= B_MOUNT_RANGE; break; }
        if (!cfg.permitAutoPump) { block_ |= B_AUTO_PUMP_OFF; break; }
        if (!budgetOk) break;
        if (settled && aimed_) {
          enter(ST_SPRAY, R_PULSE_START, now); sprayTilt_ = tilt_; sprayPan_ = pan_;
          spraySession_ = cam_.session; sprayLastSeen_ = now;
          sprayLastImage_ = camCaptureEarliest(); sprayLastRange_ = tSonar_;
          sprayFrameSeq_ = cam_.seq; sprayClearFrames_ = 0; sprayOffAim_ = false;
          sprayImageX_ = cam_.xErr; sprayImageY_ = cam_.yErr;
          // "Đã ở giữa" cho phép lệch ngang tới aimTol (~4°). Có số đo vừa xong thì phun vào đúng hướng đo được
          // (cộng phần lửa đã trôi), chỉnh tối đa bằng dung sai đó. Tilt giữ nguyên: vòi thấp hơn camera
          // (thị sai dọc) nên "tâm ảnh" chưa chắc là chỗ nước trúng; cần số lắp đặt thật trước khi sửa.
          if (seenValid_ && since(now, tSeen_) <= 500 && panHigh() - panLow() >= 1.f) {
            const float tol = imageAngle(cfg.aimTol, cfg.camHfovDeg);
            float want = seenPan_;
            if (tgtVValid_ && absf(tgtV_) >= cfg.trackMinDegPerS) want += tgtV_ * since(now, lastCapT_) / 1000.f;
            sprayPan_ = clampf(clampf(want, pan_ - tol, pan_ + tol), panLow(), panHigh());
            panT_ = sprayPan_;
          }
          P = true; break;
        }
        if (since(now, tState_) >= cfg.aimMaxMs) startAlign(now, R_AIM_TIMEOUT);
        break;
      }

      case ST_SPRAY: {
        const uint32_t t = since(now, tState_);
        if (!budgetOk) { enter(ST_REST, R_BUDGET_EMPTY, now); break; }
        if (!cfg.permitAutoPump) { block_ |= B_AUTO_PUMP_OFF; enter(ST_REST, R_PULSE_END, now); break; }
        // V5.29: phun có nước thì số đo XA hơn tầm phun được bỏ qua tối đa wetSprayRangeGraceMs (xem sprayFarGrace).
        const bool farGrace = cfg.sprayFarGrace && cfg.wetSpraySightTimeoutMs;
        if (cfg.sprayMinCm > 0 && sonarOk_ &&
            (nearerThanSpray() || (!farGrace && sonar_.cm > sprayUpperRange()))) {
          block_ |= nearerThanSpray() ? B_MOUNT_RANGE : B_OUT_OF_RANGE;
          enter(ST_REST, R_OUT_OF_RANGE, now); break;
        }
        if (cfg.wetSpraySightTimeoutMs) {
          if (cfg.continuousWetPump) { runContinuousSpray(now, P); break; }
          // Ảnh lúc phun chỉ xác nhận mục tiêu còn ở đầu vòi, không phát lệnh lái hay ngắm.
          if (!sonarOk_) { block_ |= B_SONAR; enter(ST_REST, R_SONAR_INVALID, now); break; }
          if (sonar_.cm <= sprayUpperRange() && !sprayTooNear()) sprayLastRange_ = tSonar_;
          if (sprayTooNear() || (sonar_.cm > sprayUpperRange() &&
                                 (!farGrace || since(now, sprayLastRange_) >= cfg.wetSprayRangeGraceMs))) {
            block_ |= B_OUT_OF_RANGE; enter(ST_REST, R_OUT_OF_RANGE, now); break;
          }
          const float aimMargin = cfg.aimTol * 2.f;
          if (cam_.session == spraySession_ && cam_.imageOk && cam_.fire &&
              camAge(now) <= cfg.camTtlMs && frameAfter(tState_) &&
              absf(cam_.xErr - sprayImageX_) <= aimMargin && absf(cam_.yErr - sprayImageY_) <= aimMargin &&
              atOrAfter(camCaptureEarliest(), sprayLastSeen_)) sprayLastSeen_ = camCaptureEarliest();
          if (cam_.session != spraySession_ || since(now, sprayLastSeen_) >= cfg.wetSpraySightTimeoutMs) {
            enter(ST_REST, R_SPRAY_TARGET_LOST, now); break;
          }
          tiltT_ = sprayTilt_; panT_ = sprayPan_;
          P = true;
          break;
        }
        if (t >= cfg.pulseMs) { tiltT_ = sprayTilt_; enter(ST_REST, R_PULSE_END, now); break; }
        const uint32_t ph = t % cfg.sweepPeriodMs;
        const float tri = ph < cfg.sweepPeriodMs / 2 ? (4.f * ph / cfg.sweepPeriodMs - 1.f)
                                                     : (3.f - 4.f * ph / cfg.sweepPeriodMs);
        tiltT_ = cfg.fixedNozzle ? sprayTilt_ : sprayTilt_ + cfg.sweepDeg * tri;
        // Camera mù khi phun: lửa đang trôi thì đế đi theo tốc độ đã ước lượng (không cần ảnh mới).
        if (tgtVValid_ && absf(tgtV_) >= cfg.trackMinDegPerS)
          panT_ = clampf(sprayPan_ + clampf(tgtV_ * t / 1000.f, -cfg.sprayFollowDeg, cfg.sprayFollowDeg), panLow(), panHigh());
        else panT_ = sprayPan_;
        P = true;
        break;
      }

      case ST_REST: {
        block_ |= B_RESTING;
        const uint32_t t = since(now, tState_);
        if (!budgetOk) { enter(ST_IDLE, R_BUDGET_EMPTY, now); break; }
        if (t >= cfg.restMinMs && evidence2_) {
          enter(ST_AIM, R_REST_DONE, now); resetAim(); break;
        }
        if (t >= cfg.restMaxMs) {
          // Vừa dập xong: khói còn bay một lúc — không xoay tìm ngay (chờ smokeScanCooldownMs).
          resetDetour(); haveSearchEnd_ = true; tSearchEnd_ = now; enter(ST_IDLE, R_EPISODE_DONE, now);
        }
        break;
      }

      case ST_DETOUR:
        if (cfg.monitorWheelClearance && !votes_) {
          burst_ = false; enter(ST_SUSPECT, R_EVIDENCE_LOST, now); break;
        }
        runDetour(now, L, R);
        break;

      case ST_WAIT_CLEARANCE:
        checkClearance(now);
        break;
      case ST_WATCH_CLEARANCE:
        watchWall(now);
        break;
      case ST_BACKOFF:
        runBackoff(now, L, R);
        break;
      case ST_PATROL:
        runPatrol(now, L, R);
        break;

      default:
        enter(ST_IDLE, R_MODE_AUTO, now);
        break;
    }
  }

  void runContinuousSpray(uint32_t now, bool& pump) {
    // Xe đã đứng yên trong tầm. Một echo mất hoặc một ảnh hụt lửa chưa kết thúc việc phun.
    if (sonarOk_ && (sprayTooNear() || sonar_.cm < fireStopCm(cfg))) {
      block_ |= B_MOUNT_RANGE; enter(ST_REST, R_OUT_OF_RANGE, now); return;
    }
    if (sonarOk_ && sonar_.cm <= sprayUpperRange()) sprayLastRange_ = tSonar_;
    if (since(now, sprayLastRange_) >= cfg.wetSprayRangeGraceMs) {
      block_ |= sonarOk_ ? B_OUT_OF_RANGE : B_SONAR;
      enter(ST_REST, sonarOk_ ? R_OUT_OF_RANGE : R_SONAR_INVALID, now); return;
    }
    if (cam_.session != spraySession_) { enter(ST_REST, R_SPRAY_CAMERA_LOST, now); return; }
    const bool newImage = cam_.seq != sprayFrameSeq_ && cam_.imageOk &&
        camAge(now) <= cfg.camTtlMs && frameAfter(tState_) &&
        atOrAfter(camCaptureEarliest(), sprayLastImage_);
    if (newImage) {
      const uint32_t captured = camCaptureEarliest();
      if (since(captured, sprayLastImage_) > cfg.camTtlMs) sprayClearFrames_ = 0;
      sprayFrameSeq_ = cam_.seq; sprayLastImage_ = captured;
      if (cam_.fire) {
        sprayClearFrames_ = 0;
        const float margin = cfg.aimTol * 2.f;
        const bool offAim = absf(cam_.xErr - sprayImageX_) > margin || absf(cam_.yErr - sprayImageY_) > margin;
        if (offAim && !sprayOffAim_) sprayOffAimSince_ = captured;
        sprayOffAim_ = offAim;
        if (offAim && since(captured, sprayOffAimSince_) >= cfg.lookTimeoutMs) {
          enter(ST_REST, R_MISALIGNED, now); return;
        }
      } else {
        sprayOffAim_ = false;
        if (!sprayClearFrames_) sprayClearSince_ = captured;
        if (sprayClearFrames_ < 255) ++sprayClearFrames_;
        if (sprayClearFrames_ >= 5 && since(captured, sprayClearSince_) >= cfg.wetSprayClearMs) {
          enter(ST_REST, R_FIRE_EXTINGUISHED, now); return;
        }
      }
    }
    if (since(now, sprayLastImage_) >= cfg.wetSpraySightTimeoutMs) {
      block_ |= B_CAM_STALE; enter(ST_REST, R_SPRAY_CAMERA_LOST, now); return;
    }
    tiltT_ = sprayTilt_; panT_ = sprayPan_;
    pump = true;
  }

  void startApproach(uint32_t now) {
    enter(ST_APPROACH, R_ALIGNED, now); tApproach_ = now;
    nearSamples_ = 0;
    lastApproachStep_ = now; tProgress_ = now; progressRef_ = sonarOk_ ? sonar_.cm : 1e6f;
  }

  // Below pivot clearance, weak centre IR and a centred image can justify a straight step.
  // The sonar still measures the nearest surface. An established detour keeps its own clearance rules.
  float targetStopCm() const { return fmaxf(cfg.detourLegStopCm, cfg.sprayMaxCm); }
  bool canCheckTarget() const {
    if (state_ == ST_IDLE) return needOperator_ && cfg.operatorAutoRecover && operatorBlock_ == B_PATH_BLOCKED;
    if (state_ == ST_DETOUR) return dPhase_ == DP_SETTLE && dTurned_ == 0.f && !dTriedOther_;
    return state_ == ST_ALIGN || state_ == ST_APPROACH || state_ == ST_WAIT_CLEARANCE || state_ == ST_WATCH_CLEARANCE;
  }
  bool forwardTarget(uint32_t now) const {
    float b;
    return panHigh() - panLow() < 1.f && camPos_ && camAge(now) <= cfg.visualHoldMs &&
        flameVote_ && flame_.adc[1] <= cfg.flameOnAdc && !smokeDense_ && evidence2_ &&
        camBearingAtCapture(b) && absf(b) <= cfg.realignTolDeg;
  }
  void waitForTargetSamples(uint32_t now) {
    targetMoving_ = false; targetRest_ = now; targetFrames_ = clearSamples_ = 0;
    targetSeq_ = cam_.seq; targetSession_ = cam_.session; lastClearSample_ = tSonar_;
  }
  void countStableEcho() {
    if (tSonar_ == lastClearSample_) return;
    const float low = fminf(recoveryMinCm_, sonar_.cm), high = fmaxf(recoveryMaxCm_, sonar_.cm);
    if (!clearSamples_ || since(tSonar_, lastClearSample_) > cfg.noTargetFreshMs ||
        high - low > cfg.sonarRecoverySpanCm) {
      firstClearSample_ = tSonar_; clearSamples_ = 0;
      recoveryMinCm_ = recoveryMaxCm_ = sonar_.cm;
    } else { recoveryMinCm_ = low; recoveryMaxCm_ = high; }
    lastClearSample_ = tSonar_;
    if (clearSamples_ < 3) ++clearSamples_;
  }
  void checkTargetApproach(uint32_t now, int16_t& L, int16_t& R) {
    block_ |= B_OUT_OF_RANGE;
    const bool echo = freshMeasuredEcho(now);
    const bool target = forwardTarget(now);
    if (targetMoving_) {
      if (!echo) {
        targetMoving_ = false;
        waitForClearance(now, targetStopCm() + cfg.clearanceResumeMarginCm, B_SONAR);
        return;
      }
      if (target && cam_.session == targetSession_ && !flameNear_ &&
          sonar_.cm > targetStopCm() && sonar_.cm <= cfg.pivotMinCm + cfg.clearanceResumeMarginCm &&
          absf(sonar_.cm - recoveryMinCm_) <= cfg.sonarRecoverySpanCm && !atOrAfter(now, targetStepEnd_)) {
        L = R = cfg.slowPwm;
      } else waitForTargetSamples(now);
      return;
    }
    if (!echo || (!flameNear_ && sonar_.cm <= targetStopCm())) {
      waitForClearance(now, targetStopCm() + cfg.clearanceResumeMarginCm, echo ? B_PATH_BLOCKED : B_SONAR);
      return;
    }
    if (sonar_.cm > cfg.pivotMinCm + cfg.clearanceResumeMarginCm) { startAlign(now, R_OUT_OF_RANGE); return; }
    if (targetSession_ != cam_.session) waitForTargetSamples(now);
    if (!target) {
      targetFrames_ = clearSamples_ = 0; targetSeq_ = cam_.seq; lastClearSample_ = tSonar_;
      if (since(now, targetRest_) >= cfg.lookTimeoutMs) enter(ST_SUSPECT, R_RECHECK_EVIDENCE, now);
      return;
    }
    if (since(now, targetRest_) >= cfg.sonarDeadMs) { giveUp(now, B_SONAR); return; }
    const uint32_t settled = targetRest_ + cfg.bodySettleMs;
    if (!atOrAfter(tSonar_, settled) || !frameAfter(settled)) return;
    countStableEcho();
    if (targetSeq_ != cam_.seq) {
      targetSeq_ = cam_.seq;
      if (targetFrames_ < cfg.visualFrames) ++targetFrames_;
    }
    if (targetFrames_ < cfg.visualFrames || clearSamples_ < 3 ||
        since(lastClearSample_, firstClearSample_) < cfg.bodySettleMs) return;
    if (flameNear_) { startApproach(now); return; }
    const float distance = (recoveryMinCm_ + recoveryMaxCm_) * 0.5f;
    if (targetSteps_ >= maxTargetSteps ||
        (targetSteps_ && targetSteps_ % 2 == 0 && distance > targetPairStartCm_ - cfg.backoffProgressCm)) {
      targetSteps_ = maxTargetSteps;
      giveUp(now, B_PATH_BLOCKED);
      return;
    }
    if (targetSteps_ % 2 == 0) targetPairStartCm_ = distance;
    ++targetSteps_; targetMoving_ = true; targetStepEnd_ = now + cfg.targetStepMs;
    L = R = cfg.slowPwm;
  }
  bool sonarWaitExpired(uint32_t now) const {
    return waitingForSonar_ && since(now, tSonarWait_) >= cfg.sonarDeadMs;
  }
  // Tiếp cận và căn vòi dùng chung thời hạn chờ echo, kể cả chưa từng đo được.
  bool rangeReady(uint32_t now) {
    if (sonarOk_) return true;
    block_ |= B_SONAR;
    reason_ = R_SONAR_INVALID;
    if (!waitingForSonar_) {
      waitingForSonar_ = true;
      tSonarWait_ = sonarSeen_ && since(now, tSonarValid_) <= cfg.sonarStaleMs ? tSonarValid_ : now;
    }
    if (sonarWaitExpired(now)) giveUp(now, B_SONAR);
    else if (bearingValid_ && absf(bearing_) > cfg.alignTolDeg) startAlign(now, R_SONAR_INVALID);
    return false;
  }
  void startAlign(uint32_t now, Reason r) {
    enter(ST_ALIGN, r, now); burst_ = false; burstEnd_ = now; havePrevB_ = false; panT_ = pan_;
  }

  void commandPivot(int8_t direction, int16_t& L, int16_t& R) const {
    L = (int16_t)(direction * cfg.turnPwm);
    R = (int16_t)-L;
  }
  uint32_t clearanceBlock(float minCm) const {
    if (!sonarOk_) return B_SONAR;
    return sonar_.cm < minCm ? B_PATH_BLOCKED : 0u;
  }
  void waitForClearance(uint32_t now, float minCm) {
    waitForClearance(now, minCm, clearanceBlock(minCm));
  }
  void waitForClearance(uint32_t now, float minCm, uint32_t cause) {
    block_ |= cause;
    waitingClearanceCm_ = minCm;
    measuredWall_ = cause == B_PATH_BLOCKED && sonarMeasuredTime_;
    lastClearSample_ = tSonar_; clearSamples_ = 0;
    nearSamples_ = 0;
    burst_ = false; sTurning_ = false;
    // Nhịp xoay vừa bị hủy. Ước lượng góc đã quay và tọa độ cũ không còn dùng được.
    seenValid_ = fixedTargetValid_ = false;
    visualCount_ = 0; resetAim();
    panT_ = pan_; tiltT_ = tilt_;
    enter(ST_WAIT_CLEARANCE, cause == B_SONAR ? R_SONAR_INVALID : R_PATH_BLOCKED, now);
  }
  // V5.28: đang chờ khoảng hở vì vật/lửa ở GẦN HƠN tầm phun dưới mà vẫn thấy lửa (đủ bằng chứng, camera thấy): lùi
  // thẳng ra tầm phun thay vì đứng chờ (video 18:06: lửa còn 17 cm, xe đứng "chờ khoảng hở phía trước").
  bool nearFireBackoff(uint32_t now) const {
    return cfg.nearBackoff && cfg.backoffContinuous && evidence2_ && camPos_ && !smokeDense_ &&
        freshMeasuredEcho(now) && sonarAfterStop(now) && sonar_.cm < sprayLowerRange() &&
        frameAfter(tDriveStop_ + cfg.bodySettleMs) && backoffUsedMs_ < cfg.backoffMaxMs;
  }
  void checkClearance(uint32_t now) {
    if (resumeNearApproach(now)) return;
    if (nearFireBackoff(now)) { startBackoff(now); return; }
    // Trượt quán tính có thể đưa xe vào tầm khi vừa dừng. Chỉ căn vòi đứng yên
    // nếu siêu âm đo SAU khi dừng, IR giữa xác nhận gần và ảnh mới đã thẳng với thân.
    if (fireAtRest(now)) { enter(ST_AIM, R_IN_RANGE, now); resetAim(); return; }
    const uint32_t cause = clearanceBlock(waitingClearanceCm_ + cfg.clearanceResumeMarginCm);
    block_ |= cause;
    reason_ = cause == B_SONAR ? R_SONAR_INVALID : cause ? R_PATH_BLOCKED : R_CHECK_CLEARANCE;
    if (since(now, tState_) >= cfg.sonarDeadMs) {
      if (cfg.monitorWheelClearance && measuredWall_ && sonarMeasuredTime_ && sonarOk_ && !wallWatchUsed_) {
        wallWatchUsed_ = true;
        clearSamples_ = 0; lastClearSample_ = tSonar_;
        enter(ST_WATCH_CLEARANCE, R_CHECK_CLEARANCE, now);
      } else giveUp(now, cause ? cause : (uint32_t)B_SONAR);
      return;
    }
    if (cause) { clearSamples_ = 0; return; }
    const uint32_t replayWindow = sonarMeasuredTime_ ? 0 : cfg.sonarStaleMs;
    if (since(tSonar_, lastClearSample_) <= replayWindow ||
        !atOrAfter(tSonar_, tState_ + cfg.bodySettleMs + replayWindow)) return;
    const bool longStop = measuredWall_ && since(now, tDriveStop_) >= cfg.sonarDeadMs;
    if (!clearSamples_ || longStop && since(tSonar_, lastClearSample_) > cfg.noTargetFreshMs) {
      firstClearSample_ = tSonar_; clearSamples_ = 0;
    }
    lastClearSample_ = tSonar_;
    if (clearSamples_ < 3) ++clearSamples_;
    // Chờ ảnh cũng là thời gian xe đã dừng trước vật. Một lần chờ dài cần chuỗi lối trống ổn định.
    const bool stable = !longStop || clearSamples_ >= 3 &&
        since(lastClearSample_, firstClearSample_) >= cfg.wallClearHoldMs &&
        camUsable_ && frameAfter(firstClearSample_);
    if (clearSamples_ >= 2 && stable) {
      // Quay về quan sát, tính lại từ dữ liệu hiện tại trước khi cấp lệnh bánh.
      enter(votes_ ? ST_SUSPECT : ST_IDLE, votes_ ? R_EVIDENCE_1 : R_NO_EVIDENCE, now);
    }
  }
  // "Vật chắn" vừa đo nay là chính đám lửa trong tầm (hoặc gần hơn): siêu âm đo SAU khi dừng, IR giữa xác nhận
  // gần và ảnh mới đã thẳng với thân -> căn vòi đứng yên (AIM tự lùi ngắn nếu quá gần, V5.24).
  bool fireAtRest(uint32_t now) {
    float b = 0;
    return evidence2_ && camPos_ && inRange_ && flameNear_ && sonarAfterStop(now) &&
        atOrAfter(tSonar_, tState_ + cfg.bodySettleMs) && frameAfter(tState_ + cfg.bodySettleMs) &&
        camBearingAtCapture(b) && absf(b) <= bodyAlignTolerance();
  }
  void watchWall(uint32_t now) {
    if (resumeNearApproach(now)) return;
    if (nearFireBackoff(now)) { startBackoff(now); return; }
    if (cfg.nearBackoff && fireAtRest(now)) { enter(ST_AIM, R_IN_RANGE, now); resetAim(); return; }
    const uint32_t cause = clearanceBlock(waitingClearanceCm_ + cfg.clearanceResumeMarginCm);
    block_ |= cause;
    if (since(now, tState_) >= cfg.wallWatchMs ||
        (cause == B_SONAR && since(now, tSonarValid_) >= cfg.sonarDeadMs)) {
      giveUp(now, cause ? cause : !camUsable_ ? B_CAM_STALE : B_PATH_BLOCKED);
      return;
    }
    reason_ = cause == B_SONAR ? R_SONAR_INVALID : cause ? R_PATH_BLOCKED : R_CHECK_CLEARANCE;
    if (cause || !sonarMeasuredTime_ || since(now, tSonar_) > cfg.noTargetFreshMs) {
      clearSamples_ = 0;
      return;
    }
    if (tSonar_ != lastClearSample_) {
      if (!clearSamples_ || since(tSonar_, lastClearSample_) > cfg.noTargetFreshMs) {
        firstClearSample_ = tSonar_; clearSamples_ = 0;
      }
      lastClearSample_ = tSonar_;
      if (clearSamples_ < 3) ++clearSamples_;
    }
    if (clearSamples_ >= 3 && since(lastClearSample_, firstClearSample_) >= cfg.wallClearHoldMs &&
        camUsable_ && frameAfter(firstClearSample_) && !smokeDense_) {
      tDriveStop_ = burstEnd_ = now;
      visualCount_ = 0; seenValid_ = fixedTargetValid_ = false; resetAim();
      enter(votes_ ? ST_SUSPECT : ST_IDLE, votes_ ? R_EVIDENCE_1 : R_NO_EVIDENCE, now);
    }
  }
  bool resumeNearApproach(uint32_t now) {
    float bearing = 0;
    const bool ready = cfg.nearTargetApproach && panHigh() - panLow() < 1.f &&
        evidence2_ && camPos_ && flameNear_ && !smokeDense_ && sonarOk_ && sonarMeasuredTime_ &&
        sonar_.cm > sprayUpperRange() && sonar_.cm >= fireStopCm(cfg) + cfg.clearanceResumeMarginCm &&
        sonar_.cm < cfg.pivotMinCm + cfg.clearanceResumeMarginCm &&
        since(now, tSonar_) <= cfg.noTargetFreshMs && sonarAfterStop(now) &&
        frameAfter(tDriveStop_ + cfg.bodySettleMs) &&
        camBearingAtCapture(bearing) && absf(bearing) <= cfg.realignTolDeg;
    if (!ready) { nearSamples_ = 0; return false; }
    if (tSonar_ != nearLastSample_) {
      if (!nearSamples_ || since(tSonar_, nearLastSample_) > cfg.noTargetFreshMs) {
        nearFirstSample_ = tSonar_; nearSamples_ = 0;
      }
      nearLastSample_ = tSonar_;
      if (nearSamples_ < 3) ++nearSamples_;
    }
    if (nearSamples_ >= 3 && since(nearLastSample_, nearFirstSample_) >= cfg.bodySettleMs)
      startApproach(now);
    return true;
  }
  void recoverSonar(uint32_t now) {
    // V5.23: chờ người vì vật chắn (B_PATH_BLOCKED) cũng được tự thử lại khi operatorAutoRecover bật.
    const bool pathCause = cfg.operatorAutoRecover && operatorBlock_ == B_PATH_BLOCKED;
    if (!cfg.sonarRecoveryHoldMs || (operatorBlock_ != B_SONAR && !pathCause)) return;
    if (!pathCause) reason_ = R_SONAR_RECOVERY;   // vật chắn: vẫn báo chờ người cho tới khi thật sự thử lại
    float bearing = 0;
    const bool aimAtRest = inRange_ && flameNear_ && sonar_.cm >= fireStopCm(cfg) &&
        camPos_ && camBearingAtCapture(bearing) && absf(bearing) <= bodyAlignTolerance();
    const float minClear = fmaxf(cfg.pivotMinCm, waitingClearanceCm_) + cfg.clearanceResumeMarginCm;
    // V5.24: chính đám lửa ở GẦN HƠN tầm phun dưới (camera + cảm biến lửa giữa): về AIM để lùi ngắn.
    const bool nearFire = cfg.nearBackoff && pathCause && echoFire_ && flameNear_ && camPos_ && sonarOk_ &&
        sonar_.cm < fireStopCm(cfg) && backoffUsedMs_ < cfg.backoffMaxMs;
    // Vật chắn mà tiếng dội gần nay là chính đám lửa (camera + cảm biến lửa giữa): tiếp cận lại như thường.
    const bool echoNowFire = pathCause && echoFire_ && (sonar_.cm >= fireStopCm(cfg) || nearFire);
    if (!sonarOk_ || !sonarMeasuredTime_ || since(now, tSonar_) > cfg.noTargetFreshMs ||
        (!aimAtRest && !echoNowFire && sonar_.cm < minClear) || smokeDense_) {
      clearSamples_ = 0;
      return;
    }
    if (!atOrAfter(tSonar_, tState_ + cfg.bodySettleMs)) return;
    countStableEcho();
    if (clearSamples_ < 3 || since(lastClearSample_, firstClearSample_) < cfg.sonarRecoveryHoldMs ||
        !camPos_ || !evidence2_ || !frameAfter(firstClearSample_)) return;
    needOperator_ = false; operatorBlock_ = 0; waitingForSonar_ = false;
    tDriveStop_ = burstEnd_ = now;
    visualCount_ = 0; seenValid_ = fixedTargetValid_ = false; resetAim();
    const bool toAim = aimAtRest || nearFire;
    enter(toAim ? ST_AIM : ST_SUSPECT, toAim ? R_IN_RANGE : R_EVIDENCE_2, now);
  }
  bool pivotClear() {
    const uint32_t cause = clearanceBlock(cfg.pivotMinCm);
    block_ |= cause;
    return !cause;
  }
  bool sonarAfterStop(uint32_t now) const {
    // S cũ chỉ có giờ nhận; LOCAL_SONAR có giờ phát TRIG trên cùng đồng hồ.
    const uint32_t ready = tDriveStop_ + cfg.bodySettleMs + (sonarMeasuredTime_ ? 0 : cfg.sonarStaleMs);
    return atOrAfter(now, ready) && atOrAfter(tSonar_, ready);
  }

  // Một tín hiệu camera có thể giữ góc nhìn và quay thân ngắn để xác minh.
  // Chỉ hai nguồn độc lập mới được vào ALIGN / APPROACH / AIM.
  bool verifyVisual(uint32_t now, int16_t& L, int16_t& R) {
    if (since(now, tVisual_) > cfg.visualHoldMs) visualCount_ = 0;
    const bool current = camPos_ && camAge(now) <= cfg.visualHoldMs;
    if (reason_ == R_VISUAL_REPEAT || reason_ == R_VISUAL_LIMIT) reason_ = R_EVIDENCE_1;
    if (burst_) {
      const float imageX = imageAngle(cam_.xErr, cfg.camHfovDeg);
      if (!atOrAfter(now, burstUntil_) && current && cam_.session == visualSession_ && visualCount_ &&
          burstDir_ * imageX >= -cfg.alignTolDeg &&
          (cfg.monitorWheelClearance || pivotClear())) {
        commandPivot(burstDir_, L, R);
        return true;
      }
      burst_ = false; burstEnd_ = now; visualCount_ = 0;
      return true;
    }
    if (!current) { visualCount_ = 0; return false; }
    aimStep();
    if (!frameAfter(tModeChange_) || !frameAfter(tDriveStop_ + cfg.bodySettleMs)) return true;

    float capPan, capTilt;
    if (!poseAtCapture(capPan, capTilt)) return true;
    const float b = capPan + imageAngle(cam_.xErr, cfg.camHfovDeg);
    const float pitch = targetPitch(capTilt);
    // Ba ảnh mới phải cùng chỉ về phía ngoài tầm ngang. Đổi phía thì đếm lại.
    const float panMargin = fmaxf(cfg.alignTolDeg, 10.f);
    const int8_t dir = b > panHigh() + panMargin ? 1 : b < panLow() - panMargin ? -1 : 0;
    if (!haveVisualFrame_ || cam_.session != visualSession_ || cam_.seq != visualSeq_) {
      if (cam_.session != visualSession_ || dir != visualDir_ ||
          absf(b - visualBearing_) > cfg.alignTolDeg || absf(pitch - visualPitch_) > cfg.alignTolDeg) visualCount_ = 0;
      haveVisualFrame_ = true; visualSession_ = cam_.session; visualSeq_ = cam_.seq;
      visualDir_ = dir; tVisual_ = camCaptureEarliest();
      visualBearing_ = b; visualPitch_ = pitch;
      if (visualCount_ < 255) ++visualCount_;
    }
    if (visualCount_ < cfg.visualFrames) return true;
    reason_ = R_VISUAL_REPEAT;
    if (!dir) return true;
    if (visualPivots_ >= cfg.visualMaxPivots) { reason_ = R_VISUAL_LIMIT; return true; }
    if (!pivotClear()) {
      if (cfg.monitorWheelClearance) waitForClearance(now, cfg.pivotMinCm);
      return true;
    }
    if (!sonarAfterStop(now)) return true;
    burstDir_ = dir;
    ++visualPivots_;
    // Bù phần góc còn nằm ngoài hành trình pan. Sau mỗi nhịp đều phải có ảnh mới.
    const float excess = dir > 0 ? b - panHigh() : panLow() - b;
    uint32_t dur = (uint32_t)(0.8f * excess / turnRate_);
    if (dur < cfg.burstMinMs) dur = cfg.burstMinMs;
    if (dur > cfg.burstMaxMs) dur = cfg.burstMaxMs;
    burst_ = true; burstUntil_ = now + dur;
    commandPivot(burstDir_, L, R);
    return true;
  }

  // ------------------------------------------------------------ xoay tìm khi chỉ có khói (V5.9)
  // Xoay thân tại chỗ từng nhịp ~smokeScanStepDeg, sau mỗi nhịp đứng yên smokeScanLookMs cho camera quét hết dải pan.
  // Trên xe, mỗi nhịp cần ảnh mới sau khi dừng và số đo khoảng hở phía trước.
  void startSearch(uint32_t now) {
    enter(ST_SEARCH, R_SMOKE_ONLY, now);
    sTurned_ = 0; sTurning_ = false; tSPhase_ = now; burst_ = false;
    // Xoay về phía vừa thấy lửa (nếu có nhớ), không thì sang phải trước.
    sDir_ = (seenValid_ && seenPan_ < 0) ? (int8_t)-1 : (int8_t)1;
  }
  void runSearch(uint32_t now, int16_t& L, int16_t& R) {
    if (evidence2_) { burst_ = false; startAlign(now, R_EVIDENCE_2); return; }
    if (!smokeVote_) { burst_ = false; enter(ST_SUSPECT, R_EVIDENCE_LOST, now); return; }   // hết khói / có thêm gì khác
    if (smokeDense_) { burst_ = false; enter(ST_SUSPECT, R_DENSE_SMOKE, now); return; }     // khói dày: dừng tìm
    if (sTurning_) {
      if (!atOrAfter(now, burstUntil_)) {
        if ((cfg.monitorWheelClearance || cfg.guardedNavigation) && !camUsable_) giveUp(now, B_CAM_STALE);
        else if (cfg.guardedNavigation && !pivotClear()) giveUp(now, clearanceBlock(cfg.pivotMinCm));
        else commandPivot(sDir_, L, R);
        return;
      }
      sTurning_ = false; burst_ = false; burstEnd_ = now; tSPhase_ = now;
    }
    // Đứng nhìn: thân hết trôi + camera quét hết dải pan
    if (camPos_) aimStep(); else scan(now);
    if (since(now, tSPhase_) < cfg.bodySettleMs + cfg.smokeScanLookMs) return;
    if (sTurned_ >= cfg.smokeScanTotalDeg) {   // hết vòng vẫn không thấy lửa: đứng yên, báo người
      smokeNoFire_ = true; haveSearchEnd_ = true; tSearchEnd_ = now;
      enter(ST_SUSPECT, R_SMOKE_NO_FIRE, now);
      return;
    }
    if (cfg.monitorWheelClearance || cfg.guardedNavigation) {
      const bool timedOut = since(now, tSPhase_) >= cfg.bodySettleMs + cfg.smokeScanLookMs + cfg.lookTimeoutMs;
      if (!camUsable_ || !frameAfter(tSPhase_ + cfg.bodySettleMs)) {
        block_ |= B_CAM_STALE;
        if (timedOut) giveUp(now, B_CAM_STALE);
        return;
      }
      if (!pivotClear()) {
        if (cfg.monitorWheelClearance) waitForClearance(now, cfg.pivotMinCm);
        else giveUp(now, clearanceBlock(cfg.pivotMinCm));
        return;
      }
      if (!sonarAfterStop(now)) {
        block_ |= B_SONAR;
        if (timedOut) giveUp(now, B_SONAR);
        return;
      }
    }
    uint32_t dur = (uint32_t)(cfg.smokeScanStepDeg / turnRate_);
    if (dur < cfg.burstMinMs) dur = cfg.burstMinMs;
    if (dur > cfg.smokeScanBurstMaxMs) dur = cfg.smokeScanBurstMaxMs;
    const float turn = sDir_ * turnRate_ * dur;
    sTurned_ += absf(turn);
    if (seenValid_) seenPan_ -= turn;
    sTurning_ = true; burst_ = true; burstDir_ = sDir_; burstUntil_ = now + dur; lastBurstMs_ = dur; lastBurstDir_ = sDir_;
    commandPivot(sDir_, L, R);
  }

  // ------------------------------------------------------------ đi vòng vật chắn
  // Chu trình: dừng hẳn -> nhìn (một mẫu siêu âm đo SAU khi thân hết trôi) -> chưa trống thì xoay một nhịp
  // về bên đã chọn -> ... -> trống liên tục thêm detourMarginDeg -> tiến một đoạn ngắn (siêu âm canh) ->
  // dừng -> quay lại căn hướng / tìm lửa. Không lùi. Hết tầm quét cả hai bên, siêu âm hỏng nhiều lần,
  // hoặc hết ngân sách đi vòng -> dừng chờ người (needOperator_).
  void startDetour(uint32_t now, Reason r) {
    burst_ = false;
    if (detourCost_ + 2 > 2 * cfg.detourMax) { giveUp(now, B_PATH_BLOCKED); return; }
    detourCost_ += 2;
    enter(ST_DETOUR, r, now);
    dTurned_ = 0; dClearValid_ = false; dTriedOther_ = false; dInvalid_ = 0; dEchoSeen_ = false;
    dLastEchoCm_ = (sonarOk_ && sonar_.cm < cfg.clearCm) ? sonar_.cm : 0.f;
    tDetourWall_ = tSonar_;
    // Bên đi vòng: về phía lửa (hướng đang thấy / nhớ được); lửa gần chính giữa thì phải trước.
    const float b = bearingValid_ ? bearing_ : (seenValid_ ? seenPan_ : 0.f);
    dFireB0_ = b; dReturnBursts_ = 0;   // hướng lửa so với thân lúc bắt đầu: để quay lại sau đoạn tiến
    // Bên đi vòng: lần đầu về phía lửa (lửa gần chính giữa thì phải). Các đoạn sau GIỮ bên đó (men theo vật
    // chắn, kể cả tường dài); chỉ đổi khi quét hết tầm bên đó mà không có hướng trống.
    if (!dSidePref_) dSidePref_ = absf(b) >= 3.f ? (int8_t)(b > 0 ? 1 : -1) : (int8_t)1;
    dSide_ = dSidePref_;
    detourPhase(DP_SETTLE, now);
  }
  // Hướng lửa ước lượng so với thân bây giờ: hướng lúc bắt đầu trừ phần thân đã xoay (bỏ qua thị sai đoạn tiến).
  float detourFireBearing() const { return dFireB0_ - dTurned_; }
  void giveUp(uint32_t now, uint32_t cause = 0) {
    burst_ = false; needOperator_ = true; operatorBlock_ = cause;
    clearSamples_ = 0; lastClearSample_ = tSonar_;
    enter(ST_IDLE, R_NEED_OPERATOR, now);
  }
  void detourPhase(uint8_t p, uint32_t now) { dPhase_ = p; tDPhase_ = now; }
  void detourBurst(uint32_t now) {
    uint32_t dur = (uint32_t)(cfg.detourStepDeg / turnRate_);
    if (dur < cfg.burstMinMs) dur = cfg.burstMinMs;
    if (dur > cfg.burstMaxMs) dur = cfg.burstMaxMs;
    const float turn = dSide_ * turnRate_ * dur;
    dTurned_ += turn;
    if (seenValid_) seenPan_ -= turn;     // lửa đứng yên: so với thân, nó dịch ngược chiều thân xoay
    burst_ = true; burstDir_ = dSide_; burstUntil_ = now + dur; lastBurstMs_ = dur; lastBurstDir_ = dSide_;
    detourPhase(DP_TURN, now);
  }
  void runDetour(uint32_t now, int16_t& L, int16_t& R) {
    block_ |= B_PATH_BLOCKED;
    if ((cfg.monitorWheelClearance || dPhase_ == DP_LOOK) && sonarOk_ && sonar_.cm < cfg.clearCm) {
      dLastEchoCm_ = sonar_.cm;
      tDetourWall_ = tSonar_;
      if (cfg.monitorWheelClearance && sonar_.cm < cfg.detourLegStopCm) {
        waitForClearance(now, cfg.detourLegStopCm); return;
      }
    }
    if (cfg.monitorWheelClearance && !sonarOk_) {
      if (!camUsable_ || smokeDense_) { giveUp(now, !camUsable_ ? B_CAM_STALE : B_DENSE_SMOKE); return; }
      if (!detourNoTargetRecent(now)) { waitForClearance(now, cfg.pivotMinCm); return; }
      if (!detourNoTargetReady(now)) { block_ |= B_SONAR; return; }
      // Ảnh âm tính mâu thuẫn với IR giữa: dừng đoạn tránh, chỉ quay lại để nhìn.
      if (veto_ && dPhase_ != DP_END && !dReturnBursts_) {
        burst_ = false; detourPhase(DP_END, now); return;
      }
    }
    // Camera tiếp tục nhìn chỗ vừa thấy lửa (đã trừ phần thân xoay) để giữ bằng chứng khi quay lại.
    if (seenValid_) panT_ = clampf(seenPan_, panLow(), panHigh());
    switch (dPhase_) {
      case DP_SETTLE:
        // Chỉ dùng mẫu siêu âm đo SAU khi thân xe hết trôi. Không có mẫu nào trong 1,5 s: nhìn luôn (tính là hỏng).
        if (cfg.guardedNavigation) {
          if (sonarOk_ && sonarAfterStop(now)) detourPhase(DP_LOOK, now);
          else if (since(now, tDPhase_) >= cfg.lookTimeoutMs) { block_ |= B_SONAR; giveUp(now); }
          break;
        }
        if (since(now, tDriveStop_) >= cfg.bodySettleMs &&
            (atOrAfter(tSonar_, tDriveStop_ + cfg.bodySettleMs) || since(now, tDPhase_) >= 1500)) detourPhase(DP_LOOK, now);
        break;
      case DP_LOOK: {
        if (sonarOk_) { dInvalid_ = 0; dEchoSeen_ = true; }
        else if (!silenceIsClear(now) && ++dInvalid_ > cfg.detourInvalidMax) { giveUp(now); return; }
        // Hồ sơ xe dùng số đo đủ xa hoặc hai xung ngoài tầm sau khi xoay khỏi vật vừa đo.
        const bool clear = sonarOk_ ? sonar_.cm >= cfg.clearCm : (cfg.monitorWheelClearance ?
                           detourNoTargetReady(now) : !cfg.guardedNavigation && silenceIsClear(now));
        if (clear) {
          if (!dClearValid_) { dClearValid_ = true; dClearAt_ = dTurned_; }
          if (absf(dTurned_ - dClearAt_) >= detourMargin()) {
            dShortLeg_ = cfg.guardedNavigation || (cfg.monitorWheelClearance && (!sonarOk_ || !evidence2_));
            const uint32_t legMs = dShortLeg_ && cfg.guardedLegMs < cfg.detourLegMs ? cfg.guardedLegMs : cfg.detourLegMs;
            reason_ = R_DETOUR_CLEAR; dLegUntil_ = now + legMs; tLegStart_ = now; detourPhase(DP_LEG, now);
            L = R = !dShortLeg_ && sonarOk_ ? cfg.detourPwm : cfg.slowPwm;
            break;
          }
        } else dClearValid_ = false;
        // Hết tầm quét bên này. Góc đã xoay chỉ là ƯỚC LƯỢNG (thời gian x tốc độ xoay, không encoder; nhịp ngắn
        // thường quay thật ít hơn): đang ở giữa một khoảng trống thì cho xoay thêm đủ góc tránh — hướng đi vẫn
        // luôn phải được siêu âm xác nhận trống.
        if (dSide_ * dTurned_ >= cfg.detourMaxScanDeg + (dClearValid_ ? cfg.detourMarginMaxDeg : 0.f)) {
          if (dTriedOther_) { giveUp(now); return; }
          dTriedOther_ = true; dSide_ = (int8_t)-dSide_; dSidePref_ = dSide_; dClearValid_ = false;
        }
        if (cfg.guardedNavigation && !pivotClear()) { giveUp(now); return; }
        detourBurst(now);
        commandPivot(dSide_, L, R);
        break;
      }
      case DP_TURN:
        if (atOrAfter(now, burstUntil_)) {
          burst_ = false; burstEnd_ = now;
          detourPhase(dReturnBursts_ ? DP_END : DP_SETTLE, now);   // nhịp quay về hướng lửa xong: nhìn lại ở DP_END
          break;
        }
        if (!cfg.guardedNavigation || pivotClear()) commandPivot(dSide_, L, R); else giveUp(now);
        break;
      case DP_LEG: {
        // Khi quay tránh vật, mục tiêu có thể ra ngoài ảnh. Còn một nguồn thì chỉ đi đoạn ngắn rồi nhìn lại.
        if (cfg.monitorWheelClearance && (!sonarOk_ || !evidence2_)) dShortLeg_ = true;
        const bool blindOk = cfg.monitorWheelClearance ? detourNoTargetReady(now) :
                             !cfg.guardedNavigation && silenceIsClear(now) && since(now, tLegStart_) < cfg.blindLegMs;
        const float stopCm = cfg.guardedNavigation ? fmaxf(cfg.pivotMinCm, cfg.detourLegStopCm) : cfg.detourLegStopCm;
        if ((sonarOk_ && sonar_.cm < stopCm) || (!sonarOk_ && !blindOk)) {
          detourPhase(DP_END, now); break;
        }
        if (atOrAfter(now, dLegUntil_) || (dShortLeg_ && since(now, tLegStart_) >= cfg.guardedLegMs)) {
          // Chỉ hoàn một nửa chi phí cho đoạn NGẮN từ đầu đã đi hết. Vẫn phải nhìn lại trước lần kế tiếp.
          if (cfg.monitorWheelClearance && dShortLeg_ && dLegUntil_ - tLegStart_ <= cfg.detourLegMs / 2)
            --detourCost_;
          detourPhase(DP_END, now); break;
        }
        L = R = !dShortLeg_ && sonarOk_ ? cfg.detourPwm : cfg.slowPwm;
        break;
      }
      case DP_END: {
        // Sau đoạn tiến / sau mỗi nhịp quay về: thân hết trôi, chờ ảnh mới chụp sau đó rồi mới quyết.
        if (since(now, tDriveStop_) < cfg.bodySettleMs) break;
        float fb = detourFireBearing();
        if (seenValid_ || absf(fb) <= panHigh()) panT_ = clampf(seenValid_ ? seenPan_ : fb, panLow(), panHigh());
        const bool fresh = frameAfter(tDriveStop_ + cfg.bodySettleMs);
        if (evidence2_ && camPos_ && fresh) {
          if (!cfg.monitorWheelClearance || sonarOk_) { burstEnd_ = now; startAlign(now, R_DETOUR_DONE); break; }
          camBearingAtCapture(fb);  // ở hướng chưa đo được khoảng cách: quay lại theo ảnh mới
        }
        if (!fresh && since(now, tDPhase_) < cfg.lookTimeoutMs) break;   // còn đợi ảnh
        // Camera chưa thấy lửa: quay thân từng nhịp về hướng lửa đã nhớ (chỉ xoay tại chỗ, không tiến),
        // tối đa đủ để bù phần đã xoay khi đi vòng. SUSPECT không tự quay thân nên phải làm ở đây.
        if (absf(fb) > cfg.realignTolDeg && dReturnBursts_ < 20) {
          if (cfg.guardedNavigation) {
            if (!pivotClear()) { giveUp(now); break; }
            if (!sonarAfterStop(now)) break;
          }
          ++dReturnBursts_;
          dSide_ = (int8_t)(fb > 0 ? 1 : -1);
          uint32_t dur = (uint32_t)(absf(fb) * 0.8f / turnRate_);
          if (dur < cfg.burstMinMs) dur = cfg.burstMinMs;
          if (dur > cfg.burstMaxMs) dur = cfg.burstMaxMs;
          const float turn = dSide_ * turnRate_ * dur;
          dTurned_ += turn;
          if (seenValid_) seenPan_ -= turn;
          burst_ = true; burstDir_ = dSide_; burstUntil_ = now + dur; lastBurstMs_ = dur; lastBurstDir_ = dSide_;
          detourPhase(DP_TURN, now);
          commandPivot(dSide_, L, R);
          break;
        }
        burstEnd_ = now;    // ảnh chụp trong lúc đi vòng không dùng để căn hướng
        if (evidence2_) startAlign(now, R_DETOUR_DONE); else enter(ST_SUSPECT, R_DETOUR_DONE, now);
        break;
      }
    }
  }

  // SUSPECT: quay servo tìm lửa bằng camera (bánh đứng yên).
  // Có hướng từ cảm biến lửa thì quét trong vùng đó, không thì quét toàn dải.
  void scan(uint32_t now) {
    float lo = panLow(), hi = panHigh();
    if (flameDir()) {
      if (sector_ == 0) hi = fminf(hi, -cfg.sensorAngleDeg * 0.5f);
      else if (sector_ == 2) lo = fmaxf(lo, cfg.sensorAngleDeg * 0.5f);
      else { lo = fmaxf(lo, -cfg.vetoPanTolDeg); hi = fminf(hi, cfg.vetoPanTolDeg); }
      if (lo > hi) { lo = panLow(); hi = panHigh(); }
    }
    const uint32_t gap = since(now, tScanCall_);
    tScanCall_ = now;
    const bool memory = seenValid_ && since(now, tSeen_) <= cfg.seenMemoryMs;
    // Vừa bắt đầu tìm (mới vào SUSPECT), hoặc camera vừa thấy rồi mất lửa (kể cả giữa lượt quét).
    if (gap > 100 || (memory && atOrAfter(tSeen_, tScanStart_ + 1))) {
      tScanStart_ = now; scanSweeping_ = false;
    }
    // 1) Vừa thấy lửa: nhìn lại đúng chỗ đó (kể cả ngoài vùng cảm biến gợi ý), đủ lâu để có ảnh mới.
    if (memory && since(now, tScanStart_) < cfg.recallMs) {
      panT_ = clampf(seenPan_, panLow(), panHigh());
      tiltT_ = cfg.cameraFollowsTilt ? clampf(seenTilt_, cfg.tiltMinDeg, cfg.tiltMaxDeg)
                                   : boundedFixedPitch(fixedPitchCenter());
      return;
    }
    // 2) Quét liên tục từ vị trí HIỆN TẠI (cũ: vị trí theo đồng hồ -> camera giật về chỗ bất kỳ),
    //    đi về phía còn nhiều vùng chưa nhìn hơn.
    if (!scanSweeping_) {
      scanSweeping_ = true; scanPos_ = pan_;
      scanDir_ = (hi - pan_ >= pan_ - lo) ? 1 : -1;
    }
    const float stepDeg = cfg.scanDegPerS * (gap > 100 ? 20 : gap) / 1000.f;
    if (scanPos_ > hi) scanDir_ = -1;
    else if (scanPos_ < lo) scanDir_ = 1;
    scanPos_ += scanDir_ * stepDeg;
    bool bounced = false;
    if (scanPos_ >= hi && scanDir_ > 0) { scanPos_ = hi; scanDir_ = -1; bounced = true; }
    else if (scanPos_ <= lo && scanDir_ < 0) { scanPos_ = lo; scanDir_ = 1; bounced = true; }
    if (bounced) scanRow_ = !scanRow_;  // mỗi lượt quét đổi hàng: ngang tầm / ngước lên (lửa trên cao)
    // Không để đích chạy trước servo quá xa (servo chậm hơn tốc độ quét thì quét chậm theo).
    scanPos_ = clampf(scanPos_, pan_ - 8.f, pan_ + 8.f);
    panT_ = clampf(scanPos_, panLow(), panHigh());
    const float row = scanRow_ ? cfg.tiltHomeDeg + 0.8f * cfg.camVfovDeg : cfg.tiltHomeDeg;
    tiltT_ = cfg.cameraFollowsTilt ? clampf(memory ? seenTilt_ : row, cfg.tiltMinDeg, cfg.tiltMaxDeg)
                                 : boundedFixedPitch(fixedPitchCenter());
  }

  // Một lần chỉnh servo cho mỗi ảnh MỚI chụp lúc servo đứng yên. Đích = góc LÚC CHỤP + lệch ảnh
  // (tuyệt đối, không cộng dồn), nên ảnh trễ hay nhiều ảnh cùng một tư thế đều cho cùng một đích.
  // Trả về false nếu cần quay quá giới hạn pan (phải bàn giao cho thân xe).
  bool aimStep() {
    float capPan = 0, capTilt = 0;
    if (!camPos_ || !frameAfter(tModeChange_) || !poseAtCapture(capPan, capTilt)) return true;
    if (aimSeqValid_ && cam_.seq == lastAimSeq_) return true;
    lastAimSeq_ = cam_.seq; aimSeqValid_ = true;
    // Pan bị khóa (panLimitDeg ~ 0): ngắm ngang bằng THÂN xe, dung sai ngang = dung sai căn hướng
    // (nếu chặt hơn, ALIGN và AIM sẽ đẩy qua lại mãi).
    const bool panFixed = panHigh() - panLow() < 1.f;
    const bool xCentered = absf(cam_.xErr) <= cfg.aimTol;
    const float pitch = targetPitch(capTilt);
    const float pitchTol = imageAngle(cfg.aimTol, cfg.camVfovDeg);
    const float fixedPitch = boundedFixedPitch(pitch);
    const bool pitchOutOfBounds = absf(pitch - fixedPitch) > .01f;
    const bool yCentered = cfg.fixedNozzle ? true
                         : cfg.cameraFollowsTilt ? absf(cam_.yErr) <= cfg.aimTol
                                                 : !pitchOutOfBounds && absf(tilt_ - pitch) <= pitchTol;
    aimTiltLimited_ = !cfg.fixedNozzle && !cfg.cameraFollowsTilt && pitchOutOfBounds;
    if (!cfg.cameraFollowsTilt) {
      if (!cfg.fixedNozzle) tiltT_ = fixedPitch;
      if (!burst_ && frameAfter(tDriveStop_ + cfg.bodySettleMs)) {
        tFixedTarget_ = camCaptureEarliest();
        fixedTargetValid_ = true;
        fixedTargetPan_ = clampf(capPan + imageAngle(cam_.xErr, cfg.camHfovDeg), panLow(), panHigh());
        fixedTargetTilt_ = cfg.fixedNozzle ? tilt_ : fixedPitch;
      }
    }
    if (xCentered && yCentered) {
      // Chỉ đếm khi servo vẫn ở đúng tư thế lúc chụp và không có lệnh chỉnh nào đang chạy;
      // ảnh cũ hơn lần chỉnh gần nhất không được đếm (cũng không xóa số đã đếm).
      const bool unmoved = absf(pan_ - capPan) < .3f && absf(tilt_ - capTilt) < .3f &&
                           absf(panT_ - pan_) < .3f && absf(tiltT_ - tilt_) < .3f;
      if (unmoved && (cfg.cameraFollowsTilt || camServoStable())) {
        if (aimFrames_ < 255) ++aimFrames_;
        aimed_ = aimFrames_ >= cfg.aimStableFrames;
      }
      return true;
    }
    aimFrames_ = 0; aimed_ = false;
    bool panReachable = true;
    if (!xCentered) {
      const float delta = clampf(cfg.aimGain * imageAngle(cam_.xErr,cfg.camHfovDeg),-cfg.aimMaxStepDeg,cfg.aimMaxStepDeg);
      const float p = capPan + delta + trackLead();
      panReachable = !panFixed && p >= panLow() && p <= panHigh();
      panT_ = clampf(p,panLow(),panHigh());
    }
    if (!yCentered) {
      if (cfg.cameraFollowsTilt) {
        const float delta = clampf(cfg.aimGain * (pitch - capTilt), -cfg.aimMaxStepDeg, cfg.aimMaxStepDeg);
        tiltT_ = clampf(capTilt + delta, cfg.tiltMinDeg, cfg.tiltMaxDeg);
        aimTiltLimited_ = (capTilt >= cfg.tiltMaxDeg-.1f && delta > 0) ||
                          (capTilt <= cfg.tiltMinDeg+.1f && delta < 0);
      }
    }
    return panReachable;
  }

};

}  // namespace fc
