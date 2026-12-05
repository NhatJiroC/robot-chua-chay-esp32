#pragma once
// Geometry only: no GPIO, and no claim that a commanded pose was measured.
#include <math.h>
namespace fc {
struct ServoAxis {
  float centerUs = 1500, usPerDeg = 1000.f / 90.f, homeDeg = 0;
  float trimDeg = 0, limitDeg = 30;
  int sign = 1, minUs = 1000, maxUs = 2000;
  static float clip(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
  bool valid() const {
    return isfinite(centerUs) && isfinite(usPerDeg) && isfinite(homeDeg) &&
      isfinite(trimDeg) && isfinite(limitDeg) && centerUs >= minUs && centerUs <= maxUs &&
      usPerDeg >= 2 && usPerDeg <= 30 && minUs >= 500 && maxUs <= 2500 && minUs < maxUs &&
      limitDeg >= 0 && limitDeg <= 80 && fabsf(homeDeg) <= 90 && fabsf(trimDeg) <= limitDeg &&
      (sign == 1 || sign == -1);
  }
  float lowQ() const { return fmaxf(-limitDeg, (minUs - centerUs) / usPerDeg); }
  float highQ() const { return fminf(limitDeg, (maxUs - centerUs) / usPerDeg); }
  float angleAtPulse(float us) const { return homeDeg + sign * ((us - centerUs) / usPerDeg - trimDeg); }
  int pulseAtAngle(float deg) const {
    const float q = clip(sign * (deg - homeDeg) + trimDeg, lowQ(), highQ());
    return (int)lroundf(clip(centerUs + q * usPerDeg, minUs, maxUs));
  }
  float lowDeg() const {
    const float a = homeDeg + sign * (lowQ() - trimDeg), b = homeDeg + sign * (highQ() - trimDeg);
    return fminf(a, b);
  }
  float highDeg() const {
    const float a = homeDeg + sign * (lowQ() - trimDeg), b = homeDeg + sign * (highQ() - trimDeg);
    return fmaxf(a, b);
  }
};
}
