// The compass code from before the Kalman filter, kept only so noise.cpp can compare the two.
// Compass math: calibration, smoothing and tilt-compensated heading.
// No hardware access here, so it can also be tested on a computer.

struct Vec3 { float x = 0, y = 0, z = 0; };
inline Vec3 operator+(Vec3 a, Vec3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator*(Vec3 a, float s) { return {a.x * s, a.y * s, a.z * s}; }
inline float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline float length(Vec3 a) { return sqrtf(dot(a, a)); }
inline Vec3 unit(Vec3 a) { float n = length(a); return n > 1e-6f ? a * (1.0f / n) : Vec3{}; }

// ---------- Calibration ----------

// The motor's magnet and nearby steel add a constant field (offset) and can
// stretch the readings a little per axis (scale).
struct MagCal {
  Vec3 offset;
  Vec3 scale = {1, 1, 1};
  float field = 0;  // strength of Earth's field after calibration, in uT. 0 = not calibrated
  Vec3 apply(Vec3 raw) const {
    Vec3 v = raw - offset;
    return {v.x * scale.x, v.y * scale.y, v.z * scale.z};
  }
};

// Solves the N x N system A x = b in place. Returns false if it has no clear answer.
template <int N> bool solveLinear(double A[N][N], double b[N]) {
  for (int c = 0; c < N; c++) {
    int p = c;
    for (int r = c + 1; r < N; r++) if (fabs(A[r][c]) > fabs(A[p][c])) p = r;
    if (fabs(A[p][c]) < 1e-9) return false;
    if (p != c) {
      for (int k = 0; k < N; k++) { double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
      double t = b[c]; b[c] = b[p]; b[p] = t;
    }
    for (int r = 0; r < N; r++) {
      if (r == c) continue;
      double f = A[r][c] / A[c][c];
      for (int k = c; k < N; k++) A[r][k] -= f * A[c][k];
      b[r] -= f * b[c];
    }
  }
  for (int i = 0; i < N; i++) b[i] /= A[i][i];
  return true;
}

// Collects readings while you turn the star every way, then fits an ellipsoid.
class MagCalibrator {
 public:
  void reset() { n_ = 0; bins_ = 0; lo_ = {1e9, 1e9, 1e9}; hi_ = {-1e9, -1e9, -1e9}; }

  void add(Vec3 m) {
    // Skip readings close to the last one, so holding still adds nothing.
    if (n_ > 0 && length(m - last_) < 4.0f) return;
    last_ = m;
    lo_ = {fminf(lo_.x, m.x), fminf(lo_.y, m.y), fminf(lo_.z, m.z)};
    hi_ = {fmaxf(hi_.x, m.x), fmaxf(hi_.y, m.y), fmaxf(hi_.z, m.z)};
    if (n_ < MAX) pts_[n_] = m;
    else pts_[(n_ * 7919u) % MAX] = m;  // full: replace old points here and there
    n_++;
    countBins();
  }

  // 0 to 1. Reaches 1 once enough different directions were seen.
  float progress() const {
    float p = bins_ / (float)BINS_NEEDED;
    return p > 1 ? 1 : p;
  }
  bool enough() const { return bins_ >= BINS_NEEDED && n_ >= 80; }

  // errorOut is the typical misfit as a fraction of the field (0.03 = 3 percent).
  bool solve(MagCal &out, float &errorOut) const {
    MagCal c;
    float err = 1;
    bool ok = fitEllipsoid(c) && (err = misfit(c)) < 0.10f;
    if (!ok) ok = fitSphere(c) && (err = misfit(c)) < 0.10f;
    errorOut = err;
    if (!ok || c.field < 25 || c.field > 80) return false;
    out = c;
    return true;
  }

 private:
  static constexpr uint32_t MAX = 400;
  static constexpr int BINS_NEEDED = 19;  // out of 24
  Vec3 pts_[MAX], last_, lo_, hi_;
  uint32_t n_ = 0;
  int bins_ = 0;

  uint32_t count() const { return n_ < MAX ? n_ : MAX; }

  void countBins() {
    bins_ = 0;
    if (hi_.x - lo_.x < 50 || hi_.y - lo_.y < 50 || hi_.z - lo_.z < 50) {
      // Early on the middle is unknown, so show progress from the ranges instead.
      float r = fminf(hi_.x - lo_.x, 50) + fminf(hi_.y - lo_.y, 50) + fminf(hi_.z - lo_.z, 50);
      bins_ = (int)(r / 150.0f * 5.0f);
      return;
    }
    Vec3 mid = (lo_ + hi_) * 0.5f;
    uint32_t seen = 0;
    for (uint32_t i = 0; i < count(); i++) {
      Vec3 v = pts_[i] - mid;
      float ax = fabsf(v.x), ay = fabsf(v.y), az = fabsf(v.z);
      int axis = (ax > ay && ax > az) ? 0 : (ay > az ? 1 : 2);
      int octant = (v.x > 0) | ((v.y > 0) << 1) | ((v.z > 0) << 2);
      seen |= 1u << (axis * 8 + octant);
    }
    bins_ = __builtin_popcount(seen);
  }

  Vec3 mean() const {
    Vec3 s;
    for (uint32_t i = 0; i < count(); i++) s = s + pts_[i];
    return s * (1.0f / count());
  }

  bool fitEllipsoid(MagCal &c) const {
    // A x^2 + B y^2 + C z^2 + D x + E y + F z = 1, least squares.
    Vec3 m = mean();
    double M[6][6] = {}, b[6] = {};
    for (uint32_t i = 0; i < count(); i++) {
      Vec3 p = (pts_[i] - m) * 0.02f;
      double r[6] = {p.x * p.x, p.y * p.y, p.z * p.z, p.x, p.y, p.z};
      for (int j = 0; j < 6; j++) {
        for (int k = 0; k < 6; k++) M[j][k] += r[j] * r[k];
        b[j] += r[j];
      }
    }
    if (!solveLinear<6>(M, b)) return false;
    if (b[0] <= 0 || b[1] <= 0 || b[2] <= 0) return false;
    double cx = -b[3] / (2 * b[0]), cy = -b[4] / (2 * b[1]), cz = -b[5] / (2 * b[2]);
    double g = 1 + b[0] * cx * cx + b[1] * cy * cy + b[2] * cz * cz;
    float rx = sqrt(g / b[0]) * 50, ry = sqrt(g / b[1]) * 50, rz = sqrt(g / b[2]) * 50;
    float R = cbrtf(rx * ry * rz);
    c.offset = m + Vec3{(float)cx, (float)cy, (float)cz} * 50.0f;
    c.scale = {R / rx, R / ry, R / rz};
    c.field = R;
    auto sane = [](float s) { return s > 0.7f && s < 1.4f; };
    return sane(c.scale.x) && sane(c.scale.y) && sane(c.scale.z);
  }

  bool fitSphere(MagCal &c) const {
    Vec3 m = mean();
    double M[4][4] = {}, b[4] = {};
    for (uint32_t i = 0; i < count(); i++) {
      Vec3 p = (pts_[i] - m) * 0.02f;
      double r[4] = {2 * p.x, 2 * p.y, 2 * p.z, 1}, y = dot(p, p);
      for (int j = 0; j < 4; j++) {
        for (int k = 0; k < 4; k++) M[j][k] += r[j] * r[k];
        b[j] += r[j] * y;
      }
    }
    if (!solveLinear<4>(M, b)) return false;
    double r2 = b[3] + b[0] * b[0] + b[1] * b[1] + b[2] * b[2];
    if (r2 <= 0) return false;
    c.offset = m + Vec3{(float)b[0], (float)b[1], (float)b[2]} * 50.0f;
    c.scale = {1, 1, 1};
    c.field = sqrt(r2) * 50;
    return true;
  }

  float misfit(const MagCal &c) const {
    double s = 0;
    for (uint32_t i = 0; i < count(); i++) {
      double e = length(c.apply(pts_[i])) / c.field - 1;
      s += e * e;
    }
    return sqrt(s / count());
  }
};

// ---------- Heading ----------

// Tracks which way is up and which way the magnetic field points, both as seen
// from the sensor. The gyro makes it quick, the other two sensors stop drift.
class Attitude {
 public:
  void reset() { ready_ = false; bias_ = {}; }

  // acc in g, gyro in deg/s, mag calibrated, all on the same axes. dt in seconds.
  void update(Vec3 acc, Vec3 gyro, Vec3 mag, float dt, bool useMag) {
    float g = length(acc);
    if (!ready_) {
      if (g < 0.5f || length(mag) < 1) return;
      up_ = unit(acc); mag_ = unit(mag); ready_ = true;
      return;
    }
    Vec3 w = gyro * (1.0f / DEG) - bias_;
    up_ = unit(up_ - cross(w, up_) * dt);
    mag_ = unit(mag_ - cross(w, mag_) * dt);
    Vec3 err;
    if (g > 0.8f && g < 1.2f) {
      Vec3 a = unit(acc);
      err = err + cross(up_, a);
      up_ = unit(up_ + (a - up_) * (dt / (0.5f + dt)));
    }
    if (useMag) {
      Vec3 m = unit(mag);
      err = err + cross(mag_, m);
      mag_ = unit(mag_ + (m - mag_) * (dt / (0.4f + dt)));
    }
    // Slowly learn the gyro's resting error, limited to 10 deg/s per axis.
    bias_ = bias_ + err * (0.4f * dt);
    auto clamp = [](float v) { return v > 0.17f ? 0.17f : (v < -0.17f ? -0.17f : v); };
    bias_ = {clamp(bias_.x), clamp(bias_.y), clamp(bias_.z)};
  }

  bool ready() const { return ready_; }
  Vec3 up() const { return up_; }
  Vec3 east() const { return unit(cross(mag_, up_)); }
  Vec3 north() const { return cross(up_, east()); }

  // Direction "forward" points, in degrees clockwise from magnetic north.
  // Forward is the top of the star, as seen from the sensor.
  float heading(Vec3 forward) const {
    return wrap360(atan2f(dot(forward, east()), dot(forward, north())) * DEG);
  }

 private:
  bool ready_ = false;
  Vec3 up_, mag_, bias_;
};
