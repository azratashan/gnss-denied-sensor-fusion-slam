"""Düzlemsel kokusuz (unscented) Kalman filtresi; ROS'tan bağımsız çekirdek.

Durum [x, y, θ, v, ω], hareket modeli ve Q, ekf.py ile birebir aynıdır. İki filtre
yalnızca belirsizliği doğrusal olmayan modelden geçirme biçiminde ayrılır:

    EKF : modeli kestirim noktasında türevle (Jacobian) doğrusallaştırır,
          P'yi bu doğrudan geçirir: P = F·P·Fᵀ + Q·dt
    UKF : modeli değiştirmez. P'yi temsil eden birkaç nokta (sigma noktaları)
          seçer, hepsini GERÇEK modelden geçirir ve çıkan noktaların ağırlıklı
          ortalama ve kovaryansını alır. Jacobian gerekmez.
"""

import math

import numpy as np

from gnss_denied_fusion.ekf import (DEFAULT_DISTANCE_NOISE, DEFAULT_Q, MAX_STEP,
                                    OMEGA, THETA, V, check_distance_noise,
                                    distance_covariance, motion_model, wrap)

N = 5   # durum boyutu

# --- Sigma noktası parametreleri ------------------------------------------
# λ = α²·(n + κ) - n     ve noktaların ortalamaya uzaklığı: sqrt(n + λ)·σ
#
# α (alpha): noktaların yayılımı. Literatürde sık görülen α = 0,001 noktaları
#   ortalamanın dibine koyar: UKF yerel türeve çok yaklaşır ve merkez ağırlığı
#   -10⁶ gibi dev, negatif bir sayı olur. α = 1 noktaları belirsizliğin gerçekten
#   yayıldığı bölgeye koyar; UKF'den beklediğimiz de budur.
# κ (kappa): ikincil ölçek. κ = 0 ile n + λ = 5 olur, noktalar sqrt(5) ≈ 2,24 σ
#   uzağa düşer. Tek boyutlu Gauss için önerilen κ = 3 - n burada -2 verirdi;
#   merkez ağırlığı negatif olur ve P pozitif tanımlılığını kaybedebilirdi.
# β (beta): dağılımın şekli hakkında ön bilgi; Gauss dağılımı için en iyisi 2.
#   Yalnızca merkez noktanın KOVARYANS ağırlığını artırır.
#
# Bu seçimle (α=1, β=2, κ=0) ağırlıklar:
#   ortalama   : merkez 0,  diğer 10 nokta 1/10
#   kovaryans  : merkez 2,  diğer 10 nokta 1/10
# Hiçbiri negatif olmadığı için tahmin edilen P her zaman pozitif yarı tanımlıdır.
#
# Sınır: noktalar 2,24 σ uzakta olduğundan θ'nın σ'sı π/2,24 ≈ 1,4 rad'ı aşarsa
# noktalar çemberin arkasına dolanır ve yaklaşım anlamını yitirir.
ALPHA, BETA, KAPPA = 1.0, 2.0, 0.0


def sigma_weights(alpha=ALPHA, beta=BETA, kappa=KAPPA):
    """(yayılım c = n+λ, ortalama ağırlıkları, kovaryans ağırlıkları).

        Wm₀ = λ/(n+λ)     Wc₀ = Wm₀ + (1 - α² + β)     Wᵢ = 1/(2(n+λ))
    """
    if not all(map(math.isfinite, (alpha, beta, kappa))) or alpha <= 0 or N+kappa <= 0:
        raise ValueError('alpha > 0 ve kappa > -%d olmalı' % N)
    spread = alpha**2 * (N+kappa)
    mean = np.full(2*N+1, 0.5/spread)
    mean[0] = (spread-N)/spread
    cov = mean.copy()
    cov[0] += 1 - alpha**2 + beta
    return spread, mean, cov


def sigma_points(state, P, spread):
    """2n+1 = 11 sigma noktası; her satır bir durum vektörü.

        χ₀   = s
        χᵢ   = s + i. sütun( sqrt(n+λ)·L )     i = 1..n
        χᵢ₊ₙ = s - i. sütun( sqrt(n+λ)·L )     P = L·Lᵀ (Cholesky)

    L, P'nin "karekökü"dür: tek boyutta σ'nın karşılığı. Sütunları belirsizlik
    elipsoidini tarar; ± simetrisi sayesinde noktaların ortalaması tam s,
    kovaryansı tam P çıkar. Noktalar rastgele değildir (Monte Carlo'dan farkı).
    """
    L = np.linalg.cholesky(spread*P)
    return np.vstack([state, state + L.T, state - L.T])


class Ukf:
    """ekf.Ekf ile aynı arayüz: state, P, predict, update_wheel, update_gyro."""

    def __init__(self, q=DEFAULT_Q, alpha=ALPHA, beta=BETA, kappa=KAPPA,
                 distance_noise=DEFAULT_DISTANCE_NOISE):
        q = np.asarray(q, dtype=float)
        if q.shape != (N,) or not np.all(np.isfinite(q)) or np.any(q < 0):
            raise ValueError('Q köşegeni 5 adet sonlu ve negatif olmayan sayı olmalı')
        self.Q = np.diag(q)
        self.distance_noise = check_distance_noise(distance_noise)
        self.spread, self.wm, self.wc = sigma_weights(alpha, beta, kappa)
        self.state = np.zeros(N)
        self.P = np.eye(N) * 1e-9

    def predict(self, dt):
        """Tahmin: noktaları seç → modelden geçir → ortalama ve kovaryansı topla.

            χ'ᵢ = f(χᵢ)
            s = Σ Wmᵢ·χ'ᵢ
            P = Σ Wcᵢ·(χ'ᵢ - s)(χ'ᵢ - s)ᵀ + Q·dt
        """
        steps = max(1, math.ceil(dt/MAX_STEP))
        for _ in range(steps if dt > 0 else 0):
            h = dt/steps
            travel = distance_covariance(self.state, h, self.distance_noise)
            points = np.array([motion_model(p, h) for p in
                               sigma_points(self.state, self.P, self.spread)])
            # Açılar doğrudan toplanamaz: 179° ile -179°'nin ortalaması 0° değil
            # 180°'dir. Merkez noktaya göre farklar sarılır, sonra ortalanır.
            center = points[0]
            d = points - center
            d[:, THETA] = np.arctan2(np.sin(d[:, THETA]), np.cos(d[:, THETA]))
            shift = self.wm @ d
            d -= shift
            self.state = center + shift
            self.state[THETA] = wrap(self.state[THETA])
            self.P = (d.T * self.wc) @ d + self.Q*h + travel

    def update_wheel(self, vx, vyaw, var_vx, var_vyaw):
        """/odom ölçümü: h(s) = [v, ω]. vy = 0 kısıtı modelin içindedir (bkz. ekf.py)."""
        self._update(np.array([vx, vyaw]), [V, OMEGA], np.diag([var_vx, var_vyaw]))

    def update_gyro(self, rate, variance):
        """/imu ölçümü: h(s) = ω."""
        self._update(np.array([rate]), [OMEGA], np.array([[variance]]))

    def _update(self, z, measured, R):
        """Güncelleme: noktalar bu kez ölçüm modelinden geçirilir (ζᵢ = h(χᵢ)).

            ẑ   = Σ Wmᵢ·ζᵢ                        beklenen ölçüm
            S   = Σ Wcᵢ·(ζᵢ-ẑ)(ζᵢ-ẑ)ᵀ + R         yeniliğin kovaryansı
            Pxz = Σ Wcᵢ·(χᵢ-s)(ζᵢ-ẑ)ᵀ             durum-ölçüm ilişkisi
            K   = Pxz·S⁻¹
            s = s + K·(z-ẑ),   P = P - K·S·Kᵀ

        Bizim h(s) durumun bileşenlerini seçmekten ibaret, yani doğrusaldır.
        Doğrusal h için bu adım EKF güncellemesiyle matematiksel olarak AYNI sonucu
        verir; iki filtrenin farkı yalnızca predict() içinden gelebilir.
        """
        d = sigma_points(self.state, self.P, self.spread) - self.state
        dz = d[:, measured]                       # simetriden dolayı ẑ = h(s)
        S = (dz.T * self.wc) @ dz + R
        Pxz = (d.T * self.wc) @ dz
        K = np.linalg.solve(S, Pxz.T).T
        self.state = self.state + K @ (z - self.state[measured])
        self.state[THETA] = wrap(self.state[THETA])
        P = self.P - K @ S @ K.T
        self.P = 0.5*(P + P.T)                    # yuvarlama asimetrisini temizle
