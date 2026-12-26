"""Düzlemsel genişletilmiş Kalman filtresi (ROS'tan bağımsız çekirdek).

Durum vektörü (5 bileşen):
    s = [x, y, θ, v, ω]
    x, y : odom çerçevesinde konum (m)
    θ    : yönelim (rad)
    v    : gövde ekseninde ilerleme hızı (m/s)
    ω    : dönüş hızı (rad/s)

Filtre iki adımı tekrarlar:
    tahmin     : hareket modeliyle durumu ilerlet, belirsizlik P büyür
    güncelleme : ölçümle düzelt, belirsizlik P küçülür
"""

import math

import numpy as np

X, Y, THETA, V, OMEGA = range(5)

# --- Q: süreç gürültüsü ---------------------------------------------------
# Birimi "birim²/s"; her tahminde dt ile çarpılır, yani belirsizlik geçen
# süreyle doğru orantılı büyür ve sonuç ölçüm frekansına bağlı kalmaz.
#
# v, ω : Model hızları sabit varsayar; robot ise hızlanır. Q bu eksikliği
#   karşılar. 0,025 ile iki /odom ölçümü arasında (34 ms) izin verilen tipik hız
#   değişimi sqrt(0,025·0,034) ≈ 0,029 m/s, yani ≈ 0,9 m/s² olur. Bu, robot
#   modelindeki 1,0 m/s² tekerlek ivme sınırıyla uyumludur.
#   Q çok küçük olsaydı filtre hızlanmalarda ölçümün gerisinde kalırdı.
# x, y, θ : Hiçbir sensör bunları doğrudan ölçmez. Bu Q, modelde olmayan
#   etkileri (kayma, jiroskop ölçek hatası) temsil eder; kestirimin kendisini
#   neredeyse değiştirmez, yayınlanan belirsizliğin büyüme hızını belirler.
#
# Değerler robot_localization ayarıyla bilerek aynıdır: karşılaştırmadaki fark
# ayardan değil, model ve uygulamadan gelsin.
DEFAULT_Q = (1.0e-4, 1.0e-4, 1.0e-5, 0.025, 0.02)

# --- Mesafeyle büyüyen gürültü (isteğe bağlı, varsayılan kapalı) -------------
# Yukarıdaki Q zamanla büyür; robotun ne kadar yol aldığını bilmez. Tekerlek
# ölçeği yanlışsa (ör. high_noise'daki %2) hata zamanla değil YOLLA birikir ve
# filtre düz koridorda aşırı güvenli kalır. k > 0 verilirse her adımda ilerleme
# doğrultusundaki konum varyansına k·|v|·dt eklenir (k'nin birimi m²/m).
#
# k seçimi: ölçek hatası b ise L metre düz yolda hata b·L olur. Aynı yolda
# k·L = (b·L)² olsun istenirse k = b²·L. b = 0,02 ve L = 26 m (rotanın en uzun
# düz parçası) için k ≈ 0,01. Değer referans hatasına göre ayarlanmamıştır.
#
# Bu bir yaklaşımdır: gerçek hata sistematiktir (σ yolla doğru orantılı büyür,
# geri dönüşte azalır), eklenen gürültü ise rastgele yürüyüştür (σ ~ karekök yol,
# hiç azalmaz). Kestirimin kendisini iyileştirmez, belirsizliği düzeltir.
DEFAULT_DISTANCE_NOISE = 0.0

# Uzun veri boşluklarında tahmin bu boyda adımlara bölünür (s); doğrusallaştırma
# yalnızca küçük adımlarda iyi bir yaklaşımdır.
MAX_STEP = 0.05


def wrap(angle):
    """Açıyı (-π, π] aralığına getirir."""
    return math.atan2(math.sin(angle), math.cos(angle))


def motion_model(s, dt):
    """Unicycle modeli: s_k+1 = f(s_k, dt).

        x' = x + v·dt·cos(θ + ω·dt/2)
        y' = y + v·dt·sin(θ + ω·dt/2)
        θ' = θ + ω·dt
        v' = v          (sabit hız varsayımı; sapmayı Q karşılar)
        ω' = ω

    Adım boyunca robot döndüğü için başlangıç yönelimi θ yerine adımın ortasındaki
    yönelim kullanılır (orta nokta kuralı); düz Euler'den daha doğrudur.

    Robot yalnızca baktığı yönde ilerleyebilir: denklemde yanal hız yoktur.
    Yani diferansiyel sürüşün vy = 0 (yana kaymama) kısıtı modelin içindedir.
    """
    x, y, theta, v, omega = s
    middle = theta + 0.5*omega*dt
    return np.array([x + v*dt*math.cos(middle),
                     y + v*dt*math.sin(middle),
                     wrap(theta + omega*dt),
                     v,
                     omega])


def motion_jacobian(s, dt):
    """F = ∂f/∂s: hareket modelinin durum etrafında doğrusallaştırılması.

    f, θ içindeki cos/sin yüzünden doğrusal değildir; kovaryansı taşımak için
    türevi gerekir ("genişletilmiş" Kalman filtresinin farkı budur).
    m = θ + ω·dt/2 olmak üzere:

        ∂x'/∂θ = -v·dt·sin(m)     ∂y'/∂θ = v·dt·cos(m)
        ∂x'/∂v =    dt·cos(m)     ∂y'/∂v =   dt·sin(m)
        ∂x'/∂ω = -v·dt²/2·sin(m)  ∂y'/∂ω = v·dt²/2·cos(m)
        ∂θ'/∂ω = dt

    ∂x'/∂θ ve ∂y'/∂θ terimleri sezgisel olarak şunu söyler: yönelim belirsizse,
    ilerledikçe belirsizlik gidiş yönüne DİK doğrultuda konuma geçer.
    """
    _, _, theta, v, omega = s
    middle = theta + 0.5*omega*dt
    c, n = math.cos(middle), math.sin(middle)
    F = np.eye(5)
    F[X, THETA], F[X, V], F[X, OMEGA] = -v*dt*n, dt*c, -0.5*v*dt*dt*n
    F[Y, THETA], F[Y, V], F[Y, OMEGA] = v*dt*c, dt*n, 0.5*v*dt*dt*c
    F[THETA, OMEGA] = dt
    return F


def distance_covariance(s, dt, k):
    """k·|v|·dt varyansını robotun baktığı doğrultuda 5x5 matrise yerleştirir.

    u = [cos m, sin m] ilerleme yönü olmak üzere konum bloğu k·|v|·dt·u·uᵀ'dir.
    Yana doğru belirsizlik eklenmez; onu zaten θ belirsizliği üretir.
    """
    middle = s[THETA] + 0.5*s[OMEGA]*dt
    u = np.array([math.cos(middle), math.sin(middle)])
    result = np.zeros((5, 5))
    result[:2, :2] = k*abs(s[V])*dt * np.outer(u, u)
    return result


def check_distance_noise(k):
    if not math.isfinite(k) or k < 0:
        raise ValueError('distance_noise sonlu ve negatif olmayan bir sayı olmalı')
    return k


class Ekf:
    def __init__(self, q=DEFAULT_Q, distance_noise=DEFAULT_DISTANCE_NOISE):
        q = np.asarray(q, dtype=float)
        if q.shape != (5,) or not np.all(np.isfinite(q)) or np.any(q < 0):
            raise ValueError('Q köşegeni 5 adet sonlu ve negatif olmayan sayı olmalı')
        self.Q = np.diag(q)
        self.distance_noise = check_distance_noise(distance_noise)
        # odom çerçevesi tanım gereği robotun başladığı yerdir: başlangıç pozu
        # kesin (0, 0, 0) bilinir. Hızlar da duruşta sıfırdır.
        self.state = np.zeros(5)
        self.P = np.eye(5) * 1e-9

    def predict(self, dt):
        """Tahmin: s = f(s),  P = F·P·Fᵀ + Q·dt (+ mesafe terimi)"""
        steps = max(1, math.ceil(dt/MAX_STEP))
        for _ in range(steps if dt > 0 else 0):
            h = dt/steps
            F = motion_jacobian(self.state, h)   # önceki durumda hesaplanır
            travel = distance_covariance(self.state, h, self.distance_noise)
            self.state = motion_model(self.state, h)
            self.P = F @ self.P @ F.T + self.Q*h + travel

    def update_wheel(self, vx, vyaw, var_vx, var_vyaw):
        """/odom ölçümü: z = [vx, vyaw],  h(s) = [v, ω].

        vy = 0 neden üçüncü satır değil? Durumda yanal hız yok; beklenen vy her
        zaman 0'dır ve H satırı tamamen sıfır olurdu. Sıfır satırın Kalman kazancı
        da sıfırdır, yani hiçbir şeyi düzeltmez. Kısıt zaten hareket modelinde
        KESİN olarak uygulanıyor. (robot_localization'ın durumunda vy bulunduğu
        için orada ölçüm olarak vermek gerekiyordu.)
        """
        H = np.zeros((2, 5))
        H[0, V] = H[1, OMEGA] = 1.0
        self._update(np.array([vx, vyaw]), H, np.diag([var_vx, var_vyaw]))

    def update_gyro(self, rate, variance):
        """/imu ölçümü: z = açısal hız z,  h(s) = ω."""
        H = np.zeros((1, 5))
        H[0, OMEGA] = 1.0
        self._update(np.array([rate]), H, np.array([[variance]]))

    def _update(self, z, H, R):
        """Kalman güncellemesi. Ölçümler durumda doğrusal olduğundan h(s) = H·s.

            r = z - H·s              yenilik (ölçüm - beklenen)
            S = H·P·Hᵀ + R           yeniliğin kovaryansı
            K = P·Hᵀ·S⁻¹             kazanç: P büyükse ölçüme, R büyükse modele güven
            s = s + K·r
            P = (I-KH)·P·(I-KH)ᵀ + K·R·Kᵀ

        Son satır "Joseph biçimi"dir; kısa P = (I-KH)P ile aynı sonucu verir ama
        yuvarlama hatasında bile P'yi simetrik ve pozitif tutar.

        x, y, θ ölçülmese de düzelir: P içindeki çapraz terimler (ör. θ-ω)
        hızdaki düzeltmeyi poza da yansıtır.
        """
        residual = z - H @ self.state
        S = H @ self.P @ H.T + R
        K = np.linalg.solve(S, H @ self.P).T     # S simetrik: K = P·Hᵀ·S⁻¹
        self.state = self.state + K @ residual
        self.state[THETA] = wrap(self.state[THETA])
        A = np.eye(5) - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T
