"""drone_sipp.py: zamanlı planlama, SIPP (E-6). ROS'suz, saf Python. Özet: docs/E-6_sipp_ozet.md"""
import math                                   # sonsuz, karekök
import heapq                                  # öncelik kuyruğu (A*'taki gibi)

INF = math.inf                                # "sonsuza kadar"
YONLER = ((1, 0), (-1, 0), (0, 1), (0, -1))   # 4 yön: sağ, sol, aşağı, yukarı; her adım 1 kare sürer


def guvenli_araliklar(kareler, x, y):
    """(x, y) hücresinin boş olduğu kesintisiz zaman dilimleri: [(baş, bitiş), ...] (kare).
    kareler[t][y][x] True = t. karede dolu. Son kareden sonra dünya son kare gibi kalır (güvenli taraf)."""
    araliklar = []                            # bulunan güvenli aralıklar
    bas = None                                # açık bir boş dilim varsa başladığı kare
    for t, grid in enumerate(kareler):        # her kare için
        if not grid[y][x] and bas is None:    # boş ve yeni bir dilim başlıyor
            bas = t                           # dilimin başı
        elif grid[y][x] and bas is not None:  # dolu ve açık bir dilim vardı
            araliklar.append((bas, t))        # dilim t'de bitti (t artık dolu)
            bas = None                        # dilimi kapat
    if bas is not None:                       # son kareye kadar boş kaldıysa
        araliklar.append((bas, INF))          # sonsuza kadar güvenli
    return araliklar                          # hiç boş değilse boş liste = duvar

def sipp(kareler, bas, hedef):
    """SIPP: bas'tan hedefe en erken varış. -> ([((x, y), varış karesi), ...], açılan düğüm) ya da (None, açılan)."""
    satir, sutun = len(kareler[0]), len(kareler[0][0])        # ızgara boyu
    aralik = {}                                               # hücre -> güvenli aralıkları (bir kez hesapla)

    def araliklar(c):
        if c not in aralik:                                   # daha önce hesaplanmadıysa
            aralik[c] = guvenli_araliklar(kareler, c[0], c[1])
        return aralik[c]

    def h(c):
        return abs(c[0] - hedef[0]) + abs(c[1] - hedef[1])    # sezgisel: kalan en az adım (Manhattan)

    ilk = [k for k, (s, e) in enumerate(araliklar(bas)) if s <= 0 < e]   # 0. karede drone'un hücresi boş mu
    if not ilk:                                               # başlangıç dolu
        return None, 0
    baslangic = (bas, ilk[0])                                 # düğüm = (hücre, aralık numarası)
    g = {baslangic: 0}                                        # en erken varış zamanı
    ebeveyn = {baslangic: None}                               # yolu geri kurmak için
    kuyruk = [(h(bas), 0, baslangic)]                         # (f = g + h, g, düğüm)
    kapali = set()                                            # işi biten düğümler
    acilan = 0                                                # açılan düğüm sayısı (karşılaştırma için)
    while kuyruk:
        _, t, durum = heapq.heappop(kuyruk)                   # en umutlu düğüm
        if durum in kapali:                                   # zaten işlendi
            continue
        kapali.add(durum)
        acilan += 1
        hucre, k = durum                                      # hücre ve aralığı
        _, son_a = araliklar(hucre)[k]                        # bu aralık ne zaman bitiyor
        if hucre == hedef and son_a == INF:                   # hedefte ve sonsuza kadar güvende
            yol = []
            while durum is not None:                          # ebeveynleri geri yürü
                yol.append((durum[0], g[durum]))
                durum = ebeveyn[durum]
            return yol[::-1], acilan                          # baştan sona
        for dx, dy in YONLER:                                 # 4 komşu
            komsu = (hucre[0] + dx, hucre[1] + dy)
            if not (0 <= komsu[0] < sutun and 0 <= komsu[1] < satir):   # ızgara dışı
                continue
            for j, (bas_b, son_b) in enumerate(araliklar(komsu)):   # komşunun her güvenli aralığı
                varis = max(t + 1, bas_b + 1)                 # en erken varış (gerekirse bekle)
                if varis > son_a - 1 or varis > son_b - 1:    # bekleyemiyorsun ya da varınca dolu
                    continue
                yeni = (komsu, j)
                if varis < g.get(yeni, INF):                  # daha erken bir yol bulduk
                    g[yeni] = varis
                    ebeveyn[yeni] = durum
                    heapq.heappush(kuyruk, (varis + h(komsu), varis, yeni))
    return None, acilan                                       # yol yok

