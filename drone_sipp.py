"""drone_sipp.py: zamanlı planlama, SIPP (E-6). ROS'suz, saf Python. Özet: docs/E-6_sipp_ozet.md"""
import math                                   # sonsuz, karekök
import heapq                                  # öncelik kuyruğu (A*'taki gibi)
import numpy as np                            # hızlı ızgara işlemleri (büyük harita için)

INF = math.inf                                # "sonsuza kadar"
YONLER = ((1, 0), (-1, 0), (0, 1), (0, -1))   # 4 yön: sağ, sol, aşağı, yukarı; her adım 1 kare sürer
UFUK_ADIM = 10      # (adım) SIPP'e kaç adım ilerisini tahminden verelim
ADIM_KARE = 2       # (kare) SIPP'in 1 adımı takipçinin kaç karesi (drone 1 hücreyi bu kadar karede geçer)
TAHMIN_PAY = 1      # (hücre) tahmin edilen engelin etrafına her zaman eklenen pay
BUYUME = 0.25       # (hücre/adım) ileriye gittikçe tahmin bu kadar şişer (hız hatasına karşı, güvenli taraf)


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

def sisir(maske, r):
    """maske'yi her yöne r hücre büyüt (8 komşu, kare şeklinde). Döngüsüz numpy kaydırma."""
    out = maske.copy()                        # orijinali bozma
    for _ in range(r):                        # her turda 1 hücre büyüt
        b = out.copy()                        # yeni hal
        b[1:] |= out[:-1]                     # aşağı kaydır
        b[:-1] |= out[1:]                     # yukarı kaydır
        b[:, 1:] |= b[:, :-1].copy()          # sağa kaydır (çaprazlar da gelir)
        b[:, :-1] |= b[:, 1:].copy()          # sola kaydır
        out = b                               # bir tur bitti
    return out


def kareler_tahminden(duvar, izler, hucre, ufuk=UFUK_ADIM, adim=ADIM_KARE):
    """Takipçinin tahmininden SIPP kareleri: [ızgara_0, ..., ızgara_ufuk], ızgara[y][x] True = dolu.
    duvar: sabit engeller (ROWS x COLS). izler: points_at(h) -> [(x, y) piksel] veren nesneler (Track).
    hucre: 1 hücre kaç piksel. Tahmin kesin değil: s. adımda engel TAHMIN_PAY + BUYUME*s hücre şişirilir."""
    duvar = np.asarray(duvar, bool)           # liste de gelse numpy'a çevir
    satir, sutun = duvar.shape                # ızgara boyu (büyük harita da olur)
    kareler = []                              # sonuç
    for s in range(ufuk + 1):                 # her SIPP adımı için
        tahmin = np.zeros((satir, sutun), bool)   # bu adımda hareketli engellerin olacağı yer
        for iz in izler:                      # her hareketli engel
            p = np.asarray(iz.points_at(s * adim), float)   # s adım (s*adim kare) sonra pikselleri
            if len(p) == 0:                   # noktası yoksa geç
                continue
            cx = np.floor(p[:, 0] / hucre).astype(np.int64)  # piksel -> hücre sütunu
            cy = np.floor(p[:, 1] / hucre).astype(np.int64)  # piksel -> hücre satırı
            ic = (cx >= 0) & (cx < sutun) & (cy >= 0) & (cy < satir)   # harita içindekiler
            tahmin[cy[ic], cx[ic]] = True     # o hücreler dolu olacak
        r = TAHMIN_PAY + math.ceil(BUYUME * s)    # ileriye gittikçe daha geniş pay
        kareler.append(duvar | sisir(tahmin, r))  # sabit + şişirilmiş tahmin
    return kareler                            # son kareden sonra dünya son kare gibi kalır (sipp kuralı)

def karma_plan(yol, kareler):
    """D* Lite ana planlayıcı, SIPP yardımcı. yol: D* Lite rotası (drone'dan başlar), kareler: kareler_tahminden.
    -> (plan, mod). plan: her adımda bir hücre (bekleme = aynı hücre tekrar). mod: 'dstar' | 'sipp' | 'kacis'."""
    if not yol:                               # D* Lite yol bulamadı
        return None, "yok"
    ufuk = len(kareler) - 1                   # son tahmin adımı

    def dolu(t, c):                           # t. adımda c hücresi dolu mu (ufuktan sonra son kare gibi)
        return bool(kareler[min(t, ufuk)][c[1]][c[0]])

    son = len(yol) - 1                        # rotanın son indeksi
    cakisma = None                            # D* rotası ilk hangi adımda engele çarpıyor
    for s in range(ufuk + 1):                 # ufuk boyunca her adım
        a, b = yol[min(s, son)], yol[min(s + 1, son)]   # s'de a'dan b'ye geçiyoruz (hedefte bekler)
        if dolu(s, a) or dolu(s + 1, a) or dolu(s, b) or dolu(s + 1, b):   # temkinli: ikisi de iki anda boş olmalı
            cakisma = s                       # çakışma bulundu
            break
    if cakisma is None:                       # tahmine göre engel yok
        return yol, "dstar"                   # D* Lite rotası aynen kalır
    for j in range(cakisma + 1, son + 1):     # çakışmadan sonra rotada güvenli bir buluşma noktası ara
        if not dolu(ufuk, yol[j]):            # ufukta da boşsa (SIPP hedefi sonsuza kadar boş olmalı)
            break
    else:                                     # rotada hiç uygun nokta yok
        return kacis(yol, kareler), "kacis"
    parca, _ = sipp(kareler, yol[0], yol[j])  # sadece bu kısa parça için SIPP
    if parca is None:                         # SIPP de yol bulamadı
        return kacis(yol, kareler), "kacis"
    plan = [parca[0][0]]                      # SIPP çıktısını adım adım hücre listesine aç
    for (c1, t1), (c2, t2) in zip(parca, parca[1:]):
        plan += [c1] * (t2 - t1 - 1)          # beklenen adımlar: aynı hücre tekrar
        plan.append(c2)                       # sonra bir sonraki hücre
    return plan + list(yol[j + 1:]), "sipp"   # buluşma noktasından sonra D* rotasına geri dön


def kacis(yol, kareler):
    """SIPP çare bulamadı: olduğu yerde bekleme (engel üstüne gelebilir). Kendisi + 4 komşudan
    en geç dolacak olanına geç; eşitse hedefe yakın olan. -> [şimdiki hücre, gidilecek hücre]"""
    ufuk = len(kareler) - 1                   # son tahmin adımı
    satir, sutun = len(kareler[0]), len(kareler[0][0])   # ızgara boyu
    x, y = yol[0]                             # drone'un hücresi
    hedef = yol[-1]                           # nihai hedef
    en_iyi, en_iyi_puan = (x, y), None        # şimdilik en iyisi: yerinde kal
    for dx, dy in ((0, 0),) + YONLER:         # bekle + 4 yön
        c = (x + dx, y + dy)                  # aday hücre
        if not (0 <= c[0] < sutun and 0 <= c[1] < satir):   # harita dışı
            continue
        ilk = next((t for t in range(1, ufuk + 1) if kareler[t][c[1]][c[0]]), INF)   # ilk dolacağı adım (duvar = 1)
        puan = (ilk, -(abs(c[0] - hedef[0]) + abs(c[1] - hedef[1])))   # önce geç dolan, sonra hedefe yakın
        if en_iyi_puan is None or puan > en_iyi_puan:   # daha iyi aday
            en_iyi, en_iyi_puan = c, puan
    return [yol[0], en_iyi]                   # bir adımlık kaçış