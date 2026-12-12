"""
Y-4: santiye.sdf'ten santiye_y4.sdf üret. Tek kaynak santiye.sdf: şantiyeyi değiştirince bunu yeniden çalıştır.

Neden ayrı dünya? Gazebo'nun Label eklentisi derisiz oyuncuları (kutu şeklindeki actor) etiketlemiyor: kamyon,
vinç kolu ve bisiklet Y-4 görüntülerinde etiketsiz kalıyordu ("arka plan" diye yanlış öğretir). Y-4 dünyasında bu üçü
etiketli SABİT model; y4_kaydet.py her kareden önce onları rastgele yerlere taşır. İnsan derili oyuncu, yürümeye devam eder.
K-3 / K-4 uçuşları ana santiye.sdf'i kullanır, bu dosyadan etkilenmez.

Çalıştır:  python sim/scripts/y4_dunya.py      (sim/worlds/santiye_y4.sdf'i yazar)
"""
import os                                     # dosya yolları
import xml.etree.ElementTree as ET            # SDF bir XML dosyası

DUNYALAR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "worlds")
KAYNAK = os.path.join(DUNYALAR, "santiye.sdf")
HEDEF = os.path.join(DUNYALAR, "santiye_y4.sdf")
AD = "santiye_y4"                             # dünya adı = dosya adı (PX4 böyle arar)
SILINECEK = ("kamyon_1", "vinc_kol", "bisiklet_1")   # derisiz oyuncular: etiket almıyor

ETIKET = '<plugin filename="gz-sim-label-system" name="gz::sim::systems::Label"><label>{}</label></plugin>'
EKLENECEK = [  # S-5: Gazebo etiketi = sınıf + 1. Başlangıç yerleri y4_kaydet tarafından her karede değiştirilir.
    f"""<model name="y4_kamyon"><static>true</static><pose>60 0 2 0 0 1.5708</pose>{ETIKET.format(4)}
      <link name="govde"><visual name="v"><geometry><box><size>8 3 4</size></box></geometry>
        <material><ambient>0.9 0.7 0.1 1</ambient><diffuse>0.9 0.7 0.1 1</diffuse></material></visual></link></model>""",
    f"""<model name="y4_vinc_kol"><static>true</static><pose>40 5 24.5 0 0 0</pose>{ETIKET.format(1)}
      <link name="govde"><visual name="v"><geometry><box><size>20 1 1</size></box></geometry>
        <material><ambient>0.9 0.5 0.1 1</ambient><diffuse>0.9 0.5 0.1 1</diffuse></material></visual></link></model>""",
    f"""<include><uri>https://fuel.gazebosim.org/1.0/athackst/models/bicycle</uri><name>y4_bisiklet</name>
      <pose>70 0 0 0 0 0</pose><static>true</static>{ETIKET.format(4)}</include>""",   # bütün model: desen (bike.png) de gelir
]


def main():
    with open(KAYNAK, encoding="utf-8-sig") as f:             # santiye.sdf başında BOM var
        kok = ET.fromstring(f.read())
    dunya = kok.find("world")
    dunya.set("name", AD)                                      # dünya adı = dosya adı
    for oyuncu in list(dunya.findall("actor")):
        if oyuncu.get("name") in SILINECEK:
            dunya.remove(oyuncu)                               # etiketsiz kalan oyuncular çıkar
    dunya.insert(0, ET.Comment(" BU DOSYA URETILDI: python sim/scripts/y4_dunya.py (kaynak santiye.sdf). Elle degistirme. "))
    for xml in EKLENECEK:
        dunya.append(ET.fromstring(xml))                       # etiketli sabit modeller
    ET.indent(kok, space="  ")
    with open(HEDEF, "w", encoding="utf-8", newline="\n") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(kok, encoding="unicode") + "\n")
    adlar = [e.get("name") or e.findtext("name") for e in dunya if e.tag in ("model", "actor", "include")]
    print(f"{os.path.normpath(HEDEF)} yazildi. Nesneler: {', '.join(adlar)}")


if __name__ == "__main__":
    main()
