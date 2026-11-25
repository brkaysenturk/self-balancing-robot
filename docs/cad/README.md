# Şasi Çizimleri ve Kesim Kılavuzu (`docs/cad/`) — 150 × 100 mm (5 mm Dekota)

[SVG şablonu](pleksi_kesim_sablonu.svg),
[DXF çizimi](pleksi_katmanlari.dxf) ve
[1:1 A4 PDF kesim şablonu](dekota_kesim_sablonu_1e1_A4.pdf),
[generate_chassis.py](generate_chassis.py) ve
[generate_printable_pdf.py](generate_printable_pdf.py)
ile aynı milimetre geometrisinden üretilir.

```text
python docs/cad/generate_chassis.py
python docs/cad/generate_chassis.py --check
python docs/cad/generate_printable_pdf.py
```

Üretici yalnız Python standart kütüphanesini kullanır (A4 PDF için `matplotlib`). SVG fiziksel sayfası
350 × 285 mm, viewBox birimi 1 mm'dir. Baskıda yüzde 100 ölçek kullanın ve
sayfaya sığdırmayı kapatın; kontrol çubuğu 50 mm olmalıdır. DXF birimi mm'dir.
SVG ekran gösterimindeki yakınlaştırma fiziksel baskı ölçeği değildir.
SVG, DXF ve 1:1 A4 PDF'in tamamı **gerçek üstten bakış (TRUE TOP VIEW: `+Y` ön yukarı, `+X` sağ)** yönündedir.

> **Önemli Malzeme Uyarısı (5 mm Beyaz Dekota / PVC Köpük):** Dekota PVC esaslıdır; **kesinlikle lazer kesime verilmemelidir** (zehirli klor/HCl gazı açığa çıkarır). İmalat için [1:1 A4 PDF şablonunu](dekota_kesim_sablonu_1e1_A4.pdf) plaka üzerine yapıştırıp maket bıçağı / matkap ile elde kesiniz veya CNC router kullanınız.

## Mekanik ölçüler

- Dört plaka: 150 × 100 mm, köşe yarıçapı 5 mm; **5 mm Beyaz Dekota**.
- Tij delikleri: M4 (çap 4.4 mm delik), kenarlardan **8 mm** içeride (`5.8 mm` et kalınlığı, `Ø9 mm` M4 pul payı); merkezleri `X = +/- 67 mm`, `Y = +/- 42 mm`.
- Katman 1–3 dikey kablo geçişi: **36 × 12 mm**; sol arka köşeden merkez `(75, 11)` mm (`X = 0, Y = -39 mm`). Katman 4 yekpare (deliksiz) bırakılmıştır.
- Tekerlek çapı 85 mm, kalınlığı 35 mm, merkezden merkeze iz genişliği 190 mm.
  İç açıklık 155 mm'dir; 150 mm plaka ile her yanda 2.5 mm boşluk kalır.
  Fiziksel motor/şaft/braket yerleşimi bu iz genişliğini sağlamalıdır.
- Katman yükseklikleri taban plaka merkezine göre: 0, 35, 75 ve 115 mm.
  Webots'ta mil ekseninden plaka merkezlerine: 8, 43, 83 ve 123 mm.
- Dört plaka 350 × 285 mm çizim sayfasında yerleşir; 350 × 500 mm Dekota tabakası yeterlidir.

## Katmanlar ve işleme ayrımı

| DXF katmanı / SVG rengi | İşlem |
| --- | --- |
| `CUT_OUTLINE` / lacivert | Dış kontur kesimi (150 × 100 mm, R5) |
| `CUT_HOLES` / kırmızı | Tij (Ø4.4), 36 × 12 mm kablo bacası (Katman 1–3), 4 × 18 mm kayış yarığı, switch, sigorta ve LED açıklıkları |
| `REFERENCE` / kesikli yeşil-mor-amber | Yerleşim işareti; kesilmez, DXF'te varsayılan olarak dondurulmuştur |
| `POCKET` / kesikli amber | Kasetin 80 × 26 mm iç sınırı; kesilmez, DXF'te dondurulmuştur |

CAM/router aktarımında yalnız `CUT_OUTLINE` ve `CUT_HOLES` seçilmelidir.

1. **Taban (Katman 1):** Alt-montaj JGB37 L-braket referansları (`18 × 44 mm`), merkez `TB6612FNG` (`20 × 17 mm`), sol ve sağ yanında `2` adet 5'li tırnaklı WAGO 221-415 (`19 × 30 mm`: sol `3.3 V`, sağ `GND`), ön orta kenara sıfır `TCRT5000` (2.5 cm yakınlık sensörü, `14 × 32 mm`) ve ön kenara sıfır iki adet `15 × 6 mm` şarj pedi (`PAD +/-`, `TCRT5000`'e `10.5 mm` mesafeli). Kart/braket montaj delikleri fiziksel parçadan ölçülmeden kesilmez.
2. **Güç (Katman 2):** `19 × 13 mm` KCD11 switch deliği (**5 mm Dekota kalınlığında switch yan tırnaklarının oturması için arka yüzeyden 2–2.5 mm inceltme/yuva açılmalıdır**), çap `12.2 mm` sigorta deliği, `58 × 74 mm` merkezlenmiş 3S 18650 batarya alanı, dört adet `4 × 18 mm` dikey cırt bant yarığı, sol kanatta `2` adet 5'li tırnaklı WAGO 221-415 (`19 × 30 mm`: `+12 V` ve `Ana GND` dağıtımı) ve sağ tarafta `37 × 60 mm` XL4016 regülatör (alüminyum soğutucu ve M3 yükseltme/spacer ile montaj).
3. **Kontrol (Katman 3):** Kablo bacası ile `MPU-6050` arasında `1` adet 5'li tırnaklı WAGO 221-415 (`30 × 19 mm`: `3.3 V` üst dağıtım; sensör `GND`'leri ESP32'nin kendi `GND` pinlerinden alınır), tam merkez `MPU-6050` (`X=0, Y=0`), önünde shield'sız çıplak **ESP32 DevKit V1** (`55 × 28 mm`, yanlarda USB kablosu için açık erişim) ve ön kenarda 85 mm aralıklı 2x `TSOP2238` referansları. TSOP2238 daireleri kesim deliği değildir; tutucu ve optik pencere fiziksel parçaya göre ayrıca sabitlenir. Pinler: `1 OUT`, `2 VS`, `3 GND`; 3.3 V besleme uygunluğu alınan parçanın veri sayfasıyla doğrulanır.
4. **Tavan (Katman 4):** Katman 4 yekpare plaka olup **kablo bacası deliği içermez**. Ön kenar ortasında çap `5 mm` durum LED deliği ve merkezde `80 × 26 mm` ilaç kaset iç sınırı yer alır. Kaset, sağlam plaka üzerine ayrı çerçeveyle yapılır; tam kesim yapılmaz.

Dosyalar ölçü bakımından eşdeğerdir; elektronik kart ayak izleri, TSOP tutucusu ve şaft montajı için fiziksel numune onayı yerine geçmez.
