# EE 423 — ESP32 RGB Laser 2D Projection System

ESP32 DevKit V1 tabanlı, çift step motorlu (X ekseni 6 yüzeyli poligon ayna + Y ekseni salınım aynası) ve 3 kanallı (RGB) donanımsal PWM kontrollü 2D lazer projeksiyon sistemi.

<!-- Düzenek fotoğrafı ve demo kaydı eklendiğinde aşağıdaki satırları aktif edebilirsiniz:
![Setup](media/setup.jpg)
![Demo](media/demo.gif)
-->

## Özellikler

- **Wi-Fi'siz, düşük gecikmeli tarama:** X ve Y motorları ESP32 donanım timer kesmeleri (`IRAM_ATTR`) ile sürülür; dahili HSYNC/VSYNC zamanlaması jitter olmadan çalışır.
- **Yumuşak hızlanma ve salınım:** X ekseni 20 RPM'den 1900–2500 RPM bandına kademeli rampa ile çıkar; Y ekseni 40 kHz sabit tick tablosuyla yumuşak yön değişimi yapar.
- **6 kademeli donanımsal PWM lazer kontrolü (`0–5`):** 40 kHz LEDC PWM ile kesik çizgi veya titreme olmadan parlaklık ve renk karışımı kontrolü sağlar (`pwmfreq` ile çalışma anında ayarlanabilir).
- **Eşzamanlı çalışma + otomatik test/demo modları:** 30 saniyelik tam sistem testi (`test30`) ve kesintisiz sunum/demo pratiği (`demo`) tek seri komutla başlatılır.
- **İzole güç mimarisi:** Motorlar (`20V`), ESP32 lojiği (`3.3V`) ve RGB lazerler (`5V` harici) birbirinden ayrılmış; tüm dönüş hatları Yıldız Toprak (Star GND) ile birleştirilmiştir.
- **Çekirdek uyumluluğu:** Harici kütüphane gerektirmez; Arduino-ESP32 `2.x`, `3.x` ve `4.x` sürümleriyle uyumludur.

---

## Donanım ve Pin Bağlantıları (ESP32 DevKit V1)

| Bileşen / Sinyal | ESP32 Pini | GPIO | Notlar |
| :--- | :---: | :---: | :--- |
| Ortak `EN` (X & Y DRV8825) | `D4` | 4 | Aktif-LOW (`LOW`=kilitli, `HIGH`=serbest; sökülürse sürekli aktif) |
| X-DRV8825 `STEP` / `DIR` | `D22` / `D23` | 22 / 23 | `1/2` mikrostep (sadece `M0` takılı, `M1`/`M2` boşta) |
| Y-DRV8825 `STEP` / `DIR` | `RX2` / `TX2` | 16 / 17 | `1/32` mikrostep (`M0 + M1 + M2` takılı) |
| Kırmızı Lazer (`Q1` 2N2222A) | `D18` | 18 | Low-side anahtarlama (`150 Ω` baz direnci) |
| Yeşil Lazer (`Q2` 2N2222A) | `D19` | 19 | Low-side anahtarlama (`150 Ω` baz direnci) |
| Mavi Lazer (`Q3` 2N2222A) | `D21` | 21 | Low-side anahtarlama (`150 Ω` baz direnci) |

### Güç Mimarisi (2 × 830'luk Breadboard)

- **BB-1 Sol Ray (`+20V / GND`):** Motor güç kaynağı (`VMOT`). Her DRV8825 `VMOT–GND` pininin hemen dibinde `100 µF (25V+)` dekuplaj kondansatörü bulunur.
- **BB-1 Sağ Ray (`+3.3V / GND`):** Yalnızca ESP32 `3V3` çıkışından beslenir ve X/Y DRV8825 `SLP`, `RST` ve mikrostep pinlerini sürer. Lazer beslemesine bağlı değildir.
- **BB-2 Güç Rayları (`+5V Harici / GND`):** Kırmızı, Yeşil ve Mavi lazerler ESP32 `3V3`/`VIN` pinlerinden tamamen ayrılarak harici **`5V` (≥ 2–3A)** güç kaynağıyla beslenir. Ray üzerinde `100–470 µF (16V+)` kondansatör kullanılır.
- **Yıldız Toprak (Star GND):** `20V` motor PSU `−`, harici `5V` lazer PSU `−`, ESP32 `GND` ve üç `2N2222A` transistörünün emiter (`E`) bacakları kısa kablolarla ortak `GND` noktasında birleştirilir.

Detaylı malzeme listesi ve montaj kontrol adımları için [`hardware/bom.md`](hardware/bom.md) dosyasına bakın.

---

## Kurulum ve Çalıştırma

1. Arduino IDE'de **Boards Manager** üzerinden **esp32 by Espressif Systems** paketini kurun.
2. **Tools → Board** menüsünden **ESP32 Dev Module** (veya **DOIT ESP32 DEVKIT V1**) seçin.
3. `firmware/ee423_laser_projector/ee423_laser_projector.ino` dosyasını açıp karta yükleyin.
4. **Serial Monitor** penceresini **`115200 baud`** ve satır sonunu **`Newline`** (veya `Both NL & CR`) olarak ayarlayın.
5. Emniyet için sistem açılışta motor ve lazerleri kapalı bekletir; başlatmak için `test30`, `demo` veya `go` komutunu gönderin.

---

## Seri Port Komutları

| Komut | Açıklama |
| :--- | :--- |
| `go` / `s` | X+Y motorları başlat / Acil durdur (motor ve lazerleri anında kapatır) |
| `test30` | 30 sn tam sistem testi (R/G/B `1→5` kademeler, renk karışımı, desen, yazı) |
| `demo` | Sürekli sunum / demo pratiği döngüsünü aç / kapat |
| `x` / `y` | X veya Y eksenini tek tek başlat / durdur |
| `rpm N` | X hedef hızı RPM cinsinden ayarla (örn. `rpm 1900`, `rpm 2200`) |
| `rampa` | X hızlanma rampasını `NORMAL` / `YAVAS` arasında değiştir |
| `yhz N` / `yaci N` | Y tarama hızı (`400..8000 Hz`) / Y salınım açısı (`20..600` adım) |
| `yyum` | Y dönüş yumuşatma tablosunu aç / kapat |
| `r N` / `g N` / `b N` | Tek kanal güç kademesi (`0` kapalı, `1–5` arası `%20–%100`) |
| `rgb R G B` | Üç kanalı tek seferde ayarla (örn. `rgb 5 3 0`) |
| `max R G B` | Kanal üst PWM tavanı (`0..255`, optik güç eşitleme için) |
| `pwmfreq N` | Donanımsal PWM frekansını değiştir (`1000..150000 Hz`, varsayılan `40000`) |
| `beam` / `text` / `pat` / `loff` | Sabit ışın / Yazı projeksiyonu / Çerçeve+X deseni / Lazerleri kapat |
| `txt METIN` | Projeksiyon yazısını değiştir (örn. `txt EE 423`) |
| `scroll` / `mx` / `fy` | Kayan yazı / Yatay aynalama / Dikey tersleme aç-kapa |
| `off N` / `pw N` | Yatay başlangıç ofseti (`µs`) / Piksel genişliği (`µs`) |
| `st` / `h` | Anlık sistem durumunu / komut listesini yazdır |

---

## Kalibrasyon ve Sorun Giderme İpuçları

- **PWM frekansı ve düşük kademeler:** Dahili sürücü devresi olan lazer modülleri 40 kHz PWM'de düşük seviyelerde (`1–2`) sönük kalırsa yeniden yükleme yapmadan `pwmfreq 5000` veya `pwmfreq 10000` komutunu deneyin.
- **Renk eşitleme:** Farklı dalga boylarındaki lazerlerin parlaklığını veya optik gücünü eşitlemek için `max R G B` (örn. `max 255 180 255`) komutunu kullanın.
- **Mavi lazer odak ve akım:** 450 nm mavi diyotların ileri gerilimi (~4.0–4.5 V) kırmızı/yeşilden yüksek olduğu için `5V` hattında yüksek seri direnç (`47–100 Ω`) diyotu eşik altında bırakabilir. Odak ayarı mutlaka düşük güçte (`beam` + `rgb 0 0 1`), motorlar kapalıyken ve koruyucu gözlükle yapılmalıdır.

---

## Depo Yapısı

```text
ee423-esp32-rgb-laser-projector/
├── firmware/
│   └── ee423_laser_projector/
│       └── ee423_laser_projector.ino
├── hardware/
│   └── bom.md
├── media/
├── docs/
├── .gitignore
├── LICENSE
└── README.md
```

---

## Güvenlik Uyarısı

> Bu sistem yüksek yoğunluklu lazer diyotları (450 nm / 520 nm / 650 nm) kullanır. Optik hizalama, odak ayarı ve tüm testler sırasında uygun dalga boyuna korumalı lazer gözlüğü kullanın; doğrudan veya aynadan yansımış ışına bakmayın.

## Lisans

Bu proje [MIT Lisansı](LICENSE) altında lisanslanmıştır.
