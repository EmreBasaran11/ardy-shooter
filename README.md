# ARDY Shooter - Mustafa Emre Başaran

## Proje
- **Rol:** Shooter
- **Ekip arkadaşı (Escaper):** (Eklenecek)
- **Demo Video (YouTube):** (Eklenecek)
- **3B Park Modeli (`arena.glb`):** (Harici indirme bağlantısı eklenecek; dosya repoda tutulmaz)

## Gereksinimler
- N8RO 3.0.934+, N8RO Lens, Lens SDK ve ARDY paketi
- Visual Studio 2026 (C++ x64) ve Python 3 (`pip install -r vision/requirements.txt`)
- `N8RO_ROOT` tek sabit kuralı: `C:\N8RO` yolu yalnızca `plugin/Config.h` (`kN8roRoot`) ve `vision/config.py` (`N8RO_ROOT`) içinde birer kez tanımlıdır.

## Pluginin derlenmesi
1. `C:\N8RO` klasöründe `call setup.cmd` çalıştırın.
2. `dev\samples\sim\new-sim-plugin.cmd ardy-shooter sim-plugin` ile iskelet projeyi oluşturun.
3. Bu repodaki `plugin/*.h` dosyalarını iskeletin `include/` klasörüne, `plugin/ShooterController.cpp` dosyasını `src/` klasörüne kopyalayıp `.vcxproj` projesine ekleyin.
4. İskelet dosyalarında elle yapılan bağlantılar:
   - `include/SimPlugin.h` satır 9: `#include "ShooterController.h"`
   - `include/SimPlugin.h` satır 35: `ardy::shooter::ShooterController controller_;`
   - `src/SimPlugin.cpp` satır 21 ve 32: plugin kimliği `"ardy-shooter"` olarak ayarlanır
   - `src/SimPlugin.cpp` satır 34: `controller_.initialize(context);`
   - `src/SimPlugin.cpp` satır 45: `controller_.onTickFrame(dt);`
   - `src/SimPlugin.cpp` satır 49: `controller_.shutdown();`
5. `Release | x64` yapılandırmasında derleyin (`ardy-shooter.dll` otomatik olarak `C:\N8RO\userPlugins\sim` altına kopyalanır) ve N8RO Plugin Manager üzerinden etkinleştirin.

## Sahnenin hazırlanması
- Park modeli `arena.glb`, `C:\N8RO\data\resources\3dModels\` klasörüne kopyalanır.
- Sahne merkez koordinatı: `40.140035, 33.069768` (30x30 m alan sınırları: enlem `40.139865..40.140135`, boylam `33.069563..33.069917`).
- 3B Görüntüleyicide ARDY (`ARDY Human`) açık alana yerleştirilir ve `Share as Simulation Entity` etkinleştirilir.
- Rakip vekili (`EscaperProxy`) sahneye eklenir; konumu TCP üzerinden gelen `ardy/escaper/state` mesajıyla güncellenir.
- N8RO LENS üzerinde `ARDY Human` için `Sample Day Camera` başlatılır; parlamayı engellemek için otomatik pozlamada `Hedef parlaklık ~%5`, `En uzun enstantane ~0.1 ms` kullanılır.

## Mesaj sözleşmesi
- **İki bilgisayar arası (TCP):** `47000`
- **Yerel görüntü tespiti (UDP):** `127.0.0.1:47010`
- `ardy/shooter/state` (10 Hz): `lat`, `lon`, `altM`, `headingDeg`, `speedMps`, `timestamp`
- `ardy/escaper/state` (10 Hz): `lat`, `lon`, `altM`, `headingDeg`, `speedMps`, `timestamp`
- `ardy/shooter/shot` (ateş anında): `timestamp`, `hit`, `bearingDeg`, `rangeM`, `confidence`
- `game/control` (tur kontrolü): `command` (`start` / `reset` / `stop`), `roundSeconds`

## Çalıştırma
1. İki bilgisayarda aynı yerel ağ üzerinden TCP `47000` güvenlik duvarı iznini açın (`New-NetFirewallRule -DisplayName ... -Protocol TCP -LocalPort 47000 -Action Allow`).
2. `plugin/Config.h` içindeki `kPeerConnectAddress` alanına Escaper bilgisayarının IPv4 adresini (`tcp://<IP>:47000`) yazıp derleyin.
3. N8RO simülasyonunu başlatın, ARDY karakterini paylaşıma açın ve N8RO LENS kamerasını çalıştırın.
4. Komut isteminde `python vision/detect.py --source sdk` komutunu başlatın.
5. OpenCV penceresinde `N` tuşu iki bilgisayarda eşzamanlı yeni 5 dakikalık tur (`start`) başlatır, `X` tuşu turu durdurur, `Esc` tespit betiğini kapatır.

## Değerlendirme
- Koşum kayıtları `kN8roRoot` altındaki `\logs\shooter_runs.csv` dosyasına yazılır (`round,timestamp,duration_s,shots,outcome`).
- 10 koşum sonuç tablosu (iki bilgisayar testinden sonra doldurulacaktır):

| Koşum | Süre (sn) | Atış | Sonuç |
| :---: | :---: | :---: | :---: |
| 1-10 | (Eklenecek) | (Eklenecek) | (Eklenecek) |

## AI ajanı kullanımı
- C++ eklenti mimarisi, N8RO SDK mesajlaşma/yönerge entegrasyonu, OpenCV tespit eşiklemesi, hata ayıklama ve dokümantasyon taslağı aşamalarında yapay zekâ asistanından destek alınmıştır.
- Tüm derleme, sahne yerleştirme, LENS pozlama ayarı ve simülasyon testleri yerel ortamda elle doğrulanmıştır.
