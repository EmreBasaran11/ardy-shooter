# ARDY Shooter - Mustafa Emre Başaran

## Proje
- Rol: Shooter
- Ekip arkadaşı (Escaper): (Eklenecek)
- YouTube Demo: (Eklenecek)

## Gereksinimler
- N8RO 3.0.934+, N8RO Lens, Lens SDK, ARDY paketi
- N8RO yolu: `C:\N8RO` (`vision/config.py` ve `plugin/Config.h` içinde tek sabitte tanımlıdır)
- Visual Studio 2026 (C++ x64), Python 3, `pip install -r vision/requirements.txt`

## Plugin'in derlenmesi
1. `C:\N8RO` klasöründe: `call setup.cmd`
2. `dev\samples\sim\new-sim-plugin.cmd ardy-shooter sim-plugin`
3. `plugin/` içindeki `.h` dosyalarını `include/`, `.cpp` dosyasını `src/` altına kopyalayıp `.vcxproj` dosyasına ekleyin.
4. `SimPlugin.h` ve `SimPlugin.cpp` dosyalarına `ShooterController` bağlantısını ekleyin.
5. `Release | x64` ile derleyin ve Plugin Manager'da etkinleştirin.

## Mesaj sözleşmesi
- TCP Port: `47000`, UDP Vision Port: `127.0.0.1:47010`
- `ardy/shooter/state` (10 Hz): `lat`, `lon`, `altM`, `headingDeg`, `speedMps`, `timestamp`
- `ardy/escaper/state` (10 Hz): `lat`, `lon`, `altM`, `headingDeg`, `speedMps`, `timestamp`
- `ardy/shooter/shot` (her atışta): `timestamp`, `hit`, `bearingDeg`, `rangeM`, `confidence`
- `game/control` (olay anında): `command`, `roundSeconds`

## Sahnenin hazırlanması / Çalıştırma / Değerlendirme / AI ajanı kullanımı
(Video, GLB ve 10 koşum testi tamamlanınca eklenecek.)