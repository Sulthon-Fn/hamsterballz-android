# Hamsterball Native Port (v0.1)

Port lintas platform berbasis **Pure C++20 + SDL3 + OpenGL ES 3.0** untuk *Hamsterball*, menargetkan **Desktop 64-bit** dan **Android ARM64 (`arm64-v8a`)** tanpa ketergantungan Windows API, DirectX, BASS, maupun *physics engine* pihak ketiga.

> **Portable Assets:** Aset game bersih (`assets/`: `RaceData.xml`, `Jukebox.xml`, `Data/`, `Fonts/`, `Levels/`, `Meshes/`, `Sounds/`, `Textures/`) kini sudah dibundel langsung di repositori ini agar pengembangan Desktop lintas PC cukup `git clone` dan langsung siap build & tes (tanpa Git LFS). Untuk Android, `SetupActivity` tetap mendukung impor `hamsterball_assets.zip` via Storage Access Framework.

---

## Quick Start di PC Baru (MSYS2 UCRT64)

Buka shell **MSYS2 UCRT64**, lalu jalankan:

```bash
git clone https://github.com/Sulthon-Fn/hamsterballz-android.git
cd hamsterballz-android
./dev.sh setup
./dev.sh run
```

Perintah praktis lainnya:
- `./dev.sh build` — Build paralel preset `msys2-headless` dan `msys2-desktop`
- `./dev.sh test` — Jalankan seluruh suite CTest di kedua preset
- `./dev.sh race <1..15>` — Build inkremental lalu langsung uji lintasan tertentu (contoh: `./dev.sh race 7`)

---

## Status Fitur Saat Ini (`v0.1`)

- **Milestone 1 — Asset Loaders & OpenGL ES 3.0 Renderer**
  - `BinaryReader` little-endian *bounds-checked* yang aman untuk ARM64 (0 *raw struct read*).
  - Parser biner `.MESHWORLD` dan `.MESH` terverifikasi *exact-EOF* beserta CLI inspector (`meshworld_inspect`, `mesh_inspect`) dan ekspor OBJ.
  - Renderer OpenGL ES 3.0 (`#version 300 es`) dengan *case-insensitive texture cache* (`.jpg`, `.png`, `.bmp`), 3-pass rendering (Opaque, Translucent/Glass, Decal), serta mode `FreeCamera` untuk inspeksi.
- **Milestone 2 — Native Ball Physics, Collision, Camera, & Touch Controls**
  - Fisika bola native *fixed-timestep* 100 Hz (`BallPhysics`), kolisi swept-sphere terhadap octree/triangle `.MESHWORLD` (`CollisionWorld`), pantulan dinding, deteksi trigger (`E:NODIZZY`, `E:LIMIT`, `N:GOAL`), serta fall-off & respawn `SAFESPOT`.
  - `FollowCamera` dengan dukungan spline `CameraLocus` + transformasi visual `Sphere.MESH` transparan dan `Hamster-Waiting`/`Trot1..3.MESH`.
  - `InputMapper` terpadu: Keyboard (`WASD`/Panah), Mouse relatif, Gamepad SDL3, serta **Touch Trackpad relatif Android** (geser layar untuk menggulirkan bola, ketuk sudut kiri atas **`RESET`** atau tap dua jari cepat untuk reset bola, ketuk sudut kanan atas **`CAM`** untuk beralih `FollowCamera`/`FreeCamera`).
- **Milestone 3 & Visual Polish**
  - Loop balapan lengkap 15 lintasan (`RaceData.xml`), `RaceMode`, anti-skip respawn, virtual analog stick & HUD autentik (`Fonts/`), audio SDL3 (`stb_vorbis` + `libopenmpt`), *dynamic entities* & kolisi platform dinamis, serta upgrade visual GLES 3.0 (mipmap + anisotropic filtering, backdrop per race, bayangan dinamis bola).
- **Android ARM64 Wrapper (`android/`)**
  - `SetupActivity` (launcher) dengan tombol **Import Assets (.ZIP)** via Android Storage Access Framework (SAF) yang mengekstrak aset ke penyimpanan internal (`SDL_GetPrefPath`) lalu otomatis membuka `GameActivity` (`SDLActivity`, `sensorLandscape`, fullscreen immersive).

---

## Menyiapkan Paket Aset Android (`hamsterball_assets.zip`)

Untuk memasang aset di Android, kompres folder aset dari folder `assets/` repositori ini (atau instalasi PC *Hamsterball* orisinal Anda) menjadi satu arsip ZIP bernama `hamsterball_assets.zip`:

```text
hamsterball_assets.zip
├── RaceData.xml
├── Jukebox.xml
├── Data/
├── Fonts/
├── Levels/
├── Meshes/
├── Sounds/
└── Textures/
```

- Importer Android bersifat **case-insensitive dan fleksibel**: struktur ZIP tetap terbaca baik jika folder-folder tersebut berada langsung di root ZIP maupun di dalam satu subfolder pembungkus.
- Untuk Desktop, viewer otomatis menemukan `assets/` baik dari direktori aktif (`./assets`) maupun relatif terhadap lokasi executable (`build/desktop/../../assets`), atau dapat di-override dengan flag CLI `--level`, `--textures`, dan `--meshes`.

---

## Build Desktop (CMake Presets + Ninja)

### 1. Headless CLI & Unit Tests (CTest)

```bash
cmake --preset msys2-headless
cmake --build --preset msys2-headless --parallel
ctest --preset msys2-headless
```

*(Secara manual tanpa presets: `cmake -S . -B build/headless -G Ninja -DCMAKE_BUILD_TYPE=Debug`.)*

### 2. Desktop Viewer (SDL3 + OpenGL ES 3.0)

```bash
cmake --preset msys2-desktop
cmake --build --preset msys2-desktop --parallel
ctest --preset msys2-desktop
```

Menjalankan viewer (otomatis menemukan `assets/`):

```bash
./build/desktop/hamsterball_viewer.exe --menu --touch-ui
```

Kontrol Desktop: `WASD`/Panah (gerak), `R` (reset bola ke titik start), `C` / `F1` (toggle `FollowCamera` ↔ `FreeCamera`), `T` (overlay trigger wireframe), klik kanan + drag (putar `FreeCamera`).

---

## Build Android ARM64 (`arm64-v8a`)

### Opsi A — Unduh APK dari GitHub Actions (Disarankan)

1. Buka tab **[Actions](https://github.com/Sulthon-Fn/hamsterballz-android/actions)** pada repositori ini.
2. Pilih run terbaru dari workflow **Build & Test (Desktop + Android ARM64)** yang berstatus hijau.
3. Unduh artifact **`hamsterball-port-arm64-debug`** berisi `app-debug.apk`.
4. Pasang APK pada perangkat Android ARM64 (Android 8.0 / API 26+), buka aplikasi, lalu ketuk **Import Assets (.ZIP)** dan pilih `hamsterball_assets.zip`.

### Opsi B — Build Lokal dengan Gradle & Android NDK

Prasyarat: **JDK 17**, **Android SDK** (`platforms;android-35`, `build-tools;35.0.0`), **CMake 3.22+**, dan **Android NDK** (mis. `27.2.12479018`).

```bash
cd android
./gradlew assembleDebug
```

Gradle akan otomatis menyinkronkan versi SDL3 (`HAMSTERBALL_SDL3_TAG` di `CMakeLists.txt`) untuk sumber Java `org.libsdl.app.*` dan library native `libSDL3.so` + `libmain.so`. Hasil APK berada di:

```text
android/app/build/outputs/apk/debug/app-debug.apk
```

---

## Dokumentasi Teknis

- [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) — Prinsip arsitektur & aturan lintas platform
- [`docs/SPEC_M1.md`](docs/SPEC_M1.md) — Spesifikasi biner `.MESHWORLD`, tekstur, koordinat LH, dan kamera D3D8
- [`docs/SPEC_MESH.md`](docs/SPEC_MESH.md) — Spesifikasi biner `.MESH` dan animasi frame-swap
- [`docs/SPEC_M2.md`](docs/SPEC_M2.md) — Spesifikasi fisika bola, octree collision, `InputMapper`, dan `FollowCamera`
- [`docs/SPEC_M3.md`](docs/SPEC_M3.md) — Spesifikasi race loop, HUD autentik, audio, dan dynamic entities
