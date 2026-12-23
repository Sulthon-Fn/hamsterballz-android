# Spesifikasi Teknis Milestone 3 — Race Loop, Event Dispatcher, Authentic HUD, Dynamic Entities, Audio, & Android Asset Sync (`docs/SPEC_M3.md`)

> **Status:** Draft untuk tinjauan sebelum penulisan kode C++20 (`src/game/`, `src/render/`, `src/audio/`) dan pembaruan Android (`android/`).
> **Source of Truth:** Diverifikasi langsung terhadap aset asli lokal (`originals/installed/extracted/` & `Music/Music.mo3`), dokumentasi RE di `refs/hamsterball-re/docs/` (`gameplay/`, `audio/`, `physics/`, `rendering/`, `project/`, `ui/`, `tournament/`), serta dekompilasi Ghidra mentah (`analysis/ghidra/decompilations/batch_auto/`).
> **Kepatuhan Arsitektur (`docs/ARCHITECTURE.md`):** Pure C++20 + SDL3 + OpenGL ES 3.0 (`#version 300 es`), `BinaryReader` ARM64-safe, tanpa Windows API / DirectX / `bass.dll`, dan tanpa physics engine pihak ketiga.
> **Catatan Repositori:** Seluruh aset asli (`assets/`) dan referensi RE (`refs/`) berada di `.gitignore` — dokumen ini hanya merangkum skema, format biner, serta konstanta hasil audit tanpa menyalin isi file aset.

---

## Daftar Isi

1. [Hasil Audit Aset Lokal & Cross-Check RE](#1-hasil-audit-aset-lokal--cross-check-re)
2. [Sub-Tahap M3A — Race Loop, Events, & Authentic HUD](#2-sub-tahap-m3a--race-loop-events--authentic-hud)
3. [Sub-Tahap M3B — Dynamic Entities, Audio, & Android Asset Sync](#3-sub-tahap-m3b--dynamic-entities-audio--android-asset-sync)
4. [Ringkasan Modul & Urutan Eksekusi](#4-ringkasan-modul--urutan-eksekusi)

---

## 1. Hasil Audit Aset Lokal & Cross-Check RE

### 1.1 Skema `RaceData.xml`

`RaceData.xml` adalah file **pseudo-XML non-standar tanpa single root element** (dibaca sekuensial oleh `MWParser_ReadTag` di engine asli). File berisi **15 blok race** dalam urutan turnamen tetap, masing-masing memiliki 7 sub-tag:

| Sub-Tag | Tipe | Makna |
|---|---|---|
| `<TIME>` | float/int | Time pool detik awal / tambahan untuk turnamen |
| `<PAR>` | float/int | Par time (target waktu turnamen) |
| `<WEASEL>` | float | Ambang medali Golden Weasel (detik, lebih kecil lebih baik) |
| `<GOLD>` | float | Ambang medali Gold (detik) |
| `<SILVER>` | float | Ambang medali Silver (detik) |
| `<BRONZE>` | float | Ambang medali Bronze (detik) |
| `<CAM>` | float | Sudut azimut awal kamera isometrik `FollowCamera` (radian) |

**Koreksi Penting vs Dokumen RE (`docs/project/XML_DATA_FORMATS.md`):**
1. **Off-by-one naming:** Tag `<BEGINNERRACE>` adalah **Warm-up Race** (`Level1.MESHWORLD`), sedangkan `<CASCADERACE>` adalah **Beginner Race** (`LevelCascade.MESHWORLD`).
2. **Urutan tag di `<BEGINNERRACE>`:** Di file asli tertulis dengan urutan `<WEASEL>6.6`, `<BRONZE>15.0`, `<SILVER>10.3`, `<GOLD>7.6`. Nilainya sendiri konsisten (`Weasel 6.6 < Gold 7.6 < Silver 10.3 < Bronze 15.0`), **bukan** tertukar seperti yang disimpulkan dokumen RE lama akibat asumsi urutan posisi. Parser wajib mencocokkan sub-tag berdasarkan **nama tag (case-insensitive)**, bukan urutan baris.

#### Tabel Pemetaan Lengkap 15 Race (`RaceData.xml` × `LEVEL_REFERENCE.md` × `Jukebox.xml`)

| # | Display Name | XML Tag | Level File | Time | Par | Weasel | Gold | Silver | Bronze | CAM (rad) | Jukebox Track (`HEX`) |
|---:|---|---|---|---:|---:|---:|---:|---:|---:|---:|---|
| 1 | Warm-up Race | `BEGINNERRACE` | `Level1.MESHWORLD` | 60 | 47.0 | 6.6 | 7.6 | 10.3 | 15.0 | 2.57 | Hamster Nation (`0x50`) |
| 2 | Beginner Race | `CASCADERACE` | `LevelCascade.MESHWORLD` | 50 | 25.0 | 15.9 | 17.5 | 24.5 | 30.3 | 0.64 | Cascade Race (`0x7F` / no-intro `0x81`) |
| 3 | Intermediate Race | `INTERMEDIATERACE` | `Level2.MESHWORLD` | 45 | 35.0 | 23.0 | 26.5 | 35.2 | 46.7 | 0.00 | Gerbil Groove (`0x26` / no-intro `0x28`) |
| 4 | Dizzy Race | `DIZZYRACE` | `Level3.MESHWORLD` | 40 | 35.0 | 37.2 | 41.4 | 48.0 | 58.8 | 0.88 | Dizzy! (`0x47`) |
| 5 | Tower Race | `TOWERRACE` | `Level4.MESHWORLD` | 35 | 35.0 | 36.5 | 40.0 | 47.8 | 59.2 | 0.03 | Happy Rush (`0x2F`) |
| 6 | Up Race | `UPRACE` | `LevelUp.MESHWORLD` | 30 | 25.0 | 29.7 | 32.0 | 35.1 | 40.8 | 0.33 | Up Race (`0x8B`) |
| 7 | Neon Race | `NEONRACE` | `LevelDark.MESHWORLD` | 30 | 25.0 | 37.7 | 46.0 | 55.3 | 65.8 | 0.00 | Neon Theme (`0xA8`) |
| 8 | Expert Race | `EXPERTRACE` | `Level5.MESHWORLD` | 30 | 20.0 | 34.0 | 39.5 | 48.0 | 61.2 | 0.00 | Fight! (`0x08` / no-intro `0x09`) |
| 9 | Odd Race | `ODDRACE` | `Level6.MESHWORLD` | 30 | 20.0 | 44.6 | 48.0 | 61.8 | 80.7 | 1.28 | Ninja Hamster (`0x38` / no-intro `0x3A`) |
| 10 | Toob Race | `TOOBRACE` | `Level8.MESHWORLD` | 25 | 20.0 | 42.3 | 45.2 | 53.5 | 60.6 | 0.13 | Rodenthood (`0x55` / no-intro `0x56`) |
| 11 | Wobbly Race | `WOBBLYRACE` | `Level7.MESHWORLD` | 25 | 20.0 | 37.0 | 44.0 | 52.1 | 63.8 | 0.00 | Hamster Chase (`0x19` / no-intro `0x1B`) |
| 12 | Glass Race | `GLASSRACE` | `LevelGlass.MESHWORLD` | 25 | 10.0 | 36.0 | 43.5 | 52.1 | 65.0 | 0.71 | Glass Theme (`0x9F`) |
| 13 | Sky Race | `SKYRACE` | `Level9.MESHWORLD` | 25 | 5.0 | 40.0 | 46.0 | 53.5 | 60.0 | 0.44 | Bucky Break (`0x5C`) |
| 14 | Master Race | `MASTERRACE` | `Level10.MESHWORLD` | 55 | 2.0 | 65.0 | 73.4 | 88.8 | 112.4 | 0.00 | Master Theme (`0x71`) |
| 15 | Impossible Race | `IMPOSSIBLERACE` | `LevelImpossible.MESHWORLD` | 50 | 2.0 | 44.0 | 60.0 | 80.3 | 100.4 | 0.50 | Impossible Theme (`0x94`) |

> Catatan: Urutan nomor file (`Level8` = #10 Toob, `Level7` = #11 Wobbly) memang tidak sama dengan urutan turnamen. Tabel di atas menjadi sumber tunggal mapping `RaceData` di kode C++20.

---

### 1.2 Skema `Jukebox.xml` & Format Audio (`Music/` dan `Sounds/`)

#### `Jukebox.xml` (diverifikasi vs `LoadJukebox_0x0046a4d0.c`)
- Pseudo-XML multi-root berisi **34 blok `<SONG>`** (2 tema utama, 27 entri untuk 15 race termasuk varian `- No Intro`, serta 5 lagu sistem: `Game Over` `0x62`, `Tournament` `0x63`, `Goal!` `0x6B`, `High Scores` `0x13`, `Loading` `0x6F`).
- Setiap blok `<SONG>` memiliki **komentar inline tepat setelah tag pembuka** (pola `* ... *`, misalnya `<SONG> * Title Screen Theme *`) yang wajib diabaikan oleh parser.
- Dua sub-tag per `<SONG>`:
  - `<NAME>`: string nama lagu (dicari linear secara case-insensitive saat `Audio_PlayMusic`).
  - `<HEX>`: bilangan heksadesimal (`sscanf("%x")`) yang merepresentasikan **order/pattern index** di dalam modul tunggal `Music.mo3`.
- Catatan varian `- No Intro`: beberapa lagu memiliki offset pattern berbeda (`Main Theme` `0x02` → `0x03`, `Cascade Race` `0x7F` → `0x81`, `Gerbil Groove` `0x26` → `0x28`, `Fight!` `0x08` → `0x09`, `Ninja Hamster` `0x38` → `0x3A`, `Rodenthood` `0x55` → `0x56`, `Hamster Chase` `0x19` → `0x1B`), sedangkan sisanya berbagi `HEX` yang sama (`Hamster Nation` `0x50`, `Dizzy!` `0x47`, `Happy Rush` `0x2F`, `Up Race` `0x8B`, `Bucky Break` `0x5C`, `Master Theme` `0x71`).

#### `Music/`
| File | Ukuran | Header / Magic | Format |
|---|---:|---|---|
| `Music/Music.mo3` | 264.082 byte | `4D 4F 33 03` (`MO3\x03`) | **MO3 v3** (modul tracker multi-subsong terkompresi dengan sample MP3/Ogg milik un4seen/BASS) |

- Di engine asli, `LoadMusicFile` (`0x46A020`) memuat satu file `music\music.mo3` menggunakan `BASS_MusicLoad(..., BASS_MUSIC_PRESCAN)` lalu melompat ke sub-song sesuai `HEX` melalui `BASS_MusicPlayEx` serta mengatur tempo dengan `Audio_PlayMusicAtSpeed` (`0x46A440`).

#### `Sounds/`
- **63 file `.ogg`** (total **787.226 byte** / ~769 KB), **0 file `.wav`**, 100% berheader `OggS` + `vorbis`.
- Rincian kanal & sample rate:
  - **59 file** mono (1 ch), **44.100 Hz**
  - **4 file** stereo (2 ch), **22.050 Hz**
- Di engine asli (`App_ResourceLoader` `0x4298C0`), **55 SFX** dimuat dengan ukuran *circular channel pool* antara `1` hingga `50` (`NeonFlicker` = 50; `GearClank`, `Ting`, `CreakyPlatform` = 20; `Collide`, `Roll`, `Bumper`, `PipeBump1..3`, `Fan-Start/Blow`, `Dawg*` = 10), diputar melalui DirectSound8 dengan atenuasi jarak 3D linear (`Sound_CalculateDistanceAttenuation` `0x466750`).

---

### 1.3 Format `Fonts/` (`font.description` + `DataN.png`)

Hasil inspeksi 5/5 direktori font terhadap biner asli serta dekompilasi `LoadFont` (`0x457130`), `Gadget_AddSpriteSlot` (`0x456F70`), dan `Font_DrawGlyph` (`0x457440`):

| Font | Pages (`DataN.png`) | Atlas Size | Glyphs | File Size | `8 + N×33` | Exact EOF | `max_h` | Range Kode | `x_advance <= 0` |
|---|---:|---|---:|---:|---:|---|---:|---|---|
| `ArialNarrow12Bold` | 1 | 256×256 | 95 | 3.143 B | 3.143 B | Ya | 18 px | `0x20..0x7E` | `'&'` (`0x26`) |
| `ShowcardGothic14` | 1 | 256×256 | 111 | 3.671 B | 3.671 B | Ya | 23 px | `0x20..0xFB` | `'&'` (`0x26`) |
| `ShowcardGothic16` | 1 | 256×256 | 111 | 3.671 B | 3.671 B | Ya | 27 px | `0x20..0xFB` | `'&'` (`0x26`) |
| `ShowcardGothic28` | 2 | 256×256 | 111 | 3.671 B | 3.671 B | Ya | 46 px | `0x20..0xFB` | `'&'` (`0x26`) |
| `ShowcardGothic72` | 2 | 256×256 | 11 | 371 B | 371 B | Ya | 118 px | `0x30..0x3A` (`0..9`, `:`) | — |

#### Layout Biner Exact `font.description` (Little-Endian, ARM64-Safe via `BinaryReader`)

```text
Header (8 byte):
  +0x00  int32_t  page_count      // Jumlah atlas Data0.png .. Data{page_count-1}.png
  +0x04  int32_t  glyph_count     // Jumlah definisi glyph

Repeat glyph_count kali (33 byte per glyph, TOTAL = 8 + glyph_count * 33):
  +0x00  uint8_t  char_code       // Kode karakter (ASCII/Latin-1)
  +0x01  int32_t  page_index      // Indeks atlas (0 .. page_count - 1)
  +0x05  float    atlas_x         // Koordinat piksel kiri di atlas
  +0x09  float    atlas_y         // Koordinat piksel atas di atlas
  +0x0D  float    atlas_w         // Lebar glyph (Sprite_Ctor menambah +1 piksel)
  +0x11  float    atlas_h         // Tinggi glyph (Sprite_Ctor menambah +1 piksel; max -> line_height)
  +0x15  int32_t  x_advance       // Advance horizontal; untuk spasi 0x20 disimpan sebagai space_advance
  +0x19  int32_t  x_offset        // Offset gambar X (dapat bernilai negatif, mis. -1 pada '4')
  +0x1D  int32_t  y_offset        // Offset gambar Y (0 pada semua glyph asli yang terverifikasi)
```

**Koreksi Penting vs Dokumen RE (`FONT_TEXT_SYSTEM.md` & `XML_DATA_FORMATS.md`):**
- `FONT_TEXT_SYSTEM.md` menandai byte `+0x01..+0x10` sebagai `x_advance` + `unknown1..3` dan `XML_DATA_FORMATS.md` mengira entri berukuran ~20 byte. Verifikasi terhadap `LoadFont_0x00457130.c` dan 5/5 file biner asli membuktikan layout **33 byte per glyph** di atas tepat hingga **exact-EOF**.

**Pitfall Wajib Ditangani Parser & Renderer Font:**
1. **Karakter `'&'` (`0x26`):** Di keempat font teks, `x_advance = 0` (efek flag mnemonic Windows GDI saat generasi atlas). Bila `x_advance <= 0 && atlas_w > 0`, fallback advance ke `static_cast<int>(std::ceil(atlas_w)) + 1`.
2. **Spasi (`0x20`):** `Gadget_AddSpriteSlot` hanya mengambil `x_advance` sebagai `space_advance` dan mengabaikan `x_offset` (contoh: `ArialNarrow12Bold` menyimpan `x_offset = 256` pada spasi).
3. **`ShowcardGothic72` tanpa titik `'.'`:** Hanya memuat `'0'..'9'` dan `':'`. Oleh sebab itu, timer asli (`TIMER_DISPLAY_SYSTEM.md`) digambar dalam 2 panggilan: detik bulat `%d` dengan `ShowcardGothic72`, dan desimal persepuluh detik `.%.1d` (`(ticks / 10) % 10`) dengan `ShowcardGothic28` atau `ShowcardGothic14` beserta bayangan (*drop shadow*).
4. **Case-insensitive filename:** Kode asli meminta `data0.png`, sedangkan file di disk bernama `Data0.png` / `Data1.png`. Wajib gunakan helper resolusi *case-insensitive*.

---

### 1.4 Format `Data/`

| File | Ukuran | Struktur Terverifikasi | Catatan Implementasi Port |
|---|---:|---|---|
| `Data/HS.CFG` | 1.300 byte | 5 entri × 260 byte tetap: `int32_t score` (LE, 4 B) + `char name[256]` (NUL-terminated). | Byte setelah `'\0'` pada `name[256]` berisi sisa memori stack PC asli — pembacaan **wajib** berhenti tepat di `'\0'` pertama. |
| `Data/TOURNAMENT.SAV` | 151 byte | Snapshot biner `TourneyMenu_WriteSave` (`0x4264B0`): `int32 race_index` (`+0`), `float scores[16]` (`+4`), `int32 times[15]` (`+68`), `int32 unknown` (`+128`), flag (`+132`, `+133`), `uint8 mirror` (`+134`), `int32 difficulty` (`+135`), `int32 race_time` (`+139`), `int32 score` (`+143`), `int32 unknown` (`+147`). | Di port Desktop & Android, simpan progres/high score baru di **`SDL_GetPrefPath`** (format JSON/biner aman lintas arsitektur), sembari opsional membaca seed `Data/HS.CFG` bila tersedia. |

---

## 2. Sub-Tahap M3A — Race Loop, Events, & Authentic HUD

Tujuan M3A: membuat **satu race loop lengkap yang dapat dimainkan** dari menu pilih level, hitung mundur, balapan, hazard/checkpoint `SAFESPOT`, hingga `N:GOAL` / `TimeUp`, lengkap dengan HUD 2D menggunakan font & sprite asli.

### 2.1 Parser `RaceData.xml` (`src/game/RaceData.{hpp,cpp}`)

- Parser tag C++20 ringan tanpa dependensi eksternal (meniru `MWParser_ReadTag`):
  - Mendukung multi-root (`<BEGINNERRACE>...</BEGINNERRACE>` tanpa `<root>`).
  - Mengabaikan spasi/newline dan teks bebas/komentar `* ... *` di antara tag (dipakai ulang juga oleh `JukeboxParser` di M3B).
  - Pencocokan nama tag **case-insensitive**.
  - Mengisi `std::vector<RaceDefinition>` berisi metadata statis (urutan #1..#15, display name, XML tag, nama file `.MESHWORLD`, nama track Jukebox, thumbnail `Practice-*.png` / `Tourney-*.png`) yang diperkaya nilai `<TIME>`, `<PAR>`, `<WEASEL>`, `<GOLD>`, `<SILVER>`, `<BRONZE>`, `<CAM>` dari `RaceData.xml`.
- Validasi: mengembalikan error jelas bila XML tidak ditemukan/kosong; memiliki fallback default bila pengguna menjalankan binary CLI dengan `--level`.
- Evaluasi medali (`evaluate_medal(elapsed_seconds, race_def)`):
  - `<= weasel` → `Medal::GoldenWeasel`
  - `<= gold` → `Medal::Gold`
  - `<= silver` → `Medal::Silver`
  - `<= bronze` → `Medal::Bronze`
  - selain itu → `Medal::None`

### 2.2 Race State Machine (`src/game/RaceController.{hpp,cpp}`)

```mermaid
stateDiagram-v2
    [*] --> LevelSelect
    LevelSelect --> Countdown : "Pilih race / Retry / Next"
    Countdown --> Racing : "300 tick selesai (Ready -> Set -> Go)"
    Racing --> Dizzy : "Bounce_count > 1"
    Dizzy --> Racing : "impact_count selesai (100 tick)"
    Dizzy --> Shattered : "Ball_FallDeath"
    Racing --> Shattered : "E:LIMIT* / E:SAFESWITCH / Viewport OOB / Tar timeout"
    Shattered --> RespawnStun : "Cari SAFESPOT terdekat (filter + height gate)"
    RespawnStun --> Racing : "alpha 0->1 (100 tick), bintang 150 tick"
    Racing --> GoalReached : "N:GOAL (dan !in_tarpit)"
    Racing --> TimeUp : "remaining_ticks <= 0"
    GoalReached --> LevelSelect : "Menu / Next Race"
    TimeUp --> LevelSelect : "Menu / Retry"
```

Aturan per state (fixed **100 Hz**, `100 ticks = 1.0 s`):
1. **`LevelSelect`:** Menampilkan menu pilih 15 race dari `RaceData.xml`. Fisika dijeda; kamera opsional mengorbit level preview atau menampilkan background gelap berpanel.
2. **`Countdown`:** Durasi `300` tick (3,0 detik):
   - Tick `0..99`: `ReadyText.png`
   - Tick `100..199`: `SetText.png`
   - Tick `200..299`: `GoText.png` (atau pop-in di awal `Racing` selama 60 tick untuk nuansa klasik)
   - Bola di-snap di `START1-1` (hasil downward raycast `find_spawn_position`), kamera snap ke bola + sudut `<CAM>`, input terkunci.
3. **`Racing`:**
   - `elapsed_ticks++` (waktu tempuh untuk medali/Time Trial).
   - `remaining_ticks--` (berawal dari `race_def.time_pool_sec * 100`; bila mencapai `0` → transisi ke `TimeUp`).
   - Fisika bola (`BallPhysics::step_fixed`) berjalan dengan event dispatch aktif.
4. **`Dizzy / Shatter / FallRespawn`:**
   - Mengintegrasikan state `BallPhysics` M2 dengan perpanjangan filter **`E:SAFESWITCH(X)`** pada `BallState` (`safespot_filter`, mis. `"(B"`) dan `CollisionWorld::find_closest_safespot(...)`:
     - Bila `filter` kosong: terima semua `SAFESPOT` **kecuali** yang memuat `[X]` atau `[Z]` (pada gravity plane 0).
     - Bila `filter` aktif: hanya terima `SAFESPOT` yang memuat substring `(` dengan **2 karakter pertama cocok case-insensitive** (`"(B"` vs `"(B"`), sesuai `Ball_FindClosestRespawnPoint` (`0x405190`).
     - Terapkan *height gate* `lgp.y - (ball.radius + 2.0f) < safespot.y` (dengan fallback ke `SAFESPOT` terdekat bila tidak ada yang memenuhi height gate, atau ke `START1-1` bila level tidak punya `SAFESPOT`).
5. **`GoalReached`:**
   - Kunci input gerak, hitung medali dari `elapsed_ticks / 100.0f`, tampilkan `Winner.png`, waktu tempuh, ikon medali (`GoldenWeasel.png` / `Gold-Small.png` / `Silver-Small.png` / `Bronze-Small.png`), serta aksi **Next Race / Retry / Level Select**.
6. **`TimeUp`:**
   - Hentikan simulasi, tampilkan `Lost.png`, opsi **Retry / Level Select**.

### 2.3 Collision Event Dispatcher (`src/game/EventDispatcher.{hpp,cpp}`)

Menerapkan semantik `DispatchCollisionEvents` (`0x40C5D0`) terhadap `TriggerOverlap` yang dihasilkan `CollisionWorld::query_triggers(...)`:

| Event / Tag | Pencocokan | Efek Gameplay di M3A | Cooldown / Catatan |
|---|---|---|---|
| `N:GOAL` | prefix 6 char (`ci`) | Jika `!in_tarpit && !goal_reached`: tandai `goal_reached = true`, picu `GoalReached`. | Sekali per race. |
| `E:LIMIT`, `E:LIMITX`, `E:LIMITZ`, `E:LIMITPIPE*` | exact / prefix | Set `death_pending = true` untuk memicu fall-off/respawn. | Dicegah duplikasi bila sudah `death_pending`. |
| `E:SAFESWITCH` / `E:SAFESWITCH(X)` | prefix 12 char (`ci`) | Jika ada `(`: salin 2 char `"(X"` ke `ball.safespot_filter`; jika tidak ada: kosongkan filter. **Perilaku vanilla (`0x40C6FC`):** langsung *fall-through* ke `E:LIMIT` (`death_pending = true`) sehingga memicu respawn ke `SAFESPOT(X)` baru. | Wajib didokumentasikan bila diuji sebagai checkpoint volume. |
| `E:JUMP` | exact (`ci`) | Jika `jump_cooldown == 0`: beri dorongan vertikal ke atas (`up_dir`), `jump_cooldown = 10`, `no_control_timer = 10`, `+200` skor. | 10 tick cooldown. |
| `E:TRAJECTORY<X><Y><Z>` | prefix 12 char (`ci`) | Tulis vektor arah `<X><Y><Z>` (speed pad / launcher) langsung ke `ball.velocity` (skala terkalibrasi terhadap skala unit/tick M2). | — |
| `N:BUMPER*` | prefix 8 char (`ci`) | Pantulan impuls kuat menjauhi normal kontak + `+score`. | — |
| `E:NODIZZY<TIME>N</TIME>` | prefix 9 char (`ci`) | Panggil `BallPhysics::grant_dizzy_immunity(ball, N)`. | Default `100` bila tag `<TIME>` kosong. |
| `N:TARPIT` | exact (`ci`) | Aktifkan `in_tarpit = true`, kunci posisi & blokir input/goal sampai shatter/respawn. | — |
| `N:WATER` | exact (`ci`) | `in_water = true`, `water_timer = 10` tick (hook untuk splash VFX/SFX M3B). | Auto-pulih setelah timer habis. |
| `N:NOCONTROL` | exact (`ci`) | `no_control_timer = 10` tick. | — |
| `E:SHRINK` / `E:GROW` | exact (`ci`) | Panggil `BallPhysics::shrink(ball)` / `grow(ball)` (Odd Race). | — |
| `E:DROPIN` / `E:POPOUT` / `E:PIPEBONK` | skip `"E:"` | Cooldown 50 / 50 / 10 tick, skor +200 / +100 / +100 (hook SFX M3B). | — |
| `E:ACTION<ONCE><SCORE>` | prefix 8 char (`ci`) | Tambah skor; jika `<ONCE>TRUE</ONCE>`, simpan ID geom di set `once_triggered` agar hanya terpicu sekali per race. | Direset tiap start/retry race. |

> **Catatan Arsitektur:** `EventDispatcher` mengembalikan daftar `GameEvent` (dipakai HUD untuk popup skor/status, dan di M3B dipakai `AudioEngine` untuk memutar SFX 3D).

### 2.4 Authentic 2D HUD & Bitmap Font Renderer (`src/render/BitmapFont.{hpp,cpp}`, `src/render/HudRenderer.{hpp,cpp}`)

1. **`BitmapFont` (`src/render/BitmapFont.{hpp,cpp}`):**
   - Memuat `{font_dir}/font.description` menggunakan **`BinaryReader`** (validasi `page_count > 0`, `glyph_count >= 0`, bounds `page_index`, **exact-EOF** `8 + glyph_count * 33`).
   - Memuat atlas `Data0.png`..`Data{N-1}.png` secara *case-insensitive* melalui `TextureCache`.
   - API:
     - `load(font_dir, texture_cache, error_out)` (headless parser dipisah ke `BitmapFontData::load_from_file(...)` di `hamsterball_core` agar dapat diuji di CTest tanpa OpenGL!).
     - `measure_text(text, scale)` (menghitung lebar piksel dengan fallback `'&'` dan `space_advance`).
     - `build_quads(text, x, y, scale, color, out_quads)` (mendukung `\n`, `x_offset`, `y_offset`, UV dari `(atlas_x, atlas_y, atlas_w+1, atlas_h+1) / tex_size`).
2. **`HudRenderer` (`src/render/HudRenderer.{hpp,cpp}`):**
   - Shader GLES 3.0 2D ortografis (`#version 300 es`), `glDisable(GL_DEPTH_TEST)`, `glDisable(GL_CULL_FACE)`, `glEnable(GL_BLEND)` (`SRC_ALPHA, ONE_MINUS_SRC_ALPHA`).
   - Koordinat virtual referensi **800×600** (disesuaikan rasio aspek *fit-height / safe-area* agar proporsional di 1280×720 Desktop maupun layar lebar Android ber-notch).
   - Elemen HUD otentik:
     - **Timer:** `TimerBlot.png` di tengah-atas + angka detik bulat `%d` (`ShowcardGothic72`) + desimal `.%.1d` (`ShowcardGothic28` / `ShowcardGothic14` dengan drop shadow hitam transparan). Menampilkan `remaining_ticks` (countdown pool) dan opsional `elapsed_ticks` kecil di bawahnya.
     - **Header Race:** Nama race (`ShowcardGothic16`) dan indikator checkpoint/skor (`ArialNarrow12Bold`).
     - **Overlay Countdown / Status:** `ReadyText.png`, `SetText.png`, `GoText.png`, `Winner.png`, `Lost.png`, serta ikon medali.
     - **Kontrol Sentuh Android:** Memanfaatkan area tombol pause/retry/menu yang rapi di layar.

### 2.5 Menu Pilih Level (`src/game/LevelSelectMenu.{hpp,cpp}`)

- Sumber data langsung dari `RaceData` (15 race berurutan #1..#15).
- Menampilkan nama race, waktu par/pool, ambang medali (`W / G / S / B`), dan thumbnail `Practice-*.png` / `Tourney-*.png` bila tersedia di `Textures/`.
- Input lintas platform:
  - Keyboard: `Up/Down` (atau `W/S`), `Enter`/`Space` mulai race, `Esc` kembali ke menu/tutup.
  - Mouse: hover & klik baris/tombol.
  - Gamepad: D-Pad / Left Stick + `A` mulai + `B` kembali.
  - Android Touch: tap item level & scroll vertikal.
- Opsi CLI baru di `src/main.cpp`: `--race <index|tag>` (langsung mulai race tertentu untuk testing/screenshot) dan `--skip-countdown` (opsional untuk automated test).

### 2.6 Strategi Pengujian M3A (Headless-First)

Tambahkan `tests/test_race_m3a.cpp` di CTest (kompilasi bersih dengan `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion`):
1. Parse `RaceData.xml`: pastikan 15 race terbaca, `BEGINNERRACE` memetakan ke `Level1.MESHWORLD` dengan urutan medali `weasel < gold < silver < bronze` (`6.6 < 7.6 < 10.3 < 15.0`).
2. Parse 5/5 `Fonts/*/font.description`: validasi **exact-EOF**, `page_count`, `glyph_count`, `max_h`, dan fallback `'&'`.
3. Simulasi deterministik `RaceController` + `EventDispatcher`:
   - `Countdown` mengunci input selama 300 tick lalu beralih ke `Racing`.
   - `E:SAFESWITCH(B)` mengubah `safespot_filter = "(B"` dan respawn mengarah ke `SAFESPOT(B)`.
   - `E:LIMIT` memicu `death_pending` → shatter → respawn ke `SAFESPOT`.
   - `E:NODIZZY<TIME>200</TIME>` memberi 200 tick kekebalan.
   - `E:ACTION<ONCE>TRUE</ONCE><SCORE>500</SCORE>` hanya memberi skor sekali.
   - `N:GOAL` memicu `GoalReached` dan memilih medali yang benar; terblokir bila `in_tarpit == true`.
   - `remaining_ticks == 0` memicu `TimeUp`.
4. Verifikasi visual Desktop offscreen screenshot (`--screenshot`) untuk HUD `Level1` & `LevelCascade` (Countdown, Racing, GoalReached) dan menu pilih level.

---

## 3. Sub-Tahap M3B — Dynamic Entities, Audio, & Android Asset Sync

### 3.1 Dynamic Entities & Visual Polish Bola/Hamster (`src/game/DynamicWorld.{hpp,cpp}`)

Instansiasi objek dinamis berbasis **Ref Points** (`.MESHWORLD` Seksi 1) dan prefab sub-level (`.MESHWORLD` & `.MESH`), merujuk `analysis/factory_objects_comprehensive.md`:

#### Gelombang 1 — Race 1–6 (`Level1`, `LevelCascade`, `Level2`, `Level3`, `Level4`, `LevelUp`)
| Prefix Ref Point | Factory Asli | Prefab / Mesh | Perilaku Inti |
|---|---|---|---|
| `BRIDGE` | `CreateLevelObjects` (`0x4121D0`) | `Level2-Bridge.MESHWORLD` | Jembatan dinamis / pengatur mesh |
| `TIPPER` | `CreateLevelObjects` | `Level3-Tipper.MESHWORLD` | Platform jungkat-jungkit (miring sesuai posisi bola) |
| `WATERWHEEL`, `SWIRL` | `LevelBoard_Dizzy_ctor` (`0x41D060`) | `Level3-WaterWheel`, `Level3-Swirl` | Lantai/vortex berputar |
| `GLUEBIE` | `CreateLevelObjects` | `Level3-Gluebie.MESHWORLD` | Rintangan lem lengket |
| `CATAPULT` | `CreateLevelObjects` / `Tower` | `Level4-Catapult.MESHWORLD` | Pelontar bola (`E:CATAPULTBOTTOM`) |
| `DRAWBRIDGE`, `TRAPDOOR` | `LevelBoard_Tower_ctor` (`0x41E340`) | `Level4-Drawbridge`, `Level4-Trapdoor1/2` | Jembatan/pintu jebakan (`E:OPENSESAME`, `N:TRAPDOOR`) |
| `MACE`, `WINDMILL` | `LevelBoard_Tower_ctor` | `Level4-Mace`, `Level4-Windmill` | Bandul pemukul (`E:MACETRIGGER`, `N:MACE`) & kincir |
| `LIFTER`, `SPEEDCYLINDER`, `TIMEBUTTON` | `CreateUpLevelObjects` (`0x4117B0`) | `LevelUp-Lifter`, `LevelUp-SpeedCylinder`, `LevelUp-Button` | Lift naik-turun, silinder boost, tombol bonus waktu |
| `MOUSETRAP`, `BADBALL` | `Scene_SpawnBallsAndObjects` (`0x41C5B0`) | `MouseTrap.MESHWORLD`, `8Ball.MESH` | Jebakan tikus (`N:MOUSETRAP`) & musuh bola 8 (`r=35`) |

#### Gelombang 2 — Race 7–15 (`LevelDark`, `Level5`–`Level10`, `LevelImpossible`)
- `FAN` (gaya dorong + varian `SLOW`/`SUPER`/`UP`), `SAWBLADE`, `JUDGE` (`HammyJudge.MESH`), `BELL` (`Bell.MESH`), `SPINNY`, `BLOCKDAWG1/2` (mengikuti spline `DAWGPATH1/2`), `POPCYLINDER`, `BBRIDGE1/2`, `GEAR`/`BIGGEAR`, `ROTATOR`, `PENDULUM`, `LOOPER`, dan `FLICKRING`.

#### Visual Polish Bola & Hamster (`.MESH` + Sprite Efek)
- `SphereBreak1.MESH` & `SphereBreak2.MESH`: belahan bola saat *shatter*.
- `Sphere+Tar.MESH`: lapisan tar menempel mengikuti `q_roll` saat `in_tarpit`.
- `RBGlare.MESH`: kilau kaca *view-aligned* menghadap kamera.
- `Dizzy.MESH` + **8 sprite `Star.png`** melingkar spiral saat `show_stars == true`.
- `Sweat.png`: sprite keringat berkedip tiap 20 tick saat `sweat_flag == true`.
- `Shadow.png`: decal bayangan terproyeksi tepat di bawah bola via raycast (`hit.y + bias`, skala `radius / 35.0f`).

---

### 3.2 Modul Audio Cross-Platform Pengganti `bass.dll` & DirectSound8 (`src/audio/`)

Karena `Music/Music.mo3` menggunakan format **MO3 v3** dan seluruh 63 SFX berupa **OGG Vorbis**, sementara `docs/ARCHITECTURE.md` melarang `bass.dll` dan DirectSound8, tumpukan audio lintas platform (Desktop + Android ARM64) yang paling ringan dan bersih adalah:

| Lapisan | Library Pilihan | Lisensi | Alasan Pemilihan |
|---|---|---|---|
| **Audio Device & Mixing** | **SDL3 Audio Streams (`SDL_OpenAudioDeviceStream` / `SDL_AudioStream`)** | zlib | Sudah tersedia di `FetchContent` SDL3 (nol dependensi backend baru; native WASAPI/PipeWire/CoreAudio/AAudio). |
| **SFX `.ogg` (`Sounds/*.ogg`)** | **`stb_vorbis`** (`src/third_party/stb_vorbis.c`) | Public Domain / MIT | Single-file C header/source seperti `stb_image.h` yang sudah ada di repo; cukup men-decode 63 SFX kecil (~769 KB total) ke PCM cache di memori tanpa `libogg`/`libvorbis` terpisah. |
| **Musik `Music/Music.mo3`** | **`libopenmpt`** (CMake `FetchContent`, opsi `HAMSTERBALL_ENABLE_OPENMPT`) | BSD-3-Clause | Satu-satunya library open-source portable yang mendukung dekoding **MO3 v3** (beserta sampel terkompresi MP3/Ogg di dalamnya) secara native di Windows/Linux/macOS/Android ARM64, mendukung lompatan order/pattern `set_position_order_row(hex_order, 0)` sesuai `Jukebox.xml`, *tempo scale*, dan *looping*. |

**Alternatif Fallback Build Minimal (`HAMSTERBALL_ENABLE_OPENMPT=OFF`):**
- Bila build minimal tanpa `libopenmpt` dibutuhkan, `AudioEngine` tetap berjalan penuh untuk seluruh 63 SFX `.ogg` dan dapat memutar file musik `.ogg` pengganti bila tersedia di `Music/` (tanpa error/crash).

**Desain Modul `src/audio/`:**
- **`JukeboxParser.{hpp,cpp}`:** Memakai ulang parser tag pseudo-XML M3A untuk membaca 34 blok `<SONG>` (`name` → `hex_order`), mengabaikan komentar `* ... *`.
- **`AudioEngine.{hpp,cpp}`:**
  - *Single audio mixer thread-safe* di atas SDL3 `SDL_AudioStream` (stereo float32 44.100 Hz).
  - **SFX Pool:** *Circular channel allocator* per ID SFX (paritas `Sound_GetNextChannel` `0x459810`) + **atenuasi jarak 3D linear** persis `Sound_CalculateDistanceAttenuation` (`0x466750`):
    - `dist <= min_rolloff` → `1.0f`
    - `dist >= max_rolloff` → `0.0f`
    - selain itu → `1.0f - (dist - min_rolloff) / (max_rolloff - min_rolloff)`
    - Panning stereo ringan berbasis arah relatif terhadap kamera.
  - **Music Player:** Streaming `libopenmpt` dari buffer `Music/Music.mo3` (`SDL_LoadFile` kompatibel APK/Android), API `play_music(name, speed_scale)`, `stop_music()`, `set_music_volume(0..1)`, `set_sfx_volume(0..1)`.
  - Pemetaan otomatis event `EventDispatcher` & `RaceController` ke SFX utama (`Collide`, `Roll`, `BallBreak`, `Whistle`, `Bumper`, `PipeBump1..3`, `DropIn`, `PopOut`, `GlueStuck`, `Shrink`, `Grow`, `Catapult`, `Trapdoor`, `Fwing`, `Unlock`).

---

### 3.3 Pembaruan Android Asset Sync (`AssetStorage.kt`, `SetupActivity.kt`, & `src/main.cpp`)

Hasil audit `android/app/src/main/kotlin/com/sulthonfn/hamsterballport/`:

1. **Bug Kritis Ditemukan di `AssetStorage.kt`:**
   - `CANONICAL_TOP_DIRS` saat ini sudah mencakup `levels`, `meshes`, `textures`, `data`, `fonts`, `music`, `sounds`.
   - **Namun**, untuk file root seperti `RaceData.xml` dan `Jukebox.xml`, `normalizeZipPath()` belum memetakan keduanya secara kanonis. Apabila arsip `.ZIP` memiliki satu folder pembungkus (mis. `hamsterball/Levels/...`, `hamsterball/RaceData.xml`), maka `Levels/` ikut diratakan ke root `assets/Levels/`, sehingga `flattenSingleWrapperIfNeeded()` berhenti lebih awal — akibatnya `RaceData.xml` dan `Jukebox.xml` tertinggal di `assets/hamsterball/RaceData.xml` dan gagal ditemukan native C++!
   - **Perbaikan Wajib:** Tambahkan `CANONICAL_ROOT_FILES`:
     ```kotlin
     private val CANONICAL_ROOT_FILES = mapOf(
         "racedata.xml" to "RaceData.xml",
         "jukebox.xml" to "Jukebox.xml"
     )
     ```
     dan tangani pencocokan file root di `normalizeZipPath()` sehingga keduanya selalu mendarat tepat di `assets/RaceData.xml` dan `assets/Jukebox.xml`.
2. **Pembaruan `AssetStorage.validateAssets()`:**
   - **Wajib (M3A):**
     - `Levels/LevelCascade.MESHWORLD` & `Levels/Level1.MESHWORLD`
     - `Meshes/Sphere.MESH`
     - `Textures/` (minimal 1 file tekstur)
     - `RaceData.xml`
     - `Fonts/ShowcardGothic72/font.description` & `Fonts/ShowcardGothic28/font.description`
   - **Direkomendasikan / Wajib M3B (tampilkan status migrasi ramah bila belum ada):**
     - `Jukebox.xml`
     - `Music/Music.mo3`
     - `Sounds/` (minimal 1 file `.ogg`)
     - `Data/` (opsional; seed high score & save)
3. **Pembaruan `SetupActivity.kt`:**
   - Perbarui teks petunjuk impor `.ZIP` agar mencantumkan seluruh struktur aset: `Data/`, `Fonts/`, `Levels/`, `Meshes/`, `Music/`, `Sounds/`, `Textures/`, `RaceData.xml`, dan `Jukebox.xml`.
   - Jika pengguna sebelumnya sudah mengimpor ZIP versi M2 (hanya `Levels/`, `Meshes/`, `Textures/`), `validateAssets()` otomatis menampilkan item M3 yang kurang dan memungkinkan pengguna mengimpor ulang tanpa harus *clear app data*.
4. **Pembaruan `auto_discover_assets()` di `src/main.cpp`:**
   - Perluas `AppOptions` agar sekaligus menemukan dan meneruskan `fonts_dir`, `sounds_dir`, `music_dir`, `data_dir`, `racedata_path`, dan `jukebox_path` secara *case-insensitive* baik di Desktop maupun Android (`SDL_GetPrefPath`).

---

## 4. Ringkasan Modul & Urutan Eksekusi

| Sub-Tahap | Modul / File Target | Tanggung Jawab |
|---|---|---|
| **M3A-1** | `src/game/TagParser.{hpp,cpp}`, `src/game/RaceData.{hpp,cpp}` | Parser pseudo-XML multi-root (`RaceData.xml` 15 race, tag-name matching, komentar `* ... *`) |
| **M3A-2** | `src/core/BitmapFontData.{hpp,cpp}` | Parser ARM64-safe `font.description` (33 B/glyph, exact-EOF, fallback `'&'`) di `hamsterball_core` |
| **M3A-3** | `src/physics/CollisionWorld.{hpp,cpp}`, `src/physics/BallPhysics.{hpp,cpp}` | Perluasan `safespot_filter` (`E:SAFESWITCH(X)` + tag `[X]`/`[Z]`), `once_triggered`, dan event feedback |
| **M3A-4** | `src/game/EventDispatcher.{hpp,cpp}`, `src/game/RaceController.{hpp,cpp}` | Dispatcher event `N:`/`E:` + state machine `LevelSelect -> Countdown -> Racing -> Dizzy/Shatter/Respawn -> GoalReached/TimeUp` |
| **M3A-5** | `src/render/BitmapFont.{hpp,cpp}`, `src/render/HudRenderer.{hpp,cpp}` | Renderer 2D GLES 3.0 ortografis untuk bitmap font, timer `%d` + `.%.1d`, `TimerBlot`, countdown, hasil & medali |
| **M3A-6** | `src/game/LevelSelectMenu.{hpp,cpp}`, `src/main.cpp`, `tests/test_race_m3a.cpp` | Menu pilih 15 race lintas input, integrasi runtime, unit test headless + offscreen screenshot verification |
| **M3B-1** | `src/game/DynamicWorld.{hpp,cpp}` | Instansiasi objek dinamis prefab (Gelombang 1 & 2) + visual polish bola/hamster (`SphereBreak`, `Tar`, `RBGlare`, `Dizzy`, `Star`, `Sweat`, `Shadow`) |
| **M3B-2** | `src/audio/JukeboxParser.{hpp,cpp}`, `src/audio/AudioEngine.{hpp,cpp}`, `src/third_party/stb_vorbis.c` | Audio SDL3 + `stb_vorbis` (63 SFX `.ogg` + 3D rolloff) + `libopenmpt` (`Music/Music.mo3` + `Jukebox.xml`) |
| **M3B-3** | `android/.../AssetStorage.kt`, `SetupActivity.kt`, `src/main.cpp` | Fix mapping root XML di ZIP extractor, validasi aset M3, UI re-impor, & auto-discovery lengkap |
