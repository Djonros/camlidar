# Camlidar — архитектура (инкремент 1: скелет)

## Модули

```
┌────────────────────────────────────────────────────────────┐
│ Приложения: SwiftUI (iOS) / Jetpack Compose (Android)      │
├──────────────────────┬─────────────────────────────────────┤
│ iOS-мост             │ Android-мост                        │
│ Swift 5.10,          │ JNI (CamlidarJni.kt ↔               │
│ Swift/C++ interop,   │ app/src/main/cpp/CamlidarJni.cpp),  │
│ CamlidarCore         │ System.loadLibrary("camlidar_jni")  │
│ .xcframework         │                                     │
├──────────────────────┴─────────────────────────────────────┤
│ camlidar_core (статическая C++20-библиотека, CMake)        │
│  ├─ Result/Error      — ошибки без исключений              │
│  ├─ log/Logger        — фасад + платформенный sink         │
│  ├─ memory/MemoryBudget — лимит 40% RAM (см. ниже)         │
│  ├─ io/MappedFile     — mmap (MapViewOfFile / mmap)        │
│  ├─ compute/          — IComputeBackend + CpuBackend       │
│  ├─ pipeline/         — chunked-стадии + чекпоинты         │
│  ├─ geometry/         — Intrinsics/Pose/Mesh (Eigen)       │
│  └─ export/           — IExporter, PlyWriter               │
└────────────────────────────────────────────────────────────┘
```

## Потоки данных (следующие инкременты)

1. **Захват**: ARKit `ARSession` (sceneDepth 256×192, iPhone Pro 12+/iPad Pro)
   или CameraX + ARCore Depth API (Android, depth-from-motion).
   Кадры передаются zero-copy: `CVMetalTextureCache` (iOS) / `AHardwareBuffer`
   (Android) → `IFrameSource` (контракт появляется в capture-инкременте).
   В ядро идут только невладеющие `ChunkView`/спаны.
2. **Обработка**: `PipelineRunner` режет поток на чанки (по умолчанию 1 MiB),
   стадия возвращает `Completed`/`Paused`; при паузе (thermal throttling)
   состояние сериализуется в mmap-чекпоинт: `[Header 32B][runner][stage][hash]`,
   FNV-1a-контрольная сумма. Возобновление — `PipelineRunner::resume`,
   размер входа и размер чанка проверяются (`CheckpointMismatch`).
3. **Экспорт**: `IExporter` → PLY (готов), OBJ/STL/glTF/USDZ — следующие
   инкременты. Текстурированный меш — `geometry::Mesh` (владеющие вектора
   для построения, невладеющие view для ядер).

## Бюджет памяти (жёсткое правило: ≤ 40% RAM)

- Ядро **не** запрашивает ОС. Платформенный адаптер один раз при старте
  сообщает `total_ram_bytes`:
  - iOS: `ProcessInfo.physicalMemory` (общая RAM);
    `os_proc_available_memory()` — для свободного лимита приложения.
  - Android: `ActivityManager.MemoryInfo.totalMem` (см. `RamInfo.kt`).
  - Desktop/tests: синтетические значения.
- `MemoryBudget::reserve/release` — атомарный учёт; переполнение →
  `CoreError::OutOfMemory`. В capture-инкременте все аллокации ядра
  проходят через бюджет (allocator hooks).
- Тайлинг + mmap: тяжёлые массивы не загружаются целиком
  (`io::MappedFile`, chunk 1 MiB по умолчанию).

## Thermal throttling и пауза

Любой тяжёлый этап — порциями через `IPipelineStage`; runner применяет
политику `pause_after_chunks`, стадия может pausовать себя
(`StageStatus::Paused`). Чекпоинт переживает смерть процесса
(mmap-файл + finalized-флаг через валидный заголовок и hash).

## GPU-абстракция

`compute::IComputeBackend` — dispatch по имени ядра, буферы по id,
`KernelLaunch` (до 8 буферов + 16 скаляров, `work_items`).
Правило проекта: **сначала CPU-референс** (`CpuBackend`, синхронный) +
тест на синтетике; затем Metal (MSL, iOS) / Vulkan compute (GLSL, Android)
с тестом «GPU == CPU-эталон (допуск указан явно)».
Zero-copy: id-based контракт; ручки CVMetalTextureCache/AHardwareBuffer
подключаются в capture-инкременте через backend-specific create options.

## Ограничения платформ (зафиксированы)

- **RealityKit PhotogrammetrySession — ТОЛЬКО macOS.** На iOS не вызывается;
  ObjectCaptureSession (iOS) — только съёмка с гайдами, реконструкция —
  в ядре или офлайн на Mac.
- LiDAR: только iOS (sceneDepth ~256×192). Android — ARCore Depth API
  (depth-from-motion), метрический масштаб из ARCore pose.
- Лицензии: без AGPL/GPL (OpenMVS, TetGen, части CGAL), без оригинального
  INRIA 3DGS. См. LICENSES.md.

## Migration notes

- `Result<T,E>` — минимальный C++20-аналог `std::expected` (expected — C++23).
  При переходе тулчейна на C++23: заменить вызовы, удалить `Result.h`.

## Верифицировано в этом инкременте / переносится

- Windows: configure + build + ctest (63 тест-кейса) — выполнено на этой
  машине (Release и Debug, win-x64, MSVC /W4 /WX — зелёные).
- Entitlement-инкремент: офлайн Ed25519-верификация лицензий
  (third_party/ed25519, zlib, константное сравнение подписи),
  LicenseVerifier/Entitlement, единый гейт `CoreError::LicenseRequired`
  перед записью PLY, утилита tools/license-tool (host-only), публичный ключ
  в бинарнике (LicensePublicKey.h), fail-closed на нулевой ключ.
  Монетизация — docs/monetization.md.
- OBJ-экспорт: ObjWriter (ASCII, v/vn секции, 1-based `f i//i`),
  детерминированный, общий entitlement-гейт через src/ExportGate.h
  (PlyWriter рефакторнут на тот же хелпер).
- STL-экспорт: StlWriter (binary 80+4+50n little-endian float32,
  заголовок не начинается с "solid"; ASCII-вариант), facet normal —
  единичное кросс-произведение рёбер в float64 → float32, вырожденные
  грани — нулевая нормаль, attribute byte count = 0, валидация индексов
  до записи, общий entitlement-гейт.
- Выдача лицензий вручную по почте: tools/make-license.bat (device-код с
  разделителями, даты YYYY-MM-DD/now/none, самоверификация);
  license-tool issue/verify принимают hex-файл ключа; ключи и *.license
  игнорируются gitignore. Схема — docs/monetization.md.
- Лицензия в приложениях: JNI-мост (licenseInstall/checkExport/info/clear),
  DeviceCode (SecureRandom + prefs, формат 4x8 hex), LicenseState
  (импорт + кэш + реверификация при старте), SAF-пикер и VIEW-intent на
  Android; ObjC++-шим CamlidarLicense (SecRandomCopyBytes + Keychain) и
  fileImporter на iOS. UI: секция License с копируемым device-кодом.
  JVM-тесты DeviceCode (формат/парсинг) — testDebugUnitTest.
- Capture-контракты: capture/IFrameSource (DepthFrame non-owning view,
  Next/Latest, borrow-семантика «валиден до следующего next_frame»),
  SyntheticFrameSource (детерминированный паттерн, конечный поток) и
  FrameCodec (**CDF2**: самодостаточный кадр — заголовок 128B с intrinsics
  fx/fy/cx/cy и pose (кватернион+трансляция), float64 LE, + float32 LE
  пиксели). Платформенные источники (ARKit sceneDepth / ARCore Depth API)
  реализуют IFrameSource в своих инкрементах; ядро SDK не линкует.
- Fusion-инкремент: DepthUnprojector (pinhole unproject, float64,
  детерминизм бит-в-бит), FusionStage (IPipelineStage над CDF2-потоком:
  кадры через границы чанков буферизуются, checkpoint state FST**2** с
  полным облаком points+normals+triangles и bounds-проверками).
  Meshing-инкремент: нормали сурфелей — кросс-произведение лучей соседних
  пикселей (camera-space, повёрнутые pose, единичные), ScreenSpaceMesher —
  2 треугольника на полный 2×2-квад (одна диагональ, winding к сенсору),
  гейт по нулевой нормали (разрывы depth через max_depth_step отфильтровы-
  ваются ещё в unproject), MemoryBudget-резерв на пиксельную карту
  (только при сконфигурированном бюджете). Гарантии тестами: split ==
  aligned бит-в-бит, pause/resume == uninterrupted бит-в-бит (включая
  нормали и треугольники). TSDF-сшивка между кадрами — следующий
  meshing-этап.
- CI (GitHub Actions, commit 71bbaa2): core (windows-latest + ubuntu-24.04)
  — success; android (assembleDebug + JVM-тесты, arm64-v8a) — success;
  ios (xcframework + сборка приложения под симулятор) — success.
- Свифт/C++ interop через CamlidarCore.xcframework — линковка приложения
  подтверждена CI (сборка под симулятор).
- На-девайс прогон (камера/глубина) — следующий capture-инкремент.
- Capture-инкремент (Android): ARCore Depth API (`acquireDepthImage16Bits`,
  u16 LE миллиметры, `DepthMode.AUTOMATIC`) → CDF2-кадры (интринсики depth =
  `Camera.getTextureIntrinsics()`, масштабированные к размеру depth-картинки
  по официальной формуле сэмпла raw_depth_java; pose камеры ARCore
  (OpenGL-конвенция −Z вперёд) конвертируется композицией с флипом
  diag(1,−1,−1) — кватернион `q ⊗ (1,0,0,0)` (xyzw, 180° вокруг X) — в конвенцию ядра +Z
  вперёд, Y вниз). JNI-сессия фьюжна (CamlidarCapture.cpp → FusionStage):
  start/addFrame/stats/vertices/indices/export/setVolume/framesStored/reprocess;
  превью — GL_POINTS/треугольники в GLSurfaceView (бесплатно), экспорт PLY/OBJ
  через SAF-CreateDocument с лицензионным гейтом Entitlement
  (ERR_LICENSE_REQUIRED). Чистая конверсия — ArCoreMath (JVM-тесты
  ArCoreMathTest); строки — L10n (scan*). Живой прогон на устройстве —
  вручную (CI собирает, но не сканирует).
- Объём сканирования (фронт-гейт в FusionStage): сфера в мировых координатах
  (`VolumeClip`, дефолт выключен, r=0.5 м). Точки вне сферы не фьюзятся;
  конфиг не сериализуется в FST2 (чекпоинт bit-exact при disabled). Auto-center
  на первом кадре с трекингом: медиана валидной глубины в центральной трети
  (fallback 0.5 м). Смена центра/радиуса — со следующего кадра. In-memory
  reprocess: JNI хранит сырые кадры (кап 200 МиБ; при переполнении
  `scanFramesDropped > 0`, кнопка «Пересчитать» и смена решётки недоступны),
  `scanReprocess` создаёт свежий FusionStage и реплеит сохранённые кадры;
  при переполнении буфера отказывается, чтобы не потерять хвост скана.
  TSDF-ограничение и бокс — будущие вехи; `.cmlscan` — тоже.
- Профили сканирования (v0.1.29): `capture/ScanProfile.h` — чистая функция
  `(размер объекта, освещение, измеренная дистанция) -> ScanProfile`
  (DepthFilterConfig + FusionOptions + ObjectMaskConfig + TurntableConfig +
  радиус авто-сферы). Auto выбирает Small/Medium/Large по медиане рабочей
  дистанции, ручной выбор важнее. Small = 4 мм воксель / сфера 0.25 м / окно
  0.2–1.0 м, Medium = 8 мм / 0.6 м / 0.25–2.5 м, Large = 16 мм / 1.2 м /
  0.3–8 м; low light снижает confidence-порог, порог наблюдений и скорость
  камеры, добавляет проход сглаживания. Смена вокселя применяется перестройкой
  FusionStage и replay сохранённых кадров (`scanSetProfile` → тот же путь,
  что `scanReprocess`); фильтр/маска/observation gate применяются на живую.
  `scanStats` теперь отдаёт кэшированные счётчики последней экстракции, а
  превью обновляется с частотой 4 Гц: до этого каждый fused-кадр запускал
  полный marching tetrahedra и копировал весь меш через JNI. Детали и
  таблица пресетов — `docs/scan-quality.md`.
