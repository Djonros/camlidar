# Camlidar

Мобильное приложение 3D-сканирования объектов (iOS + Android).
Вход: RGB-камера + LiDAR (где доступен). Выход: текстурированный меш
в USDZ / glTF / OBJ / STL / PLY.

## Статус

Инкремент 1 — скелет: ядро `camlidar_core` (C++20), мосты iOS/Android,
юнит-тесты, CI-конфигурации. Захват кадров, GPU-бэкенды и алгоритмы
реконструкции — в следующих инкрементах (см. `docs/architecture.md`).

## Профили сканирования (v0.1.29)

В приложении выбирается класс объекта — **Авто / Малый / Средний / Крупный**
— и режим **Мало света**. Профиль согласованно меняет воксель TSDF (4/8/16
мм), радиус авто-сферы (0.25/0.6/1.2 м), окно глубины, порог confidence,
observation gate, допуски маски объекта, cleanup и параметры карусели.
«Авто» выбирает класс по измеренной рабочей дистанции; прицел показывает
«ближе / норма / дальше». Подробности, таблица пресетов и ограничения —
`docs/scan-quality.md`.

В том же инкременте убран полный пересчёт меша на каждый fused-кадр:
`scanStats` отдаёт кэшированные счётчики, превью и статистика обновляются с
частотой 4 Гц.

## Сборка ядра

### Windows (developer machine)

Сборка выполняется через MSVC-тулчейн из Visual Studio. Скрипт
`tools/build-core-windows.ps1` инициализирует окружение VS (vcvars64),
конфигурирует и собирает пресет `win-x64`, затем запускает тесты.

```powershell
powershell -ExecutionPolicy Bypass -File tools\build-core-windows.ps1
```

Вручную:

```powershell
cmake --preset win-x64
cmake --build --preset win-x64
ctest --preset win-x64
```

Требуется, чтобы `cmake` и `ninja` были в PATH (или входят в комплект
Visual Studio — тогда запускайте из Developer Command Prompt).

### Linux

```bash
cmake --preset linux-x64
cmake --build --preset linux-x64
ctest --preset linux-x64
```

### Android

Собирается Gradle-проектом `platform/android` (externalNativeBuild подтягивает
ядро через `platform/android/jni/CMakeLists.txt`). Требуется Android SDK/NDK,
путь к NDK задаётся в `platform/android/local.properties`.

```bash
cd platform/android
./gradlew :app:assembleDebug :app:testDebugUnitTest
```

### iOS

Собирается на Mac: `tools/build-ios.sh` собирает ядро для device и simulator
(CMake-пресеты `ios-arm64` / `ios-sim-arm64`), формирует статический
xcframework и генерирует Xcode-проект через XcodeGen (`platform/ios/project.yml`).

```bash
cd platform/ios
xcodegen generate
xcodebuild -project CamlidarApp.xcodeproj -scheme CamlidarApp \
  -destination 'generic/platform=iOS Simulator' build
```

Требования: macOS 14+, Xcode 15.4+ (Swift 5.10 для Swift/C++ interop),
XcodeGen, CMake+Ninja.

## Тесты

Юнит-тесты ядра — doctest, запускаются ctest (пресеты `win-x64`,
`win-x64-debug`, `linux-x64`). Покрытие: Result, MemoryBudget (лимит 40% RAM),
MappedFile (mmap), детерминизм чекпоинт-пайплайна, PLY round-trip.

## Лицензии зависимостей

Список вендорных зависимостей и их лицензий: `LICENSES.md`.
Запрещены к добавлению: AGPL/GPL-библиотеки (OpenMVS, TetGen, части CGAL),
оригинальный INRIA 3D Gaussian Splatting (non-commercial license).
