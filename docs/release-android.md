# Релиз Android APK (прямая раздача)

Канал: подписанный APK на GitHub Releases по тегу `v*`. Без Google Play.
CI-workflow: `.github/workflows/android-release.yml`.

## Один раз: keystore и секреты

На машине с JDK (подойдёт тот же temurin 17) сгенерируй ключ:

```
keytool -genkeypair -v -keystore camlidar-release.jks \
  -alias camlidar -keyalg RSA -keysize 2048 -validity 10000
```

Запомни пароль keystore, пароль ключа (можно тот же) и alias (`camlidar`).
Файл `camlidar-release.jks` — **никогда не в репо** (потеря = невозможность
обновлять приложение; утечка = кто-то может выпускать APK от твоего имени).

Добавь в GitHub Secrets репозитория (Settings → Secrets and variables →
Actions → New repository secret):

| Секрет | Значение |
|---|---|
| `CAMLIDAR_KEYSTORE_B64` | base64 от jks: `base64 -w0 camlidar-release.jks` (Linux/macOS) или `[Convert]::ToBase64String([IO.File]::ReadAllBytes("camlidar-release.jks"))` (PowerShell) |
| `CAMLIDAR_KEYSTORE_PASSWORD` | пароль keystore |
| `CAMLIDAR_KEY_ALIAS` | `camlidar` |
| `CAMLIDAR_KEY_PASSWORD` | пароль ключа (можно тот же, что у keystore) |

## Каждый релиз

1. Подними версию в `platform/android/app/build.gradle.kts`:
   `versionCode` +1 (целое, монотонно), `versionName` = "X.Y.Z".
2. Закоммить, дождись зелёного CI на main.
3. Поставь тег и запушь:
   ```
   git tag v0.1.0
   git push origin v0.1.0
   ```
4. Workflow соберёт подписанный APK, проверит подпись `apksigner verify`,
   создаст GitHub Release `v0.1.0` с ассетом `camlidar-v0.1.0-arm64.apk`.

## Локальная release-сборка (опционально)

```
# Windows PowerShell
$env:CAMLIDAR_KEYSTORE_PATH = "C:\keys\camlidar-release.jks"
$env:CAMLIDAR_KEYSTORE_PASSWORD = "..."
$env:CAMLIDAR_KEY_ALIAS = "camlidar"
.\gradlew :app:assembleRelease
```

Без переменных окружения release-сборка подписывается debug-ключом:
APK ставится для теста, но **публиковать его нельзя**.

## Первая установка у пользователя

APK arm64-v8a, Android 10+. Скачать из GitHub Release → разрешить
установку из этого источника → запустить. На экране появится device-код
для письма владельцу (выдача лицензии — docs/monetization.md); без
лицензии экспорт заблокирован (`CoreError::LicenseRequired`).

## Обновления из приложения

Кнопка «Check for updates» в приложении: запрос
`api.github.com/repos/Djonros/camlidar/releases/latest` → сравнение тега
с текущей версией → скачивание `camlidar-<тег>-arm64.apk` в
`cacheDir/updates/` → системный установщик через FileProvider
(`ACTION_VIEW`, `application/vnd.android.package-archive`). Требуются
`INTERNET` + `REQUEST_INSTALL_PACKAGES` (манифест) и разовый грант
«install unknown apps» для Camlidar — Android сам показывает запрос при
первом обновлении. Обновление с той же подписью ставится поверх без
удаления (данные и лицензия сохраняются). Ошибки сети молча показывают
«update check failed» — проверка не мешает работе приложения.

iOS обновляется стандартно через TestFlight/App Store; in-app update
check не нужен (docs/architecture.md).
