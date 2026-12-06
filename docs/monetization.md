# Монетизация и entitlements

Статус: **реализовано в ядре (entitlement-инкремент)**: гейт
`CoreError::LicenseRequired` перед `IExporter::write()`, офлайн Ed25519-верификация
(third_party/ed25519), `Entitlement::install/check_export`,
`tools/license-tool` (gen-keypair/make-payload/sign/verify/issue), публичный ключ в
`core/include/camlidar/license/LicensePublicKey.h`. Приватный ключ — GitHub
secret `LICENSE_SIGNING_KEY`; до первой продакшн-подписи ключ в репо —
заглушка из нулей (верификация fail-closed, любой экспорт лицензируется
только через `install_verified` в тестах).

## Выдача лицензий: вручную, по почте (решение владельца)

Магазины (StoreKit 2 / Play Billing) на этом этапе **не используются**.
Схема выдачи:

1. Покупатель оплачивает лицензию и присылает device-код из приложения
   (32 hex-символа; формат с разделителями принимается как есть).
2. Владелец запускает `tools\make-license.bat`:

   ```
   tools\make-license.bat subscription A1B2C3D4-E5F6... 2026-12-01 2027-12-01 C:\licenses\buyer.license
   ```

   Аргументы: продукт (`onetime`|`subscription`), device-код (или `none`),
   дата выдачи и expiry (unix | `YYYY-MM-DD` | `now` | `none`). Батник
   находит `license-tool.exe` (build\win-x64), берёт ключи
   `license-pub.hex` / `license-priv.hex` рядом с собой (вне репо,
   игнорируются gitignore), подписывает и **самоверифицирует** лицензию.
3. Файл `.license` (106 байт) отправляется покупателю по почте.
4. Приложение импортирует файл; платформенный слой вызывает
   `Entitlement::install()`; экспорт разблокирован. Проверка полностью
   офлайн, сеть не нужна.

Одна лицензия = одно устройство (device-bound); «перенос» на новое
устройство = выдача новой лицензии владельцем.

Приложение (платформенный инкремент):
- **Device-код**: экран лицензии показывает сгруппированный код
  (`xxxxxxxx-xxxxxxxx-xxxxxxxx-xxxxxxxx`); Android — SecureRandom +
  SharedPreferences, iOS — SecRandomCopyBytes + Keychain.
- **Пошаговый флоу активации** на экране лицензии («How to activate»):
  1. **Copy device code** — код в буфер обмена одной кнопкой
     (Android: ClipboardManager, iOS: UIPasteboard); код остаётся
     выделяемым для ручного копирования.
  2. **Email the code to us…** — открывает почтовый клиент с готовым
     письмом владельцу (`djonros@gmail.com`, тема «Camlidar license
     request», в теле — код устройства и модель телефона): покупателю
     остаётся нажать «отправить». Android: ACTION_SENDTO mailto +
     resolveActivity (visibility через `<queries>`); iOS: mailto URL
     через URLComponents, canOpenURL (mailto exempt от
     LSApplicationQueriesSchemes). Без почтового приложения на экране
     остаётся адрес для ручной отправки.
  3. **Import license file…** или «Открыть в приложении» из почты:
     Android — SAF-пикер + VIEW-intent на любом mime, iOS — fileImporter
     + document type `ru.camlidar.license` (.license, public.data) с
     `.onOpenURL` (Mail/Files показывают «Open in Camlidar»).
- **Обратная связь при импорте**: Android показывает toast с результатом
  («license installed, export unlocked» / «not a Camlidar license file» /
  «license rejected (wrong device, expired, or invalid)») и обновляет
  статус на экране; iOS пишет результат в message на экране. После
  импорта платформенный слой вызывает `Entitlement::install()`;
  лицензия кэшируется (Android: SharedPreferences, iOS: Keychain) и
  реверифицируется при каждом старте — истёкшая лицензия закрывает гейт
  сама.
- Сообщения об ошибках не различают «нет лицензии» / «подделана» /
  «другое устройство» / «истекла» (docs/monetization.md, единый
  `LicenseRequired`).
- **Язык интерфейса (RU/EN)**: все строки экрана лицензии локализованы
  (Android: `L10n.kt`, iOS: `L10n.swift` в CamlidarKit); выбор
  сохраняется в app-prefs (`lang`), по умолчанию — язык системы (ru →
  русский, иначе английский); переключатель «Язык / Language» внизу
  экрана. Английская тема письма «Camlidar license request» остаётся
  фильтром почты владельца; русским покупателям уходит тема «Запрос
  лицензии Camlidar». Письмо от владельца: `tools/make-license.bat` —
  интерактивный мастер на русском (CLI-режим с 5 аргументами не
  изменился).

## Продуктовая модель

| Действие | Режим |
|---|---|
| Сканирование, мониторинг, предпросмотр | бесплатно |
| Создание файлов (в памяти приложения) | бесплатно |
| Сохранение на диск | подписка или разовый платёж |
| Экспорт (PLY/OBJ/STL/glTF/USDZ) | подписка или разовый платёж |
| Передача/шеринг файлов | подписка или разовый платёж |

## Техническая схема

- **Единая точка контроля**: entitlement-проверка перед `IExporter::write()`.
  Нет активного entitlement → ядро возвращает `CoreError::LicenseRequired`
  (новая вариант в `Error.h`), экспорт невозможен в обход UI. Бесплатная
  часть приложения не содержит точек сохранения.
- **Лицензия**: payload (product: `subscription` / `onetime`, issue date,
  expiry для подписки, device-bound id) + Ed25519-подпись. Проверка
  полностью offline — сеть при экспорте не нужна.
- **Ключи**:
  - публичный ключ — файл в репо, компилируется в бинарник
    (`core/include/camlidar/license/LicensePublicKey.h`);
  - приватный ключ — генерируется локально, **никогда не попадает в репо**
    и в историю; хранится на машине подписания рядом с
    `tools/make-license.bat` (`license-priv.hex`, игнорируется gitignore)
    и в GitHub repo secrets как `LICENSE_SIGNING_KEY`.
- **Покупки**: StoreKit 2 / Google Play Billing не используются; выдача —
  вручную по почте (см. выше). Ядро только верифицирует подписанную
  лицензию и не знает о каналах доставки.
- **Верификация подписи** — constant-time сравнение; при провале — та же
  ошибка `LicenseRequired`, без различения «нет лицензии» / «подделана» в
  сообщении пользователю.

## Правила безопасности

1. Никаких секретов в репо и в истории (приватный ключ — только secrets).
2. Публичный ключ в бинарнике: подмена лицензии без приватного ключа
   невозможна; подмена бинарника — вне модели угроз (аппаратные платформы).
3. Проверка entitlement — до любой записи файла пользователем; ядро никогда
   не пишет экспорт «сначала, а проверить потом».

## Анти-цели (не делаем)

- Онлайн-активация/DRM-обфускация: офлайн-проверка подписи достаточна для
  модели угроз «честный пользователь + случайная утечка».
- Сервер entitlements: нет бэкенда в продукте на этом этапе.
