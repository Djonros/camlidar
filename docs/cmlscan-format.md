# Формат архива скана `.cmlscan` (спека v0)

Статус: v0 — контейнер для спайка серверной фотограмметрии
(`tools/cmlscan2colmap.py`, `spike/`). Писер на девайсе — отдельная веха;
сейчас формат создаёт только генератор тестовой фикстуры
(`tools/make_test_cmlscan.py`). Читатель — `tools/cmlscan2colmap.py`.

## 1. Контейнер

`.cmlscan` — ZIP-архив (magic `PK\x03\x04`):

- все записи **ZIP_STORED** (без компрессии): JPEG/PNG байты кадров
  кладутся в архив ровно в том виде, в каком их отдал захват — «без
  пережатия» гарантируется побайтовой копией и на записи, и на экспорте;
- метка времени записей фиксированная (1980-01-01), `create_system = 3`;
  генерация воспроизводима **в той же среде** (та же ОС/zlib/libm):
  `tools/make_test_cmlscan.py --check` пересобирает архив в памяти и
  сравнивает с файлом побайтово (CI делает это на обоих раннерах).
  Кросс-платформенная побайтовая идентичность не гарантируется — zlib
  разных сборок даёт разные IDAT-байты, libm может расходиться в
  последнем ULP; для детерминизма внутри среды этого достаточно.

ZIP вместо кастомного бинарника: стандартная запись/чтение на всех
платформах (java.util.zip на Android, libzip/NSFileCoordinator на iOS,
stdlib `zipfile` в тулзе), произвольный доступ к кадрам без полного
распакования, без новых зависимостей в ядре.

## 2. Раскладка

```
scan.cmlscan
├── cmlscan.json          метаданные (единственный JSON, обязателен)
└── images/NNNNNN.<ext>   кадры в порядке съёмки (в v0 — только keyframe)
```

`images/NNNNNN.<ext>` — 6-значный десятичный индекс с нуля, `ext` —
`png` или `jpeg`. Индексы без дыр, порядок = порядок съёмки.

## 3. cmlscan.json

```json
{
  "format": "cmlscan",
  "version": 0,
  "device_model": "Pixel 8",
  "app_version": "0.1.28",
  "color_frame": "png",
  "pose_convention": "camera_to_world",
  "pose_rotation_order": "xyzw",
  "frames": [
    {
      "image": "images/000000.png",
      "timestamp_ns": 0,
      "keyframe": true,
      "pose_q_xyzw": [0.0, 0.0, 0.0, 1.0],
      "pose_t_m": [0.0, 0.0, 0.0],
      "color_intrinsics": {"fx": 220.0, "fy": 220.0, "cx": 160.0, "cy": 120.0,
                           "width": 320, "height": 240}
    }
  ]
}
```

| Поле | Тип | Обяз. | Смысл |
|---|---|---|---|
| `format` | str | да | литерал `"cmlscan"` |
| `version` | int | да | `0`; версия больше — читатель отказывается |
| `device_model`, `app_version` | str | нет | информационные |
| `color_frame` | str | да | `"png"` или `"jpeg"` — кодек кадров |
| `pose_convention` | str | да | литерал `"camera_to_world"` |
| `pose_rotation_order` | str | да | литерал `"xyzw"` |
| `frames` | list | да | ≥2 записи; порядок = порядок съёмки |

Поля кадра:

| Поле | Тип | Обяз. | Смысл |
|---|---|---|---|
| `image` | str | да | строго `"images/<имя>.<ext>"`, два компонента |
| `timestamp_ns` | int | да | неубывающие наносекунды от начала сессии |
| `keyframe` | bool | нет (деф. true) | в v0 все кадры — keyframe; читатель пропускает `false` (задел под v1) |
| `pose_q_xyzw` | [4] float | да | кватернион ориентации камеры, единичный (±1e-6) |
| `pose_t_m` | [3] float | да | позиция камеры в мире, метры |
| `color_intrinsics` | obj | да | RGB-интринсики: `fx`, `fy`, `cx`, `cy` (пиксели), `width`, `height` |

Интринсики всех кадров должны совпадать бит-в-бит: одна камера на
устройство (см. §6). Все числа конечные (без NaN/Inf).

## 4. Конвенция позы

`pose` = **camera→world** (позиция и ориентация камеры в мире):
`P_world = R_cw · P_camera + t_cw`, кватернион — `R_cw`, порядок xyzw.

Это фактическая конвенция ядра: все места использования читают
`camera_pose.matrix()` как cam→world —
`DepthUnprojector.cpp:53` (`world_from_camera = header.camera_pose.matrix()`),
`TsdfVolume.cpp:237`, `FusionStage.cpp:184`
(`camera_pose.matrix().inverse() * world_point`), `TurntableStage.cpp:408`.
Комментарий в `GeometryTypes.h` («world to camera space») устаревший; при
появлении писера на девайсе поправить комментарий, не конвенцию.

Оси камеры: X вправо, Y вниз, Z вперёд — та же конвенция, что после
ARCore/ARKit-флипа в ядре и в OpenCV/COLMAP. Поэтому при конверсии в
COLMAP флип осей не нужен, только инверсия трансформации (§6).

## 5. Чтение (валидация читателя)

1. ZIP читается; `cmlscan.json` есть; `format="cmlscan"`; `version=0`.
2. Пути: строго `images/<имя>`, без `..`, без абсолютных.
3. Байты каждого кадра есть в архиве и непусты.
4. Кватернионы единичные (±1e-6); все числа finite.
5. Keyframe ≥ 2 (меньше — COLMAP строить нечего).
6. Интринсики всех keyframe совпадают точно — иначе отказ.
7. `keyframe: false` — кадр пропускается (не попадает в экспорт).

## 6. Экспорт в COLMAP (tools/cmlscan2colmap.py)

```
<out>/images/NNNNNN.<ext>   побайтовые копии кадров в порядке keyframe
<out>/cameras.txt           ОДНА камера: 1 PINHOLE width height fx fy cx cy
<out>/poses_prior.txt       priors в формате COLMAP images.txt
<out>/sparse-prior/         cameras.txt + images.txt (= priors) + пустой
                            points3D.txt — готовая модель для
                            point_triangulator --input_path
<out>/export_summary.txt    счётчики + заметка о подаче priors
```

- Имена кадров — по порядку keyframe (`000000.<ext>` …), независимо от
  имён внутри архива.
- `poses_prior.txt`: `IMAGE_ID qw qx qy qz tx ty tz CAMERA_ID NAME` —
  внимание: кватернион **qw-first**, вторая строка каждой записи пустая.
  Поза пересчитывается из camera→world в **world→camera** (конвенция
  COLMAP): `q_wc = conj(q_cw)`, `t_wc = −R_cwᵀ · t_cw`. `NAME` — имя файла
  относительно `images/`, `CAMERA_ID = 1`.
- Файл называется `poses_prior.txt` (не `images.txt`), чтобы mapper не
  подхватил его случайно; для point_triangulator готова копия в
  `sparse-prior/images.txt`.

### Подача priors в COLMAP (ответ)

Прямой подачи произвольных поз-приоров файлом в COLMAP CLI **нет**
(ни `feature_extractor`, ни `mapper` не принимают images.txt-priors как
аргумент). Два пути без ручной правки файлов:

1. **point_triangulator** — позы используются как известные фиксированные:
   `colmap point_triangulator --workspace_path W --input_path
   <out>/sparse-prior --output_path sparse-t` (после feature_extractor +
   matcher по тому же датасету): точки триангулируются по матчам при
   зафиксированных позах из priors.
2. **mapper с инициализацией**: `colmap mapper --input_path
   <модель-с-priors> --Mapper.fix_existing_images 1` — priors
   фиксируются, остальные кадры долетают (COLMAP 3.8+; подтвердить
   поведение своей версии на спайке).

В спайке priors используются для контроля: сравнение оценённых mapper'ом
поз с `poses_prior.txt` (те же имена кадров).

## 7. Что не входит в v0 (v1+)

- depth-планы CDF3 и чекпоинт TSDF (серверный ре-фьюжн);
- non-keyframe кадры в архиве (поле `keyframe` уже поддержано);
- конфиг сессии/профиля, маска объекта, turntable-метаданные;
- сжатие `cmlscan.json` (файл мал, ZIP_STORED сохраняет
  детерминированность байт-в-байт).
