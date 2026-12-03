# Лицензии зависимостей Camlidar

Политика: только permissive-лицензии. AGPL/GPL запрещены
(OpenMVS, TetGen, части CGAL), оригинальный INRIA 3DGS запрещён
(non-commercial). Каждая вендорная зависимость фиксируется в этой таблице
с версией и SHA256 артефакта.

## Вендорные зависимости (third_party/)

| Компонент | Версия | Лицензия | Источник | SHA256 |
|---|---|---|---|---|
| doctest | 2.4.12 | MIT | github.com/doctest/doctest (single header) | 94029A7D32DA24A56249658147DBD2B33FF0B9ED665295CBBAF19AAFFF5B0CED |
| Eigen | 3.4.0 | MPL2 | gitlab.com/libeigen/eigen (tar.gz) | 8586084F71F9BDE545EE7FA6D00288B264A2B7AC3607B974E54D13E7162C1C72 |
| ed25519 | b1f19fab (master) | zlib | github.com/orlp/ed25519 (zip) | 75F39E64F22EC7474E7881315A3F9135AFE6C990737388FB16A6950911B55721 |

## Планируемые (ещё не подключены)

| Компонент | Лицензия | Статус |
|---|---|---|
| OpenCV | Apache 2.0 | не подключено, планируется в capture/алгоритм-инкрементах |
| Ceres Solver | BSD 3-Clause | не подключено, планируется в SOLVER-инкременте |
| Open3D | MIT | не подключено, планируется в meshing-инкременте |

## Собственный код

Ядро и платформенный код Camlidar — собственность владельца проекта
(лицензия назначается владельцем репозитория).
