# Практическая работа 5 · SLAM · вариант 10

Пакет `practice05_slam` запускает TurtleBot3 Burger в Webots и строит карту
по LiDAR и колёсной одометрии через `slam_toolbox`. Условия работы описаны
в [TASK.md](TASK.md). Анализ четырёх записей сохранён в
[ноутбуке](analysis/slam_experiments.ipynb).

## Сцена и системы координат

Площадка 6 × 6 м, стены высотой 0,5 м и неподвижные цифры **1** и **0**
высотой 0,4 м взяты из практики 4. У единицы асимметричный верхний выступ
и широкое основание, у нуля есть внутренний просвет. Начальная поза робота
в системе сцены `world` равна `(0, −2.2, 0)` в метрах и радианах.

Эталонная карта `maps/digits_10.yaml` и `maps/digits_10.pgm` построена по
геометрии сцены на высоте LiDAR. Она имеет 121 × 121 ячейку с шагом 0,05 м.
Скрипт `python3 scripts/generate_map.py` из папки практики воспроизводит
оба файла. Эталон публикуется в `/reference_map` для отображения в RViz и
читается ноутбуком из файла. Для наложения в RViz включите слой Reference map.
Входы SLAM — нормализованные сканы `/scan`
и колёсный TF `odom → base_link`.

```text
world
├── base_link_gt
└── map
    └── odom
        └── base_link
```

Супервизор публикует `world → base_link_gt` и часы симуляции. Статическое
преобразование `world → map` задаётся начальной позой робота, так как пустая
карта SLAM начинается у робота. Преобразование для чистой одометрии
фиксируется отдельно в ноутбуке по синхронным начальным позам.
Истинная поза используется для анализа, а управление задаётся постоянными
командами.

## Сборка и запуски

Используйте ROS 2 Jazzy и Webots R2025a из подготовленного окружения курса
с графикой. Запуск окружения описан в [README курса](../../README.md).
Из workspace, где корень репозитория или папка практики находится в путях
поиска colcon, выполните:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select practice05_slam
source install/setup.bash
```

Перейдите в `practices/practice-05`. Запускайте эксперименты по одному,
дожидаясь завершения каждого. Для всех четырёх используется один launch-файл.

```bash
ros2 launch practice05_slam experiment.launch.py experiment:=standard_0
ros2 launch practice05_slam experiment.launch.py experiment:=standard_002
ros2 launch practice05_slam experiment.launch.py experiment:=standard_01
ros2 launch practice05_slam experiment.launch.py experiment:=tuned_0
```

| Эксперимент | Конфигурация | `encoderNoise`, рад |
| --- | --- | ---: |
| `standard_0` | `standard.yaml` | 0 |
| `standard_002` | `standard.yaml` | 0,02 |
| `standard_01` | `standard.yaml` | 0,1 |
| `tuned_0` | `tuned.yaml` | 0 |

Launch создаёт временный мир с указанным `encoderNoise`. Поле задаёт
стандартное отклонение гауссовского шума датчиков положения обоих колёс
в локальном `TurtleBot3Burger.proto`. Каждый запуск начинает новую карту.

После подключения подписок rosbag, активации колёсного контроллера и
получения первой карты робот получает `v=0,176 м/с` и `ω=0,08 рад/с` с
частотой 10 Гц по времени симуляции. Он движется 319 с по окружности
радиусом около 2,2 м. После остановки запись продолжается как минимум 12 с
и захватывает свежую карту. Затем launch завершает симуляцию и сохраняет MCAP.

Webots и RViz по умолчанию запускаются с графикой в режиме реального
времени. Для ускоренного сбора данных можно передать
`mode:=fast gui:=false use_rviz:=false`. Повторный запуск требует нового пути
записи. Для видео можно использовать:

```bash
ros2 launch practice05_slam experiment.launch.py experiment:=tuned_0 bags_dir:=/tmp/practice05-video
```

## Параметры SLAM

База — стандартный `online_async_launch.py` и его параметры ROS 2 Jazzy.
В [standard.yaml](config/standard.yaml) выставлены `base_frame: base_link`
для колёсного TF и `max_laser_range: 3.5` для LDS-01. Штатное разрешение
0,05 м сохранено. В launch включено `use_sim_time: true`, а узел запускается
в режиме `mapping`. Адаптер сканов переставляет лучи с убывающими углами
в возрастающий порядок, сохраняя длину и направление каждого луча.
Это обеспечивает совместимость с версией драйвера Webots из окружения
курса. [Исправление драйвера Webots ROS 2](https://github.com/cyberbotics/webots_ros2/pull/1063)

Изменения в [tuned.yaml](config/tuned.yaml) относительно стандартного
запуска:

| Параметр | Стандарт | Подбор |
| --- | ---: | ---: |
| `minimum_travel_distance`, м | 0,50 | 0,20 |
| `minimum_travel_heading`, рад | 0,50 | 0,12 |
| `correlation_search_space_dimension`, м | 0,50 | 0,30 |
| `correlation_search_space_smear_deviation`, м | 0,10 | 0,04 |

Меньшие пороги увеличивают частоту сопоставления сканов на окружности.
Более узкий поиск ограничивает поправку к одометрии. Меньшее размытие
снижает влияние точек вдали от края препятствия при локальном сопоставлении. Сравнение по данным записи приведено в ноутбуке.

## Записанные данные

Записи четырёх запусков находятся в `bags/<эксперимент>/`. Временные
метки записи соответствуют времени симуляции.

| Топик | Данные для анализа |
| --- | --- |
| `/tf` | Истинная поза, колёсная одометрия и поправка SLAM `map → odom` |
| `/tf_static` | Начальное преобразование `world → map` |
| `/map` | Сетки занятости SLAM, включая карту после четвёртого круга |
| `/cmd_vel` | Временные метки начала движения и остановки |

## Ноутбук

Ноутбуку нужны ROS 2 Jazzy с `rosbag2_py` и поддержкой MCAP, типы сообщений
ROS из окружения курса, Jupyter Notebook, NumPy, Matplotlib, Pillow и
PyYAML. Выполните из папки практики:

```bash
source /opt/ros/jazzy/setup.bash
python3 -m venv --system-site-packages ~/practice05-notebook
source ~/practice05-notebook/bin/activate
python -m pip install notebook numpy matplotlib Pillow PyYAML
cd analysis
python -m notebook slam_experiments.ipynb
```

Откройте ядро Python 3 из этого окружения и выполните все ячейки.
Ноутбук читает четыре записи, строит графики ошибок и отмечает круги
по GT, выводит ATE и ошибки замыкания, приводит карты к сетке эталона и
сравнивает их по Coverage и IoU.
