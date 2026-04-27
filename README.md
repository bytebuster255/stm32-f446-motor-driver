# STM32 Micro-ROS Motor Controller (Nucleo-F446RE)

Bu firmware, 4 tekerlekli skid-steer (tank sürüşü) robotlar için tasarlanmış, micro-ROS tabanlı bir motor kontrol ve encoder geri bildirim sistemidir.

## 🔌 Donanım Bağlantı Tablosu

Aşağıdaki pin tanımlamaları Nucleo-F446RE kartı üzerindeki Arduino header isimlerine göre düzenlenmiştir.

| Motor / Fonksiyon | PWM (Hız) | DIR (Yön) | ENCODER (Sinyal) |
| :--- | :---: | :---: | :---: |
| **Motor 1 (Sol Ön)** | `D7` | `D6` | `D5` |
| **Motor 2 (Sağ Ön)** | `D3` | `D4` | `D2` |
| **Motor 3 (Sol Arka)** | `D10` | `D9` | `D8` |
| **Motor 4 (Sağ Arka)** | `A3` | `A4` | `A5` |

> **Not:** Encoder pinleri `INPUT_PULLUP` modundadır. Motor sürücünüzün ve encoder'ınızın GND hattını Nucleo'nun GND hattı ile birleştirmeyi unutmayın.

## 🛰 ROS 2 Arayüzü

### Yayınlanan Konular (Publishers)

- `/encoder_ticks_1` (std_msgs/Int32)
- `/encoder_ticks_2` (std_msgs/Int32)
- `/encoder_ticks_3` (std_msgs/Int32)
- `/encoder_ticks_4` (std_msgs/Int32)

### Abone Olunan Konular (Subscriptions)

- `/cmd_vel` (geometry_msgs/Twist): Robotun lineer ve açısal hız komutlarını dinler.

## 🚀 Hızlı Başlangıç

### 1. USB Yetkisi Ver

Terminalden cihazın bağlı olduğu porta erişim yetkisi tanımlayın:

```bash
sudo chmod 666 /dev/ttyACM0
```

### 2. Micro-ROS Agent'ı Başlat

Nucleo ile ROS 2 arasındaki köprüyü kurmak için agent'ı seri port üzerinden başlatın:

```bash
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM0
```

### 3. Bağlantıyı Kontrol Et

Agent çalıştıktan sonra yeni bir terminalde nodeları listeleyerek bağlantıyı doğrulayın:

```bash
ros2 node list
# Listede 'mcu_motor_node' görünmelidir.
```
