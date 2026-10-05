# TUNA Sensor Parser

ROS 2 tabanlı insansız deniz aracı için UART ve I²C sensör verilerini tek bir düğümde işleyen C++ haberleşme katmanı.

## Neler yapıyor?

- Seri porttan GPS, IMU, LiDAR, görev ve kontrol paketlerini ayrıştırır.
- MPU6050 ve QMC5883L sensörlerinden I²C üzerinden veri okur.
- İvmeölçer ve jiroskop verilerini complementary filter ile birleştirir.
- Yönelim verisine Kalman filtresi uygular.
- Sensör çıktılarını ROS 2 topic'lerine yayınlar.
- Otonom modda motor PWM komutlarını seri hatta iletir.
- Seri cihaz koptuğunda yeniden bağlanmayı dener.

## Teknolojiler

![C++](https://img.shields.io/badge/C++-17-00599C?logo=cplusplus&logoColor=white)
![ROS 2](https://img.shields.io/badge/ROS%202-rclcpp-22314E?logo=ros&logoColor=white)
![Linux](https://img.shields.io/badge/Linux-I%C2%B2C%20%2B%20UART-FCC624?logo=linux&logoColor=black)

## Donanım ve arayüzler

- MPU6050 — ivmeölçer ve jiroskop
- QMC5883L — manyetometre
- UART — mikrodenetleyici ve çevre birimleri
- ROS 2 — sensör, görev ve kontrol mesajlaşması

> Bu depo, daha büyük TUNA insansız deniz aracı yazılımının sensör/haberleşme bileşenini içerir. Derleme için ilgili `tuna_interfaces` mesaj paketleri gereklidir.
