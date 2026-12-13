# 🤖 Mini CNC Plotter - Máy Vẽ Tranh 2D Từ Ổ DVD Cũ

![STM32](https://img.shields.io/badge/MCU-STM32F103C8T6-blue)
![C/C++](https://img.shields.io/badge/Language-C%2FC%2B%2B-orange)
![Python](https://img.shields.io/badge/Language-Python-yellow)
![Status](https://img.shields.io/badge/Status-In_Progress-brightgreen)

> **Dự án xây dựng một hệ thống máy vẽ 2D (CNC Plotter) chi phí thấp, tận dụng cơ cấu cơ khí từ ổ đĩa DVD cũ. Hệ thống được điều khiển bởi vi điều khiển STM32 và phần mềm xử lý ảnh trên máy tính.**

<img src="1.jpg" width="600" alt="Toàn cảnh CNC Drawing">

---

## 📑 Mục lục
- [Giới thiệu dự án](#-giới-thiệu-dự-án)
- [Tính năng nổi bật](#-tính-năng-nổi-bật)
- [Cấu trúc hệ thống](#-cấu-trúc-hệ-thống)
- [Danh sách linh kiện (Hardware)](#-danh-sách-linh-kiện)
- [Video Demo](#-video-demo)
- [Phân công công việc nhóm](#-phân-công-công-việc)

---

## 🎯 Giới thiệu dự án
Dự án này là sự kết hợp giữa Xử lý ảnh, Truyền thông Serial và Điều khiển chuyển động (Motion Control). Hệ thống nhận đầu vào là một bức ảnh số (Raster), xử lý thành các đường nét (Vector), xuất ra mã G-code và gửi xuống vi điều khiển STM32 để điều khiển các động cơ bước vẽ lại bức tranh đó ra giấy.

## ✨ Tính năng nổi bật
* **Chuyển đổi Ảnh sang G-code:** Tự động tách viền và nội suy đường đi từ ảnh đầu vào.
* **Handshaking Protocol:** Giao thức giao tiếp UART ổn định giữa PC và STM32 (Send - Wait "OK" - Send).
* **Thuật toán Bresenham:** Tính toán nội suy tuyến tính giúp 2 động cơ bước phối hợp mượt mà để vẽ các đường chéo không bị răng cưa.
* **Microstepping 1/16:** Sử dụng Driver A4988 với cấu hình vi bước, giúp tăng độ mịn của nét vẽ và giảm tiếng ồn động cơ.

---

## 🧠 Cấu trúc hệ thống
Dự án được chia làm 3 tầng (Layers) hoạt động độc lập và song song:

1. **High-Level (PC - Python):** Xử lý hình ảnh (OpenCV/Inkscape), tạo file `.nc` (G-code) và truyền dữ liệu qua cổng Serial.
2. **Middle-Level (STM32 - Parser):** Tiếp nhận chuỗi ký tự qua UART, bóc tách dữ liệu (Parser) thành các tọa độ X, Y và lệnh nâng/hạ bút.
3. **Low-Level (STM32 - Motion Control):** Sử dụng Hardware Timer ngắt để chạy thuật toán điều khiển động cơ bước và phát xung PWM điều khiển Servo.


---

## 🛠 Danh sách linh kiện
| Linh kiện | Chức năng | Số lượng |
| :--- | :--- | :--- |
| **STM32F103C8T6 (Blue Pill)** | Vi điều khiển trung tâm | 1 |
| **CNC Shield V3** | Mạch đệm kết nối phần cứng | 1 |
| **A4988 Stepper Driver** | Điều khiển động cơ bước (chỉnh Vref < 0.2V) | 2 |
| **Động cơ bước đĩa quang (DVD)**| Trục X (Bàn vẽ) và Trục Y (Bút vẽ) | 2 |
| **Servo SG90** | Cơ cấu nâng/hạ bút (Z-axis) | 1 |
| **Mạch hạ áp LM2596** | Hạ 12V xuống 5V nuôi hệ thống Logic | 1 |
| **Nguồn PD Trigger 12V** | Cấp nguồn chính cho CNC Shield | 1 |

<img src="image.png" width="600" alt="Toàn cảnh CNC Drawing">

---

## 🎬 Video Demo

[![Mini CNC Plotter Demo](https://img.youtube.com/vi/YOUR_VIDEO_ID/0.jpg)](https://www.youtube.com/watch?v=YOUR_VIDEO_ID)

*(Click vào ảnh trên để xem video quá trình Robot hoạt động trên YouTube)*

---

## 🔌 Sơ đồ nối dây (Pinout Mapping)

| Tín hiệu | Chân STM32 | Chức năng / Kết nối ngoại vi | Ghi chú |
| :--- | :--- | :--- | :--- |
| **X_Step** | `PA0` | X-STEP trên CNC Shield / Driver A4988 | Xung bước trục X (Bàn vẽ) |
| **X_Dir** | `PA1` | X-DIR trên CNC Shield / Driver A4988 | Chiều quay trục X |
| **Y_Step** | `PA2` | Y-STEP trên CNC Shield / Driver A4988 | Xung bước trục Y (Cần bút) |
| **Y_Dir** | `PA3` | Y-DIR trên CNC Shield / Driver A4988 | Chiều quay trục Y |
| **Stepper_EN** | `PA4` | EN trên CNC Shield / Driver A4988 | Kích hoạt driver (Active LOW) |
| **Servo_PWM** | `PA8` | Tín hiệu Servo SG90 (Dây cam) | TIM1_CH1 phát PWM 50Hz |
| **UART_TX** | `PA9` | Chân **RX** của module USB-UART (CH340/CP2102) | Gửi phản hồi "ok" về PC |
| **UART_RX** | `PA10` | Chân **TX** của module USB-UART (CH340/CP2102) | Nhận lệnh G-code từ PC |
| **Status LED** | `PC13` | LED tích hợp trên mạch Blue Pill | Báo trạng thái nhận/chạy lệnh |
| **GND** | `GND` | Nối chung GND của STM32, USB-UART, Nguồn 5V | **Bắt buộc nối chung Mass** |

---

## 🚀 Hướng Dẫn Vận Hành Hệ Thống

### 1. Nạp Firmware cho STM32
1. Mở project trong **STM32CubeIDE**.
2. Nhấn nút **Build** (biểu tượng búa 🔨) để biên dịch toàn bộ firmware.
3. Kết nối mạch nạp ST-Link (SWDIO `PA13`, SWCLK `PA14`) và nạp code vào vi điều khiển STM32F103C8T6.

### 2. Cài đặt môi trường trên Máy Tính (PC)
```bash
pip install opencv-python numpy pyserial
```

### 3. Chuẩn bị máy CNC trước khi vẽ
1. **Gạt cơ khí về gốc (Zeroing):** Dùng tay đẩy nhẹ bàn vẽ (X) và đầu bút (Y) về sát góc tọa độ `(0, 0)`.
2. Cắm cáp nguồn 12V cho CNC Shield (nguồn động cơ bước).
3. Cắm cáp USB-UART vào máy tính.

### 4. Kiểm tra phần cứng bằng chế độ thủ công (Manual Jog)
Chạy lệnh sau để kiểm tra kết nối, test nhấc/hạ bút và di chuyển motor:
```bash
python gcode_sender.py --manual
```
*Gõ `up` (nhấc bút), `down` (hạ bút), `test` (vẽ thử ô vuông 10x10mm), `0` (về gốc 0,0).*

### 5. Tạo G-code và Vẽ tranh
**Cách 1 — Chạy tuần tự:**
```bash
# Bước 1: Chuyển ảnh thành G-code (lưu tại output/star.gcode)
python image_to_gcode.py --input images/star.jpg

# Bước 2: Truyền file G-code xuống máy vẽ
python gcode_sender.py --file output/star.gcode
```

**Cách 2 — Tự động Chuyển ảnh & Vẽ ngay lập tức:**
```bash
python image_to_gcode.py --input images/star.jpg --send
```

---

## 👥 Phân công công việc (Team Members)
* **Nguyễn Hoàng Minh Phú (Software & Image Processing):** Phát triển GUI Python, xử lý ảnh và thuật toán gửi nhận G-code.
* **Hà Trọng Sơn (Firmware & G-code Parser):** Lập trình bộ dịch G-code trên STM32, quản lý luồng UART.
* **Lê Thanh Phong (Hardware & Motion Control):** Thiết kế khung cơ khí, đấu nối mạch điện, lập trình thuật toán nội suy Bresenham và điều khiển tín hiệu PWM/Timer.

---
*Dự án được thực hiện nhằm mục đích nghiên cứu và học tập.*
