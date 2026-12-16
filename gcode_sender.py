#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
=============================================================================
G-CODE SENDER / STREAMER - CNC Drawing Robot (STM32)
=============================================================================
Giao diện dòng lệnh gửi mã G-code từ máy tính xuống STM32 qua cổng Serial (UART).
Hỗ trợ giao thức Handshaking (Send - Wait "OK" - Send), tự động nhận diện COM,
thanh tiến trình trực quan và chế độ điều khiển thủ công (Manual Jog).

Cách dùng:
  python gcode_sender.py --list-ports              # Xem danh sách cổng COM
  python gcode_sender.py -f output/image.gcode     # Gửi file G-code
  python gcode_sender.py -p COM3 -f output/image.gcode
  python gcode_sender.py --manual                  # Chế độ test/jog thủ công
=============================================================================
"""

import sys
import os
import time
import argparse

if sys.platform.startswith('win'):
    try:
        if sys.stdout is not None:
            sys.stdout.reconfigure(encoding='utf-8')
        if sys.stderr is not None:
            sys.stderr.reconfigure(encoding='utf-8')
    except Exception:
        pass

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    print("\n[LỖI] Chưa cài đặt thư viện 'pyserial'!")
    print("Vui lòng chạy lệnh: pip install pyserial\n")
    sys.exit(1)


def list_serial_ports():
    """Liệt kê toàn bộ các cổng COM đang kết nối."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("[!] Không tìm thấy cổng COM nào đang kết nối!")
        return []
    print("\nDanh sách các cổng COM khả dụng:")
    for idx, p in enumerate(ports):
        print(f"  [{idx + 1}] {p.device} - {p.description}")
    return ports


def select_port(user_port=None):
    """Tự động chọn hoặc yêu cầu người dùng chọn cổng COM."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        print("\n[LỖI] Không tìm thấy cổng COM nào! Hãy cắm cáp USB-UART của STM32 vào máy tính.")
        sys.exit(1)

    if user_port:
        return user_port

    if len(ports) == 1:
        selected = ports[0].device
        print(f"[*] Tự động nhận diện cổng: {selected} ({ports[0].description})")
        return selected

    print("\nNhiều cổng COM được tìm thấy:")
    for idx, p in enumerate(ports):
        print(f"  [{idx + 1}] {p.device} - {p.description}")
    
    while True:
        try:
            choice = input("\nChọn số cổng COM để kết nối (1-{}): ".format(len(ports))).strip()
            num = int(choice)
            if 1 <= num <= len(ports):
                return ports[num - 1].device
        except (ValueError, KeyboardInterrupt):
            pass
        print("Lựa chọn không hợp lệ, vui lòng thử lại!")


def connect_serial(port, baudrate=115200, timeout=10):
    """Mở cổng Serial và đợi STM32 sẵn sàng."""
    print(f"[*] Đang kết nối tới {port} với baudrate {baudrate}...")
    try:
        ser = serial.Serial(port, baudrate, timeout=timeout)
    except serial.SerialException as e:
        print(f"\n[LỖI] Không thể mở cổng {port}: {e}")
        print("Gợi ý: Kiểm tra xem cổng COM có đang bị phần mềm khác (như STM32CubeIDE / Putty) chiếm giữ không.")
        sys.exit(1)

    # Đợi STM32 khởi động lại và đọc banner
    time.sleep(1.8)
    ser.reset_input_buffer()
    
    # Gửi thử 1 lệnh rỗng để đánh thức và xóa buffer
    ser.write(b"\r\n")
    time.sleep(0.2)
    ser.reset_input_buffer()
    
    print(f"[✓] Đã kết nối thành công tới {port}!\n")
    return ser


def send_line_and_wait_ok(ser, line, timeout_sec=45):
    """Gửi một dòng lệnh G-code và đợi STM32 phản hồi 'ok'."""
    clean_line = line.strip()
    if not clean_line or clean_line.startswith(';') or clean_line.startswith('('):
        return True

    # Gửi lệnh với ký tự xuống dòng
    ser.write((clean_line + "\n").encode('utf-8'))

    start_time = time.time()
    while True:
        if ser.in_waiting > 0:
            resp = ser.readline().decode('utf-8', errors='ignore').strip()
            if resp:
                if resp.startswith("debug:") or resp.startswith("[DEBUG]"):
                    print(f"  {resp}")
                elif "ok" in resp.lower():
                    time.sleep(0.02) # Cho buffer USB ổn định
                    return True
                elif "error" in resp.lower():
                    print(f"\n[Cảnh báo STM32] {resp} khi thực hiện: {clean_line}")
                    time.sleep(0.02)
                    return True

        if time.time() - start_time > timeout_sec:
            print(f"\n[LỖI TIMEOUT] STM32 không phản hồi sau {timeout_sec}s cho lệnh: {clean_line}")
            return False
        time.sleep(0.005)


def stream_gcode_file(ser, file_path):
    """Truyền toàn bộ file G-code với giao thức Handshake và thanh tiến trình."""
    if not os.path.exists(file_path):
        print(f"\n[LỖI] Không tìm thấy file: {file_path}")
        return False

    with open(file_path, "r", encoding="utf-8") as f:
        all_lines = f.readlines()

    # Lọc ra các dòng lệnh thực sự (bỏ comment và dòng trống)
    cmd_lines = [l.strip() for l in all_lines if l.strip() and not l.strip().startswith(';') and not l.strip().startswith('(')]
    total_cmds = len(cmd_lines)

    if total_cmds == 0:
        print("[!] File G-code không có lệnh nào để vẽ!")
        return False

    print("=" * 65)
    print(f"  BẮT ĐẦU VẼ: {os.path.basename(file_path)}")
    print(f"  Tổng số lệnh: {total_cmds}")
    print("=" * 65)
    print("💡 Nhấn Ctrl+C bất kỳ lúc nào để DỪNG KHẨN CẤP và nhấc bút lên.")
    print("-" * 65)

    start_time = time.time()
    bar_width = 30

    try:
        for idx, line in enumerate(cmd_lines, start=1):
            success = send_line_and_wait_ok(ser, line)
            if not success:
                print("\n[!] Dừng gửi do mất kết nối hoặc quá thời gian phản hồi.")
                break

            # Tính toán tiến độ và thời gian
            percent = (idx / total_cmds) * 100
            filled = int(bar_width * idx // total_cmds)
            bar = "█" * filled + "░" * (bar_width - filled)
            elapsed = time.time() - start_time
            eta = (elapsed / idx) * (total_cmds - idx) if idx > 0 else 0

            elapsed_str = time.strftime("%M:%S", time.gmtime(elapsed))
            eta_str = time.strftime("%M:%S", time.gmtime(eta))

            # Rút gọn lệnh hiển thị
            short_line = line[:20]

            sys.stdout.write(
                f"\r[{bar}] {percent:5.1f}% ({idx}/{total_cmds}) | Đã chạy: {elapsed_str} | Còn lại: {eta_str} | Lệnh: {short_line:<20}"
            )
            sys.stdout.flush()

        print("\n\n" + "=" * 65)
        print(f"🎉 HOÀN THÀNH BẢN VẼ TRONG {time.strftime('%M phút %S giây', time.gmtime(time.time() - start_time))}!")
        print("=" * 65)

    except KeyboardInterrupt:
        print("\n\n[!] Người dùng đã hủy (Ctrl+C)! Đang nhấc bút và về gốc an toàn...")
        try:
            send_line_and_wait_ok(ser, "G0 Z5.0", timeout_sec=2) # Nhấc bút
            send_line_and_wait_ok(ser, "G0 X0 Y0", timeout_sec=5) # Về gốc
            send_line_and_wait_ok(ser, "M18", timeout_sec=2)      # Ngắt điện motor
        except Exception:
            pass
        print("[✓] Đã dừng máy an toàn.")
        return False

    return True


def manual_jog_mode(ser):
    """Chế độ điều khiển thủ công để kiểm tra phần cứng."""
    print("\n" + "=" * 60)
    print("  CHẾ ĐỘ ĐIỀU KHIỂN THỦ CÔNG (MANUAL JOG)")
    print("=" * 60)
    print("  Lệnh hỗ trợ:")
    print("    up        : Nhấc bút (Servo UP)")
    print("    down      : Hạ bút (Servo DOWN)")
    print("    home      : Đặt vị trí hiện tại là gốc (0, 0)")
    print("    0         : Di chuyển về gốc (G0 X0 Y0)")
    print("    x <mm>    : Di chuyển trục X tới tọa độ mm (0 - 38)")
    print("    y <mm>    : Di chuyển trục Y tới tọa độ mm (0 - 38)")
    print("    xy <x> <y>: Di chuyển tới tọa độ (X, Y)")
    print("    test      : Vẽ thử hình vuông 10x10 mm")
    print("    off       : Tắt cấp điện động cơ bước (M18)")
    print("    on        : Bật lại động cơ bước (M17)")
    print("    q / exit  : Thoát chế độ thủ công")
    print("=" * 60 + "\n")

    while True:
        try:
            cmd = input("CNC> ").strip().lower()
            if not cmd:
                continue

            # Tự động loại bỏ dấu < > nếu người dùng gõ nhầm ví dụ xy <5> <9>
            cmd = cmd.replace("<", "").replace(">", "").strip()

            if cmd in ["q", "exit", "quit"]:
                send_line_and_wait_ok(ser, "G0 Z5.0")
                break
            elif cmd == "up":
                send_line_and_wait_ok(ser, "G0 Z5.0")
                print("  [✓] Đã nhấc bút.")
            elif cmd == "down":
                send_line_and_wait_ok(ser, "G1 Z0.0")
                print("  [✓] Đã hạ bút.")
            elif cmd == "home":
                send_line_and_wait_ok(ser, "G92 X0 Y0")
                print("  [✓] Đã gán tọa độ hiện tại là (X0, Y0).")
            elif cmd == "0":
                send_line_and_wait_ok(ser, "G0 Z5.0")
                send_line_and_wait_ok(ser, "G0 X0 Y0")
                print("  [✓] Đã về gốc (0, 0).")
            elif cmd.startswith("x "):
                parts = cmd.split()
                if len(parts) >= 2:
                    val = float(parts[1])
                    send_line_and_wait_ok(ser, f"G0 X{val:.2f}")
                    print(f"  [✓] Di chuyển X tới {val:.2f} mm.")
            elif cmd.startswith("y "):
                parts = cmd.split()
                if len(parts) >= 2:
                    val = float(parts[1])
                    send_line_and_wait_ok(ser, f"G0 Y{val:.2f}")
                    print(f"  [✓] Di chuyển Y tới {val:.2f} mm.")
            elif cmd.startswith("xy "):
                parts = cmd.split()
                if len(parts) >= 3:
                    x_val = float(parts[1])
                    y_val = float(parts[2])
                    send_line_and_wait_ok(ser, f"G0 X{x_val:.2f} Y{y_val:.2f}")
                    print(f"  [✓] Di chuyển tới (X{x_val:.2f}, Y{y_val:.2f}).")
            elif cmd == "test":
                print("  [*] Bắt đầu vẽ thử hình vuông 10x10 mm...")
                steps = [
                    ("G0 Z5.0", "Nhấc bút"),
                    ("G0 X5 Y5", "Tới tọa độ bắt đầu (X5, Y5)"),
                    ("G1 Z0.0", "Hạ bút vẽ"),
                    ("G1 X15 Y5", "Cạnh 1: X5 -> X15"),
                    ("G1 X15 Y15", "Cạnh 2: Y5 -> Y15"),
                    ("G1 X5 Y15", "Cạnh 3: X15 -> X5"),
                    ("G1 X5 Y5", "Cạnh 4: Y15 -> Y5 (Khép góc)"),
                    ("G0 Z5.0", "Nhấc bút kết thúc"),
                    ("G0 X0 Y0", "Về gốc (0, 0)")
                ]
                success = True
                for gcmd, desc in steps:
                    print(f"    -> Đang chạy: {desc} ({gcmd})...")
                    if not send_line_and_wait_ok(ser, gcmd):
                        print(f"    [!] Thất bại tại bước: {desc}")
                        success = False
                        break
                if success:
                    print("  [✓] Hoàn thành vẽ thử hình vuông 10x10 mm!")
            elif cmd == "off":
                send_line_and_wait_ok(ser, "M18")
                print("  [✓] Đã ngắt điện motor.")
            elif cmd == "on":
                send_line_and_wait_ok(ser, "M17")
                print("  [✓] Đã kích hoạt motor.")
            else:
                # Gửi trực tiếp chuỗi G-code người dùng nhập
                send_line_and_wait_ok(ser, cmd.upper())
                print(f"  [✓] Đã gửi: {cmd.upper()}")

        except (ValueError, IndexError):
            print("  [!] Cú pháp lệnh không hợp lệ.")
        except KeyboardInterrupt:
            print("\n")
            break


def main():
    parser = argparse.ArgumentParser(
        description="G-code Sender cho máy vẽ CNC mini (STM32F103)"
    )
    parser.add_argument("--file", "-f", default=None,
                        help="Đường dẫn file .gcode cần vẽ (ví dụ: output/image.gcode)")
    parser.add_argument("--port", "-p", default=None,
                        help="Cổng Serial COM của STM32 (ví dụ: COM3)")
    parser.add_argument("--baud", "-b", type=int, default=115200,
                        help="Tốc độ Baud (mặc định: 115200)")
    parser.add_argument("--list-ports", "-l", action="store_true",
                        help="Hiển thị tất cả cổng COM đang cắm")
    parser.add_argument("--manual", "-m", action="store_true",
                        help="Mở chế độ điều khiển thủ công (Jog mode)")

    args = parser.parse_args()

    if args.list_ports:
        list_serial_ports()
        return

    # Chọn cổng Serial
    port = select_port(args.port)
    ser = connect_serial(port, args.baud)

    try:
        if args.manual:
            manual_jog_mode(ser)
        else:
            # Nếu không chỉ định file, tìm file gcode mặc định trong output/
            gcode_file = args.file
            if not gcode_file:
                default_file = "output/image.gcode"
                if os.path.exists(default_file):
                    gcode_file = default_file
                else:
                    output_files = [os.path.join("output", f) for f in os.listdir("output") if f.endswith(".gcode")] if os.path.exists("output") else []
                    if output_files:
                        gcode_file = output_files[0]
                    else:
                        print("\n[!] Không tìm thấy file .gcode nào trong thư mục output/.")
                        print("    Dùng lệnh: python gcode_sender.py -f <duong_dan_file.gcode>")
                        manual_jog_mode(ser)
                        return

            print(f"[*] File được chọn: {gcode_file}")
            stream_gcode_file(ser, gcode_file)

    finally:
        ser.close()
        print("\n[*] Đã đóng kết nối Serial.")


if __name__ == "__main__":
    main()
