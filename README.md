# Mobile robot bánh Mecanum bám vật thể (Raspberry Pi 4)

Xe 4 bánh Mecanum dùng camera để khóa và bám vật, cảm biến siêu âm HC-SR04 để giữ khoảng cách, có thêm chế độ lái tay bằng bàn phím.

## Phần cứng
- Raspberry Pi 4B, Camera Raspberry Pi V2.1
- 2 mạch L298N, 4 động cơ DC giảm tốc, 4 bánh Mecanum
- Cảm biến siêu âm HC-SR04 (chân ECHO qua cầu chia áp)

## Đấu chân (đánh số BCM)

| Bánh | EN | IN1 | IN2 |
|---|---|---|---|
| Trước trái | 18 | 17 | 27 |
| Trước phải | 12 | 5 | 6 |
| Sau trái | 24 | 22 | 23 |
| Sau phải | 13 | 20 | 21 |

HC-SR04: TRIG = 16, ECHO = 26.

## Cài thư viện
```bash
sudo apt update
sudo apt install python3-opencv python3-picamera2 python3-rpi.gpio python3-xlib
```

## Chạy chương trình
Cần chạy trong môi trường có màn hình (màn hình trực tiếp hoặc VNC).
```bash
python3 mecanum_pid.py
```

## Cách dùng
| Phím / thao tác | Chức năng |
|---|---|
| Kéo chuột | Khoanh vật cần bám |
| K | Khóa vật |
| L | Hủy khóa, dừng xe |
| SPACE | Tạm dừng / chạy tiếp (lái tay: dừng ngay) |
| M | Đổi giữa tự động và lái tay |
| W S A D Q E | Tiến, lùi, trượt trái, trượt phải, xoay trái, xoay phải |
| + / - | Tăng, giảm tốc độ lái tay |
| ESC | Thoát |

Khi chạy, chương trình ghi log ra file `mecanum_log_*.csv` trong thư mục home.
