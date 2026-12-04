# ZTE ZXD4000 Smart Charger + JK BMS BLE v3.0 (ESP32 2.8" CYD)

**🛵 Bình Ebike Huế : 0869924488**

Bộ firmware điều khiển nguồn sạc **ZTE ZXD4000 (42–58.5V, 5–75A, CAN Bus)** kết hợp giám sát không dây **JK BMS (Bluetooth BLE)** trên màn hình cảm ứng **ESP32-2432S028R (2.8 inch CYD — hỗ trợ cả ILI9341 và ST7789)**, tích hợp sẵn **Web Flasher (Chrome USB)**, **OTA trực tuyến** và **Điều khiển từ xa qua 4G (MQTT ký số HMAC-SHA256)**.

## Liên kết trực tiếp
- **Nạp Firmware qua Chrome / Edge (ESP Web Tools):** `https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/`
- **Bảng điều khiển từ xa qua 4G:** `https://vanbinh1810.github.io/-i-u-Khi-n-S-c-ZTE-4000-qua-esp32/remote.html`

## Điểm mới trong phiên bản v3.0
1. **Bảo mật điều khiển 4G MQTT (`HMAC-SHA256` + `seq`):**
   - Mỗi mạch ESP32 tự sinh **Mã thiết bị** riêng theo địa chỉ phần cứng và **Khóa bí mật ký lệnh** lưu trong Flash NVS (không bao giờ phát khóa bí mật lên MQTT công cộng).
   - Mọi lệnh bật sạc / chỉnh áp dòng / cập nhật OTA qua 4G đều được xác thực chữ ký HMAC-SHA256 kèm bộ đếm chống phát lại (`seq`), không phụ thuộc đồng hồ NTP. Riêng lệnh dừng khẩn cấp `power=0` luôn ưu tiên ngắt ngay để đảm bảo an toàn.
   - Bấm **"📲 Mở trang 4G (Tự điền)"** trong Web LAN (hoặc chạm thanh trên cùng màn hình 2.8" để xem mã) giúp ghép nối điện thoại trong 1 chạm.
2. **Bảo vệ an toàn đa tầng & Sạc thông minh:**
   - **Tự động ngắt bảo vệ luôn bật:** Quá áp bất kỳ cell nào trên JK BMS (`cellLimit`), quá nhiệt nguồn ZXD4000 (`>= 75°C`), quá nhiệt MOS (`>= 85°C`) hoặc 2 cảm biến nhiệt pin (`packTempLimit`), BMS chủ động ngắt MOS sạc, mất tín hiệu CAN liên tục `> 15s` khi đang sạc, hẹn giờ tối đa và tự ngắt khi chưa cắm giắc tải.
   - **Giới hạn SOC mục tiêu (50%–100%):** Cho phép đặt sạc dừng ở 80% / 90% hằng ngày để kéo dài tuổi thọ pin Li-ion, kèm tính toán thời gian dự kiến đầy (ETA).
   - **Khởi động mềm (Soft-Start) & Giảm dòng theo nhiệt độ (Thermal Derating):** Tăng dòng êm `+5A/s` khi bắt đầu sạc và tự hạ dòng mượt mà khi nhiệt độ ZXD4000 `> 62°C` hoặc nhiệt pin tăng cao.
   - **Lưu mặc định Offline an toàn (`0x12780022`):** Cho phép ghi mức điện áp/dòng điện an toàn vào EEPROM của nguồn ZXD4000 phòng trường hợp đứt dây CAN.
3. **Tối ưu kết nối CAN, BLE & Giao diện:**
   - Tự động khôi phục trình điều khiển TWAI CAN khi rơi vào trạng thái `BUS_OFF` và xóa số đo ảo khi mất CAN.
   - Kết nối BLE JK BMS chạy bất đồng bộ trong `loop()` (không làm nghẽn Web/CAN), tự nhận diện chuẩn khung `JK02_24S` / `JK02_32S`, hiển thị tới **32 cell**, tự nhắc luồng `0x96` định kỳ tránh đứng dữ liệu, và có nút **Nhường BLE cho App ĐT**.
   - Tự động thử kết nối lại Wi-Fi nhà khi khởi động ở chế độ phát Wi-Fi dự phòng (`ZXD4000_Charger`), hỗ trợ `http://zxd4000.local` và xuất lịch sử sạc ra file CSV.

## Mật khẩu mặc định
- Wi-Fi phát dự phòng `ZXD4000_Charger`: `0869924488`
- Trang Web LAN (`http://192.168.4.1` hoặc IP trong mạng nhà): tài khoản `admin` / `0869924488`
- Khóa ký lệnh điều khiển 4G (nhập ở trang `remote.html`): `0869924488`
- Có thể đổi lại trong trang Web LAN; khi cập nhật lên bản này, các mật khẩu sẽ được đặt về giá trị trên một lần.

## Sơ đồ đấu nối phần cứng
- **Cổng CN1 trên CYD 2.8" → Module thu phát CAN `SN65HVD230`:**
  - `3V3` → `VCC`, `GND` → `GND`, `IO22` → `CTX (TXD)`, `IO27` → `CRX (RXD)`
- **Quạt làm mát PWM 25 kHz:** `GPIO 26`
- **Cân chỉnh lại cảm ứng bất cứ lúc nào:** Nhấn giữ nút `BOOT (IO0)` phía sau màn hình trong **3 giây**.
