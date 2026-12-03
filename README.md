# ZTE ZXD4000 Smart Charger — Web Flasher (ESP32 2.8" CYD)

Bộ mã nguồn tích hợp sẵn **GitHub Actions + GitHub Pages (ESP Web Tools)** giúp tự động biên dịch firmware và nạp thẳng vào màn hình **ESP32-2432S028R (2.8 inch)** bằng trình duyệt **Google Chrome**.

## 3 bước triển khai lên GitHub để nạp qua Chrome

1. Tạo một repository mới trên GitHub (chế độ **Public**), giải nén file ZIP này và tải toàn bộ thư mục/file lên nhánh `main` (lưu ý giữ nguyên thư mục `.github/workflows/build_and_deploy.yml`).
2. Vào **Settings → Pages → Build and deployment → Source**, chọn **GitHub Actions**.
3. Vào tab **Actions**, đợi khoảng 2–3 phút để GitHub tự biên dịch xong dấu tích xanh, sau đó mở đường link trang web `https://<ten-github>.github.io/<ten-repo>/` trên **Chrome**, cắm cáp USB ESP32 và bấm **NẠP FIRMWARE QUA CHROME**.

## Kết nối JK BMS qua Bluetooth (BLE)
- Tắt app JK BMS trên điện thoại trước (vì JK BMS chỉ cho phép 1 kết nối BLE tại một thời điểm).
- Trên màn hình ESP32 2.8", chuyển sang tab **BMS** và bấm **QUET BLE**. Sau khi kết nối thành công, địa chỉ MAC sẽ tự lưu vào Flash cho các lần bật sau.
