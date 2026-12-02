# HỆ THỐNG BLE QUẢNG CÁO (BEACON): QUẢN LÝ VÀ CẢNH BÁO MẤT CẮP TÀI SẢN CÁ NHÂN
**Đồ án học phần IoT - Nhóm 14**  
*Trường Đại học Công Thương TP.HCM (HUIT) - Khoa Công nghệ Thông tin*  
*Giảng viên hướng dẫn: Võ Hoàng Hải*

---

## 1. Cấu trúc thư mục mã nguồn và đồng bộ với Báo cáo

Toàn bộ mã nguồn trong dự án này được thiết kế và đồng bộ 100% với từng bảng số liệu, hình ảnh, sơ đồ và kịch bản trong cuốn báo cáo Word / PDF:

| Tệp tin | Vị trí trong báo cáo | Chức năng và mô tả |
| :--- | :--- | :--- |
| `src/main.cpp` | **Chương 3.1 & 3.2, Phụ lục 1** | Mã nguồn C++/Arduino nạp cho ESP32 (dùng cho PlatformIO). |
| `sketch.ino` | **Phụ lục 1** | Mã nguồn định dạng Arduino IDE / Wokwi Web Editor. |
| `diagram.json` | **Bảng 3.1, Bảng 3.9, Hình 3.7** | Sơ đồ đấu nối phần cứng mô phỏng trên Wokwi (ESP32, LED 26, Buzzer 27, Nút rớt Wi-Fi 25, Nút rớt MQTT 33). |
| `flow_canh_bao_beacon.json` | **Chương 3.3, 3.4, Phụ lục 2** | Luồng xử lý trung gian Node-RED (Rule 1, Rule 2, Watchdog 20s, log hệ thống, cảnh báo Telegram & Blynk). |
| `platformio.ini` | **Chương 3.2** | Cấu hình nạp ESP32 DevKit, thư viện PubSubClient & ArduinoJson. |
| `wokwi.toml` | **Chương 3.1** | Cấu hình chạy giả lập nhúng trực tiếp trong VS Code bằng Wokwi Simulator extension. |

---

## 2. Thông số kỹ thuật và Logic hệ thống (Đồng bộ Báo cáo)

### A. Tầng 1: Sensing & Actuator
- **Chân GPIO:**
  - LED đỏ: `GPIO26` qua điện trở 220 Ω (Mức HIGH là sáng).
  - Còi Buzzer: `GPIO27` (Điều khiển xung vuông 1 kHz bằng hàm `beep()`, phát kêu 300 ms mỗi chu kỳ).
  - Nút "Rớt Wi-Fi": `GPIO25` (`INPUT_PULLUP`).
  - Nút "Rớt MQTT": `GPIO33` (`INPUT_PULLUP`).
- **Bộ lọc tín hiệu:**
  - `WINDOW = 5` (Moving Average trung bình cộng 5 mẫu gần nhất).
  - Ngưỡng cảnh báo RSSI yếu: `< -85 dBm`.
  - Ngưỡng an toàn phục hồi: `>= -82 dBm` (Độ trễ Hysteresis 3 dBm chống nhấp nháy).
  - Thời gian duy trì yếu liên tục để kích hoạt còi/đèn: `5 giây`.
  - Thời gian không nhận được gói để kết luận mất tín hiệu: `5 giây`.
- **Kịch bản mô phỏng 80s (Bảng 3.5):**
  - Giây 0–15: -60 dBm (Gần)
  - Giây 15–30: Giảm dần -60 -> -88 dBm (Ra xa dần)
  - Giây 30–45: -90 dBm (Quá ngưỡng)
  - Giây 45–60: -62 dBm (Quay lại gần)
  - Giây 60–70: Mất gói tin (Mất tín hiệu)
  - Giây 70–80: -62 dBm (Xuất hiện trở lại)

### B. Tầng 2: Mạng & MQTT
- **Broker:** `broker.hivemq.com` (Cổng `1883`).
- **Topic trạng thái (ESP32 -> Broker -> Node-RED):** `home/beacon/status` (QoS 0).
- **Topic điều khiển (Node-RED/App -> ESP32):** `home/beacon/cmd` (QoS 1).
- **Cơ chế Reconnect Non-blocking:** Tự kết nối lại Wi-Fi và MQTT tăng dần thời gian (exponential backoff) mà không làm treo vòng lặp giám sát.
- **Kịch bản rớt mạng tự động (120s):** Tự ngắt Wi-Fi ở giây 30 (10s) và ngắt MQTT ở giây 80 (6s).

### C. Tầng 3 & 4: Middleware Node-RED, Telegram & Blynk
- **Rule 1 (RSSI yếu):** RSSI < -85 dBm liên tục 5 giây -> gửi lệnh `{"cmd":"buzzer_on"}`.
- **Rule 2 (Mất tín hiệu):** Nhận `state: "lost"` hoặc nhận bản tin LWT offline hoặc Watchdog 20s không có dữ liệu -> kích hoạt báo động.
- **Telegram Bot (Bảng 3.17 – 3.19):** Gồm 6 node (`Lưu thông tin Beacon gần nhất`, `Tạo tin nhắn Telegram`, `Telegram sendMessage`, `Ghi log kết quả Telegram`, `Lỗi gọi Telegram`, `Thử gửi Telegram`); lấy `TELEGRAM_TOKEN` và `TELEGRAM_CHAT_ID` từ biến môi trường Docker; ghi log `TELEGRAM_DA_GUI`, `TELEGRAM_GUI_LAI`, `TELEGRAM_LOI`.
- **Blynk Dashboard:** Hiển thị RSSI (`V0`), trạng thái (`V1`), trạng thái còi (`V2`) và nút bấm Tắt còi khẩn cấp (gửi lệnh `buzzer_off`).

---

## 3. Hướng dẫn chạy thử và kiểm chứng

### Cách 1: Chạy mô phỏng trên Wokwi (Trực tiếp hoặc Web)
1. Mở dự án trong VS Code có cài extension **Wokwi Simulator**, bấm `F1` chọn `Wokwi: Start Simulator`.
2. Hoặc mở liên kết Wokwi Web: `https://wokwi.com/projects/478310798893995009`
3. Copy toàn bộ nội dung file `sketch.ino` và `diagram.json` dán vào trình duyệt rồi bấm **Play**.
4. Quan sát Serial Monitor hiển thị đúng định dạng các mốc thời gian như Hình 3.3 đến Hình 3.11 trong báo cáo.

### Cách 2: Chạy Node-RED
1. Khởi động Node-RED qua Docker (truyền biến môi trường `TELEGRAM_TOKEN`, `TELEGRAM_CHAT_ID`, và tùy chọn `BLYNK_TOKEN`):
   ```bash
   docker run -d -p 1880:1880 -v nodered_data:/data --env-file telegram.env --name mynodered nodered/node-red
   ```
2. Truy cập `http://localhost:1880`.
3. Chọn **Menu (góc phải) > Import**, chọn tệp `flow_canh_bao_beacon.json` và nhấn **Import**.
4. Nhấn nút **Deploy** để kích hoạt luồng. Mở tab **Debug** để xem các dòng `LOG HỆ THỐNG` tương ứng với Bảng 3.16, Hình 3.16 – 3.19 và Hình 3.22, 3.24 trong báo cáo.
