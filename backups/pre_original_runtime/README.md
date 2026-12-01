# Điều khiển Unitree G1 trong văn phòng v10

Chạy `.\run_sim.bat` trong PowerShell ở thư mục dự án, hoặc mở file BAT. G1 đứng ở (17,4 m; 8,2 m) gần cửa thang máy. Nhấn vào cửa sổ Isaac Sim để nhận bàn phím.

| Phím | Thao tác |
| --- | --- |
| W/S hoặc ↑/↓ | Tiến / lùi |
| A/D hoặc ←/→ | Yêu cầu xoay trái / phải |
| Q/E | Bước ngang trái / phải |
| X | Dừng |
 
Khả năng xoay tại chỗ phụ thuộc policy. Khi di chuyển, bộ lọc thử giảm tốc và bước ngang nếu hướng yêu cầu bị chặn. Khả năng tránh phụ thuộc các tia quét và độ ổn định của bước chân.

Cửa sổ **G1 – Live costmap and YOLO** hiển thị các ô có vật cản và tên lớp YOLO phát hiện. Robot ở giữa, phía trước ở trên. Lưới cục bộ độ phân giải 10 cm được dựng lại bằng raycast PhysX 360 độ ở ba độ cao. Camera RGB đi theo thân robot. YOLO dùng trọng số yolo11n.pt trong checkpoints/yolo. Lệnh né dựa trên hình học costmap. Kết quả nhận dạng, khung hình RGB và costmap gần nhất nằm trong thư mục lần chạy dưới logs/locomotion_runs.

Mặc định dùng C:\isaacsim và môi trường suy luận D:\unitree_g1\.venv\yolo\Scripts\python.exe. Có thể đặt biến ISAAC_SIM_ROOT và YOLO_PYTHON khi chuyển máy. Chỉ cần Python có Ultralytics cho YOLO. Chạy `.\run_sim.bat --sensor-test` để thử không giao diện với một khối di chuyển qua đường đi. Kết quả ở logs/locomotion_result.json.
