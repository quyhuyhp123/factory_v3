# Cấu trúc dự án factory_v3

File này giới thiệu từng thư mục và từng chương trình con trong dự án mô phỏng Unitree G1. Mỗi chương trình con có một dòng mô tả tác dụng.

**Ký hiệu nơi dùng:**

- **[MuJoCo]**: bản mô phỏng đang chạy chính (`run_mujoco_sim.bat`).
- **[Isaac]**: bản Isaac Sim, giữ lại để chạy sau.
- **[Chung]**: cả hai bản cùng dùng.

Muốn biết cách chạy, xem [Huong_dan/Instructions_for_Running_project.md](Huong_dan/Instructions_for_Running_project.md). Muốn thêm địa điểm cho robot, xem [Huong_dan/Huong_dan_them_dia_diem.md](Huong_dan/Huong_dan_them_dia_diem.md). Muốn xem tổng quan kiến trúc, xem [Overview.md](Overview.md).

---

## 1. File ở thư mục gốc

| File | Tác dụng |
|---|---|
| `run_mujoco_sim.bat` | Chạy mô phỏng MuJoCo; gọi `scripts/run_mujoco_sim.py`. **[MuJoCo]** |
| `run_chat_ui.bat` | Mở cửa sổ Chat UI để ra lệnh cho robot bằng tiếng Việt (`python -m agent.chat_ui`). **[Chung]** |
| `run_sim.bat` | Chạy bản Isaac Sim trên Windows; gọi `scripts/run_sim.ps1`. **[Isaac]** |
| `run_sim.sh` | Chạy bản Isaac Sim trên Linux; gọi `scripts/run_factory_g1.py`. **[Isaac]** |
| `README.md` | Giới thiệu ngắn và phím điều khiển. |
| `Huong_dan/` | Thư mục tài liệu hướng dẫn: `Instructions_for_Running_project.md` (cài đặt và chạy dự án: LLM, Colab, Ollama…), `Huong_dan_them_dia_diem.md` (thêm địa điểm mới cho robot). |
| `Overview.md` | Tổng quan kiến trúc và danh sách tài liệu tham khảo. |
| `SEMANTIC_ZONES_AND_PATHFINDING.md` | Giải thích bản đồ semantic (phòng, cửa) và cách tìm đường. |
| `CAU_TRUC_DU_AN.md` | File này. |

---

## 2. `agent/`: AI Agent và Chat UI

Phần này nhận câu lệnh từ người dùng, cho LLM chọn công cụ, rồi gửi lệnh cho robot qua HTTP. **[Chung]**

| Chương trình con | Tác dụng |
|---|---|
| `chat_ui.py` | Cửa sổ điều khiển trên máy tính: ô chat, nút nhanh (dẫn tới Phòng 1..5, về thang máy, STOP), trạng thái robot. |
| `chat_workers.py` | Các luồng nền của Chat UI: gửi lệnh, đọc sự kiện từ robot. Đọc cấu hình `chat_ui_config.json`. |
| `chat_ui_config.json` | Địa chỉ cầu nối robot, địa chỉ Ollama, thời gian chờ. |
| `llm_agent.py` | Vòng lặp LLM: gửi câu lệnh, nhận lệnh gọi công cụ, thực thi. Có chốt chặn để robot chỉ đứng ngoài cửa phòng họp, trừ khi người dùng nói "vào trong". Người dùng chỉ chào robot ("chào bạn") thì robot tự cúi người chào lại. |
| `providers.py` | Kết nối tới Gemini hoặc Ollama. |
| `tools.py` | Danh sách công cụ cho LLM (đi tới địa điểm, đi tới toạ độ, về thang máy, dừng, cúi chào có đưa tay `bow_greet`, chỉ cúi người `bow`, chỉ đường tại chỗ `give_directions`…) và cách gọi HTTP tương ứng. Không còn công cụ tuần tra. |
| `robot_bridge.py` | Máy chủ HTTP nội bộ (127.0.0.1) nằm trong mô phỏng, nhận lệnh từ Chat UI. |
| `runtime_session.py` | Chuyển lệnh từ cầu nối HTTP vào luồng mô phỏng một cách an toàn. Lệnh chỉ đường được tính đường ở luồng phụ, xong thì robot chỉ tay và trả lời chỉ dẫn. |
| `event_watcher.py` | Sinh thông báo tiếng Việt khi trạng thái robot đổi (đã tới nơi, bị chặn…). |
| `benchmark.py` | Đo hiệu năng khi bật cầu nối agent. |
| `requirements.txt` | Thư viện Python cần cho Chat UI. |

---

## 3. `controllers/`: điều khiển robot và mô phỏng

| Chương trình con | Tác dụng |
|---|---|
| `mujoco_runtime.py` | **Chương trình chính của bản MuJoCo.** Ghép robot, cảm biến, nhận diện, dẫn đường và cầu nối agent. **[MuJoCo]** |
| `mujoco_scene.py` | Dựng cảnh MuJoCo gồm robot G1 Edu Ultimate C-U6 (thân 29 bậc tự do + 2 tay Inspire = 41 bậc) và bản đồ văn phòng V10. **[MuJoCo]** |
| `inspire_hand.py` | Gắn 2 tay khéo léo Inspire RH56DFTP vào mô hình G1 từ URDF chính thức của Unitree: 6 động cơ mỗi tay, các khớp ngón liên động, khối lượng thật. Giữ ngón tay ở tư thế thả lỏng khi reset. Lưu lựa chọn tay Inspire / tay cao su (`configs/robot_hands.json`). **[MuJoCo]** |
| `mesh_lod.py` | Tạo bản rút gọn của lưới 3D hiển thị trên robot (932 nghìn → 212 nghìn tam giác) để viewer vẽ mượt trên GPU tích hợp. Chỉ dùng cho phần hiển thị, không ảnh hưởng vật lý; tự sinh vào `assets/robot/mujoco_g1/assets/lod/` khi thiếu. **[MuJoCo]** |
| `camera_smoothing.py` | Chống rung cho phần hiển thị (giống gimbal): làm mượt hướng nhìn và vị trí của camera đầu robot trên cửa sổ Camera & Lidar và của camera bám theo trong viewer, giữ chân trời nằm ngang. Dẫn đường vẫn dùng camera thật. **[MuJoCo]** |
| `mujoco_panel.py` | Bảng điều khiển Tkinter: thông số, lái tay, chọn điểm đến, chỉnh tốc độ, ô chọn bộ điều khiển chuyển động (RL Locomotion / SONIC). **[MuJoCo]** |
| `mujoco_camera_window.py` | Cửa sổ hiển thị camera đầu robot, khung nhận diện và bản đồ chi phí nhìn từ trên. Chỉ vẽ lại khi có ảnh mới; khi cửa sổ đóng thì camera dẫn đường không vẽ ảnh màu. **[MuJoCo]** |
| `g1_mjlab_locomotion.py` | Chạy mô hình đi bộ ONNX chính thức của Unitree (Mjlab): nhận vận tốc, trả về góc khớp. Đây là bộ "RL Locomotion" mặc định. **[Chung]** |
| `locomotion_switch.py` | **Adapter chuyển đổi RL Locomotion ↔ SONIC.** Là chủ duy nhất của góc khớp mục tiêu; khi đổi thì nạp SONIC (lần đầu), ghi lại hệ số PD, giới hạn lực, armature cho bộ được chọn. Chỉ cho đổi khi robot đứng yên, không lỗi, không đang dẫn đường hay cúi chào. Báo cho dẫn đường các thông số riêng của từng bộ (độ lắc khi bước, khoảng cách tới tường). **[MuJoCo]** |
| `sonic_locomotion.py` | **Lõi SONIC (NVIDIA GEAR-SONIC) cho MuJoCo.** Đổi lệnh vận tốc thành yêu cầu cho planner (30 Hz) → quỹ đạo tham chiếu 50 Hz → encoder + decoder → góc khớp. Planner chạy luồng riêng; động tác cúi chào/mời khách được trộn vào quỹ đạo tham chiếu. Mô hình ONNX ở `checkpoints/sonic/`. **[MuJoCo]** |
| `g1_locomotion.py` | Mô hình đi bộ ONNX bản v0 của Unitree. **[Isaac]** |
| `arrival_greeting.py` | Hành vi khi tới cửa phòng họp: dừng đúng chỗ, quay mặt, cúi chào, mời khách vào. Cử chỉ chỉ đường: xoay người, giơ tay trái chỉ hướng, quay lại. **[Chung]** |
| `keyboard_controller.py` | Đổi phím bấm thành lệnh vận tốc có giới hạn (bản MuJoCo có bộ lái tay riêng trong `mujoco_runtime.py`). **[Isaac]** |
| `controller_interface.py` | Khuôn mẫu chung mà mọi bộ điều khiển phải tuân theo. **[Isaac]** |
| `controller_selector.py` | Chọn bộ điều khiển trước khi chạy; không tự ý đổi sang bộ khác. **[Isaac]** |
| `factory_g1_runtime.py` | Chương trình chính của bản Isaac Sim: ghép nhà máy và robot G1. **[Isaac]** |
| `factory_selector.py` | Nạp cấu hình bản đồ văn phòng (chỉ còn bản v2; map nhà máy V1 đã bỏ). **[Isaac]** |
| `g1_keyboard_runtime.py` | Lái G1 bằng bàn phím trong Isaac Sim. **[Isaac]** |
| `g1_joint_targets.py` | Gửi góc khớp mục tiêu cho G1 trong mô phỏng. **[Isaac]** |
| `g1_sonic_controller.py` | Khung SONIC cũ cho Isaac Sim, vẫn cố ý tắt (bản MuJoCo dùng `sonic_locomotion.py`). **[Isaac]** |
| `sonic_command_adapter.py`, `sonic_joint_adapter.py`, `sonic_motion_planner.py`, `sonic_observation_adapter.py` | Các bộ chuyển đổi SONIC cũ cho Isaac Sim; mới chỉ dùng để kiểm tra ngoại tuyến. **[Isaac]** |

---

## 4. `navigation/`: dẫn đường

Phần này tìm đường, đi theo tuyến, né vật cản và hiểu tên phòng. Phần lớn file được cả hai bản dùng chung. **[Chung]**

### 4.1 Bản đồ và hiểu địa điểm

| Chương trình con | Tác dụng |
|---|---|
| `free_space.py` | Tạo bản đồ sàn trống từ hình học cảnh, kèm bộ tìm đường Dijkstra trên lưới 10 cm. |
| `semantic_zones.py` | Bản đồ semantic: tự tìm cửa phòng, chọn điểm đến "ngoài cửa" hay "trong phòng". |
| `directions.py` | Chỉ đường (robot đứng yên): tính đường đi bộ ngắn nhất, rút gọn thành vài chặng (rẽ trái/phải, khoảng cách, cửa phòng đi qua, vào/ra phòng) và vị trí đích khi tới nơi. |
| `semantic_locations.py` | Đọc danh sách địa điểm có tên (phòng họp, thang máy…) và chuẩn hoá tên tiếng Việt. |
| `semantic_zone_check.py` | Kiểm tra độ chính xác của bản đồ semantic. |
| `corridor_lanes.py` | Giữ làn bên phải trong hành lang và bo tròn góc rẽ. |
| `lane_map.py` | Kiểm tra thân robot có nằm gọn trong làn cho phép không. |
| `occupancy_grid.py` | Lưới ô trống/ô bị chiếm, có tính độ phình thân robot. |

### 4.2 Lập đường và đi theo đường

| Chương trình con | Tác dụng |
|---|---|
| `free_trip.py` | Lập đường từ vị trí hiện tại tới bất kỳ điểm nào. Thử lần lượt: bản đồ có nới rộng quanh người, bản đồ thường, rồi bản đồ tĩnh. |
| `multi_route_controller.py` | **Bộ điều khiển dẫn đường chính.** Chạy tuyến, đi tới địa điểm, lập lại đường khi bị chặn. Đây là nơi duy nhất phát lệnh vận tốc. |
| `global_planner.py` | Thuật toán A* không cắt góc, có làm mượt đường. |
| `local_planner.py` | Bám theo đường: đổi sai lệch vị trí thành lệnh vận tốc. |
| `local_avoidance.py` | Né vật cản tại chỗ kiểu DWA (thử nhiều hướng, chọn hướng tốt nhất). |
| `command_adapter.py` | Giới hạn lệnh vận tốc theo đúng khả năng của mô hình đi bộ. |
| `speed_profile.py` | Mức tốc độ tối đa của robot. |

### 4.3 Khung điều khiển nền (kế thừa từ dự án nhà máy)

Người dùng không còn chọn tuyến, chạy tuần tra A-B-A hay lặp chu kỳ được nữa. Các file dưới đây vẫn giữ vì `multi_route_controller.py` (cả bản MuJoCo lẫn Isaac) dựng trên chúng: lấy trạng thái di chuyển (IDLE, MOVING, ARRIVED…), các nút của bản đồ (thang máy, cửa phòng) và đường dự phòng khi không lập được đường tự do.

| Chương trình con | Tác dụng |
|---|---|
| `patrol_controller.py` | Lớp nền của bộ điều khiển: bộ chọn chế độ MANUAL/AUTO, giám sát an toàn, trạng thái. |
| `patrol_scheduler.py`, `route_scheduler.py` | Máy trạng thái di chuyển (IDLE → MOVING → ARRIVED, STOPPED, FAULT). |
| `route_graph.py`, `route_manager.py` | Đồ thị các nút cố định (thang máy, sảnh, cửa phòng); dùng làm đường dự phòng. |
| `patrol_ui.py` | Bảng điều khiển trong Isaac Sim. **[Isaac]** |

### 4.4 An toàn và người thử nghiệm

| Chương trình con | Tác dụng |
|---|---|
| `safety_supervisor.py` | Giám sát an toàn: dừng khi người hoặc vật quá gần trên hướng đi (chỉ trong mô phỏng, không phải chuẩn an toàn công nghiệp). |
| `obstacle_detector.py` | Đọc vật cản thật từ cảnh USD/PhysX (không dùng AI). **[Isaac]** |
| `blocker_humans.py` | Thêm người thử nghiệm đứng chắn đường để kiểm tra né tránh. |

---

## 5. `perception/`: cảm biến và nhận diện

Phần này chỉ đọc dữ liệu từ mô phỏng, không bao giờ ra lệnh cho robot.

| Chương trình con | Tác dụng |
|---|---|
| `sim_sensors.py` | Lidar 360° giả lập (thay cho Livox MID-360) và camera RGB-D giả lập trong MuJoCo. **[MuJoCo]** |
| `local_costmap.py` | Bản đồ vật cản cục bộ 10 × 10 m quanh robot, cập nhật liên tục. **[Chung]** |
| `obstacle_tracker.py` | Ghép điểm lidar với kết quả camera thành danh sách vật cản có theo dõi (người hay vật, đứng yên hay di chuyển). **[Chung]** |
| `yolo_detector.py` | Nhận diện người, ghế, hộp bằng YOLO (ONNX Runtime, chạy luồng nền). **[MuJoCo]** |
| `yolo_config.py` | Đọc cấu hình YOLO và kiểm tra file mô hình. **[Chung]** |

---

## 6. `configs/`: cấu hình

Đổi hành vi robot bằng cách sửa các file này, không cần sửa code.

| File | Nội dung |
|---|---|
| `semantic_locations.json` | Danh sách địa điểm có tên (5 phòng họp, thang máy…), tên gọi khác, toạ độ. |
| `semantic_zones.json` | Ranh giới từng phòng, cửa, và phòng nào cần cúi chào khi tới. |
| `navigation.json` | Thông số dẫn đường: tốc độ, khoảng cách nhường người, khoảng né, thời gian chờ. |
| `navigation_braking.json` | Thông số phanh: thời gian phản ứng, gia tốc giảm tốc. |
| `navigation_map_v2.json` | Bản đồ dẫn đường của văn phòng V2: làn cho phép, vật cản tĩnh, kích thước thân robot. |
| `navigation_speed_v2.json` | Các mức tốc độ cho bản V2. |
| `patrol_routes.json` | Các nút cố định trên bản đồ (thang máy ENTRY, cửa phòng DOOR_1..5…) và cạnh nối. |
| `patrol_route_settings.json` | Chế độ tuyến và lịch chạy mặc định. |
| `patrol_schedule.json` | Lịch tuần tra. |
| `perception.json` | Thông số lidar, camera, bộ theo dõi vật cản. |
| `local_costmap.json` | Kích thước và độ phân giải bản đồ vật cản cục bộ. |
| `yolo.json` | Đường dẫn mô hình YOLO, ngưỡng tin cậy, danh sách lớp. |
| `blocker_humans.json` | Vị trí và kịch bản người thử nghiệm. |
| `agent_bridge.json` | Dung lượng hàng đợi lệnh và sự kiện của cầu nối agent. |
| `locomotion_mjlab.yaml` | Cấu hình mô hình đi bộ Mjlab. |
| `factory_v2.json` | Cấu hình cảnh văn phòng V2 (điểm xuất phát, file bản đồ). |
| `environment.json` | Đường dẫn Blender, Isaac Sim trên máy. **[Isaac]** |
| `factory_selector.json` | Chỉ còn bản đồ văn phòng v2. **[Isaac]** |
| `g1_robot.yaml`, `g1_joint_indices.json`, `locomotion.yaml`, `keyboard.yaml` | Thông số robot, thứ tự khớp, mô hình đi bộ v0, phím bấm. **[Isaac]** |
| `sonic.yaml` | Cấu hình SONIC (đang tắt). **[Isaac]** |

---

## 7. `scripts/`: chương trình chạy, dựng bản đồ, kiểm tra

### 7.1 Chạy mô phỏng

| Chương trình con | Tác dụng |
|---|---|
| `run_mujoco_sim.py` | Chạy mô phỏng MuJoCo kèm bảng điều khiển, nhận diện và cầu nối agent. **[MuJoCo]** |
| `run_factory_g1.py` | Chạy Isaac Sim với nhà máy, G1, mô hình ONNX và bàn phím. **[Isaac]** |
| `run_sim.ps1`, `run_g1_flat.ps1`, `run_keyboard.ps1`, `run_locomotion.ps1`, `run_smoke_test.ps1` | Các lệnh PowerShell để khởi chạy Isaac Sim theo từng chế độ. **[Isaac]** |
| `g1_scene.py`, `g1_flat_test.py` | Dựng cảnh G1, thử G1 trên sàn phẳng. **[Isaac]** |

### 7.2 Dựng bản đồ văn phòng (chạy trong Blender)

| Chương trình con | Tác dụng |
|---|---|
| `build_company_map.py` | Phần dựng chung của bản đồ văn phòng trong Blender (`build_v10.py` nạp lại file này). |
| `build_v10.py` | Dựng bản đồ **V10** đang dùng. Các bản V01–V09 đã bỏ (vẫn còn trong lịch sử git). |
| `export_office.py` | Xuất bản đồ văn phòng ra USD. |

### 7.3 Tải mô hình và tài nguyên

| Chương trình con | Tác dụng |
|---|---|
| `download_mujoco_g1_meshes.py` | Tải mesh G1 chính thức cho MuJoCo, kèm mesh tay Inspire. **[MuJoCo]** |
| `download_g1_assets.ps1`, `download_locomotion_policy.ps1`, `download_sonic.py` | Tải tài nguyên G1, mô hình đi bộ, SONIC. **[Isaac]** |
| `export_yolo_onnx.py` | Đổi trọng số YOLO11 sang ONNX (chạy một lần). |

### 7.4 Kiểm tra và đánh giá

| Chương trình con | Tác dụng |
|---|---|
| `validate_semantic_zones.py` | Chứng minh độ chính xác của bản đồ semantic, xuất ảnh vào `overview/semantic_validation/`. **[Chung]** |
| `test_yolo_images.py` | Kiểm tra YOLO trên ảnh có sẵn (không cần mô phỏng). **[MuJoCo]** |
| `check_locomotion_contract.py`, `verify_locomotion_policy.py`, `validate_sonic_models.py` | Kiểm tra mô hình đi bộ và SONIC. |
| `check_route_geometry.py` | Dựng lưới bản đồ cho bài test `tests/test_multi_route.py`. |
| `inspect_g1_asset.py`, `diagnose_v2_head_camera.py`, `probe_keyboard_input.py` | Các công cụ soi và chẩn đoán nhỏ. **[Isaac]** |
| `smoke_test.py` | Thử khởi động Isaac Sim với cảnh rỗng. **[Isaac]** |
| `test_*.py` (còn lại) | Bài thử chạy thật trong Isaac Sim: đi bộ, bàn phím, rẽ, tốc độ, camera đầu, giao diện. **[Isaac]** |

---

## 8. `tests/`: kiểm thử tự động

Chạy toàn bộ bằng `python -m unittest discover tests`. Không cần mở mô phỏng.

| Nhóm file | Kiểm tra gì |
|---|---|
| `test_chat_ui*.py` | Chat UI: gọi công cụ, nút nhanh, đổi mô hình, luồng nền, đọc sự kiện, chốt chặn "đứng ngoài cửa phòng họp". |
| `test_agent_integration.py`, `test_robot_bridge.py`, `test_event_watcher.py` | Agent, cầu nối HTTP, thông báo. |
| `test_navigation.py`, `test_multi_route.py`, `test_patrol_return_turn.py` | Khung điều khiển nền: máy trạng thái, đồ thị nút, quay đầu. |
| `test_semantic_navigation.py`, `test_semantic_zone_accuracy.py` | Đi tới địa điểm theo tên và độ chính xác bản đồ semantic. |
| `test_autonomy.py`, `test_blocker_humans.py` | Tự hành, né người chắn đường. |
| `test_mujoco_runtime.py` | Chương trình chính của bản MuJoCo; giữ đúng thời gian thực khi mở viewer (bù bước chậm, đọc phím không chặn khi cửa sổ MuJoCo được chọn). |
| `test_mujoco_panel.py` | Khung tốc độ của bảng điều khiển: kéo thanh trượt là tự áp dụng, hiện tốc độ robot đang dùng, đi theo lệnh `set_speed` từ chat, báo khi không áp dụng được (FAULT). Cần màn hình Tk, không có thì tự bỏ qua. |
| `test_inspire_hand.py` | Mô hình tay Inspire, bật/tắt tay, giữ tốc độ và bộ điều khiển khi khởi động lại vì đổi tay. |
| `test_render_cost.py` | Các bước giảm tải vẽ không làm đổi dữ liệu dẫn đường: ảnh độ sâu/phân vùng của camera giống hệt từng bit; ảnh màu chỉ vẽ khi mở cửa sổ camera; lưới rút gọn chỉ dùng cho phần hiển thị, vỏ mỏng không bị dính hai mặt. |
| `test_camera_smoothing.py` | Chống rung camera: lọc dao động theo nhịp bước mà khung nhìn không tụt lại sau robot; tạm dừng thì giữ nguyên, dịch chuyển tức thời thì bám ngay; ô nhận diện được chiếu đúng vào khung nhìn đã ổn định; camera follow lắc ít hơn hông robot. |
| `test_local_costmap.py` | Bản đồ vật cản cục bộ. |
| `test_controller_*.py`, `test_factory_selector.py`, `test_sonic_*.py` | Chọn bộ điều khiển, nạp bản đồ văn phòng, SONIC. `test_sonic_locomotion.py` chạy SONIC thật trong MuJoCo: đổi bộ điều khiển, đứng, đi đúng tốc độ, giữ 0,8 m/s trên hành lang thẳng không vọt tốc, dừng, cúi chào, đổi lại RL (tự bỏ qua nếu chưa tải mô hình). |

---

## 9. Mô hình và tài nguyên

| Thư mục | Nội dung |
|---|---|
| `checkpoints/unitree_g1_mjlab_velocity_v0/` | Mô hình đi bộ Mjlab chính thức (`policy.onnx`) và mã nguồn tham chiếu. **Bản MuJoCo dùng mô hình này.** |
| `checkpoints/unitree_g1_velocity_v0/` | Mô hình đi bộ v0 (cho Isaac Sim). |
| `checkpoints/sonic/` | Mô hình SONIC: `model_encoder.onnx`, `model_decoder.onnx`, `planner_sonic.onnx` (không đưa lên git, tải bằng `scripts/download_sonic.py`) và `provenance.json` (kích thước + mã băm để kiểm tra). Bản MuJoCo dùng khi chọn SONIC trên bảng điều khiển. |
| `checkpoints/yolo/` | Trọng số YOLO11n gốc (`.pt`). `scripts/export_yolo_onnx.py` đổi nó sang ONNX để làm mô hình dự phòng. |
| `Training_model/runs/.../best_640.onnx` | **Mô hình YOLO tự huấn luyện** nhận diện người, ghế, hộp; đây là mô hình đang chạy. |
| `assets/robot/mujoco_g1/` | Mô hình G1 dạng MJCF và mesh cho MuJoCo. |
| `assets/robot/unitree_model/`, `assets/robot/upstream/`, `assets/robot/*.usd*` | Mô hình G1 dạng USD cho Isaac Sim và thông tin nguồn tải. `upstream/` có URDF G1 + tay Inspire FTP của Unitree (nguồn cho tay trong MuJoCo). |
| `assets/office/` | Bản đồ văn phòng V10 (`map_v10.usdc`) và texture. |
| `assets/humans/` | Hình thẻ đồng phục cho người thử nghiệm. |
| `assets/perception/test_images/` | Ảnh mẫu để thử YOLO. |

---

## 10. Tài liệu, kết quả và nhật ký

| Thư mục | Nội dung |
|---|---|
| `overview/` | Tổng kết dự án (`TONG_KET_DU_AN.md`), báo cáo slide VN/EN, ảnh minh hoạ, đồ thị kiến trúc Graphify (`graph.html`), kết quả kiểm chứng bản đồ semantic. |
| `docs/` | Tài liệu chi tiết từng phần kèm kết quả thử nghiệm (`.json`). Thư mục con: `navigation/` (dẫn đường), `perception/` (nhận thức), `sonic_integration/` (SONIC). Các file `chat_ui.md`, `agent_bridge.md` hướng dẫn Chat UI và cầu nối agent. |
| `output/` | Bản đồ văn phòng V10 (`company_map_v10.blend`, mặt bằng `floorplan_v10.png`) và ảnh chụp kịch bản người chắn đường. Xem `output/HUONG_DAN.txt`. |
| `logs/` | Nhật ký và kết quả các lần chạy. |
| `references/` | Ảnh mặt bằng gốc dùng để dựng bản đồ. |
| `.agents/` | Quy tắc và quy trình cho công cụ Graphify. |

---

## 11. Luồng chạy chính (bản MuJoCo)

```
run_mujoco_sim.bat
  └─ scripts/run_mujoco_sim.py
       └─ controllers/mujoco_runtime.py            (vòng lặp mô phỏng)
            ├─ controllers/mujoco_scene.py          dựng cảnh G1 + văn phòng V10
            ├─ controllers/locomotion_switch.py     chọn RL Locomotion hoặc SONIC
            │    ├─ controllers/g1_mjlab_locomotion.py   RL: vận tốc → góc khớp (ONNX)
            │    └─ controllers/sonic_locomotion.py      SONIC: planner → encoder → decoder
            ├─ perception/sim_sensors.py            lidar + camera
            │    ├─ perception/yolo_detector.py     nhận diện người/vật
            │    ├─ perception/local_costmap.py     bản đồ vật cản 10 × 10 m
            │    └─ perception/obstacle_tracker.py  danh sách vật cản
            ├─ navigation/multi_route_controller.py lập đường, đi, né
            │    ├─ navigation/free_trip.py + free_space.py + corridor_lanes.py
            │    ├─ navigation/semantic_zones.py    ngoài cửa / trong phòng
            │    └─ navigation/safety_supervisor.py dừng khi nguy hiểm
            ├─ controllers/arrival_greeting.py      cúi chào ở cửa phòng họp, chỉ tay khi chỉ đường
            ├─ controllers/mujoco_panel.py          bảng điều khiển
            └─ agent/robot_bridge.py                nhận lệnh HTTP

run_chat_ui.bat
  └─ agent/chat_ui.py → agent/llm_agent.py → agent/tools.py → HTTP → agent/robot_bridge.py
```
