# Tổng Kết Tiến Hóa Dự Án Unitree G1 (`factory_v3`)

> So sánh toàn diện từ phiên bản ban đầu (**chỉ điều khiển bằng bàn phím trên nhà xưởng cũ**) đến hệ thống hiện tại (**robot tự hành hoàn toàn, cảm biến Lidar + Camera, nhận thức không gian phòng/cửa, AI Agent tiếng Việt, chào đón khách và chạy mượt trên MuJoCo không cần GPU rời**).

---

## 1. Bảng So Sánh Nhanh: Ban Đầu vs. Hiện Tại

| Hạng mục | Ban đầu (`G1_factory_keyboard` — Lái tay) | Hiện tại (`feature/mujoco-autonomy` — Tự hành + AI Agent) |
|---|---|---|
| **Môi trường mô phỏng** | Chỉ chạy trên **Isaac Sim** (yêu cầu GPU rời mạnh), map nhà xưởng V1/V2 cũ | Chạy **native Windows trên MuJoCo 4.1** (CPU thuần, không cần GPU rời) với mô hình văn phòng V10 1-1 từ Blender + vẫn giữ tương thích Isaac Sim |
| **Cách điều khiển** | Chỉ bấm phím tay `WASD` / mũi tên / `Q` `E` / `X` / `R` | **3 chế độ song song**: Điều khiển bằng ngôn ngữ tự nhiên tiếng Việt (AI Chat UI), Panel điều khiển trực quan (Tkinter), và Lái tay (có tự phanh an toàn trước tường/người) |
| **Lập đường & Dẫn đường** | Không có tự hành; sau đó mới có tuần tra A↔B cố định và tuyến waypoint cứng | **Tự hành hoàn toàn (`planning_mode: free`)**: tự quét bản đồ sàn trống (`FreeSpace`), tự lập đường ngắn nhất, tự bo cua mượt, tự đi làn bên phải hành lang (`corridor_lanes`) |
| **Hiểu không gian (Semantic Map)** | Không hiểu tên phòng hay cửa; chỉ biết tọa độ cứng hoặc chấm xanh waypoint | **Bản đồ vùng ngữ nghĩa (`semantic_zones.json`)**: phân vùng hành lang/phòng họp 1–5/phòng Debug/khu làm việc/khu Cafe; **tự phát hiện vị trí cửa** và phân biệt đứng **trước cửa (`outside_door`)** vs **đi vào trong (`inside`)** |
| **Cảm biến & Nhận thức** | Camera đầu chỉ để xem trực tiếp, không nối vào điều khiển; vật cản chỉ đọc ground truth | **Lidar MID-360 360° giả lập + Camera RGB-D D435i + YOLO/Segmentation** → đổ vào **Local Costmap cuộn 10×10 m** → **Obstacle Tracker** theo dõi người & thùng hàng theo thời gian thực |
| **Tránh vật cản & Ứng xử xã hội** | Không có né vật cản | Dự đoán quỹ đạo người đang đi trong 2 s, tự vòng tránh hoặc dừng ~1.5 m xin nhường đường / ~1.2 m nhờ dời thùng hàng, lùi tránh khi người lao thẳng vào, cảm ơn và đi tiếp khi đường trống |
| **Giao tiếp AI & Điều khiển bằng lời** | Không có | **Hybrid AI Agent** (Gemini 3 Flash + Ollama/Colab fallback) nối qua HTTP Bridge (`127.0.0.1:8765`), hiểu câu lệnh tiếng Việt, gọi tool điều hướng, đổi tốc độ, mô tả xung quanh, cúi chào |
| **Tương tác đón khách (Greeting)** | Không có | Tự động bước sang mép cửa phải (+50 cm), xoay ngang, **cúi chào ~14° + mở tay mời vào** và nhắn tin chào tại **Phòng họp 1–5** (không chào ở Debug/Cafe/Khu làm việc); hỗ trợ cúi chào tại chỗ (`bow_greet`), độ trôi khi cúi chỉ **`~2.5 cm`** |
| **Hạ tầng & Tài liệu hóa** | Đường dẫn cứng `D:\agent_unitree`, khó chuyển máy | 100% đường dẫn động (chạy được trên mọi máy Windows/Linux), tích hợp **Graphify** sinh knowledge graph kiến trúc (`overview/GRAPH_REPORT.md`, `graph.html`) và bộ unit test tự động không cần Isaac Sim |

---

## 2. Kiến Trúc Hệ Thống Hiện Tại

```mermaid
flowchart TD
    User["Người dùng (Chat UI / Control Panel / Bàn phím)"]
    Agent["Hybrid AI Agent<br/>(agent/llm_agent.py, tools.py)"]
    Bridge["HTTP Robot Bridge (127.0.0.1:8765)<br/>(agent/robot_bridge.py, runtime_session.py)"]
    Zones["Semantic Zones & Auto-Doorways<br/>(navigation/semantic_zones.py)"]
    Nav["Autonomy Stack<br/>FreeSpace + FreeTrip + CorridorLanes<br/>+ LocalAvoidance + SafetySupervisor"]
    Perc["Perception Stack<br/>SimLidar MID-360 + SimRGBD D435i<br/>+ LocalCostmap + ObstacleTracker"]
    Greet["ArrivalGreeting (Zero-Drift Bow)<br/>(controllers/arrival_greeting.py)"]
    RL["G1MjlabLocomotion ONNX Policy (50 Hz)<br/>(controllers/g1_mjlab_locomotion.py)"]
    Sim["MuJoCo Office V10 Physics (200 Hz)<br/>(controllers/mujoco_runtime.py, office_g1.xml)"]

    User --> Agent
    User --> Sim
    Agent --> Bridge
    Bridge --> Zones
    Bridge --> Greet
    Zones --> Nav
    Perc --> Nav
    Nav --> RL
    Greet --> RL
    RL --> Sim
    Sim --> Perc
```

---

## 3. Chi Tiết Các Nâng Cấp Theo Từng Giai Đoạn

### Giai đoạn 1 — Khởi điểm (Lái tay bằng bàn phím)
- Chạy Unitree G1 29-DOF bằng policy RL locomotion (`G1MjlabLocomotion`, ONNX 50 Hz) trên Isaac Sim.
- Chỉ hỗ trợ bấm phím tay `WASD` / mũi tên / `Q` `E`, dừng `X`, khóa camera `Space`/`F`, reset `R`.
- Camera đầu chỉ hiển thị thụ động, chưa có bản đồ, chưa có tự hành hay AI.

### Giai đoạn 2 — Tuần tra tự động & Bản đồ Văn phòng V10 (`86f6359`, `874fb23`)
- Nâng cấp từ nhà xưởng V1/V2 sang **văn phòng công ty V10** (sảnh thang máy, hành lang chính, 5 phòng họp, phòng Debug, khu làm việc, khu Cafe, phòng phụ).
- Thêm **Multi-Route Patrol** (`navigation/multi_route_controller.py`, `route_manager.py`, `patrol_controller.py`): hỗ trợ 5 tuyến đi `room_1..5` và 5 tuyến quay về thang máy `return_1..5`, có kiểm tra hình học và cấu hình tốc độ an toàn (`configs/navigation_speed_v2.json`).
- Thêm **Blocker Humans & Boxes** (`navigation/blocker_humans.py`, `configs/blocker_humans.json`): thả người mặc đồng phục công ty / thùng hàng ngẫu nhiên lên đường đi để kiểm thử phản xạ dừng chờ & nhường đường.
- Xóa toàn bộ đường dẫn cứng `D:\agent_unitree` trên hơn 78 file sang đường dẫn động để dễ dàng chuyển máy và đồng bộ GitHub.

### Giai đoạn 3 — Hybrid AI Agent, Robot Bridge & Chat UI (`86f6359`, `874fb23`, `daf6df6`)
- Xây dựng **Robot Bridge HTTP** (`agent/robot_bridge.py`, `agent/runtime_session.py`) lắng nghe tại `127.0.0.1:8765` kèm cơ chế `motion_token` & `Idempotency-Key` chống lệnh trùng/lệnh cũ.
- Xây dựng **Hybrid AI Agent** (`agent/llm_agent.py`, `agent/tools.py`) hỗ trợ Gemini 3 Flash và Ollama/Colab fallback, xử lý lỗi TLS mạng nội bộ bằng `_SystemTLSAdapter` (tin cậy Windows System Certificate Store).
- Xây dựng **Chat UI tiếng Việt** (`agent/chat_ui.py`, `agent/event_watcher.py`): hiển thị hội thoại sạch gọn (ẩn log kỹ thuật `cmd-xxxxxx`), có nút thao tác nhanh (về thang máy, thêm/bỏ người cản đường, thêm/bỏ thùng hàng) và tự động báo trạng thái đến nơi / chào khách / xin nhường đường.
- Các tool LLM hiện có:
  - `navigate_to_location` (hỗ trợ `placement`: `outside_door` / `inside` / `corridor`)
  - `navigate_to_point`, `return_to_elevator`, `start_patrol`, `stop_robot`, `set_speed`
  - `describe_surroundings` (mô tả robot đang ở đâu, nhìn thấy gì)
  - `spawn_blocker`, `clear_blockers`, `bow_greet` (cúi chào tại chỗ bất cứ lúc nào)

### Giai đoạn 4 — Port sang MuJoCo Native Windows + Tự hành Lidar/Camera (`2c4876f`)
- **MuJoCo Native Runtime** (`controllers/mujoco_runtime.py`, `controllers/mujoco_scene.py`, `assets/robot/mujoco_g1/office_g1.xml`, `run_mujoco_sim.bat`):
  - Tải đầy đủ 35 file mesh STL chính thức của Unitree G1 29-DOF.
  - Dựng lại toàn bộ văn phòng V10 1-1 từ Blender (576 geoms, bộ giải `implicitfast`, khớp PD chuẩn `unitree_rl_mjlab`).
  - **Control Center Tkinter** (`controllers/mujoco_panel.py`): hiển thị HUD tọa độ/vận tốc/FPS, thanh trượt tốc độ `0.12–1.0 m/s`, D-pad, nút đi từng phòng, nút thả người/thùng, nút cúi chào, và cửa sổ Camera đầu + YOLO trực tiếp.
  - Poller phím Windows `GetAsyncKeyState` 50 Hz giúp giữ phím `WASD`/mũi tên mượt mà trong cửa sổ MuJoCo.
- **Tự hành hoàn toàn bằng cảm biến (`perception/` + `navigation/`)**:
  - `navigation/free_space.py` + `free_trip.py`: tự quét sàn trống tĩnh khi khởi động và lập đường tự do từ bất kỳ vị trí nào tới bất kỳ điểm nào (kèm bo cua cung tròn $R = 0.6\text{ m}$).
  - `perception/sim_sensors.py`: giả lập **Lidar MID-360** (`mj_multiRay`) và **Camera RGB-D D435i** (ảnh màu, độ sâu, phân vùng/YOLO).
  - `perception/local_costmap.py` + `obstacle_tracker.py`: hợp nhất đám mây điểm Lidar + Camera vào **Local Costmap cuộn 10×10 m**, gom cụm và ước lượng vận tốc người/thùng hàng.
  - `navigation/local_avoidance.py` + `safety_supervisor.py`: kiểm tra quỹ đạo dự báo 2 s + quãng phanh, tự vòng tránh người, đứng nhường ~1.5 m, lùi tránh khi người đi thẳng vào robot, tự thoát khỏi góc sát tường (`ESCAPE`), và phanh an toàn cả khi lái tay.

### Giai đoạn 5 — Bản đồ Vùng Ngữ Nghĩa, Làn Phải & Tự Tìm Cửa (`daf6df6`)
- **Semantic Zone Map** (`configs/semantic_zones.json`, `navigation/semantic_zones.py`):
  - Chia bản đồ thành các vùng rõ ràng (`Hanh_Lang`, `Phong_Hop_1..5`, `Phong_Debug`, `Khu_Lam_Viec`, `Khu_Vuc_Cafe`, `Phong_Phu`) và **tự động dò vị trí cửa phòng** từ `FreeSpace` mà không cần cắm thủ công các chấm waypoint xanh.
  - Giải quyết đúng ngữ nghĩa câu lệnh: bảo *"đứng trước cửa phòng Debug"* → dừng đúng hành lang trước cửa (`outside_door`); bảo *"vào trong phòng Debug"* → đi hẳn vào trong phòng (`inside`).
- **Đi làn bên phải hành lang** (`navigation/corridor_lanes.py`): robot đi thẳng bám mép phải hành lang như luật giao thông, vòng qua vật cản xong tự trở về làn phải.
- **Tối ưu kích thước an toàn (footprint)**: thu gọn từ `0.67 m` xuống mức sát thực tế thân G1 (`0.32–0.38 m`) giúp robot đi lọt qua các cửa phòng rộng `1.12–1.20 m`.

### Giai đoạn 6 — Nghi thức Cúi Chào Đón Khách & Chống Lao Người (`daf6df6`)
- **Arrival Greeting** (`controllers/arrival_greeting.py`):
  - **Chỉ tự động kích hoạt** khi đến cửa **Phòng họp 1–5** (`"Đã đến Phòng họp X, mời bạn vào!"`); các khu vực như Phòng Debug, Khu làm việc, Khu Cafe, Thang máy không cúi chào.
  - Quy trình: bước ngang sang mép cửa phải (`+50 cm` nhường lối đi) → xoay ngang dọc khung cửa → ổn định (`SETTLE`) → cúi chào lịch sự `~14°` đồng thời mở tay phải mời vào và đẩy thông báo lên Chat UI.
- **Khắc phục triệt để lỗi mất cân bằng / lao người khi cúi chào**:
  - Phân tích vật lý phát hiện khớp `waist_pitch_joint` khá mềm (`kp = 28.5 N·m/rad`, `kd = 1.8 N·m·s/rad`), nên vòng P ngoài (`BOW_HOLD_GAIN = 2.0`) trước đây gây cộng hưởng lắc thân 5 Hz làm robot bước lao đi `0.574 m`.
  - Chuyển sang kỹ thuật **dịch điểm cân bằng trong không gian quan sát RL** (`"shift"` trong `MujocoArticulation.set_gesture_mask`: dịch `qpos` nhưng giữ nguyên `qvel` để chính policy RL tự giảm chấn) kết hợp tay trái thu nhẹ về sau đối trọng trọng tâm.
  - Kết quả đo thực tế: độ trôi giảm **23 lần** từ **`0.574 m` → `0.025 m` (~2.5 cm)** trên mọi hướng (Phòng họp 1, Phòng họp 5, vị trí spawn, cúi chào tại chỗ `bow_greet`), chiều cao hông luôn ổn định `> 0.777 m`.

### Giai đoạn 7 — Kiểm thử Tự động & Graphify Knowledge Graph (`daf6df6`)
- Bộ unit test chạy không cần Isaac Sim (`tests/test_mujoco_runtime.py`, `test_autonomy.py`, `test_semantic_navigation.py`, `test_chat_ui*.py`, `test_robot_bridge.py`, ...), bao gồm kiểm thử siết chặt độ trôi khi cúi chào `< 0.08 m` (**4/4 PASS**).
- Cài đặt công cụ **Graphify** (`graphifyy 0.9.125`) kèm skill/rule cho Antigravity (`.agents/rules/graphify.md`) và sinh báo cáo cấu trúc toàn bộ dự án (`overview/GRAPH_REPORT.md`, `overview/graph.html`, `overview/graph.json` — 2.683 nodes, 5.831 edges, 160 communities).

---

## 4. Số Liệu Tổng Quan Quy Mô Thay Đổi

- **Tổng số commit tiến hóa chính trên `feature/mujoco-autonomy`:** 4 cột mốc lớn (`86f6359` → `874fb23` → `2c4876f` → `daf6df6`).
- **Quy mô codebase hiện tại (theo Graphify):** 433 file · 2.683 nodes · 5.831 edges.
- **Lệnh chạy nhanh trên máy hiện tại (không cần GPU rời):**
  - Chạy mô phỏng MuJoCo + Control Panel + Agent Bridge: `.\run_mujoco_sim.bat`
  - Chạy giao diện Chat AI tiếng Việt: `.\run_chat_ui.bat`
  - Chạy kiểm thử tự động: `python -m unittest tests/test_mujoco_runtime.py -v`
