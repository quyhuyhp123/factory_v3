# Tổng quan hệ thống dẫn đường robot Unitree G1 trong văn phòng

Tài liệu này tóm tắt kiến trúc, công nghệ và các hàm chính của hệ thống, trình bày theo đúng luồng xử lý từ lúc người dùng ra lệnh cho đến khi robot di chuyển:

1. **AI Agent:** tiếp nhận câu lệnh tiếng Việt, hiểu ý định và chọn hàm điều khiển phù hợp.
2. **Tầng điều khiển robot:** chuyển lệnh cấp cao thành quỹ đạo, vận tốc và góc khớp.
3. **Bản đồ ngữ nghĩa (Semantic Map):** quy đổi tên phòng (ví dụ "Phòng họp 3") sang tọa độ đích, hướng đứng và trạng thái chào khách, kèm kết quả kiểm chứng.
4. **Định vị hiện tại & lập đường đi.**
5. **Nhận diện vật thể (YOLO), tránh vật cản động và kết quả đo kiểm.**
6. **Danh sách các repository sử dụng và tham khảo.**

*Lưu ý: Phạm vi hiện tại tập trung trên môi trường mô phỏng MuJoCo; toàn bộ số liệu trong tài liệu đều được đo kiểm trực tiếp từ mô phỏng.*

```mermaid
flowchart LR
    U[Người dùng] --> UI[Chat UI<br/>agent/chat_ui.py]
    UI --> LLM[LLMAgent<br/>Gemini / Qwen]
    LLM -->|tool call| T[RobotTools<br/>agent/tools.py]
    T -->|HTTP 127.0.0.1:8765| B[RobotBridge<br/>agent/robot_bridge.py]
    B --> S[AgentSession<br/>agent/runtime_session.py]
    S --> NAV[MultiRouteController<br/>navigation/multi_route_controller.py]
    SEM[SemanticZoneMap<br/>bản đồ semantic] --> NAV
    PER[Lidar + Camera + YOLO<br/>perception/] --> NAV
    NAV -->|vx, vy, wz| RL[RL locomotion policy<br/>ONNX 50 Hz]
    RL -->|29 góc khớp| G1[G1 trong MuJoCo]
    NAV -->|sự kiện| EW[EventWatcher] --> B --> UI
```

| Công nghệ | Vai trò trong hệ thống |
|---|---|
| **MuJoCo** | Môi trường mô phỏng vật lý robot G1 (29 bậc tự do) và không gian văn phòng, chạy ở 200 Hz |
| **RL locomotion policy (Unitree, ONNX)** | Mạng điều khiển dáng đi nhận lệnh vận tốc `(vx, vy, wz)` và xuất 29 góc khớp mục tiêu ở 50 Hz |
| **ONNX Runtime** | Suy luận policy đi bộ và mô hình YOLO trên CPU hoặc GPU |
| **LLM: Gemini 3 Flash (cloud) / Qwen 2.5 7B (Ollama local)** | Hiểu câu lệnh tiếng Việt và gọi hàm (function calling) |
| **Tkinter** | Giao diện Chat UI và bảng điều khiển mô phỏng |
| **HTTP loopback** | Cầu nối cục bộ giữa Agent và robot, tích hợp kiểm tra chống trùng lệnh và loại bỏ lệnh lỗi thời |
| **YOLO11 (ONNX)** | Nhận diện người, ghế, bàn, thùng hàng từ camera đầu robot |
| **NumPy, SciPy** | Xử lý lưới bản đồ, tính khoảng cách vật cản và tìm đường Dijkstra |

---

## 1. AI Agent

### 1.1 Danh sách hàm LLM được phép gọi ([agent/tools.py](agent/tools.py))

LLM không can thiệp trực tiếp vào vận tốc hay góc khớp mà chỉ chọn gọi một trong các hàm chuẩn hóa dưới đây:

| Tên hàm | Chức năng |
|---|---|
| `navigate_to_location(location_id, placement?)` | Đi tới địa điểm theo tên (Phòng họp 1–5, Phòng Debug, Khu Cafe, Khu Làm việc, Thang máy…). Tham số `placement` chọn kiểu đứng: `outside_door` (ngoài cửa), `inside` (vào trong phòng), `corridor` (ra hành lang) |
| `navigate_to_point(x, y)` | Đi tới một tọa độ bất kỳ trên bản đồ |
| `start_patrol(route_id)` | Chạy tuyến tuần tra `room_1` … `room_5` tới cửa từng phòng họp |
| `return_to_elevator()` | Đưa robot (hoặc dẫn khách) quay về thang máy |
| `describe_surroundings()` | Trả lời robot đang ở khu vực nào, phát hiện người hay vật cản gì, khoảng cách và hướng ra sao |
| `bow_greet()` | Cúi chào và đưa tay chào tại chỗ |
| `check_meeting_rooms()` | Kiểm tra tình trạng trống/bận của các phòng họp |
| `robot_status()` | Đọc trạng thái hiện tại của robot (tọa độ, vận tốc, trạng thái dẫn đường) |
| `stop()` | Dừng robot ngay lập tức |

Ngoài ra, một số lệnh vận hành và kiểm thử chỉ kích hoạt qua nút bấm hoặc Bridge (không mở cho LLM), gồm: `set_speed`, `toggle_avoidance`, `update_room_status`, và nhóm lệnh thả vật cản `spawn_blocker` / `clear_blockers` / `spawn_box` / `clear_boxes`.

### 1.2 Các hàm chính trong tầng Agent

| Hàm | Vai trò |
|---|---|
| `LLMAgent.chat(text, provider, …)` ([agent/llm_agent.py](agent/llm_agent.py)) | Vòng xử lý hội thoại có giới hạn tối đa 5 bước gọi hàm; mỗi lượt chỉ cho phép thực thi tối đa một lệnh di chuyển |
| `LLMAgent.switch_model(provider, model)` | Kiểm tra kết nối và chuyển đổi qua lại giữa Gemini (cloud) và Ollama (local) |
| `guard_placement(name, args, user_text)` | Kiểm tra an toàn vị trí dừng: khi dẫn khách tới phòng họp, mặc định dừng ngoài cửa và chỉ đi vào trong nếu người dùng yêu cầu rõ "vào trong" / "bên trong" |
| `Provider.check()` / `Provider.reply(messages)` ([agent/providers.py](agent/providers.py)) | Kiểm tra tình trạng model và gửi yêu cầu chat theo chuẩn OpenAI-compatible tới Gemini hoặc Ollama |
| `RobotTools.call(name, args, token, key)` | Kiểm tra hợp lệ tham số, gửi lệnh qua Bridge kèm `Idempotency-Key` (chống trùng) và `If-Motion-Token` (chống lệnh cũ) |
| `RobotTools.read(path)` / `simulate(name)` | Đọc các endpoint `/status`, `/rooms`, `/events` và gửi lệnh mô phỏng từ nút bấm |
| `RobotBridge.submit(body, key, motion_token)` ([agent/robot_bridge.py](agent/robot_bridge.py)) | Tiếp nhận, xác thực và xếp hàng đợi lệnh có ưu tiên (`stop` luôn chạy trước; hàng đợi đầy trả mã 429) |
| `RobotBridge.next_command()` | Lấy lệnh tiếp theo cho vòng mô phỏng, ưu tiên kênh dừng khẩn cấp |
| `RobotBridge.motion_token()` | Cấp mã phiên chuyển động; mỗi khi robot dừng mã sẽ đổi để chặn các lệnh cũ gửi trễ |
| `loopback_host(header)` | Giới hạn truy cập nội bộ trên máy local để tránh lỗi DNS rebinding |
| `AgentSession.dispatch(item)` ([agent/runtime_session.py](agent/runtime_session.py)) | Thực thi lệnh ngay trong luồng mô phỏng bằng cách gọi đúng hàm điều hướng tương ứng |
| `AgentSession.allowed(item)` | Kiểm tra robot có đang ở trạng thái sẵn sàng nhận lệnh mới hay không |
| `AgentSession.before()` / `publish()` | Chạy ở mỗi chu kỳ điều khiển để rút lệnh mới và cập nhật trạng thái lên HTTP Bridge |
| `AgentSession.nearest_location(position)` | Tìm địa điểm gần robot nhất để phục vụ câu hỏi về vị trí hiện tại |
| `EventWatcher.update(snapshot)` ([agent/event_watcher.py](agent/event_watcher.py)) | So sánh trạng thái giữa các chu kỳ để phát hiện sự kiện (tới nơi, gặp vật cản, lỗi an toàn…) |
| `EventWatcher.emit_event(kind, …)` / `get_events_since(id)` | Đẩy sự kiện kèm câu thoại tiếng Việt để Chat UI lấy dần theo chỉ số |
| `ChatUI.send()` / `action()` / `stop()` / `status()` ([agent/chat_ui.py](agent/chat_ui.py)) | Xử lý gửi tin nhắn, nút bấm nhanh, nút dừng và làm mới bảng trạng thái |

### 1.3 Các sự kiện robot đẩy lên Chat UI

| Sự kiện | Ý nghĩa |
|---|---|
| `ARRIVED` / `ARRIVAL_GREETING` | Báo đã tới đích; riêng phòng họp sẽ gửi thêm lời mời khách vào |
| `HUMAN_BLOCKING` / `OBJECT_BLOCKING` | Bị người hoặc đồ vật chắn kín lối đi; robot dừng lại và xin nhường đường / nhờ dời vật |
| `HUMAN_PASSING` | Chào lịch sự khi đi vòng ngang qua người |
| `YIELD_MOVING` | Dừng chờ người đang di chuyển đi qua trước |
| `BYPASS_STARTED` / `BYPASS_DONE` | Đánh dấu lúc bắt đầu và hoàn tất vòng tránh vật cản |
| `THANKS_HUMAN` / `THANKS_OBJECT` | Gửi lời cảm ơn ngay khi lối đi được giải phóng |
| `PATH_BLOCKED` | Chờ quá 180 s không có lối đi; robot tự hủy chuyến và thông báo |
| `SAFETY_FAULT` | Phát hiện bất thường an toàn (nghiêng quá mức, vượt tốc…), kích hoạt dừng cứng |
| `COMMAND_STATUS` | Cập nhật vòng đời của một lệnh (đã xếp hàng, đang chạy, hoàn tất, đã hủy) |

---

## 2. Tầng điều khiển robot

Luồng điều khiển đi qua 5 lớp liên tiếp: **Lệnh từ Agent/UI** → `MultiRouteController` (chọn đích, lập đường, điều phối hành vi) → `LocalPlanner` (bám đường, tính vận tốc) → `SafetySupervisor` (kiểm duyệt an toàn) → **RL locomotion policy** (đổi vận tốc thành 29 góc khớp) → bộ chấp hành trong MuJoCo.

### 2.1 Điều hướng cấp nhiệm vụ ([navigation/multi_route_controller.py](navigation/multi_route_controller.py))

| Hàm | Vai trò |
|---|---|
| `navigate_to_location(location_id, placement)` | Tra bản đồ semantic để lấy tọa độ và hướng đích rồi lập đường. Nếu robot đang cúi chào hoặc còn đà di chuyển, lệnh sẽ đợi robot đứng hẳn mới bắt đầu |
| `navigate_to_point(x, y, yaw)` | Đi tới tọa độ tự do bất kỳ trên bản đồ sàn trống |
| `resolve_semantic_goal(location_id, placement)` | Quy đổi tên địa điểm thành bộ thông số `(tọa độ, hướng dừng, tên hiển thị, kiểu đứng)` |
| `start()` / `patrol_shortcut()` | Chạy tuần tra; nếu đang đứng xa thang máy thì đi thẳng tới cửa phòng thay vì vòng về điểm xuất phát |
| `return_to_elevator()` | Đưa robot về thang máy theo các chặng đã kiểm tra hình học |
| `stop(reason)` / `resume()` | Dừng hoặc tiếp tục hành trình |
| `set_speed(speed)` | Chỉnh tốc độ di chuyển trong khoảng 0.12–1.0 m/s |
| `command(dt)` | Hàm chính chạy ở 50 Hz: cập nhật vật cản, xử lý hành vi, bám đường, né vật cản, duyệt an toàn và xuất vận tốc cuối |
| `_activate_target(…)` | Kiểm tra điều kiện đứng yên/an toàn, lập kế hoạch đường đi và chuyển sang trạng thái di chuyển |
| `_semantic_arrival(state)` | Xử lý khi tới đích: chuyển trạng thái `ARRIVED` và kích hoạt nghi thức chào nếu là phòng họp |
| `manual_guard(cmd)` | Bảo vệ khi lái tay: giữ tốc độ điều khiển nhưng vẫn tự phanh trước tường, đồ vật hoặc người |
| `notify(kind)` | Đẩy thông báo trạng thái lên Chat UI và bảng điều khiển |

### 2.2 Bám đường và giám sát an toàn

| Hàm | Vai trò |
|---|---|
| `LocalPlanner.command(state, goal, dt)` ([navigation/local_planner.py](navigation/local_planner.py)) | Tính vận tốc `(vx, vy, wz)` từ vị trí hiện tại tới điểm mục tiêu kế tiếp, giới hạn mặc định 0.35 m/s và 0.5 rad/s |
| `pose(state)` / `wrap(angle)` | Trích xuất `(x, y, yaw)` từ trạng thái robot và chuẩn hóa góc về `[-π, π]` |
| `SafetySupervisor.check(state, command, grid, obstacles, …)` ([navigation/safety_supervisor.py](navigation/safety_supervisor.py)) | Kiểm duyệt lệnh vận tốc theo quãng phanh phía trước; tự giảm tốc hoặc dừng nếu có nguy cơ va chạm tường/người. Nghiêng > 25° hoặc vượt tốc sẽ chuyển sang `FAULT` |
| `SafetySupervisor.stop_distance(speed)` | Tra quãng đường phanh tương ứng với tốc độ hiện tại từ bảng hiệu chuẩn |
| `person_in_path` / `obstacle_in_path` / `near_path` | Xác định người hoặc vật cản đang nằm trên hay sát đoạn đường sắp đi |
| `PatrolScheduler.transition / update / arrived` ([navigation/patrol_scheduler.py](navigation/patrol_scheduler.py)) | Quản lý máy trạng thái của chuyến đi (`IDLE`, `PLANNING`, `MOVING`, `ARRIVED`, `STOPPED`, `FAULT`…) |

### 2.3 Điều khiển dáng đi bằng RL ([controllers/g1_mjlab_locomotion.py](controllers/g1_mjlab_locomotion.py))

| Hàm | Vai trò |
|---|---|
| `G1MjlabLocomotion.__init__` | Nạp policy ONNX chính thức của Unitree (`mjlab velocity v0`), đầu vào 98 chiều và đầu ra 29 góc khớp |
| `make_observation(state, command)` | Tổng hợp vector quan sát gồm vận tốc góc thân, vector trọng lực, lệnh vận tốc, vị trí/vận tốc 29 khớp, hành động trước đó và pha bước (chu kỳ 0.6 s) |
| `step(command)` / `reset()` | Suy luận mỗi 20 ms để ra góc khớp mục tiêu cho bộ điều khiển PD; reset lại trạng thái nội bộ khi cần |

Nhờ dùng policy huấn luyện sẵn bằng học tăng cường (RL), tầng dẫn đường phía trên chỉ cần gửi lệnh vận tốc `(vx, vy, wz)`, còn toàn bộ việc giữ thăng bằng và nhịp đặt chân do mạng xử lý.

### 2.4 Đón khách tại cửa phòng họp ([controllers/arrival_greeting.py](controllers/arrival_greeting.py))

| Hàm | Vai trò |
|---|---|
| `observe_navigation()` | Chỉ tự động kích hoạt khi robot dừng ở **ngoài cửa** các phòng họp 1–5 (không chạy khi đi vào bên trong phòng) |
| `plan_spot(zone_id)` | Tính chỗ đứng gọn sang mép cửa phải cách 0.5 m; nếu vướng tường, người hay cửa kế bên thì giảm dần xuống 0.4, 0.3, 0.2 m rồi thử đổi sang mép trái, cùng lắm mới chào tại chỗ |
| `start(room_name, zone_id)` | Bắt đầu chuỗi động tác: bước ngang mép cửa → xoay ngang → ổn định thân → cúi chào |
| `step(dt)` | Máy trạng thái chào; bước ngang điều khiển vòng kín và tự dừng chờ nếu có người chen vào |
| `update_policy_mask(…)` / `apply_upper_body_targets(…)` | Ghép động tác mở tay mời và cúi khoảng 14° vào policy RL để robot cúi lịch sự mà vẫn giữ vững thăng bằng |
| `bow_greet(message)` | Cho phép cúi chào tại chỗ bất kỳ lúc nào qua lệnh `bow_greet` |
| `mirrored_targets(targets)` | Đảo động tác sang tay trái khi robot phải đứng ở mép cửa bên trái |

---

## 3. Bản đồ ngữ nghĩa (Semantic Map)

### 3.1 Cách thiết kế

Thay vì phải nhập tọa độ thủ công, người dùng chỉ cần gọi tên địa điểm (ví dụ "Phòng họp 3"), hệ thống sẽ tự quy đổi ra vị trí dừng, hướng quay mặt và xác định có cần cúi chào hay không.

Dữ liệu bản đồ được tách thành hai file cấu hình:

| File | Nội dung |
|---|---|
| [configs/semantic_zones.json](configs/semantic_zones.json) | Khai báo các vùng hình chữ nhật gồm hành lang, 9 phòng/khu vực và 2 điểm mốc (thang máy, sảnh), kèm thiết lập `default_placement`, `greet_on_arrival` (bật cho Phòng họp 1–5) và cấu hình làn đi bên phải |
| [configs/semantic_locations.json](configs/semantic_locations.json) | Danh sách 12 địa điểm cùng các cách gọi đồng nghĩa tiếng Việt ("phòng họp 3", "p3", "3"…) |

Vị trí các cửa phòng không cần khai báo thủ công: hệ thống tự quét dọc đường biên giữa từng phòng và hành lang trên bản đồ sàn trống để tìm ra các khe hở đủ rộng cho robot đi qua. Nếu bố cục cửa thay đổi, chỉ cần quét lại bản đồ mà không phải sửa tay tọa độ cửa.

### 3.2 Các hàm xử lý ([navigation/semantic_zones.py](navigation/semantic_zones.py))

| Hàm | Vai trò |
|---|---|
| `SemanticZoneMap._detect_all_doorways()` | Lấy mẫu mỗi 4 cm dọc ranh giới phòng/hành lang và gom các đoạn trống đủ lọt bán kính an toàn 0.38 m thành cửa phòng |
| `locate(xy)` | Xác định tọa độ `xy` đang nằm ở vùng nào (ví dụ "Phòng họp 3", "Hành lang (trước cửa Phòng họp 3)", "Hành lang"…), ưu tiên nhãn phòng hơn hành lang |
| `resolve_goal(zone_id, placement, robot_xy)` | Tính tọa độ đích theo ngữ cảnh: đứng ngoài cửa thì lùi ra hành lang 0.85 m và quay mặt vào cửa; vào trong phòng thì chọn chỗ thoáng cách cửa ~1.8 m; ra hành lang thì chọn điểm an toàn gần nhất |
| `_pick_door(zone_id, robot_xy)` | Chọn cửa gần robot nhất đối với các phòng có nhiều lối ra vào |
| `_pick_inside_spot(zone, door)` | Chấm điểm các điểm trống trong phòng để chọn vị trí rộng rãi, gần vùng đệm cửa và tránh bị kẹt góc |
| `_resolve_corridor_exit(robot_xy)` | Xử lý lệnh "ra hành lang": nếu đang ở trong phòng thì dẫn ra ngay ngoài cửa phòng đó |
| `Locations.resolve(name)` ([navigation/semantic_locations.py](navigation/semantic_locations.py)) | Chuẩn hóa tên gọi hoặc tên viết tắt (có dấu lẫn không dấu) về đúng mã địa điểm |

### 3.3 Kết quả kiểm chứng độ chính xác

Các chỉ số dưới đây được đối chiếu trực tiếp với mặt bằng gốc và chạy thử trên MuJoCo (xem thêm [overview/KIEM_CHUNG_SEMANTIC_ZONES.md](overview/KIEM_CHUNG_SEMANTIC_ZONES.md)):

| Hạng mục | Kết quả đo |
|---|---|
| Cửa tự dò so với cửa thực tế | Đúng 10/10 cửa, không phát hiện nhầm, sai số tâm **0–1 cm** |
| Khung vùng so với tường | 56/56 cạnh đạt yêu cầu (49 cạnh khớp 0 cm, lệch lớn nhất 3.5 cm) |
| Ranh giới phòng / hành lang | Đổi nhãn chính xác tại vạch cửa (sai lệch ≤ 0.5 cm) |
| Điểm đích tự sinh | 21/21 điểm đảm bảo khoảng trống, đúng vùng, đúng tâm cửa và hướng quay |
| Sai số dừng thực tế (16 chuyến) | Trung bình **7.5 cm**, lớn nhất **10.9 cm** (dưới ngưỡng 16 cm); góc lệch ≤ 3°; nhận diện đúng vùng 16/16 |
| Vị trí đứng chào ngoài cửa | 5/5 phòng đạt; riêng Phòng họp 5 do hành lang hẹp nên thân robot hơi che khoảng 20 cm mép cửa |

### 3.4 Đánh giá mức độ tin cậy

- Dữ liệu đối chiếu lấy trực tiếp từ mặt bằng gốc, độc lập với file cấu hình vùng.
- Có sẵn bộ kiểm thử tự động `python -m unittest tests.test_semantic_zone_accuracy` chạy trong vài giây sau mỗi lần cập nhật bản đồ; lần kiểm tra đầu tiên đã giúp phát hiện và sửa lỗi vùng hành lang bị lấn vào khu WC.
- Hạn chế khai báo thủ công tối đa: cửa phòng tự dò hoàn toàn, còn khung hình chữ nhật chỉ cần bám sát tường và được kiểm tra tự động.
- Giới hạn hiện tại: khoảng 16% diện tích sàn (WC, phòng phụ) chưa được gán tên vùng nên robot sẽ báo "Khu vực khác" khi đứng tại đó.

---

## 4. Định vị hiện tại và lập đường đi

### 4.1 Xác định vị trí robot

| Thông số | Cách lấy trong mô phỏng MuJoCo |
|---|---|
| Vị trí & hướng `(x, y, yaw)` | Đọc trực tiếp từ trạng thái vật lý MuJoCo (`MujocoArticulation.get_world_poses` → `qpos`), sai số 0 |
| Vận tốc thân & góc khớp | Lấy từ MuJoCo (`read_feedback`) |
| Vị trí theo ngữ nghĩa | Xác định qua `SemanticZoneMap.locate()` và `AgentSession.nearest_location()` |

| Hàm | Vai trò |
|---|---|
| `read_feedback()` | Đọc đầy đủ một khung trạng thái gồm vị trí, góc quay quaternion, vận tốc thân và trạng thái 29 khớp |
| `pose(state)` ([navigation/local_planner.py](navigation/local_planner.py)) | Chuyển quaternion sang `(x, y, yaw)` cho tầng dẫn đường |
| `perception_summary()` | Tổng hợp vị trí, vùng hiện tại và vật cản xung quanh cho hàm `describe_surroundings` |

### 4.2 Bản đồ sàn trống cho lập đường

| Hàm | Vai trò |
|---|---|
| `FreeSpace.from_mujoco(model, data, …)` ([navigation/free_space.py](navigation/free_space.py)) | Quét một lần toàn bộ tường, vách kính, cửa và nội thất cố định thành lưới 4 cm (đóng vai trò bản đồ SLAM tĩnh). Người và robot không bị ghi vào bản đồ này |
| `FreeSpace.clearance(p)` / `clear(p, r)` / `clear_mask(…)` | Tính khoảng trống tới vật cản gần nhất tại một điểm và kiểm tra hình tròn bán kính `r` có đặt lọt hay không |
| `LaneMap.safe(p)` / `safe_static(p)` ([navigation/lane_map.py](navigation/lane_map.py)) | Kiểm tra điểm có đủ an toàn với bán kính 0.38 m (thân 0.28 m + độ lắc khi đi 0.04 m + sai số vị trí 0.02 m + biên dự phòng 0.04 m). Bản `safe` tính thêm cả người và vật cảm biến đang thấy |
| `OccupancyGrid.free / point_free / segment_free` ([navigation/occupancy_grid.py](navigation/occupancy_grid.py)) | Kiểm tra ô lưới, tọa độ điểm hoặc đoạn thẳng có thông thoáng không |

### 4.3 Lập đường đi

| Hàm | Vai trò |
|---|---|
| `plan_free_trip(grid, position, goal, goal_yaw, …)` ([navigation/free_trip.py](navigation/free_trip.py)) | Hàm lập đường chính từ vị trí bất kỳ tới đích: tìm đường trống, nắn theo làn phải hành lang, bo tròn góc cua và tách thành từng chặng |
| `FreeSpacePlanner.flood(start)` / `path(flood, goal)` | Tìm đường bằng Dijkstra trên lưới 10 cm (SciPy), tính khoảng cách từ điểm xuất phát ra toàn bộ bản đồ. Đường đi ưu tiên giữa lối, tăng chi phí ×1.3 ở ô sát tường và không cắt góc chéo |
| `FreeSpacePlanner.smooth(points)` | Rút gọn đường răng cưa thành các đoạn thẳng đã kiểm tra va chạm |
| `FreeSpacePlanner.escape_point(p)` / `attach(p)` | Tạo chặng thoát chậm (`ESCAPE`) ra chỗ thoáng nếu robot đang bị đứng sát tường |
| `inflate(lane_map, extra)` | Cộng thêm vùng đệm an toàn quanh người (+0.3 m) hoặc đồ vật trước khi lập đường |
| `CorridorLanes.apply(points, check)` ([navigation/corridor_lanes.py](navigation/corridor_lanes.py)) | Điều chỉnh lộ trình đi theo làn bên phải hành lang (cách tường phải tối thiểu 10 cm, mở rộng khi chạy nhanh), vào/ra làn vuông góc; nếu làn bị chắn thì quay về đường bình thường |
| `CorridorLanes.profile(…)` / `for_speed(speed)` | Tính tọa độ làn phải dọc hành lang theo bản đồ quét và tự tăng khoảng cách tường theo tốc độ |
| `round_corners(points, meta, check, cfg)` | Bo góc vuông thành cung tròn bán kính 0.3–0.6 m (có kiểm tra va chạm) để robot rẽ liên tục không cần dừng hẳn |
| `DirectedRouteGraph.plan_path_to_target(…)` ([navigation/route_graph.py](navigation/route_graph.py)) | Dùng cho chế độ tuyến cố định: chạy Dijkstra trên đồ thị các chặng tuần tra và tìm điểm nhập tuyến ngắn nhất nếu robot đang đứng ngoài tuyến |
| `RouteManager.edge / validate` ([navigation/route_manager.py](navigation/route_manager.py)) | Tạo và kiểm tra hợp lệ từng chặng của tuyến tuần tra |
| `replan_free(state)` / `adopt_plan(state, plan)` | Lập lại đường khi bản đồ vật cản thay đổi và chuyển tiếp mượt sang lộ trình mới |
| `recover_edge_contact(state, position)` | Tự động lập lại đường kèm chặng thoát chậm khi robot bị trôi sát tường |

---

## 5. Nhận diện vật thể (YOLO) và tránh vật cản động

### 5.1 Cảm biến mô phỏng ([perception/sim_sensors.py](perception/sim_sensors.py))

| Hàm | Vai trò |
|---|---|
| `SimLidar.scan()` | Giả lập Lidar 360° Livox MID-360 gắn trên đầu: 12 vòng tia (−45° đến +4°), bước góc 1°, tầm đo 0.1–40 m, nhiễu 1 cm, tần số 5 Hz, trả về đám mây điểm 3D |
| `SimRgbdCamera.capture()` | Giả lập camera RGB-D RealSense D435i (424×240) xuất ảnh màu, ảnh độ sâu và ảnh phân vùng |
| `SimRgbdCamera.detect(rgb, depth, seg, pose)` | Phát hiện người/thùng hàng và dùng độ sâu tính tọa độ 3D. Chế độ `segmentation` đóng vai trò bộ nhận diện lý tưởng trong mô phỏng (cùng góc nhìn và bị che khuất như camera thật) |
| `depth_points(…)` | Chiếu ngược ảnh độ sâu thành đám mây điểm 3D kèm nhãn lớp |

### 5.2 Mô hình YOLO ([perception/yolo_detector.py](perception/yolo_detector.py))

Hệ thống sử dụng YOLO11n tinh chỉnh cho 4 lớp **person, chair, table, box** (`best_640.onnx`), kích thước ảnh đầu vào 640×640, ngưỡng tin cậy 0.35, IoU 0.45, chạy 10 Hz trên GPU CUDA và tự chuyển về CPU nếu máy không có card rời.

| Hàm | Vai trò |
|---|---|
| `YoloOnnx.preprocess(rgb)` | Resize ảnh giữ đúng tỷ lệ về 640×640, đệm viền xám và chuẩn hóa giá trị về `[0, 1]` |
| `YoloOnnx.detect(rgb)` | Chạy suy luận mạng, trả về danh sách `(lớp, độ tin cậy, bounding box)` kèm thời gian xử lý |
| `YoloOnnx.postprocess(…)` / `nms(…)` | Quy đổi khung bao về kích thước ảnh gốc và lọc bỏ khung chồng lặp bằng Non-Max Suppression |
| `YoloWorker.submit / latest` | Chạy YOLO trên luồng riêng và chỉ giữ khung ảnh mới nhất để không làm nghẽn vòng điều khiển chính |
| `annotate(rgb, detections)` | Vẽ khung bao, nhãn lớp và độ tin cậy lên ảnh phục vụ hiển thị |

### 5.3 Từ kết quả nhận diện đến bản đồ vật cản

| Hàm | Vai trò |
|---|---|
| `ObstacleTracker.clusters(points)` ([perception/obstacle_tracker.py](perception/obstacle_tracker.py)) | Gom các điểm Lidar không thuộc tường/nội thất tĩnh thành từng cụm vật cản theo lưới 10 cm |
| `ObstacleTracker.update(now, lidar_points, detections, robot_xy)` | Ghép cụm Lidar với nhãn từ camera (người hay thùng), theo dõi liên tục để tính vận tốc; vật di chuyển > 0.25 m/s được gắn cờ là vật cản động |
| `LocalCostmap.update / _build / latest` ([perception/local_costmap.py](perception/local_costmap.py)) | Bản đồ vật cản cục bộ 10×10 m (ô 10 cm) luôn bám quanh robot; lưu dấu vết người trong 2 s và đồ vật trong 3 s rồi tự xóa |
| `ObstacleLocalizer.process(frame, detections)` ([perception/obstacle_localizer.py](perception/obstacle_localizer.py)) | Tách nền trong khung YOLO kết hợp ảnh RGB-D để lấy khoảng cách gần nhất, vị trí và kích thước 3D của vật thể |

### 5.4 Cơ chế tránh vật cản động (3 tầng từ xa đến gần)

| Tầng xử lý | Hàm | Vai trò |
|---|---|---|
| 1. Hành vi (tầm xa, nhìn trước 4.5 m) | `behavior_step(state, position, velocity)` | Đánh giá người/vật phía trước để quyết định vòng tránh, đứng nhường hay dừng chờ |
| | `try_detour(state, position, path)` | Tìm đường vòng mới tránh vật cản; chỉ chấp nhận nếu dài thêm ≤ 8 m và ≤ 1.8 lần đường cũ, giữ khoảng cách tối thiểu 0.75 m với người và 0.2 m với đồ vật |
| | `yield_to_person(position, velocity)` | Khi không còn lối vòng: dừng cách người ~1.5 m (thùng hàng ~1.2 m) và xin nhường đường; kiểm tra lại mỗi 1 s và báo `PATH_BLOCKED` nếu chờ quá 180 s |
| | `rejoin_lane_after_detour(state, p)` | Lập lại đường để đưa robot quay về làn phải sau khi vượt qua vật cản |
| 2. Né phản xạ (tầm gần, kiểu DWA) | `LocalAvoidance.choose(pose, nominal, target, clear, stop_distance)` ([navigation/local_avoidance.py](navigation/local_avoidance.py)) | Dự đoán quỹ đạo trong 2 s tới cho lệnh vận tốc hiện tại; nếu có nguy cơ va chạm sẽ thử giảm tốc (60%, 30%), đi chậm 0.15 m/s hoặc lách ngang, không khả thi thì đứng nhường (`YIELD`) |
| | `rollout(pose, cmd, stop_distance)` / `candidates(nominal)` | Tính quỹ đạo dự báo cho từng lệnh và sinh tập phương án vận tốc thay thế |
| | `evade(pose, clear, stop_distance)` | Khi người đi thẳng về phía robot đang đứng: bước né sang bên hoặc lùi về phía thoáng nhất (tối đa 4 s) |
| | `avoidance_clearance()` / `apply_avoidance(…)` | Đánh giá khoảng trống tại vị trí `p`, thời điểm `t` (gộp bản đồ tĩnh, costmap và vị trí dự đoán của người) để điều chỉnh lệnh bám đường |
| 3. Lớp an toàn cuối | `SafetySupervisor.check(…)` | Rà soát lần cuối mọi lệnh vận tốc trên suốt quãng phanh; buộc dừng nếu vẫn còn rủi ro chạm (cộng thêm biên an toàn 0.3 m đối với người) |

### 5.5 Tổng hợp độ chính xác và thông số kiểm chứng

Ký hiệu nguồn dữ liệu trong bảng:
- **[Đo]:** kết quả chạy thực tế trên mô phỏng MuJoCo.
- **[Cấu hình]:** tham số thiết kế trong các file config.

| Hạng mục | Độ chính xác / Chỉ số | Nguồn |
|---|---|---|
| Vị trí robot trong mô phỏng | 0 cm (lấy trực tiếp từ vật lý MuJoCo) | [Đo] |
| Độ chính xác dừng tại đích | Trung bình 7.5 cm, tối đa 10.9 cm, lệch góc ≤ 3° (qua 16 chuyến) | [Đo] |
| Vị trí vật cản từ Lidar | Khoảng ±10 cm (nhiễu 1 cm, ô gom cụm 10 cm, làm tròn 5 cm; khoảng cách giữa các tia ở tầm 4 m là ~7 cm, ở 8 m là ~14 cm) | [Cấu hình] |
| Nhận diện trong mô phỏng (`segmentation`) | Đạt 100% với vật nằm trong tầm nhìn 8 m và diện tích ≥ 40 pixel | [Cấu hình] |
| YOLO với mô hình người trong MuJoCo | Không nhận diện được hình người dạng khối đơn giản nên bản mô phỏng dùng chế độ `segmentation` | [Đo] |
| Độ trễ phản ứng | Chu kỳ cập nhật 5 Hz (0.2 s) + thời gian phản ứng 0.45 s ≈ 0.65 s (người đi 1.2 m/s di chuyển được ~0.8 m). Được bù bằng dự đoán trước 0.8 s, biên người +0.3 m và khoảng dừng 1.5 m | [Cấu hình] |
| Khoảng cách thân robot tới tường | Luôn ≥ 10 cm trong suốt 16 chuyến kiểm chứng, không xảy ra va chạm | [Đo] |
| Khoảng cách khi đi vòng qua người | Cấu hình tối thiểu ≥ 0.75 m; ở chuyến ghi hình thực tế, robot phát hiện sớm từ xa nên giữ khoảng cách tâm tối thiểu 4.1 m | [Cấu hình] + [Đo] |

---

## 6. Các repository sử dụng và tham khảo

### 6.1 Thành phần sử dụng trực tiếp trong dự án
*(Thông tin phiên bản đối chiếu từ `provenance.json` và `download_manifest.json`)*

| Repository | Vai trò trong dự án |
|---|---|
| [unitreerobotics/unitree_rl_mjlab](https://github.com/unitreerobotics/unitree_rl_mjlab) (commit `1425b15f`) | Policy đi bộ RL chính đang dùng (`deploy/robots/g1/config/policy/velocity/v0/exported/policy.onnx`), lưu tại `checkpoints/unitree_g1_mjlab_velocity_v0/` |
| [unitreerobotics/unitree_rl_lab](https://github.com/unitreerobotics/unitree_rl_lab) (commit `4960b847`) | Policy đi bộ bản cũ dùng ở giai đoạn Isaac Sim, lưu tại `checkpoints/unitree_g1_velocity_v0/` |
| [unitreerobotics/unitree_ros](https://github.com/unitreerobotics/unitree_ros) | Nguồn mô hình robot G1 (URDF và mesh) |
| [huggingface.co/datasets/unitreerobotics/unitree_model](https://huggingface.co/datasets/unitreerobotics/unitree_model) | Mô hình G1 29 khớp định dạng USD |
| [huggingface.co/nvidia/GEAR-SONIC](https://huggingface.co/nvidia/GEAR-SONIC) | Bộ điều khiển toàn thân SONIC đã tải về `checkpoints/sonic/` (chưa kích hoạt) |

### 6.2 Thư viện và nền tảng phụ trợ

| Repository | Vai trò |
|---|---|
| [google-deepmind/mujoco](https://github.com/google-deepmind/mujoco) | Bộ mô phỏng vật lý |
| [mujocolab/mjlab](https://github.com/mujocolab/mjlab) | Framework huấn luyện RL trên MuJoCo mà `unitree_rl_mjlab` sử dụng |
| [microsoft/onnxruntime](https://github.com/microsoft/onnxruntime) | Runtime chạy policy đi bộ và mô hình YOLO |
| [ultralytics/ultralytics](https://github.com/ultralytics/ultralytics) | Huấn luyện và xuất mô hình YOLO11 sang ONNX |
| [ollama/ollama](https://github.com/ollama/ollama) | Triển khai LLM chạy cục bộ |
| [QwenLM/Qwen2.5](https://github.com/QwenLM/Qwen2.5) | Model Qwen 2.5 7B chạy qua Ollama |
| [Gemini API (OpenAI-compatible)](https://ai.google.dev/gemini-api/docs/openai) | Dịch vụ Gemini 3 Flash trên cloud |
| [scipy/scipy](https://github.com/scipy/scipy) | Tìm đường Dijkstra (`csgraph`) và biến đổi khoảng cách trên lưới bản đồ |

### 6.3 Nguồn tham khảo cho tách phòng tự động (Semantic Map)
*(Các hướng nghiên cứu cùng bài toán với mục 3, hiện chưa tích hợp vào code)*

| Repository | Nội dung | Khả năng áp dụng |
|---|---|---|
| [ipa320/ipa_coverage_planning](https://github.com/ipa320/ipa_coverage_planning) (`ipa_room_segmentation`, Fraunhofer IPA) | Tự động chia phòng từ bản đồ lưới 2D bằng Voronoi, morphological, distance… kèm bộ 20 bản đồ tòa nhà | Sát nhất với `SemanticZoneMap`; có thể chạy trên cùng mặt bằng văn phòng để đối chiếu độc lập với `semantic_zones.json` |
| [goldleaf3i/declutter-reconstruct](https://github.com/goldleaf3i/declutter-reconstruct) (ROSE², [arXiv 2203.03519](https://arxiv.org/abs/2203.03519)) | Tái tạo cấu trúc tường và phân tách phòng trên bản đồ lưới nhiều nhiễu, có nội thất | Phù hợp khi chuyển từ mặt bằng mô phỏng sang bản đồ quét bằng Lidar thật |
| [MIT-SPARK/Hydra](https://github.com/MIT-SPARK/Hydra) (RSS 2022) | Dựng scene graph 3D thời gian thực theo các lớp vật thể → vị trí → phòng → tòa nhà | Hướng mở rộng lên 3D tự động cho mô hình vùng + cửa + đồ thị tuyến hiện tại |

---

*Tài liệu liên quan:*
- [overview/TONG_KET_DU_AN.md](overview/TONG_KET_DU_AN.md): tổng kết các tính năng đã tích hợp kèm hình ảnh chạy thực tế.
- [overview/KIEM_CHUNG_SEMANTIC_ZONES.md](overview/KIEM_CHUNG_SEMANTIC_ZONES.md): báo cáo kiểm chứng chi tiết bản đồ semantic.
