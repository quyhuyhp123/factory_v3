# G1 tại văn phòng v10

Mở `run_sim.bat` để điều khiển G1 bằng giao diện gốc của unitree_g1. Cấu hình mặc định nạp map văn phòng và policy MJLab. G1 xuất hiện cạnh thang máy tại (17,4 m; 8,2 m). Nhấp vào cửa sổ Isaac Sim để nhận bàn phím.

W/S tiến/lùi, A/D xoay, Q/E bước ngang, X dừng, F hoặc Space đổi camera, R yêu cầu reset. Các phần bên dưới là tài liệu dự án nguồn. Đường tuần tra đã đổi tọa độ sang hành lang văn phòng; tốc độ tự động tạm giới hạn 0,22 m/s vì bài đo 0,30 m/s thuộc bản đồ xưởng cũ.

## Chạy trên máy server

Windows (khi Isaac Sim không nằm ở `C:\isaacsim`, chỉ đường dẫn):

```powershell
.\run_sim.bat -Factory v2 -AgentBridge -IsaacRoot 'D:\isaacsim'
# hoặc đặt một lần: setx ISAAC_SIM_ROOT D:\isaacsim
```

Linux (mặc định `~/isaacsim`; cờ giống `scripts/run_factory_g1.py`):

```bash
export ISAAC_SIM_ROOT=~/isaacsim
bash run_sim.sh --factory v2 --agent-bridge             # có cửa sổ
bash run_sim.sh --factory v2 --agent-bridge --headless  # server không màn hình
```

Bridge chỉ nghe trên loopback. Chat UI trên máy Windows nối tới server qua SSH tunnel;
cổng phía Windows có thể khác cổng trên server (đặt ROBOT_BRIDGE_URL cho khớp):

```powershell
ssh -N -L 8765:127.0.0.1:8765 user@server
.\run_chat_ui.bat
```

Có 5 tuyến tuần tra `room_1` … `room_5` từ thang máy (ENTRY) tới cửa phòng họp 1–5, và 5 tuyến
về `return_1` … `return_5` (cửa phòng → NORTH → RIGHT_LANE → LOBBY → ENTRY) trong mục
`return_routes` của `configs/patrol_routes.json`. Tuần tra chỉ bắt đầu khi robot đứng ở ENTRY.
Để về thang máy: nút **⟲ Về thang máy** trên Chat UI, chat "về thang máy" / "dẫn khách về thang máy",
hoặc nút **RETURN TO ELEVATOR** trên panel Isaac Sim. Robot dừng ở ENTRY với hướng như sau reset,
nên tuần tra tiếp được ngay. Kiểm tra hình học cả 10 tuyến với vật cản thật của cảnh (kết quả ở
`logs/office_routes_verified.json`): `.\run_sim.bat -Factory v2 -VerifyOffice -Headless -Duration 5`
hoặc `bash run_sim.sh --factory v2 --verify-office --headless --duration 5`;
kiểm tra offline chỉ theo hành lang: `python scripts/check_route_geometry.py`.

Thử robot gặp người cản đường: bấm **+ PERSON ON PATH** / **REMOVE PEOPLE** trên panel G1 PATROL NAVIGATION,
hoặc **👤 Thêm người cản đường** / **✕ Bỏ người cản đường** trên Chat UI. Người mặc đồng phục công ty
(cấu hình `configs/blocker_humans.json`, xem `docs/blocker_humans_preview.png`) đứng ngẫu nhiên trên đường robot
sắp đi; robot dừng chờ và tự đi tiếp khi bỏ người (chờ quá 60 s thì FAULT).

Ảnh minh họa 5 tình huống người cản robot (góc sau robot, camera đầu G1, nhìn từ trên):
`output/blocker_snapshots/` (bảng tổng hợp `contact_sheet.png`); sơ đồ bố trí `docs/blocker_scenarios_top.png`.

Kiểm thử không cần Isaac Sim (cần `numpy`, `scipy`, `requests`): `python -m unittest discover -s tests`.

# G1_factory_keyboard

## Factory V2 — nhà xưởng Blender mới

```powershell
cd <thư mục dự án>
.\run_sim.bat -Factory v2 -Controller locomotion
```

Mặc định launcher chọn V2. G1 xuất hiện tại cửa tây nam, marker
`(-8.85, -13.75, 0)` m, hướng +X vào xưởng; base đứng khoảng Z=0.785 m theo FK
của policy hiện có. Một factory, một G1, viewport chính và cửa sổ
**G1 Head Camera | LIVE** góc trên phải (320×180). Mái ẩn hiển thị để xem bên trong,
collider mái vẫn có. Camera đầu chỉ xem trực tiếp, không đưa vào policy hay AI.

Theo lựa chọn đã xác nhận: **Space chỉ khóa camera Follow, X dừng, R reset** ở cả V1/V2.
V2 còn cho phép F khóa camera. Space không ngắt di chuyển hoặc AUTO. WASD/arrow/Q/E không đổi.
Camera Free, Follow, Overview và Top View có trên panel.

V2 dùng `configs/navigation_map_v2.json` và Multi-Route trong `configs/patrol_routes.json`.
Trong **ROUTE SELECTION**, chọn Route 1 (giữa), Route 2 (phải), hoặc Alternate;
Apply khi STOP/đứng chậm, PREVIEW/VALIDATE rồi START. Mỗi tuyến có checkpoint bắt buộc,
không tìm đường tắt qua nhánh khác. Mặc định mới: delay 5 s, interval 120 s,
Repeat off, Max Cycles=1; bật Repeat và >=2 cycles để kiểm tra Alternate.
Cấu hình route lưu riêng `configs/patrol_route_user.json`. Không load A/B V1 vào V2.
Tốc độ tuần tra V2 mặc định và giới hạn đã kiểm thử là **0.30 m/s** (11/11/2026).
Trong **Schedule / limits**, chọn nhanh **0.22 / 0.25 / 0.30 m/s**, rồi Apply khi STOP
hoặc trước START. Robot giảm về tối đa 0.22 m/s trong 1.2 m trước góc/đích,
và tiếp tục giảm tốc để dừng/quay. Các mức cao hơn chưa đạt kiểm thử toàn xưởng;
giới hạn 1 m/s của policy chỉ đạt bài đi thẳng ngắn trên sàn trống.
Xem [báo cáo thử tốc độ](docs/navigation/speed_test_report.md).

**Cấu hình tốc độ (bản văn phòng / MuJoCo hiện tại):**

| Thông số | File | Giá trị |
|---|---|---|
| Trần tốc độ đi thẳng đã kiểm chứng + mặc định | `configs/navigation_speed_v2.json` (`maximum_verified_m_s`, `default_m_s`) | 0.22 m/s; nâng mức *đã kiểm chứng* cần file `evidence` audit đạt (`scripts/audit_factory_speed.py`) |
| Trần người vận hành được chọn | `configs/navigation_speed_v2.json` (`operator_max_m_s`) | 1.0 m/s (giới hạn policy). Trên 0.22 m/s = **chưa kiểm chứng**, panel cảnh báo đỏ; cung rẽ ≤ 0.45 m/s, góc gắt 0.3 m/s, đoạn cuối 0.10 m/s |
| Tốc độ / tốc độ quay / dung sai từng route | `configs/patrol_routes.json` (`speed_limit_m_s`, `turn_speed_limit_rad_s`, `waypoint_tolerance_m`) | 0.22 m/s, 0.5 rad/s, 0.13 m |
| Bộ điều khiển cục bộ | `configs/navigation.json` → `local` (`max_yaw_rate`, `turn_blend_m`, `min_turn_yaw_rate`, …) | 0.5 rad/s (tuyến cố định); xoay dần trong 0.6 m cuối trước góc; tối thiểu 0.15 rad/s khi còn lệch hướng |
| Rẽ trên chuyến đi tự do | `configs/navigation.json` → `turning` | Góc được bo thành cung R 0.6 m (kiểm tra va chạm), đi liên tục ≤ 0.45 m/s; tốc độ xoay 0.9 rad/s; phanh trước góc theo v² = v_góc² + 2·0.35·d |
| Đi bên phải hành lang | `configs/semantic_zones.json` → `corridor_lanes` | Đi thẳng sát tường bên tay phải theo chiều đi; khe thân–tường 10 cm (≤ 0.35 m/s), tăng theo tốc độ tới ~25 cm ở 1.0 m/s; vào/ra làn vuông góc (đoạn ngắn = bước ngang) |
| Footprint robot | `configs/navigation_map_v2.json` → `footprint` | Thân 0.28 m (đo trên model G1: 0.28 đứng / 0.295 m khi đi) + lắc 0.04 + sai số vị trí 0.02 + biên 0.04 = 0.38 m |
| Đổi tốc độ khi đang chạy | Panel MuJoCo: khung **Tốc độ di chuyển tự động** (thanh trượt + nút 0.22/0.40/0.60/0.80/1.00, bấm Áp dụng); Agent/Chat UI lệnh `set_speed` | 0.12 – 1.0 m/s |
| Giới hạn lệnh của policy RL | `checkpoints/unitree_g1_mjlab_velocity_v0/deploy.yaml` | vx −0.5…1.0, vy ±0.5, yaw ±1.0 |
| Khoảng dừng xin nhường đường | `configs/navigation.json` → `safety.human_yield_distance_m` | 1.5 m (tâm robot → người, đã cộng quãng phanh) |

Người đứng trên hành lang không làm lệnh bị từ chối: route được lập trên bản đồ không có người
(chỉ né người khi hành lang còn đủ chỗ). Robot đi tới, dừng trước người ~1.5 m, phát sự kiện
`HUMAN_BLOCKING` ("Xin anh/chị nhường đường…") và tự đi tiếp khi đường trống (chờ quá 60 s → `PATH_BLOCKED`).

**Tự hành hoàn toàn: lập đường tự do + lidar/camera + hành vi (mặc định, `configs/navigation.json` → `"planning_mode": "free"`):**

| Tầng | Làm gì | Code |
|---|---|---|
| Bản đồ tĩnh | "Quét" tường, kính, cửa, bàn ghế một lần khi khởi động (robot thật: bản đồ SLAM lidar). Không chứa người/thùng | `navigation/free_space.py` |
| Cảm biến | Lidar MID-360 giả lập 360° (`mj_multiRay`) + camera D435i giả lập (màu, độ sâu, nhận diện) | `perception/sim_sensors.py` |
| Costmap | Điểm lidar + điểm ảnh độ sâu đổ vào **một costmap cuộn 10×10 m** (sàn thấy = trống, điểm vật cản = chiếm, tường từ bản đồ quét, nhãn YOLO theo ô) | `perception/local_costmap.py` |
| Nhận biết | Ô chiếm của costmap → cụm → theo dõi theo thời gian (nhãn người/thùng từ camera, vận tốc trên cửa sổ 1 s) | `perception/obstacle_tracker.py` |
| Lập đường | Từ vị trí hiện tại tới đích (tên địa điểm hoặc toạ độ), đường ngắn nhất trên sàn trống, ưu tiên giữa lối, chừa rộng quanh người | `navigation/free_trip.py` |
| Né tại chỗ | Mỗi chu kỳ: lệnh bám đường thử trên quỹ đạo 2 s + quãng phanh với bản đồ, costmap và **vị trí dự đoán của người đang đi**; không an toàn → thử chậm lại / lệch trái-phải; không còn → đứng nhường ("Mời anh/chị đi trước ạ"). Người đi thẳng vào robot → bước tránh/lùi (tối đa 4 s) | `navigation/local_avoidance.py` (theo `docs/perception/dynamic_avoidance.md`) |
| Hành vi | Đi ngang người → chào, xin đứng yên, đi vòng. Bị chắn hết lối → dừng ~1.5 m (người) / ~1.2 m (vật) xin nhường hoặc nhờ dời. Thông đường → cảm ơn, đi tiếp. Chờ quá 180 s → dừng (không FAULT) báo `PATH_BLOCKED` | `MultiRouteController.behavior_step` |
| Agent | Hiểu lệnh, chọn đích (`navigate_to_location`, `navigate_to_point`), trả lời "đang ở đâu/thấy gì" (`describe_surroundings`) | `agent/tools.py`, `agent/llm_agent.py` |

- Thứ tự quyết định mỗi chu kỳ: Safety (dừng khẩn) → né người đang lao tới → hành vi (vòng/xin nhường/nhờ dời, tính lại cả đường) → bám đường → né tại chỗ → Safety kiểm tra lệnh cuối.
  Safety không cho robot **tiến lại gần** người trong vùng phanh + 0.3 m, nhưng cho phép đi ra xa/đi tránh.
  Người/vật đi vào vùng an toàn của robot → dừng chờ (không khóa FAULT); FAULT chỉ khi robot ra khỏi vùng đi được của bản đồ tĩnh.
- Nguồn vật cản cho dẫn đường: `configs/perception.json` → `"navigation_source": "perception"` (lidar + camera).
  `"ground_truth"` = đọc thẳng vị trí trong sim (chỉ để so sánh). Vị trí thật vẫn được ghi kèm để chấm độ chính xác.
- Trong sim, bộ nhận diện mặc định là `"detector": "segmentation"` (ảnh phân vùng của chính camera = YOLO lý tưởng:
  cùng góc nhìn, bị che khuất như thật). Người mô phỏng bằng khối đơn giản nên model YOLO đã train không nhận ra;
  trên robot thật đặt `"detector": "yolo"`.
- Câu robot nói (chào, xin nhường, nhờ dời thùng, cảm ơn) là sự kiện `HUMAN_PASSING`, `HUMAN_BLOCKING`,
  `OBJECT_BLOCKING`, `THANKS_*`, `PATH_BLOCKED` trên Chat UI và dòng trạng thái panel (`agent/event_watcher.py` → `MESSAGES`).
- Thử nghiệm: nút "Thêm/Bỏ người cản đường", "Thêm/Bỏ thùng hàng" trên panel và Chat UI.
- Robot đứng sát tường (thân không chạm, vùng an toàn 0.38 m đã chạm): tự đi đoạn `ESCAPE` chậm ra chỗ thoáng.
- Hành lang: đi thẳng theo làn bên phải (như luật giao thông), không đi chéo; gặp người/vật trên làn thì đi vòng hoặc xin nhường như trước, đi qua rồi tự quay lại làn phải (`navigation/corridor_lanes.py`).
- Tới cửa phòng họp: robot bước ngang ra mép cửa bên phải + 50 cm (tính từ cửa dò được trên bản đồ, có kiểm tra tường/người/cửa phòng khác; không được thì sang mép trái, tay chào đổi bên; không có chỗ thì chào tại chỗ), xoay ngang rồi cúi chào (`controllers/arrival_greeting.py`). Ra lệnh mới trong lúc chào: robot dừng chào, đứng yên rồi thực hiện lệnh.
- Lái tay (MANUAL): giữ tốc độ đặt (tới 1.0 m/s) nhưng tự phanh trước tường / vật / người theo quãng phanh.
  Thân robot cách tường dưới 10 cm thì từ chối: lái tay ra trước. Đang đi mà vùng an toàn chạm mép → tự lùi ra, tính lại đường.
- Phòng có cửa hẹp hơn vùng an toàn 1.34 m của robot không vào/ra được (đúng theo safety).
- `"planning_mode": "routes"` quay lại cách cũ: các chặng bắt buộc trong `configs/patrol_routes.json`
  (`connector_routes` nối cửa 2 ↔ 5, `REJOIN` về hành lang). Chế độ tuần tra xoay vòng `alternate` vẫn đi theo tuyến.

Legacy A/B V2 còn được giữ qua `multi_route_enabled=false`; khi đó B vẫn UNSET.
Các ví dụ A/B gần `(0,-4)` trong tài liệu V1 phía dưới không áp dụng cho V2.

Rollback bằng `./run_sim.bat -Factory v1 -Controller locomotion`; chọn factory
chỉ có hiệu lực khi khởi động phiên mới. Không chuyển môi trường khi đang chạy.
Xem [báo cáo tích hợp V2](docs/factory_v2_integration_report.md).
Hướng dẫn [Multi-Route GUI](docs/navigation/multi_route_gui_manual.md),
[kiến trúc](docs/navigation/multi_route_architecture.md),
[kết quả kiểm thử từng tuyến](docs/navigation/multi_route_test_report.md).

## Automatic Patrol A/B — V1 / legacy

Chạy `./run_sim.bat -Factory v1 -Controller locomotion`, mở panel **G1 PATROL NAVIGATION**.
Mặc định vẫn MANUAL, A lấy từ robot, B chưa đặt. Nhập A/B, nhấn **Apply A/B + Validate Route**,
cấu hình lịch rồi **START PATROL**. Bộ điểm đã thử: A gần `(0,-4)`, B `(0,-2.5)`.
Mặc định chờ 5 giây, đến B chờ 10 giây, về A rồi nghỉ 5 giây trước lượt tiếp theo.
Bật Repeat và đặt Max Cycles = 10 để chạy mười vòng A→B→A. Max Speed mặc định 0.35 m/s,
cho phép 0.12–0.35 m/s; vẫn giảm tốc gần đích. Thời gian chờ dùng clock đã chọn;
simulation chậm sẽ kéo dài thời gian chờ ngoài đời. Khi đang chờ tại A có thể sửa
Interval/Speed rồi nhấn **Apply schedule / speed (while waiting)**.
SPACE chỉ khóa camera Follow, không dừng robot hoặc tuần tra. X dừng lệnh tay / tạm dừng AUTO; Resume phải chủ động trên UI.

Patrol dùng A* và footprint trong làn cho phép, phản hồi PhysX và Locomotion RL hiện tại.
Vật cản/người được đọc từ **SIM GROUND TRUTH**, chưa có AI perception. SONIC vẫn bị khóa.
Xem [hướng dẫn GUI](docs/navigation/gui_manual.md), [kiến trúc](docs/navigation/architecture.md),
[lịch tuần tra](docs/navigation/patrol_schedule.md), [kết quả kiểm thử](docs/navigation/navigation_test_report.md).
Các test dùng Python Isaac Sim: `scripts/test_patrol.py`, `test_patrol_obstacles.py`, `test_patrol_gui.py`.

## SONIC integration status (2026-11-08)

**PARTIALLY IMPLEMENTED. SONIC does not yet control G1 in PhysX.**
Default `run_sim.bat` continues using the verified Locomotion RL backend.
`run_sim.bat -Controller locomotion` selects it explicitly.
`run_sim.bat -Controller sonic` currently rejects before simulation startup with
`CONTROLLER_UNAVAILABLE`; model sessions and offline idle planner inference are
verified, but full observation/reference and actuator parity are unresolved.
The G1 CONTROLLER MANAGER panel reports this limitation and blocks hot switching.

See [run instructions](docs/sonic_integration/run_instructions.md),
[compatibility](docs/sonic_integration/compatibility_report.md),
[baseline evidence](docs/sonic_integration/baseline_report.md), and
[test report](docs/sonic_integration/test_report.md).
Large SONIC weights stay local and are reproducibly downloaded with
`scripts/download_sonic.py`; existing locomotion weights and factory assets are preserved.

Giao diện G1 Keyboard Control/Head Camera là **Isaac Sim**. Blender dùng để sửa mô hình tại blender/factory.blend, sau đó xuất USD để Isaac chạy mô phỏng. Hướng dẫn hai ứng dụng và cập nhật mô hình: docs/blender_isaac_workflow.md. Gizmo biên tập được ẩn riêng khỏi khung head camera.

Một nhà xưởng Blender 10×10 m, một Unitree G1 29-DOF, policy velocity ONNX chính thức của Unitree và điều khiển bàn phím trên NVIDIA Isaac Sim. Chỉ mô phỏng bằng PhysX; không robot thật, ROS, Navigation hoặc training.

**Cập nhật:** robot bắt đầu tại cửa, world xyz sàn [0,-4,0], quay mặt +Y vào nhà xưởng. Đã port và thử policy G1 velocity chính thức từ Unitree RL Mjlab: A/← và D/→ quay tại chỗ bằng joint targets + PhysX với vx=vy=0. Policy Unitree RL Lab cũ được giữ nguyên để đối chiếu. Phím vật lý Windows vẫn cần checklist thủ công; bài tự động dùng Carb logical keyboard. Xem docs/entrance_in_place_turning.md cho hợp đồng policy và kết quả hiện hành.

Policy mới đã quay trái khoảng +155.82° và phải -128.30° trong 5 giây, độ dịch chuyển ngang tối đa khoảng 0.10/0.12 m. docs/turning_check.md là kết quả lịch sử của policy cũ, không phải policy mặc định hiện tại.

## Mở bằng một lệnh

Trong PowerShell:

```powershell
.\run_sim.bat
```

Hoặc mở trực tiếp run_sim.bat trong Explorer. Launcher tìm Isaac Sim theo thứ tự: tham số -IsaacRoot, biến ISAAC_SIM_ROOT, rồi isaac_sim_root trong configs/environment.json (mặc định C:\isaacsim); Isaac Sim 6.1.0-rc.26, Python 3.12.13 đi kèm. Không chạy bằng Python mặc định của Windows. Lần đầu có thể cần đợi shader/cache; cửa sổ console cho biết đường log.

Khi cửa sổ mở, click viewport hoặc bảng **G1 Keyboard Control**. Simulation tự Play, robot dùng policy giữ thăng bằng. Thả hết phím rồi nhấn mới nếu vừa đổi focus/Pause/Resume.

| Phím | Chức năng |
|---|---|
| W / ↑ | Tiến |
| S / ↓ | Lùi |
| A / ← | Quay trái tại chỗ, yaw target +0.6 rad/s |
| D / → | Quay phải tại chỗ, yaw target -0.6 rad/s |
| Q / E | Ngang trái / phải |
| W+A hoặc ↑+→ | Đi và quay |
| SPACE | Khóa camera chính về bám robot, không dừng di chuyển |
| X | Dừng lệnh tay / tạm dừng AUTO |
| R | Yêu cầu reset an toàn |

Giữ phím để đi; nhả để giảm target về 0. Phím đối nghịch triệt tiêu. Robot vẫn có quán tính; target=0 không phải phanh cơ học tức thì. Không có tránh chướng ngại tự động. Đổ thì runtime Pause; dùng R, Resume và nhấn mới. Reset dễ kiểm tra nhất bằng Pause → R → Resume. Đóng cửa sổ để kết thúc.

## Camera, chế độ so sánh và test

Mặc định **Free Camera**, không tự kéo camera theo robot. Dùng chuột phải + rê để nhìn quanh, giữ chuột giữa + rê để pan, lăn chuột để tiến/lùi góc nhìn. WASD/mũi tên/Q/E vẫn dành cho robot. HUD có nút Camera: Free / Follow / Overview; chọn Free để ngừng khóa theo robot, Follow để bám lại. Free giữ góc nhìn khi reset robot. Camera đầu có khung xem riêng ở góc phải. Cần đóng/mở lại chương trình cũ để nạp thay đổi.

**Cập nhật camera đầu:** góc trên bên phải có G1 Head Camera | LIVE, camera gắn trên đầu qua torso_link, hướng theo robot, ảnh RGB xem trực tiếp 320×180. SPACE đưa camera chính về Follow ở phía sau robot; chọn Camera: Free để di chuyển lại bằng chuột. Ảnh head camera chưa được dùng trong observation của policy, không có depth/LiDAR hay vision AI. Hiện có viewport chính và một viewport nhỏ head camera theo yêu cầu mới; các ghi chú một viewport/không camera ở báo cáo cũ là lịch sử.

**S/↓ bị triệt tiêu do W kẹt:** log native từng ghi nhận W còn trong pressed_keys khi bấm lùi, làm vx=0. Đã thêm release-only polling GetAsyncKeyState trên Windows để loại phím đã thả bị mất KEY_RELEASE; không tạo PRESS từ polling. Nếu thật sự giữ cả W và S/↓, lệnh vẫn triệt tiêu đúng. Khi lùi hãy thả phím tiến, kiểm tra HUD Keys và Desired vx âm. X xóa lệnh giữ cũ.

Thao tác chuột theo [Omniverse viewport navigation](https://docs.omniverse.nvidia.com/extensions/latest/ext_core/ext_viewport/navigation.html). Alt+chuột trái cũng orbit được, nhưng shortcut Alt hiện xóa lệnh robot đang giữ; thả rồi nhấn lại phím robot sau thao tác đó. Để vừa điều khiển robot vừa nhìn quanh, dùng chuột phải/giữa và bánh xe, không dùng Alt.

```powershell
# Góc tổng quan cố định
.\run_sim.bat -Overview
# Cùng G1/policy/keyboard nhưng chỉ sàn phẳng
.\run_sim.bat -Flat
# Các bài physics A–J, input tự động qua Carb
.\run_sim.bat -SelfTest -Headless
# Bài so sánh flat, H không áp dụng
.\run_sim.bat -Flat -SelfTest -Headless
# GUI tự đóng sau 15 giây và lưu ảnh, phục vụ smoke test
.\run_sim.bat -Duration 15
```

Self-test phải đọc test_status/failed_tests trong JSON để biết kết quả từng bài. Crash/Fatal/exception hoặc thiếu marker kết thúc khiến launcher báo lỗi. Không coi exit code của python.bat là bằng chứng duy nhất.

## Cấu hình và file

```text
factory_v3\
├── run_sim.bat
├── run_sim.sh             # launcher Linux server
├── run_chat_ui.bat
├── blender\                 # factory.blend và script dựng lại
├── assets\factory\          # factory.usd, factory_physics.usd, manifest
├── assets\robot\            # USD G1 chính thức và scene test sinh lại
├── checkpoints\             # policy thật và deploy/provenance
├── configs\factory_g1.json  # factory, spawn, checkpoint, timing, render/camera
├── configs\keyboard.yaml    # mapping, tốc độ, ramp, safe reset
├── configs\locomotion_mjlab.yaml # contract policy mới, 98 obs -> 29 actions
├── configs\locomotion.yaml  # contract policy cũ được giữ nguyên
├── controllers\             # policy, joint adapter, keyboard, runtime
├── scripts\                 # entry point, launcher PowerShell, test
├── logs\                    # stdout/stderr, telemetry, performance, ảnh
└── docs\                    # báo cáo môi trường và các bước kiểm thử
```

configs/factory_g1.json cấu hình đường factory/checkpoint, spawn override [0,-4,0], heading 90°, timestep, control rate và render. Physics dt=0.005 s, policy 50 Hz là contract hiện đã kiểm chứng; thay timing tùy ý bị từ chối. keyboard_overrides.max_yaw_rate=0.6 áp dụng cho policy mới, được ưu tiên hơn giá trị trong keyboard.yaml. Checkpoint thay thế phải đúng hash/interface tương ứng, không chỉ đổi tên file. Đoạn sàn nối EntranceApron bên ngoài cửa hỗ trợ lùi ra ngoài; không đè lên sàn nhà xưởng.

Renderer RaytracedLighting, TAA, chất lượng thấp, viewport chính 960×640 và preview đầu 320×180, một G1/một environment, không depth/LiDAR/path tracing. Backend mặc định Direct3D12 trên Windows để tránh lỗi shader Vulkan đã gặp với driver hiện có; có thể chọn vulkan trong config để chẩn đoán, chưa coi là ổn định. Không sửa cài đặt hệ thống hoặc driver.

Mọi script tự xác định project root (thư mục chứa run_sim.bat) bằng pathlib khi quản lý file Python. Kit/Warp có thể dùng cache mặc định trên C:. Không có bản sao project ở Desktop/Documents/Downloads. README cũ đã được lưu trong logs/README_before_factory_<timestamp>.md.

## Log và kiểm tra thủ công

Launcher in đường logs/factory_g1_<timestamp>.log; logs/factory_g1_run_summary.json ghi exit/errors/status. Mỗi runtime lưu ở logs/keyboard_runs/<timestamp>/:

- telemetry.jsonl: pose, velocities, joints, action/targets và command.
- events.jsonl: phím/focus/reset, cảnh báo UNKNOWN.
- performance.jsonl: loop FPS, physics steps/s theo wall time, GPU tổng used/total và utilization.
- scene_checks.json, factory_g1_composed.usda: kiểm tra composition và scene phục vụ review.
- integration_results.json khi SelfTest, ảnh GUI khi dùng Duration.

logs/factory_g1_results.json và factory_g1_flat_results.json là kết quả self-test gần nhất; lỗi cũ không bị xóa. FPS là tốc độ loop/render request, không phải GPU presentation profiler; VRAM đo toàn GPU. 200 Hz physics là simulation time, chưa bảo đảm realtime trên máy này.

Sau khi chạy, cần tự kiểm tra giữ/nhả W và ↑, S và ↓, Q/E, W+A, SPACE, Pause/Resume, chuyển ứng dụng khi giữ phím, reset và va chạm. Checklist A–J đầy đủ tại docs/factory_g1_integration.md. Công cụ tự nhấn phím Windows trước đây gửi UNKNOWN, nên chưa xác nhận native keyboard end-to-end.

Nếu mũi tên điều khiển camera: click viewport/HUD, kiểm tra Focus=True/Capture=True, thả và nhấn lại; xem events.jsonl. Callback mapped keys chặn listener phía sau. Extension giành shortcut trước đó cần bỏ shortcut trùng; hướng dẫn chi tiết docs/keyboard_report.md.

## Xử lý lỗi

- Missing USD/checkpoint: đọc đường lỗi, kiểm tra đủ reference dependencies và checkpoint thật. Nguồn/provenance tại docs/locomotion_report.md.
- Joint mapping hoặc policy dimension mismatch: dừng, đối chiếu configs/g1_robot.yaml, locomotion.yaml và deploy; không đoán lại thứ tự joint.
- Isaac API incompatibility: kiểm tra VERSION và đường cài từ environment.json. Không dùng pip Python bên ngoài để chạy Sim.
- Vulkan shader crash `Unsupported ... extractelement` / nvgpucomp64.dll: giữ backend d3d12; xem log, không tự nâng/hạ driver. Crash ngoài Python vẫn được launcher phát hiện qua Fatal/marker.
- CUDA out of memory: giảm resolution, đóng ứng dụng dùng GPU khác, thử -Flat; không tự cài lại phần mềm.
- Runtime exception: đọc logs/factory_g1_error.json và log timestamp hiện tại; file lỗi cũ có thể còn tồn tại, phải đối chiếu thời gian/run.

RTX 5070 12 GB dưới mức VRAM tối thiểu chính thức nêu trong environment_report.md. Scene này đã có số liệu VRAM thực chạy; không suy ra mọi scene khác sẽ phù hợp.

## Mở mã nguồn và báo cáo

```powershell
code .
nvidia-smi
Get-Content .\logs\factory_g1_run_summary.json
```

Các báo cáo lịch sử: docs/environment_report.md, factory_scene.md, factory_physics.md, g1_articulation_report.md, g1_joint_indices.md, locomotion_report.md, keyboard_report.md và factory_g1_integration.md. Trạng thái policy/spawn mới ở docs/entrance_in_place_turning.md. Không cần Blender chạy để mở USD đã tạo. Không training lại RL; đã đổi sang checkpoint velocity có sẵn chính thức của Unitree sau kiểm thử port.

Chi tiết sửa lùi/SPACE/head preview và bằng chứng: docs/reverse_space_head_camera.md.
