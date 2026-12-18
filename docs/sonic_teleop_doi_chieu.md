# Đối chiếu mode `teleop` của SONIC: deploy C++ chính thức và factory_v3

Ngày 16/12/2026. Trạng thái: mới đọc code và chạy kiểm tra trong thư mục tạm. **Chưa sửa code factory_v3.**

> **18/12/2026:** mode `teleop` đã bị gỡ khỏi factory_v3 (`SonicLocomotion.start_teleop`, vòng sửa `TELEOP_KI`, các hàm bọc trong `LocomotionSwitch`, `tests/test_sonic_teleop.py`). Tay gắp chạy bằng IK trên cả RL lẫn SONIC (mục 13). Bản có teleop nằm ở commit `e3830f0`; tài liệu này giữ lại để đối chiếu.

Nguồn C++: repo `quyhuyhp123/g1-pickup-bottle-simulation`, nhánh `manual_backend_controlerG1`, commit
`7db0032` (bản chụp của NVIDIA GR00T-WholeBodyControl, upstream `b042411`). Trong tài liệu, "deploy" là
`gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/`, "train" là `gear_sonic/` (mã huấn luyện).

---

## 0. Tóm tắt

1. **`teleop` là encoder mode 1 của SONIC.** Planner và decoder giữ nguyên, chỉ đổi dữ liệu đưa vào encoder:
   chân bám quỹ đạo planner, tay và thân bám **3 điểm mục tiêu** (cổ tay trái, cổ tay phải, "đầu").
2. **Checkpoint của factory_v3 dùng đúng bố cục này.** File [checkpoints/sonic/observation_config.yaml](../checkpoints/sonic/observation_config.yaml)
   **trùng khớp** với `gear_sonic_deploy/policy/release/observation_config.yaml` (đã so bằng `diff`). Vì vậy
   bảng vị trí ở mục 3 dùng thẳng được: tổng 1762 số, đúng kích thước đầu vào encoder `[1, 1762]`.
3. **Mode 1 chỉ đọc 6 trường:**

   | Trường | Vị trí |
   |---|---|
   | mode = (1, 0, 0, 0) | `[0:4]` |
   | hướng gốc, 1 khung | `[595:601]` |
   | góc chân, 10 khung | `[661:781]` |
   | vận tốc chân | `[781:901]` |
   | vị trí 3 điểm | `[901:910]` |
   | quaternion 3 điểm | `[910:922]` |

   Mọi trường khác để 0.
4. **Ba điểm** gồm `left_wrist_yaw_link` + (0,18; −0,025; 0), `right_wrist_yaw_link` + (0,18; +0,025; 0),
   `torso_link` + (0; 0; 0,35). Mỗi độ lệch tính trong hệ toạ độ của chính link đó.
   - Toạ độ ba điểm tính **trong hệ của khung chậu (pelvis) trên quỹ đạo tham chiếu**, xoay đủ cả 3 trục (không
     chỉ quay quanh trục đứng).
   - Quaternion theo thứ tự w, x, y, z, bằng q_gốc⁻¹ · q_link.
5. **Deploy chính thức có hai giao diện điều khiển tay**, đều nằm trong bản tin `planner` qua ZMQ:
   - `upper_body_position/velocity`: 17 khớp, chạy mode `g1`, ghi đè thân trên trong quỹ đạo tham chiếu;
   - `vr_position/vr_orientation`: chạy mode `teleop`.

   → **Sửa lại nhận định trước:** "`g1` + ghi đè tay" cũng là một giao diện chính thức, không hẳn là chắp vá. Riêng
   đường ROS2 (dùng cho điều khiển bằng kính VR) thì luôn chạy `teleop`.
6. **Đổi mode trong bản chính thức là đổi tức thời, không có pha trộn.** ZMQ tự đổi 0→1 khi có `vr_position`,
   1→0 khi không còn. ROS2 luôn chạy mode 1. Bàn phím đổi bằng phím Z.
7. **Bản SONIC v1.1 có bố cục khác:** 1751 số, hướng gốc chỉ tính theo góc quay quanh trục đứng (yaw), không còn
   độ cao gốc. Vì vậy phải chọn bản trước khi port. Nếu chọn v1.1 thì phần `g1` hiện tại cũng phải sửa theo.
8. **Kiểm tra sơ bộ** trên mô hình MuJoCo của factory_v3 (chi tiết ở mục 8):
   - điểm "đầu" khớp với giá trị mặc định của NVIDIA (lệch 3 cm và 4,8°, tương ứng thân cúi khoảng 4,6°);
   - giá trị mặc định của cổ tay trái đạt được chính xác bằng một tư thế tay tự nhiên.

   Đây mới là kiểm tra cho thấy quy ước hợp lý, chưa phải chứng minh.

---

## 1. Nguồn đã đọc

| File | Nội dung dùng |
|---|---|
| deploy `src/g1_deploy_onnx_ref.cpp` [L616-695][anchor] | Hướng gốc tham chiếu so với robot (`GatherMotionAnchorOrientationMutiFrame`) |
| deploy `src/g1_deploy_onnx_ref.cpp` [L740-816][jointpos] | Góc khớp tham chiếu; ghi đè thân trên khi có `upper_body_position` |
| deploy `src/g1_deploy_onnx_ref.cpp` [L1106-1269][vr3] | Vị trí và hướng của 3 điểm: độ lệch, chuẩn hoá theo gốc, lấy từ bộ đệm khi có dữ liệu ngoài |
| deploy `src/g1_deploy_onnx_ref.cpp` [L1691-1798][registry] | Mã mode, bảng tên trường → kích thước → hàm thu thập |
| deploy `src/g1_deploy_onnx_ref.cpp` [L2025-2140][modefilter] | Bộ lọc theo mode: chỉ điền trường bắt buộc, còn lại = 0, có thử mode khác khi thiếu dữ liệu |
| deploy `include/policy_parameters.hpp` [L67-97][params] | Chỉ số 3 điểm, danh sách khớp chân / thân trên / cổ tay |
| deploy `include/input_interface/input_interface.hpp` [L176-215][defaults] | Giá trị mặc định của 3 điểm khi không có dữ liệu VR |
| deploy `include/input_interface/zmq_manager.hpp` [L1-40][zmqhdr], [L587-671][zmqswitch], [L781-798][zmqfields] | Giao thức ZMQ, hết thời gian chờ planner, tự đổi mode 0↔1 |
| deploy `include/input_interface/ros2_input_handler.hpp` [L1-40][ros2hdr], [L371-505][ros2wrist] | Chế độ ROS2: luôn có planner, luôn mode 1, cách dựng 3 điểm từ tư thế cổ tay |
| deploy `include/input_interface/keyboard_handler.hpp` [L363-378][kbd] | Phím Z đổi mode 0↔1 |
| train `envs/manager_env/mdp/observations.py` [L1348-1363][trainpos], [L1430-1442][trainorn] | Định nghĩa `vr_3point_local_target` / `_orn_target` lúc huấn luyện |
| train `config/manager_env/commands/terms/motion.yaml` [L47-49][motionyaml] | Tên link và độ lệch của 3 điểm, gốc = `pelvis` |
| `gear_sonic_deploy/policy/sonic_v1_1/observation_config.yaml` | Bố cục của bản v1.1 |

---

## 2. Luồng dữ liệu trong deploy chính thức

```text
lệnh đi (mode, movement, facing, speed, height)
   → planner → quỹ đạo tham chiếu 50 Hz (toàn thân)
        ├─ mode 0 (g1):     góc + vận tốc 29 khớp, hướng gốc 10 khung ─────────┐
        └─ mode 1 (teleop): góc + vận tốc 12 khớp chân, hướng gốc 1 khung,     ├─→ encoder → token 64
                            3 điểm (vr_position, vr_orientation) ──────────────┘
token 64 + lịch sử cảm biến 10 khung → decoder → góc đích 29 khớp (cả hai tay)
```

Decoder không biết đang chạy mode nào, nó chỉ thấy token. Ở mode 1, chính decoder quyết định góc của các khớp
tay để đưa cổ tay tới mục tiêu.

---

## 3. Bố cục 1762 số của encoder (checkpoint mặc định, đang dùng)

Các trường được nối liên tiếp theo đúng thứ tự trong `observation_config.yaml`. Bộ lọc theo mode giữ 0 cho các
trường không thuộc mode đang chạy.

| Vị trí | Trường | Số lượng | `g1` (0) | `teleop` (1) | factory_v3 đang điền |
|---|---|---|---|---|---|
| `[0:4]` | `encoder_mode_4` | 4 | ✔ (0,0,0,0) | ✔ (1,0,0,0) | ✔, luôn 0 |
| `[4:294]` | `motion_joint_positions_10frame_step5` | 290 | ✔ | | ✔ |
| `[294:584]` | `motion_joint_velocities_10frame_step5` | 290 | ✔ | | ✔ |
| `[584:594]` | `motion_root_z_position_10frame_step5` | 10 | | | |
| `[594:595]` | `motion_root_z_position` | 1 | | | |
| `[595:601]` | `motion_anchor_orientation` (1 khung) | 6 | | ✔ | |
| `[601:661]` | `motion_anchor_orientation_10frame_step5` | 60 | ✔ | | ✔ |
| `[661:781]` | `motion_joint_positions_lowerbody_10frame_step5` | 120 | | ✔ | |
| `[781:901]` | `motion_joint_velocities_lowerbody_10frame_step5` | 120 | | ✔ | |
| `[901:910]` | `vr_3point_local_target` | 9 | | ✔ | |
| `[910:922]` | `vr_3point_local_orn_target` | 12 | | ✔ | |
| `[922:1642]` | `smpl_joints_10frame_step1` | 720 | | | |
| `[1642:1702]` | `smpl_anchor_orientation_10frame_step1` | 60 | | | |
| `[1702:1762]` | `motion_joint_positions_wrists_10frame_step1` | 60 | | | |

Code hiện tại ([sonic_locomotion.py:505-530](../controllers/sonic_locomotion.py#L505-L530)) đã dùng đúng các vị trí
`[4:294]`, `[294:584]`, `[601:661]` của mode `g1`, và robot đi được. Điều này xác nhận bảng vị trí là đúng.

**Bản v1.1 (tham khảo):**

| Vị trí | Trường |
|---|---|
| `[0:4]` | mode |
| `[4:294]` | góc khớp |
| `[294:584]` | vận tốc khớp |
| `[584:644]` | hướng gốc 10 khung, chỉ theo yaw |
| `[644:650]` | hướng gốc 1 khung, chỉ theo yaw |
| `[650:770]` | góc chân |
| `[770:890]` | vận tốc chân |
| `[890:899]` | vị trí 3 điểm |
| `[899:911]` | quaternion 3 điểm |
| `[911:1751]` | SMPL |

Tổng 1751. Bảng này tính từ thứ tự trong file cấu hình, chưa kiểm bằng model v1.1 thật (chưa tải). Ở v1.1, cả
mode `g1` và `teleop` đều tính hướng gốc **chỉ theo yaw của robot** (`orientation_mode = 1`).

---

## 4. Chi tiết các trường của `teleop`

### 4.1 Mã mode `[0:4]`
`GatherEncoderMode` ghi `[mode, 0, 0, 0]`, nên `teleop` là `(1, 0, 0, 0)` ([registry]).

### 4.2 Hướng gốc 1 khung `[595:601]`
Theo [anchor], với `orientation_mode = 0`:

```text
q = conj(q_chậu_robot_đo) · (q_apply_delta_heading · q_gốc_tham_chiếu[khung hiện tại])
6 số = hai cột đầu của ma trận xoay R(q), trải theo hàng: R00 R01 R10 R11 R20 R21
```

Công thức này giống **hàng đầu tiên** trong vòng 10 khung mà factory_v3 đang tính
([sonic_locomotion.py:523-529](../controllers/sonic_locomotion.py#L523-L529); `self.apply` đóng vai `apply_delta_heading`).

### 4.3 Chân `[661:901]`
- Chỉ số `{0, 3, 6, 9, 13, 17, 1, 4, 7, 10, 14, 18}` ([params]): 12 khớp chân theo thứ tự MuJoCo (chân trái 6 khớp
  rồi chân phải 6 khớp), lấy từ mảng xếp theo thứ tự IsaacLab. Dãy này **trùng với `I2M[:12]`** trong
  [sonic_locomotion.py:48](../controllers/sonic_locomotion.py#L48) (đã kiểm bằng script).
- Lấy 10 khung, mỗi khung cách nhau 5 bước (0,1 s), giống cách lấy góc khớp ở mode `g1`. Mỗi khung 12 số, xếp
  khung trước rồi tới khung sau.
- Vận tốc lấy tương tự. Khi deploy không ở trạng thái "play" thì vận tốc = 0. factory_v3 luôn ở trạng thái play.

### 4.4 Vị trí 3 điểm `[901:910]`
Định nghĩa lúc huấn luyện ([trainpos], [motionyaml]):

```text
p_i     = p_link_i + R_link_i · offset_i               (toạ độ thế giới)
local_i = R_gốc_tham_chiếu⁻¹ · (p_i − p_gốc_tham_chiếu)
gốc = pelvis của QUỸ ĐẠO THAM CHIẾU
thứ tự: cổ tay trái, cổ tay phải, đầu
```

| Điểm | Link | Độ lệch trong hệ của link |
|---|---|---|
| Cổ tay trái | `left_wrist_yaw_link` | (0,18; −0,025; 0) |
| Cổ tay phải | `right_wrist_yaw_link` | (0,18; +0,025; 0) |
| Đầu | `torso_link` | (0; 0; 0,35) |

- Comment trong mã huấn luyện ghi rõ: "local" nghĩa là so với gốc **tham chiếu**, không phải gốc robot.
- Deploy khi tự tính từ quỹ đạo thì làm y hệt công thức trên ([vr3], `BodyPositions(frame)[0]` là gốc).
- Khi dữ liệu đến từ ZMQ hoặc ROS2, deploy **chép nguyên**. Bên gửi tự chịu trách nhiệm cộng độ lệch và đổi sang hệ
  gốc ("The sender … has already applied offsets and root normalization").

### 4.5 Quaternion 3 điểm `[910:922]`
`q_local_i = conj(q_gốc_tham_chiếu) · q_link_i`, theo thứ tự w, x, y, z, nối 3 quaternion liền nhau ([trainorn], [vr3]).
Độ lệch ở 4.4 không ảnh hưởng tới hướng.

### 4.6 Điểm "đầu" khi không có kính VR
Ở chế độ ROS2 không dùng IK và ở đường dự phòng, deploy dùng hằng số ([ros2wrist]):

| | Giá trị |
|---|---|
| Vị trí | (0,0241; −0,0081; 0,4028) |
| Quaternion | (0,9991; 0,011; 0,0402; −0,0002) |

Tức là thân thẳng, hơi cúi về trước khoảng 4,6°.

### 4.7 Mặc định khi không có dữ liệu VR
Theo [defaults]:

| Điểm | Vị trí | Quaternion |
|---|---|---|
| Cổ tay trái | (0,0903; 0,1615; −0,2411) | (0,7295; 0,3145; 0,5533; −0,2506) |
| Cổ tay phải | (0,1280; −0,1522; −0,2461) | (0,7320; −0,2639; 0,5395; 0,3217) |
| Đầu | như 4.6 | như 4.6 |

Quỹ đạo do planner tạo ra **không có vị trí của tay**: `ComputeFK` chỉ chạy cho quỹ đạo đọc từ file. Vì vậy nếu
chạy mode 1 với planner mà không gửi dữ liệu VR, SONIC nhận các giá trị mặc định trên, tức hai tay buông hai bên.

Checkpoint mặc định **không có** trường `vr_3point_compliance`, nên các phím điều chỉnh độ mềm (g/h/b/v) không có
tác dụng.

---

## 5. Cách đổi mode trong deploy chính thức

| Nguồn lệnh | Cách đổi |
|---|---|
| ZMQ ([zmqswitch]) | Có `vr_position` trong bản tin `planner` → `SetEncodeMode(1)`. Không còn → `SetEncodeMode(0)`. Nếu quá 1 s không có bản tin `planner` thì robot về đứng yên (IDLE) và các cờ điều khiển thân trên / bàn tay bị xoá |
| ROS2 ([ros2hdr]) | Luôn có planner, luôn mode 1 (`SetEncodeMode(1)` ở dòng 596 và 650). Lệnh đi lấy từ `navigate_cmd`, chiều cao hông từ `base_height_command`: 0,72–0,88 là đi, 0,50–0,72 là ngồi xổm, 0,10–0,50 là quỳ |
| Bàn phím ([kbd]) | Phím Z đổi qua lại giữa 0 và 1 |
| Khi thiếu dữ liệu ([modefilter]) | Nếu không thu đủ trường bắt buộc của mode hiện tại, deploy thử lần lượt các mode khác |

Không chỗ nào pha trộn token khi đổi mode. Phần mượt chỉ đến từ lịch sử 10 khung cảm biến của decoder.

---

## 6. Hai giao diện tay chính thức (bản tin `planner` qua ZMQ)

Các trường của bản tin ([zmqfields]): `mode`, `movement`, `facing`, `speed`, `height`, `upper_body_position` (17),
`upper_body_velocity` (17), `left_hand_joints`, `right_hand_joints`, `vr_position` (9), `vr_orientation` (12),
`vr_compliance` (3). Topic `command` có các trường `start`, `stop`, `planner`, `delta_heading`.

| | `upper_body_position/velocity` | `vr_position/orientation` |
|---|---|---|
| Mode | `g1` (0) | `teleop` (1), deploy tự chuyển |
| Ý nghĩa | Góc và vận tốc của 17 khớp thân trên, theo thứ tự IsaacLab `{2,5,8,11,12,15,16,19,20,21,22,23,24,25,26,27,28}`: eo (xoay, nghiêng, gập) rồi các khớp tay trái/phải xen kẽ | Vị trí và hướng của 3 điểm |
| Cách dùng trong deploy | Thay **cả góc lẫn vận tốc** của 17 khớp, ở cả 10 khung của quỹ đạo `g1` ([jointpos]) | Chép thẳng vào `[901:922]` |
| Ai tính góc khớp tay | Bên gửi (IK của mình) | Decoder SONIC |

---

## 7. Đối chiếu với factory_v3

| Hạng mục | Deploy chính thức | factory_v3 hiện tại | Khi port `teleop` |
|---|---|---|---|
| Nơi chạy | Chương trình C++ riêng, nhận lệnh qua ZMQ/ROS2 | Python chạy trong cùng tiến trình với MuJoCo ([sonic_locomotion.py](../controllers/sonic_locomotion.py)) | Giữ Python, nhưng đặt tên dữ liệu vào giống bản tin `planner` để sau này thay bằng deploy thật |
| Mã mode | 0/1/2 tuỳ dữ liệu vào | Luôn 0 (`obs[0:4] = 0`) | Thêm biến mode, gán `obs[0] = mode` |
| Trường của `g1` | Chỉ điền ở mode 0 | Luôn điền | Ở mode 1 để 0 |
| Hướng gốc 1 khung `[595:601]` | Mode 1 | Chưa điền | Lấy hàng đầu của vòng 10 khung đang có |
| Chân `[661:901]` | Mode 1 | Chưa điền | `motion.joints/vel[frames][:, I2M[:12]]` |
| 3 điểm `[901:922]` | Bên gửi tính | Chưa có | Module mới: đổi tư thế tay mong muốn (hệ thế giới) sang hệ gốc tham chiếu |
| Điểm đầu | Kính VR hoặc hằng số | Không có | Dùng hằng số chính thức trước. Sau đó thử dùng điểm đầu để cúi người với xa (thay mẹo gập hông) |
| Ghi đè thân trên ở `g1` | 17 khớp, cả góc lẫn vận tốc | `set_gesture` ([L488-502](../controllers/sonic_locomotion.py#L488-L502)): chỉ ghi đè các khớp được nêu, chỉ góc (vận tốc vẫn lấy của planner), bỏ khớp gập eo, cúi bằng hông và nghiêng gốc | Không đổi. Lưu ý khác biệt về vận tốc nếu sau này dùng giao diện này cho việc gắp |
| Cúi chào và chỉ đường | Không có | Ghi đè khớp tay trong quỹ đạo ([arrival_greeting.py:439-444](../controllers/arrival_greeting.py#L439-L444), [mujoco_runtime.py:949-956](../controllers/mujoco_runtime.py#L949-L956)) | Ở mode 1 encoder **không đọc** góc khớp tay, nên cử chỉ tay mất tác dụng. Phải chạy cử chỉ ở mode 0, hoặc viết lại bằng 3 điểm |
| Đổi mode | Đổi tức thời | Không có | Đề xuất riêng (không có trong code chính thức): chỉ đổi khi robot đứng yên; lúc đổi, đặt mục tiêu bằng vị trí tay hiện tại rồi nội suy dần tới mục tiêu mới |
| Planner, decoder, hệ số PD, lịch sử | | Đã port | Giữ nguyên |
| Thông số dẫn đường (bù tốc độ, quãng trôi khi dừng, độ lắc) | | Đo với mode 0 | Nếu đi bằng mode 1 thì phải đo lại |
| Loại tay | Chưa rõ SONIC được huấn luyện với loại tay nào | Tay Inspire nặng hơn tay cao su khoảng 0,7 kg mỗi bên | Đo ở bước 1 |
| Ngón tay | `left/right_hand_joints` riêng, SONIC không điều khiển | Actuator ngón riêng | Giữ nguyên |

---

## 8. Kiểm tra sơ bộ (đã chạy trong thư mục tạm, không sửa code)

Mô hình: `office_g1.xml` (tay Inspire), chậu ở gốc toạ độ, các khớp ở tư thế mặc định của SONIC (`DEFAULT`).

| Kiểm tra | Kết quả | Ý nghĩa |
|---|---|---|
| Điểm đầu (`torso_link` + 0,35 z) so với hằng số chính thức | (−0,004; 0; 0,394) so với (0,0241; −0,0081; 0,4028): lệch 3,1 cm, 4,8° | Khớp. Phần lệch đúng bằng thân hơi cúi khoảng 4,6° trong hằng số chính thức |
| Điểm cổ tay ở tư thế mặc định của SONIC | Lệch 15–17 cm và khoảng 52° so với giá trị mặc định chính thức | Chỉ là khác tư thế tay: tư thế mặc định của SONIC co khuỷu 0,6 rad, đưa tay ra trước |
| Giải IK để đạt giá trị mặc định chính thức của **cổ tay trái** | Đạt chính xác (0,0 mm; 0,0°) với các khớp (0,03; 0,31; −0,83; 0,98; −0,04; 0,15; 0,01) | Tư thế tay tự nhiên, không chạm giới hạn khớp |
| Giải IK cho **cổ tay phải** | Tốt nhất lệch 10,5 mm và 2,2°, khớp cổ tay xoay −1,97 rad, sát giới hạn −1,972 | Giá trị mặc định của tay phải hơi nằm ngoài tầm với của mô hình này ở hướng đó (hai giá trị trái/phải chính thức không đối xứng nhau) |

Lưu ý:
- Tay có 7 bậc tự do nên đạt được rất nhiều tư thế 6 chiều. Kết quả trên chỉ cho thấy quy ước **hợp lý**, chưa phải
  chứng minh.
- Phép kiểm chứng thật nằm ở bước 1: đặt mục tiêu bằng đúng vị trí tay hiện tại, khi đó tay phải đứng yên.
- Khi đi bằng mode 1, nên lấy mục tiêu "tay buông" từ chính mô hình này (tính vị trí tay từ góc khớp), thay vì dùng
  giá trị mặc định chính thức của tay phải.

---

## 9. Điểm cần quyết định trước khi port

1. **Chọn bản model.**
   - Bản mặc định: đã có trong máy, bố cục ở mục 3.
   - Bản v1.1: 1751 số, hướng gốc chỉ theo yaw, được huấn luyện thêm cho tư thế cổ tay. Phải tải encoder và decoder
     mới (planner dùng chung), và sửa luôn phần `g1`.
   - Đề xuất: port trên bản mặc định trước. Viết phần thu thập dữ liệu dựa theo bảng cấu hình, để sau này đổi sang
     v1.1 chỉ cần đổi bảng.
2. **Hệ gốc để đổi mục tiêu.**
   - Lúc huấn luyện, gốc là chậu của quỹ đạo tham chiếu. Quỹ đạo của factory_v3 lưu vị trí trong hệ của planner,
     hiện chỉ có phép quay `self.apply` để chuyển sang hệ thế giới, chưa có phép tịnh tiến.
   - Đề xuất: dùng hướng của gốc tham chiếu (`apply · q_ref`) cùng vị trí chậu đo được. Phần lệch còn lại để vòng
     sửa ngoài xử lý.
3. **Điểm đầu:** giữ hằng số chính thức, hay dùng điểm đầu để cúi người với xa.
4. **Đổi mode:** đổi tức thời như bản chính thức, hay bắt đầu bằng vị trí tay hiện tại rồi nội suy (đề xuất).
5. **Phạm vi mode 1:** chỉ dùng mode 1 khi đứng gắp, hay dùng cả lúc đi như chế độ ROS2.
6. **Điểm gắp của tay Inspire.**
   - Độ lệch (0,18; ∓0,025; 0) cố định theo lúc huấn luyện, **không được sửa**.
   - Tâm lòng bàn tay Inspire đo được khoảng (0,163; ∓0,012; 0,001) trong hệ cổ tay.
   - Vì vậy điểm gắp phải quy đổi sang điểm mục tiêu của SONIC qua một phép biến đổi cố định.
7. **Bù trọng lực cho tay:** bật hay không, và hệ số bao nhiêu.

---

## 10. Thay đổi dự kiến khi port (chưa làm)

**Thay đổi code:**
- [sonic_locomotion.py](../controllers/sonic_locomotion.py):
  - thêm hằng `LOWER = I2M[:12]`, độ lệch của 3 điểm, các mục tiêu mặc định;
  - thêm biến mode;
  - thêm hàm đặt mục tiêu tay (nhận tư thế trong hệ thế giới, đổi sang hệ gốc);
  - thêm nhánh mode 1 trong `_encoder_obs`;
  - `reset()` đưa về mode 0.
- [locomotion_switch.py](../controllers/locomotion_switch.py):
  - chuyển tiếp hàm đặt mục tiêu tay;
  - thêm cờ "gắp được hay không";
  - chặn đổi bộ điều khiển khi đang ở mode 1.
- [mujoco_runtime.py](../controllers/mujoco_runtime.py) và [arrival_greeting.py](../controllers/arrival_greeting.py):
  không chạy cử chỉ tay khi đang ở mode 1.

**Kiểm thử:**
1. **Bố cục:** ở mode 1 chỉ 6 trường của mục 3 khác 0, đúng vị trí.
2. **Không hồi quy:** mode 0 vẫn cho ra vector đầu vào y hệt hiện nay.
3. **Đổi hệ:** khi mục tiêu bằng vị trí tay tính từ góc khớp hiện tại, giá trị local phải bằng giá trị tính trực
   tiếp theo công thức 4.4–4.5.
4. **Mô phỏng:** đặt mục tiêu bằng vị trí tay hiện tại, robot đứng yên 10 s; tay lệch dưới 1 cm, chân không bước.
5. **Bước 1 của kế hoạch:** so sánh các cấu hình T, T+ (thêm vòng sửa và bù trọng lực) và D (ghi đè, để đối chứng).

---

## 11. Kết quả port (Phase 2, 2026-12-16)

Đã làm theo mục 10 trong [sonic_locomotion.py](../controllers/sonic_locomotion.py) (`start_teleop`, `set_hand_target`,
`stop_teleop`, `_teleop_obs`) và [locomotion_switch.py](../controllers/locomotion_switch.py) (chuyển tiếp, chặn đổi bộ
điều khiển khi đang gắp). Kiểm thử: [tests/test_sonic_teleop.py](../tests/test_sonic_teleop.py).

| Kiểm tra | Kết quả |
|---|---|
| Bố cục mode 1 | Chỉ `[0]`, `[595:601]`, `[661:922]` khác 0; hướng gốc = hàng đầu của vòng 10 khung; chân = `I2M[:12]` |
| Mode 0 không đổi | Vector đầu vào trùng bản cũ; 4 bài đo SONIC (planner đồng bộ) trước và sau khi port giống nhau từng số |
| Hệ quy chiếu | Đặt mục tiêu lệch 6 cm về trước / trái / lên: tay đi đúng hướng, hệ số 0,6–0,7. Xuống: không đi được vì tay đang buông gần hết tầm |
| Giữ tay, không vòng sửa | Tay đứng vững nhưng lệch 2–4 cm và khoảng 9° so với mục tiêu (tay Inspire lùi về thân; tay cao su thì ra trước và lên). Không phải lỗi quy ước: đổi điểm đầu hay đổi hệ chậu chỉ bớt 1–2 cm |
| Giữ tay, có vòng sửa (`TELEOP_KI` = 1/s) | 5 s cuối: sai số trung bình 0,7 cm, đỉnh khoảng 1,3 cm. Chân không nhấc; trượt 1,4–1,8 cm, bằng mức tự trôi khi đứng ở mode 0 (1,6–1,7 cm trong 10 s) |

Vòng sửa: mục tiêu gửi đi = mục tiêu + độ bù; độ bù tích phân sai số đo được ở điểm cổ tay, chỉ khi mục tiêu đi chậm hơn
5 cm/s, giới hạn 10 cm và 30°. Hệ số lớn hơn làm tay dao động theo độ trễ, nhỏ hơn thì hội tụ chậm mà không êm hơn.
Độ chính xác khi với tới chai trên bàn (cao hơn chậu khoảng 8 cm, cách 35–45 cm) là việc của Phase 3.

---

## 12. Cầm chai, mang đi và đặt (Phase 3–6, 2026-12-17)

Code: [bottle_grasp.py](../controllers/bottle_grasp.py) (gắp, mang, đặt), [fetch_task.py](../controllers/fetch_task.py)
(chuỗi lấy → mang → đặt), công cụ agent `fetch_object` ([tools.py](../agent/tools.py),
[runtime_session.py](../agent/runtime_session.py)). Chỉ SONIC làm việc cầm nắm. RL chỉ đi lại và dẫn đường: RL từ chối
gắp, và không đổi được bộ điều khiển khi tay đang cầm đồ. Kiểm thử: [tests/test_bottle_grasp.py](../tests/test_bottle_grasp.py),
[tests/test_fetch_task.py](../tests/test_fetch_task.py).

| Phase | Nội dung | Kết quả |
|---|---|---|
| 3 | Độ chính xác khi với tới chai trên bàn | Đạt |
| 4 | Đứng trước bàn: gắp, nhấc, đặt lại (10 lần) | 10/10: đặt lệch 0,2–1,7 cm, chai đứng thẳng, chân không bước |
| 5 | Chuỗi đầy đủ: từ lối đi lấy chai ở bàn anh Phong, mang sang bàn anh Vũ (10 lần, điểm xuất phát và hướng ngẫu nhiên) | 10/10: đặt lệch 0,7–2,8 cm, chai đứng thẳng, mỗi chuyến 91–133 s mô phỏng. 2 trong 20 lần vào chỗ đứng phải thử lại. Thêm 3/3 lần mang sang bàn anh Khôi |
| 6 | Công cụ agent `fetch_object` (chỉ có khi `manipulation.enabled`), STOP huỷ được, báo kết quả | Đã có, kiểm thử nhanh đạt |

Những điểm chính:

1. **Mang chai ở mode `g1`, không ở teleop.** Đi bằng teleop thì chân ì, tay lệch 10–30 cm và rơi chai. Sau bước STOW,
   teleop tắt, 7 khớp tay phải được giữ ở góc lúc cất tay bằng gesture, cộng thêm phần bù tích phân chống võng tay
   (3/s, tối đa 0,6 rad).
2. **Tiếp xúc tay–chai cứng hơn.** Chỉ áp dụng cho các hộp tiếp xúc của ngón tay và chai (bit va chạm 2), nên bàn chân
   không đổi: `solref 0.01 1`, `solimp 0.95 0.99 0.001 0.5 2`. Tốc độ chai bò trong tay giảm từ khoảng 0,4 xuống 0,1 cm/s.
   Cứng hơn nữa (dmax 0,999) thì chai nảy ra: 3/4 lần rơi.
3. **Bộ giải noslip của MuJoCo khi đang cầm.** Dù đã cứng hơn, chai vẫn bò và xoay trong tay mỗi khi robot xoay tại chỗ:
   sau quãng 6 m, chai trượt 6–9 cm và rơi ở 6/10 lần. Bật noslip (10 vòng) thì chai trượt dưới 1,3 cm. Noslip tác động
   lên mọi tiếp xúc, kể cả bàn chân, nên chỉ bật khi chai đang trong tay. Đi lại không cầm gì vẫn giữ nguyên như đã kiểm định.
4. **Đặt chai.**
   - Độ bù của vòng sửa teleop được lưu lúc bắt đầu mang và trả lại khi đặt. Thiếu bước này, tay võng khoảng 6 cm trong
     0,2 s, đáy chai đập xuống bàn.
   - Robot đo lại tư thế chai trong tay, rồi xoay cổ tay tối đa 25° cho chai thẳng đứng.
   - Chỉ báo "Đã đặt" khi chai nghiêng dưới 10° và lệch dưới 5 cm so với chỗ đặt.
   - Sau khi thả, tay đi thẳng lên 18 cm rồi mới ra ngang (vừa ra vừa nâng thêm 3 cm). Khi chỉ nâng 14 cm, có lần tay trôi
     4 cm sang ngang, lòng bàn tay nằm ngay trên nắp chai và kéo chai rơi khỏi bàn.
5. **Phát hiện rơi.** Báo rơi khi chai không còn chạm tay, hoặc lệch quá 8 cm so với chỗ trong tay, kéo dài 0,5 s.
6. **Vào chỗ đứng trước bàn.**
   - Điều hướng đưa robot tới điểm cách chỗ đứng 0,40 m về phía sau, quay mặt vào bàn. Sau đó một bộ điều khiển tư thế
     chậm đi thẳng vào. SONIC bước ngang chậm rất kém.
   - Robot dừng sớm theo quán tính của SONIC (tỉ lệ `STOP_LEAD_FRACTION` × `stop_lead_s` × vận tốc đã lọc). Nếu không,
     robot vượt chỗ đứng 5–8 cm và phải thử lại. Thử lại tối đa 2 lần.
   - Chỗ đứng nằm trong vùng phình của bàn trên costmap, nên lúc robot đứng ở bàn, giám sát của điều hướng chỉ xét
     trạng thái của chính robot (`vitals`).
   - Khi đang mang chai, điều hướng đi tối đa 0,35 m/s và quay tối đa 0,5 rad/s (bình thường 0,9). Ở 0,9 rad/s, có lần
     SONIC xoay 90° bị lố 30° về cả hai phía, rồi vừa đi vừa lệch vào bàn anh Phong và kẹt cách bàn dưới 5 cm.
7. **Gắp chai.**
   - RAISE là điểm trung gian SONIC không với tới (thiếu khoảng 12 cm), nên robot không chờ tay tới đó. Nếu chờ, vòng sửa
     dồn độ bù tới mức trần 10 cm, rồi tay vọt lên ở OVER và hụt xuống 3–4 cm ở DOWN.
   - DOWN chấp nhận lệch tới 5 cm: ở tư thế duỗi xa, ngón út có thể tì lên mặt bàn.
8. **Cúi chào, vẫy tay và chỉ đường** được bỏ qua khi tay đang cầm đồ.
9. **Tư thế tay khi đi (bổ sung 2026-12-17).**
   - Tư thế cất tay sau khi gắp là tư thế cao, gọi là tư thế "bàn": khớp vai và cổ tay xoắn 0,5–0,85 rad, chai cao
     khoảng 20 cm trên mặt bàn. Tư thế này chỉ dùng khi bước vào hoặc lùi ra khỏi bàn.
   - Bước LOWER_ARM: lùi ra khỏi bàn xong, robot đứng yên và hạ tay về tư thế "đi" (`WALK_REL`). Cánh tay trên buông gần
     thẳng, cẳng tay hướng ra trước, bàn tay nằm ngang để chai đứng thẳng, mọi khớp tay trong khoảng 0,65 rad quanh 0.
   - Bước RAISE_ARM: tới điểm trước bàn đích, robot nâng tay về tư thế "bàn" rồi mới bước vào. Ở tư thế "đi", đáy chai chỉ
     cao hơn mặt bàn vài cm.
   - Tay chuyển giữa hai tư thế bằng nội suy góc khớp trong 2 s, giữ ở mode `g1` (không bật teleop). Góc khớp của tư thế
     "đi" được tính bằng động học ngược ngay lúc chuyển. Trên đường chuyển, tay chỉ đi xuống và chai chỉ thẳng dần lên.
   - Kết quả: 6/6 chuyến khác nhau đạt, đặt lệch 0,3–2,8 cm. Khi đi, tay ở khoảng 37 cm phía trước và 17–20 cm trên hông,
     lắc khoảng ±2–3 cm.
10. **Một lệnh cho cả chuỗi.**
    - `fetch_object` nhận `location_id="Cho_Cu"`: mang chai về chỗ cũ, tức chỗ đặt gần nhất từ bảng điều khiển, hoặc chỗ
      trong `configs/manipulation.json`. Nếu chai đang ở đó, robot cầm lên rồi đặt lại đúng chỗ.
    - Tham số tuỳ chọn `from_location_id`: nếu chai không ở bàn đó, robot từ chối và nói chai đang ở đâu.
    - Robot luôn lấy chai ở bàn chai đang đứng, theo vị trí thật trong mô phỏng.
    - Bảng điều khiển có ô "Mang chai tới" (các bàn và "Về chỗ cũ"), nút "Bắt đầu mang chai", và dòng hiện bước đang chạy.
11. **Mang chai tới cho người nhận, không đặt xuống.**
    - Lệnh chat `deliver_object` (`object_id`, `location_id` là địa điểm bất kỳ: phòng họp, khu cafe, thang máy, sảnh, bàn
      ai đó…, `placement` tuỳ chọn) và `deliver_object_to_point` (`object_id`, `x`, `y`). Chuỗi: lấy chai ở bàn đang có
      chai (nếu tay chưa cầm), BACK_OFF, LOWER_ARM, GO_DELIVER (đi với tốc độ và tốc độ quay khi cầm đồ), OFFER: robot đứng
      yên, đưa tay ra tư thế "offer" (`OFFER_REL`, tay khoảng 45 cm phía trước hông) và cầm chai chờ. Lệnh kết thúc với
      "đang cầm chờ người nhận".
    - Lệnh chat `handover_object`: robot đứng yên, các ngón mở dần trong 0,6 s, người nhận cầm chai; tay lướt về tư thế
      buông trước lúc gắp, các ngón mở hết, cử chỉ giữ tay mờ dần trong 0,6 s rồi trả tay cho SONIC. Mất khoảng 4 s.
    - Trong mô phỏng không có người cầm thật: lúc tay mở, chai được coi là đã giao. Chai được dời ra ngoài văn phòng và chuyển
      sang nhóm hình học 5 (không vẽ, lidar và camera không thấy). Bảng điều khiển ghi "đã đưa cho người nhận". Đặt lại chai
      lên bàn ("Đặt chai") hoặc reset robot thì chai trở lại. Khi chai đã giao, lệnh lấy chai bị từ chối kèm hướng dẫn đó.
    - Robot đang cầm chai (sau khi mang tới) mà nhận `fetch_object` hoặc `deliver_object` mới thì hạ tay về tư thế "đi"
      rồi mang tiếp. Lệnh `navigate_to` hoặc `navigate_to_point` khi tay đang cầm bị từ chối, kèm gợi ý dùng
      `deliver_object`. Trên bảng điều khiển không thêm nút: bấm nút đi tới phòng khi tay đang cầm chai thì robot mang chai
      tới đó cho người nhận.
    - Kết quả chạy vòng kín, 6 kịch bản, tất cả đạt, không lỗi:
      - Khu cafe, cầm chờ 60 s rồi đưa chai.
      - Bàn anh Vũ.
      - Điểm (12.5, 16.0) ở hành lang.
      - Phòng họp 1 (robot dừng ngoài cửa), đưa chai, đặt lại chai lên bàn anh Phong, rồi mang tới thang máy.
      - Thang máy, rồi "về chỗ cũ": đặt lại đúng chỗ, lệch 1 mm.
      - Khu cafe, rồi mang tiếp sang phòng họp 3 và đưa chai.
    - Số đo:
      - Khi cầm chờ, tay lắc dưới 1 cm. Chai nghiêng 1–14° tuỳ lần, do chai xoay trong tay lúc đi.
      - Đưa chai mất 3,8–3,9 s, robot xê dịch 1–2 cm.
      - Sau khi đưa, tay về tư thế buông, lệch tối đa 0,18 rad.
      - Ở tốc độ mặc định 0,22 m/s (`configs/navigation_speed_v2.json`), chặng bàn anh Phong → phòng họp 1 mất 186 s,
        gần giới hạn 240 s của mỗi chặng. Giới hạn này chỉ là chốt chặn cuối, vì navigation tự báo khi dừng hoặc lỗi,
        nên đã nâng `TRIP_TIMEOUT_S` lên 600 s.
      - Chặng này đi qua cửa 2: robot qua vách khu làm việc ở y ≈ 16,5. Đường lập ra dài 36 m: từ bàn chéo xuống lối đi
        y ≈ 14, sang cửa 2, theo hành lang lên phía Bắc tới cửa phòng họp 1. Riêng thời gian đi tối thiểu ở 0,22 m/s đã là
        164 s. Cùng chặng, không cầm chai: RL mất 170 s, SONIC 172 s. SONIC mất thêm thời gian vì dừng và lập lại đường
        ở hành lang (đường bám bên phải, cách tường khoảng 0,6 m) và đứng khoảng 15 s ở một điểm rẽ. Đây là lỗi
        navigation có từ trước.

## 13. SONIC chỉ lo dáng đi, tay theo IK, tìm chai bằng RGB-D + YOLO (2026-12-18)

Hướng đã chốt: SONIC chỉ cho tư thế và dáng đi của mô hình. Tay phải chạy bằng động học ngược (IK) trên cả hai bộ điều
khiển. Vị trí chai đo bằng camera đầu, không lấy toạ độ cố định hay vị trí thật trong mô phỏng. Các mục 1, 4 (độ bù teleop)
và 7 (RAISE với teleop) của phần 12 không còn áp dụng.

1. **Tay phải dùng chung một bộ IK** ([ik_arm_grasp.py](../controllers/ik_arm_grasp.py)):
   - Bộ IK bình phương tối thiểu có giảm chấn, khởi động ấm mỗi bước điều khiển. Mỗi khớp đi tối đa 3 rad/s. Có thêm khâu
     tích phân sai số khớp, chỉ chạy khi tay gần như đứng yên.
   - Sau mỗi bước của bộ điều khiển, góc đích của 7 khớp tay được ghi đè trực tiếp, cộng phần bù trọng lực của tay và của
     chai (khi chai đã nhấc khỏi bàn). Khi đang cầm chai, độ cứng khớp tay tăng 3 lần.
   - SONIC: cùng góc đích đó được đưa vào chuyển động tham chiếu dưới dạng gesture, để SONIC giữ thăng bằng đúng với tư thế
     tay. Không dùng teleop nữa. Nếu chỉ đưa gesture, SONIC bám tay rất lỏng: lệch khớp 0,2–0,5 rad, bàn tay lệch 6–9 cm,
     hỏng 3/6 chuyến.
   - Khi cầm, cả hai bộ điều khiển giữ chai sát người (tư thế "bàn" 0,18 m, "đi" 0,25 m, "offer" 0,35 m phía trước hông).
     Với các tư thế cũ của SONIC teleop (0,30 / 0,38 / 0,45 m), dáng đi của SONIC làm chai trượt dần khỏi ngón tay, khoảng
     1–2 cm mỗi 100 s, và rơi ở 4/7 chuyến đưa chai đường dài. Tăng độ cứng khớp tay lên 5 lần hay đi chậm 0,25 m/s đều
     không đỡ. Giữ tay chỉ bằng gesture thì tệ hơn: chai trượt 4 cm trong 70 s. Cầm sát người: chính các chuyến đó đều
     qua, chai trượt dưới 2,2 cm.
   - SONIC còn kéo nhẹ 3 khớp cổ tay về 0 trong không gian rỗng của IK. Thiếu phần này, lời giải trôi dần: cổ tay gập tới
     −1,3 rad, hoặc khi lùi tay sau lúc đặt, tay kẹt cách điểm BACK 19–32 cm.
2. **Tìm chai bằng camera đầu** ([object_locator.py](../perception/object_locator.py), cấu hình
   [object_locator.json](../configs/object_locator.json)):
   - Phát hiện: YOLO11n huấn luyện sẵn trên COCO (lớp `bottle`), xuất ONNX ở 640 (`checkpoints/yolo/yolo11n_640.onnx`),
     chạy CPU. Có thể đổi sang ảnh phân đoạn của MuJoCo (bộ phát hiện lý tưởng) bằng `"detector": "segmentation"`.
   - Đo vị trí: lấy các điểm ảnh độ sâu ở dải cột giữa khung chai, chỉ giữ cụm gần nhất (bỏ mặt bàn và tường phía sau),
     chiếu ra toạ độ thế giới. Đỉnh chai là điểm cao nhất. Trục chai là trung bình các điểm thân chai đẩy lùi theo tia nhìn
     một đoạn bằng bán kính chai. Đáy chai bằng đỉnh trừ chiều cao chai. Kích thước chai lấy từ hồ sơ vật thể
     (`configs/manipulation.json`); vị trí là đo được.
   - Sai số so với vị trí thật trong mô phỏng: khoảng 1–3 mm, cả YOLO lẫn phân đoạn, với chai dời ±10 cm dọc bàn. Ở chỗ
     đứng gắp, camera không thấy chai (chai nằm dưới mép ảnh), nên phải nhìn từ xa hơn.
3. **Bước LOOK trong chuỗi lấy chai** ([fetch_task.py](../controllers/fetch_task.py)):
   - GO_PICK đi tới điểm nhìn, cách chỗ đứng gắp 0,60 m về phía sau (chai cách khoảng 1,0 m). Chỗ đứng tính theo nơi robot
     tin là chai đang ở: chỗ nó thấy hoặc đặt chai lần cuối, nếu không thì chỗ của chai trong cấu hình hoặc chỗ đặt từ bảng
     điều khiển.
   - LOOK: robot bước nốt vào điểm nhìn (điều hướng dừng trong dung sai riêng của nó), đứng yên 1 s, rồi chụp 3 khung cách
     nhau 0,2 s và lấy trung vị. Từ đó chỗ đứng và điểm gắp đều theo vị trí camera thấy. Nếu chai lệch xa đến mức điểm nhìn
     mới cách hơn 15 cm, robot đi lại tới đó và nhìn lần nữa (một lần). Không thấy chai trong 5 s thì báo "Camera không thấy
     Chai nước ở …".
   - Ở 0,40 m (điểm cũ), mép dưới ảnh cắt chân chai: độ tin cậy YOLO 0,4–0,7, có lần không thấy. Ở 0,60 m: 0,63–0,86 với
     cả RL và SONIC, ở bàn anh Phong lẫn bàn anh Vũ.
4. **Vào chỗ đứng:** chỉ chấp nhận khi chai (hoặc chỗ đặt) thật sự nằm trong tầm tay phải. Trước đây SONIC có lần đứng ở
   góc vùng chấp nhận, rồi lệnh đặt bị từ chối vì chỗ đặt ở 0,24 m bên phải. Số lần thử lại tăng từ 2 lên 3.

Kết quả chạy vòng kín (chai bị dời mà robot không được báo):

| Lượt | Kết quả |
|---|---|
| SONIC lấy chai bằng camera, bàn anh Phong → bàn anh Vũ → về chỗ cũ, chai dời 7–15 cm (7 lượt) | 7/7 đạt cả hai chặng (sau khi sửa điểm nhìn 0,60 m và điều kiện tầm tay) |
| RL, cùng kịch bản (5 lượt) | 4/5. Lượt hỏng: lúc đặt chai ở bàn anh Vũ, chỗ đặt chỉ cách 8,4 cm về bên phải (sát mép trong tầm tay), tay đưa ra đẩy RL xê dịch 7,7 cm. Đây là độ chính xác vào chỗ đứng của RL, có từ trước, chưa sửa |
| SONIC đưa chai cho người nhận: 2 chặng + trao chai (4 lượt, có 2 lượt trước đây rơi chai) | 4/4, chai trượt trong tay tối đa 0,9–2,2 cm |
| RL đưa chai cho người nhận (1 lượt) | 1/1 |
| Vị trí camera đo được so với vị trí thật | lệch 1–3 mm ở mọi lượt |

Vẫn dùng vị trí thật trong mô phỏng cho các bước kiểm tra, không dùng để nhắm: chai có trên bàn nào không khi nhận lệnh,
chai còn trong tay không, chai nằm thế nào trong tay sau khi nhấc (trên robot thật là việc của camera đầu), và chai đặt
xuống có đứng vững không.

Còn tồn tại (có từ trước, không thuộc phần cầm nắm): khi robot cách đích khoảng 0,15 m mà đích nằm lệch sang bên, hướng
đi đã bị khoá nên robot có thể đứng yên khoảng 15 s. Sau đó nó tự lập lại đường đi và vẫn tới nơi (gặp 1/10 lần).

[anchor]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp#L616-L695
[jointpos]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp#L740-L816
[vr3]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp#L1106-L1269
[registry]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp#L1691-L1798
[modefilter]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/src/g1_deploy_onnx_ref.cpp#L2025-L2140
[params]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/policy_parameters.hpp#L67-L97
[defaults]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/input_interface.hpp#L176-L215
[zmqhdr]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/zmq_manager.hpp#L1-L40
[zmqswitch]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/zmq_manager.hpp#L587-L671
[zmqfields]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/zmq_manager.hpp#L781-L798
[ros2hdr]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/ros2_input_handler.hpp#L1-L40
[ros2wrist]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/ros2_input_handler.hpp#L371-L505
[kbd]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/input_interface/keyboard_handler.hpp#L363-L378
[trainpos]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic/envs/manager_env/mdp/observations.py#L1348-L1363
[trainorn]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic/envs/manager_env/mdp/observations.py#L1430-L1442
[motionyaml]: https://github.com/quyhuyhp123/g1-pickup-bottle-simulation/blob/7db003217a5a60a361ee1eec74ac9c5d900040a2/gear_sonic/config/manager_env/commands/terms/motion.yaml#L47-L49
