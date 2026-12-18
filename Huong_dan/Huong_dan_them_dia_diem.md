# Hướng dẫn thêm địa điểm mới cho robot

Tài liệu này hướng dẫn cách thêm một địa điểm mới để robot tự tìm đường tới khi được ra lệnh trong Chat UI. Ví dụ: bàn của một người, máy in, quầy lễ tân hay một phòng mới.

Ví dụ xuyên suốt tài liệu là **bàn anh Phong** (`Ban_Anh_Phong`), đã có sẵn trong dự án.

---

## 1. Tổng quan

Thêm địa điểm chủ yếu là **sửa cấu hình**, không phải viết code điều hướng. Robot tự lập đường đi trên bản đồ quét từ cảnh MuJoCo.

| # | File | Nội dung khai báo | Bắt buộc |
|---|---|---|---|
| 1 | [configs/semantic_zones.json](../configs/semantic_zones.json) | Vị trí và hướng robot đứng khi tới nơi | ✓ |
| 2 | [configs/patrol_routes.json](../configs/patrol_routes.json) | Node toạ độ tương ứng (phải trùng toạ độ ở bước 1) | ✓ |
| 3 | [configs/semantic_locations.json](../configs/semantic_locations.json) | Tên hiển thị và các tên gọi khác (alias) | ✓ |
| 4 | [agent/tools.py](../agent/tools.py) và [agent/llm_agent.py](../agent/llm_agent.py) | Báo cho LLM biết có địa điểm mới | ✓ |
| 5 | [controllers/mujoco_panel.py](../controllers/mujoco_panel.py) | Nút bấm nhanh trên panel mô phỏng | Tuỳ chọn |

Thứ tự kiểm tra khi chương trình khởi động: bước 2 phải khớp với bước 3, nếu không chương trình báo lỗi ngay. Vì vậy hãy làm đủ cả 4 bước rồi mới chạy.

---

## 2. Chọn loại địa điểm

| Loại (`kind`) | Dùng cho | Ví dụ có sẵn | Robot dừng ở đâu |
|---|---|---|---|
| `point` | Một vị trí cố định | Thang máy, Sảnh chính, bàn anh Phong | Đúng toạ độ khai báo, quay đúng hướng khai báo |
| `room` | Một phòng có cửa thông ra hành lang | Phòng họp 1–5, Phòng Debug | Code tự tìm cửa: đứng ngoài cửa (mặc định) hoặc vào trong phòng |

**Gần như mọi trường hợp mới (bàn, máy in, tủ…) đều dùng loại `point`.** Loại `room` khó hơn, xem [mục 8](#8-thêm-phòng-mới-loại-room).

---

## 3. Xác định toạ độ

### 3.1. Hệ toạ độ bản đồ

- Đơn vị là mét. **x tăng về phía Đông (phải)**, **y tăng về phía Bắc (lên trên)** khi nhìn bản đồ từ trên xuống.
- Hướng robot khi tới nơi (`arrival_heading_rad`), tính bằng radian:

| Robot quay mặt về | Giá trị |
|---|---|
| Đông (+x) | `0` |
| Bắc (+y) | `1.5708` |
| Tây (−x) | `3.14159` |
| Nam (−y) | `-1.5708` |

### 3.2. Tìm toạ độ đồ vật

Vị trí bàn ghế, tường được khai báo trong [controllers/mujoco_scene.py](../controllers/mujoco_scene.py), hàm `build()`. Ví dụ, 3 bàn gỗ đặt tại x = −9.45, y = 8.34 / 12.46 / 16.58.

### 3.3. Chọn điểm đứng

- Robot có bán kính an toàn khoảng **0,32 m**. Điểm đứng nên cách mép đồ vật khoảng **0,6–0,8 m**.
- Ví dụ bàn anh Phong: mép phía Đông của bàn ở x = −8.90, nên điểm đứng là **(−8.2; 16.58)**, quay mặt về Tây (`3.14159`) để nhìn vào người ngồi.

### 3.4. Kiểm tra điểm đứng trước khi khai báo

Lưu đoạn sau thành một file tạm, ví dụ `check_point.py` (đừng lưu trong dự án), rồi chạy `python check_point.py` từ thư mục gốc dự án:

```python
import sys; sys.path.insert(0, ".")
import mujoco
from controllers.mujoco_scene import SCENE_XML, load_scene_model
from navigation.free_space import FreeSpace
from navigation.semantic_zones import SemanticZoneMap
from navigation.semantic_zone_check import reachable_fn

m = load_scene_model(SCENE_XML); d = mujoco.MjData(m); mujoco.mj_forward(m, d)
fs = FreeSpace.from_mujoco(m, d, z_range=(0.06, 1.9))
zm = SemanticZoneMap(fs, 0.32)
reach = reachable_fn(zm, fs)

p = (-8.2, 16.58)   # <-- điểm cần kiểm tra
print("khoảng trống:", round(fs.clearance(p), 2), "m")
print("thuộc vùng:", zm.locate(p)["display_name"])
print("đi tới được từ thang máy:", reach(p))
```

Điểm đạt yêu cầu khi **khoảng trống ≥ 0,4 m** và **đi tới được = True**.

---

## 4. Các bước thêm địa điểm loại `point`

### Bước 1: `configs/semantic_zones.json`

Thêm một phần tử vào cuối mảng `"zones"`. Nhớ thêm dấu phẩy sau phần tử đứng trước nó.

```json
{
  "zone_id": "Ban_Anh_Phong",
  "display_name": "Bàn anh Phong",
  "kind": "point",
  "default_placement": "outside_door",
  "greet_on_arrival": false,
  "point": [-8.2, 16.58],
  "arrival_heading_rad": 3.14159
}
```

| Trường | Ý nghĩa |
|---|---|
| `zone_id` | Mã địa điểm: không dấu, không cách, nối bằng `_`. Phải **giống hệt** `location_id` ở bước 3. |
| `display_name` | Tên tiếng Việt hiển thị cho người dùng. |
| `point` | Toạ độ `[x, y]` nơi robot đứng. |
| `arrival_heading_rad` | Hướng robot quay mặt khi tới nơi (bảng ở mục 3.1). |
| `greet_on_arrival` | Để `false`. Giá trị `true` dành cho cửa phòng họp (robot bước sang mép cửa, cúi chào, mời khách vào). |

### Bước 2: `configs/patrol_routes.json`

Thêm một node vào mục `"nodes"`, với toạ độ **giống hệt** `point` ở bước 1:

```json
"DESK_PHONG": [-8.2, 16.58]
```

Bước này bắt buộc: khi khởi động, chương trình kiểm tra mỗi địa điểm phải có node tồn tại với toạ độ khớp chính xác. Chỉ cần thêm node, **không cần** thêm route.

### Bước 3: `configs/semantic_locations.json`

Thêm một phần tử vào cuối mảng:

```json
{
  "location_id": "Ban_Anh_Phong",
  "display_name": "Bàn anh Phong",
  "target_node": "DESK_PHONG",
  "aliases": ["anh Phong", "chỗ anh Phong", "bàn Phong"],
  "description": "Bàn làm việc của anh Phong (Khu Làm việc, phía Tây)",
  "position": [-8.2, 16.58],
  "available": true
}
```

| Trường | Ý nghĩa |
|---|---|
| `location_id` | Trùng `zone_id` ở bước 1. |
| `target_node` | Tên node ở bước 2. |
| `aliases` | Các cách người dùng hay gọi địa điểm này. |
| `position` | Trùng toạ độ ở bước 1 và bước 2. |
| `available` | `true` hoặc `false` (viết thường, không có dấu nháy). |

**Quy tắc đặt alias:**

- Chương trình **bỏ dấu và không phân biệt hoa thường** khi so tên: "Chỗ anh Phong" và "cho anh phong" được coi là một.
- Mọi tên và alias của **tất cả** địa điểm phải là duy nhất sau khi bỏ dấu. Nếu trùng, chương trình báo lỗi khi khởi động.
- **Không dùng tên người đứng trơn** như "Phong": bỏ dấu đi thì nó trùng với "phòng", dễ gây nhầm. Hãy dùng "anh Phong", "chỗ anh Phong".

### Bước 4: báo cho LLM

Danh sách mã địa điểm mà LLM được phép chọn tự lấy từ `semantic_locations.json`. Tuy nhiên có 2 đoạn văn bản đang **liệt kê cứng** tên địa điểm, cần thêm mã mới vào cả hai:

**a) [agent/tools.py](../agent/tools.py)**, mô tả tool `navigate_to_location`:

```python
'Đi tới địa điểm được yêu cầu (Phong_Hop_1…Phong_Hop_5, Phong_Debug, Khu_Lam_Viec, Khu_Vuc_Cafe, Phong_Phu, Hanh_Lang, Sanh_Chinh, Thang_May, '
'Ban_Anh_Phong, Ban_Anh_Vu, Ban_Anh_Khoi). '
```

**b) [agent/llm_agent.py](../agent/llm_agent.py)**, system prompt `SYSTEM`:

```python
'Bàn làm việc riêng: Ban_Anh_Phong (anh Phong), Ban_Anh_Vu (anh Vũ), Ban_Anh_Khoi (anh Khôi); khi người dùng muốn tới chỗ/gặp '
'một người (vd "đến chỗ anh Phong", "dẫn khách tới bàn anh Vũ"), gọi navigate_to_location với bàn của người đó, không truyền placement. '
```

Lưu ý khi sửa code Python:

- Mỗi dòng là một chuỗi đặt trong dấu nháy đơn `'...'`. Python tự nối các chuỗi đứng liền nhau.
- Giữ **dấu cách ở cuối** mỗi chuỗi, để các câu không bị dính vào nhau.
- Không xoá dấu ngoặc `(` `)` bao quanh cả khối.

Nếu địa điểm mới **không phải** bàn của một người (ví dụ máy in), chỉ cần thêm mã vào đoạn (a). Ở đoạn (b), thêm mã vào câu liệt kê "Có 5 phòng họp … Thang_May".

**Chỉ đường** (tool `give_directions`: robot đứng tại chỗ, giơ tay chỉ và nói đường đi) dùng chung danh sách địa điểm này, nên địa điểm mới tự hỏi đường được ngay, không phải sửa gì thêm. Khi tới nơi, câu "… ở bên tay trái/phải" được tính từ `arrival_heading_rad` ở Bước 1, vì vậy hãy đặt hướng đó **quay mặt vào đồ vật** (bàn, máy in…).

### Bước 5 (tuỳ chọn): nút bấm trên panel

Muốn có nút bấm nhanh trên panel mô phỏng, thêm một dòng cạnh nút "Khu Làm việc" trong [controllers/mujoco_panel.py](../controllers/mujoco_panel.py):

```python
ttk.Button(extra_row, text="Bàn anh Phong", command=lambda: self._go_room("Ban_Anh_Phong", None)).pack(side="left", expand=True, fill="x", padx=2)
```

---

## 5. Kiểm tra sau khi thêm

Chạy lần lượt từ thư mục gốc dự án:

```powershell
# 1. Kiểm tra tĩnh (~5 giây): zone, cửa, điểm đích có va chạm không, có đi tới được không
python scripts/validate_semantic_zones.py --no-sim

# 2. Cho robot đi thật trong mô phỏng tới địa điểm mới, đo sai số khi dừng (xem lưu ý bên dưới)
python scripts/validate_semantic_zones.py --only Ban_Anh_Phong

# 3. Test tự động (máy chưa cài pytest nên dùng unittest)
python -m unittest tests.test_semantic_zone_accuracy tests.test_semantic_navigation tests.test_agent_integration tests.test_chat_ui_tool_calls
```

- Ở lệnh 1, mục `"targets"` phải có `passed` bằng `total`.
- Lệnh 2 chỉ chạy các chuyến có trong danh sách `TRIPS` ở đầu file [scripts/validate_semantic_zones.py](../scripts/validate_semantic_zones.py). Với địa điểm mới, thêm một dòng vào danh sách đó trước, ví dụ `("Ban_Anh_Phong", None, *ENTRY),` (xuất phát từ thang máy). Nếu không, lệnh 2 sẽ không chạy chuyến nào.
- Ở lệnh 3, kết quả cuối phải là `OK`.

Cuối cùng, mở mô phỏng và Chat UI (xem [Instructions_for_Running_project.md](Instructions_for_Running_project.md)), rồi thử các câu như *"đến chỗ anh Phong"*, *"dẫn khách tới bàn anh Phong"*.

---

## 6. Lỗi thường gặp

| Thông báo lỗi / hiện tượng | Nguyên nhân | Cách sửa |
|---|---|---|
| `Invalid semantic waypoint: <mã>` | Thiếu node ở bước 2, hoặc toạ độ node khác `position` ở bước 3 | Thêm node, chép đúng toạ độ ở cả 3 nơi |
| `Duplicate or empty location name: <tên>` | Alias trùng với tên hoặc alias của địa điểm khác (sau khi bỏ dấu) | Đổi alias cho khác đi |
| `Unknown location: <tên>` | Tên người dùng gõ không có trong `aliases` | Thêm alias |
| Lỗi đọc JSON khi khởi động | Thiếu hoặc thừa dấu phẩy, sai dấu ngoặc | Kiểm tra bằng `python -c "import json;json.load(open('configs/semantic_zones.json',encoding='utf-8-sig'))"` (thay tên file tương ứng) |
| LLM trả lời nhưng robot không đi | Bỏ sót bước 4, LLM không biết mã địa điểm | Thêm mã vào `tools.py` và `llm_agent.py` |
| Robot tới đúng chỗ nhưng không quay đúng hướng | Có trong `semantic_locations.json` nhưng **thiếu** trong `semantic_zones.json`, nên robot chỉ đi tới node mà không biết `arrival_heading_rad` | Thêm zone ở bước 1 |
| Kiểm tra tĩnh báo `collision_free: false` | Điểm đứng quá sát đồ vật hoặc tường | Lùi điểm ra xa thêm khoảng 0,2 m rồi kiểm tra lại (mục 3.4) |
| Sửa file nhưng chương trình không nhận | File chưa được lưu, hoặc mô phỏng đang chạy | Lưu file (Ctrl+S) rồi khởi động lại mô phỏng và Chat UI |

---

## 7. Đổi chỗ hoặc xoá địa điểm

- **Đổi chỗ** (ví dụ anh Phong chuyển bàn): sửa toạ độ ở **cả 3 nơi**: `point` (bước 1), node (bước 2) và `position` (bước 3). Không cần sửa code.
- **Tạm ngừng**: đặt `"available": false` trong `semantic_locations.json`. Robot sẽ từ chối đi tới địa điểm đó.
- **Xoá hẳn**: xoá mục tương ứng ở cả 4 bước.

Nếu có thay đổi đồ đạc trong cảnh (`mujoco_scene.py`), phải dựng lại file cảnh rồi kiểm tra lại các điểm đứng:

```powershell
python controllers/mujoco_scene.py
python scripts/validate_semantic_zones.py --no-sim
```

---

## 8. Thêm phòng mới (loại `room`)

Chỉ dùng khi thêm một **phòng thật** có cửa mở ra hành lang. Khai báo hình chữ nhật của phòng thay cho toạ độ:

```json
{
  "zone_id": "Phong_Moi",
  "display_name": "Phòng mới",
  "kind": "room",
  "default_placement": "outside_door",
  "greet_on_arrival": false,
  "rects": [[x_min, y_min, x_max, y_max]]
}
```

Điều kiện để code tự tìm được cửa:

1. Phòng phải có thật trong cảnh MuJoCo, tức là tường và cửa đã có trong `mujoco_scene.py`.
2. Mỗi cạnh của hình chữ nhật phải nằm **đúng trên đường tâm tường**. Kiểm tra tĩnh (mục `edges`) sẽ báo nếu lệch.
3. Phòng phải có **cạnh chung với hành lang** (`Hanh_Lang`), và cửa nằm trên cạnh đó.

Các bước 2–4 làm giống loại `point`. Riêng `position` và node dùng một điểm ngay trước cửa phòng.

Robot hỗ trợ 2 kiểu dừng: đứng **ngoài cửa** (mặc định) và **vào trong** (khi người dùng nói "vào trong phòng…"). Đặt `"greet_on_arrival": true` nếu muốn robot cúi chào và mời khách vào, giống phòng họp. Khi đó robot sẽ không bao giờ tự vào trong nếu không được yêu cầu rõ ràng.

Chi tiết về cách tìm cửa và lập đường đi, xem [SEMANTIC_ZONES_AND_PATHFINDING.md](../SEMANTIC_ZONES_AND_PATHFINDING.md).
