# Cơ chế `FreeSpace`, `semantic_zones` và Thuật toán Tự động Dò đường

Tài liệu giải thích ngắn gọn cách robot Unitree G1 hiểu không gian văn phòng, tự tìm cửa phòng và tự lập đường đi trong mô phỏng MuJoCo mà không cần cắm waypoint hay vẽ tuyến thủ công.

---

## Tổng quan luồng hoạt động

Có thể hình dung 3 thành phần này như một hệ thống dẫn đường nội bộ trong văn phòng:

- **`FreeSpace`** — Bản vẽ mặt bằng sàn trống: biết chính xác chỗ nào có tường/bàn ghế, chỗ nào robot đi lọt.
- **`semantic_zones`** — Lớp dán nhãn vùng ngữ nghĩa: biết phòng nào nằm ở đâu, tự tìm vị trí cửa và chốt tọa độ đích theo tên gọi.
- **Bộ tự dò đường (`free_trip` + `corridor_lanes`)** — Thuật toán vẽ đường ngắn nhất, tránh vật cản, đi bám làn bên phải hành lang và bo cua mượt.

```mermaid
flowchart LR
    C["Lệnh người dùng<br/>(vd: 'trước cửa Phòng Debug')"] --> SZ["semantic_zones<br/>Chốt điểm đích (x, y, hướng)"]
    FS["FreeSpace (lưới 4 cm)<br/>Bản đồ sàn trống & khoảng cách tường"] --> SZ
    FS --> FP["Dijkstra (lưới 10 cm)<br/>Tìm đường ngắn nhất an toàn"]
    OBS["Vật cản từ Lidar + Camera<br/>(Local Costmap)"] --> FP
    SZ --> FP
    FP --> SM["Làm mượt (smooth)<br/>Bỏ đoạn răng cưa"]
    SM --> CL["CorridorLanes + Bo cua<br/>Đi làn phải · cung R = 0.3–0.6 m"]
    CL --> G1["Robot G1 di chuyển"]
```

---

## 1. `FreeSpace` — Bản đồ sàn trống ([navigation/free_space.py](navigation/free_space.py))

Thay vì dùng dữ liệu vị trí ẩn trong mô phỏng, khi khởi động hệ thống quét một lần toàn bộ hình học tĩnh của văn phòng (`FreeSpace.from_mujoco`) — gồm tường, vách kính, khung cửa, bàn ghế cố định trong dải chiều cao `0.06–1.9 m` — rồi chuyển thành **lưới ô vuông `4 cm × 4 cm`**.

- **Phân biệt trống / chiếm:** ô nào chạm vào tường hoặc đồ đạc cố định bị đánh dấu là *chiếm*; phần sàn còn lại là *trống*. Người đi bộ và thùng hàng di động không đưa vào bản đồ này mà xử lý riêng ở lớp cảm biến động.
- **Tính sẵn khoảng cách tới vật cản (`distance_transform_edt`):** mỗi ô trống lưu luôn khoảng cách (tính bằng mét) tới mép tường gần nhất. Nhờ đó, hàm `clear(p, r)` kiểm tra gần như tức thời xem tại điểm `p` có đặt lọt vòng tròn an toàn của robot hay không.
- **Bán kính an toàn của robot (`0.38 m`):** tổng hợp từ bán kính thân robot `0.28 m` + độ lắc khi bước `0.04 m` + sai số vị trí `0.02 m` + biên dự phòng `0.04 m`.

---

## 2. `semantic_zones` — Vùng ngữ nghĩa & Tự dò cửa

Bản đồ ngữ nghĩa gồm 2 file chính:
- Cấu hình vùng: [configs/semantic_zones.json](configs/semantic_zones.json)
- Xử lý hình học: [navigation/semantic_zones.py](navigation/semantic_zones.py)

Lưu ý đây là **thuật toán hình học thuần** (không dùng AI/ML), chạy dưới `1 ms` và cho kết quả cố định, kiểm chứng được.

### 2.1 Khai báo vùng màu thay vì cắm waypoint tay
Mỗi khu vực trong văn phòng (`Hành lang`, `Phòng họp 1–5`, `Phòng Debug`, `Khu Làm việc`, `Khu vực Cafe`, `Phòng trống`) chỉ cần khai báo bằng một hoặc vài hình chữ nhật `[x0, y0, x1, y1]`, kèm hai thuộc tính:
- `default_placement`: mặc định dừng ngoài cửa (`outside_door`) hay đi vào trong (`inside`).
- `greet_on_arrival`: chỉ bật `true` cho **Phòng họp 1–5** để tự động bước ngang cúi chào khách.

### 2.2 Thuật toán tự dò cửa phòng (`_detect_all_doorways`)
1. Tìm tất cả các **cạnh tiếp giáp** giữa khung hình chữ nhật của từng phòng và khung của `Hành lang` (`_shared_edges`).
2. Quét dọc theo từng cạnh chung với bước lấy mẫu `4 cm`, kiểm tra trên `FreeSpace` xem ô đó có đủ khoảng trống cho thân robot đi lọt hay không.
3. Những đoạn liên tiếp không bị tường chắn sẽ được gom thành **1 cửa phòng**, tự động tính ra:
   - **Tâm cửa `(cx, cy)`**
   - **Độ rộng cửa**
   - **Vector hướng mở ra hành lang `(nx, ny)`**

Nhờ cơ chế này, hệ thống không cần khai báo thủ công tọa độ cửa hay cắm chấm waypoint xanh; nếu đổi vị trí cửa trên mặt bằng chỉ cần quét lại `FreeSpace`.

### 2.3 Quy đổi tên địa điểm sang điểm đích (`resolve_goal`)

| Kiểu yêu cầu (`placement`) | Cách tính điểm đích | Ví dụ |
|---|---|---|
| `outside_door` (đứng trước cửa) | Lấy tâm cửa, đẩy thẳng ra phía hành lang `0.85 m` (tự rút gọn `0.72 → 0.60 → 0.48 m` nếu hành lang hẹp) và xoay mặt quay vào cửa | *"Đứng trước cửa Phòng Debug"*, *"Đưa khách tới Phòng họp 3"* |
| `inside` (đi vào trong phòng) | Quét lưới điểm `20 cm` bên trong hình chữ nhật phòng (`_pick_inside_spot`), chấm điểm ưu tiên vị trí rộng rãi, tránh kẹt góc và cách cửa khoảng `1.8 m` | *"Đi vào trong Phòng Debug"*, *"Vào Khu Cafe"* |
| `corridor` (ra hành lang) | Nếu đang ở trong phòng thì dẫn ra ngay ngoài cửa phòng đó; ngược lại chọn điểm trống gần nhất trên hành lang | *"Đi ra hành lang"* |

Ngoài ra, hàm `locate(xy)` kiểm tra tọa độ hiện tại của robot rơi vào hình chữ nhật nào (hoặc có đứng trong bán kính `1.6 m` trước cửa phòng nào không) để trả lời chính xác câu hỏi *"Robot đang ở đâu?"*.

### 2.4 Độ chính xác đã đo kiểm trong mô phỏng
- Tự dò đúng **10/10 cửa phòng**, không phát hiện nhầm, sai số tâm cửa **0–1 cm**.
- Sai số dừng thực tế qua 16 chuyến kiểm thử: trung bình **7.5 cm**, lớn nhất **10.9 cm** (dưới ngưỡng `16 cm`), độ lệch hướng **≤ 3°**.

---

## 3. Thuật toán Tự động Dò đường ([navigation/free_trip.py](navigation/free_trip.py) & [navigation/corridor_lanes.py](navigation/corridor_lanes.py))

Khi đã biết vị trí robot hiện tại và điểm đích từ `semantic_zones`, hàm `plan_free_trip()` tự lập lộ trình qua 5 bước:

### Bước 1 — Thoát góc sát tường nếu cần (`ESCAPE`)
Nếu robot đang đứng quá sát tường (vùng an toàn `0.38 m` chạm tường nhưng thân thật vẫn cách tường > `10 cm`), thuật toán tự thêm một đoạn `ESCAPE` ngắn đi chậm ra chỗ thoáng trước khi lập đường chính.

### Bước 2 — Xử lý vật cản động theo 3 mức ưu tiên
Trước khi chạy tìm đường, hệ thống thử lần lượt 3 bản đồ để đảm bảo vừa lịch sự vừa không bỏ cuộc sớm:
1. **Bản đồ có vật cản + vùng đệm rộng (`inflate`):** cộng thêm biên an toàn quanh người (`+0.75 m` khi vòng tránh) và đồ vật (`+0.2 m`) để ưu tiên vòng rộng.
2. **Bản đồ có vật cản nguyên bản:** dùng khi lối đi hơi hẹp nhưng vẫn đủ lọt an toàn.
3. **Bản đồ tĩnh (bỏ qua vật cản tạm thời):** khi đường bị chặn kín hoàn toàn, robot vẫn đi tới gần điểm bị chắn rồi dừng ở khoảng cách an toàn (`~1.5 m` trước người, `~1.2 m` trước thùng) để xin nhường đường hoặc nhờ dời vật.

### Bước 3 — Tìm đường ngắn nhất bằng Dijkstra (`FreeSpacePlanner`)
- Chạy thuật toán **Dijkstra** (SciPy `csgraph`) trên lưới độ phân giải `10 cm`.
- Các ô sát tường được gán chi phí cao hơn (`×1.3`) và chặn cắt góc chéo sát mép tường, nên đường tìm ra tự nhiên ưu tiên đi vào giữa lối đi thoáng.

### Bước 4 — Làm mượt đường đi (`smooth`)
Đường Dijkstra trên lưới ô vuông thường có dạng bậc thang; hàm `smooth()` nối thẳng các điểm trung gian nếu đoạn nối vượt qua kiểm tra va chạm chính xác, tạo ra chuỗi đoạn thẳng gọn gàng.

### Bước 5 — Nắn vào làn bên phải & Bo tròn góc cua (`CorridorLanes` + `round_corners`)
- **Đi làn bên phải hành lang:** trên các đoạn hành lang đã cấu hình, đường đi được nắn thẳng bám sát tường bên tay phải theo chiều di chuyển (cách tường ~`10 cm` ở tốc độ chậm và tự mở rộng lên tới ~`25 cm` khi chạy nhanh). Vào/ra làn thực hiện vuông góc, không cắt chéo. Nếu làn phải đang bị người hoặc thùng chắn thì tự động nhường lại đường vòng của Dijkstra.
- **Bo cua mượt:** các góc gãy được thay bằng cung tròn bán kính `0.3–0.6 m` (đã kiểm va chạm) giúp robot rẽ liên tục thay vì phải dừng hẳn tại góc mới xoay.

---

## 4. Ví dụ minh họa một lệnh thực tế

**Trường hợp 1 — *"Đứng trước cửa Phòng Debug"*:**
1. `semantic_zones` tra `Phong_Debug` + `outside_door` → lấy cửa tự dò hướng ra hành lang → chốt đích `(10.65, 3.52)`, quay mặt vào cửa phòng.
2. `plan_free_trip` chạy Dijkstra trên `FreeSpace` từ chỗ robot đang đứng tới `(10.65, 3.52)`, nắn theo làn phải và bo cua.
3. Robot đi tới dừng đúng ngoài hành lang trước cửa (không đi vào phòng, không cúi chào).

**Trường hợp 2 — *"Đưa khách tới Phòng họp 3"*:**
1. `semantic_zones` tra `Phong_Hop_3` + `outside_door` (mặc định, `greet_on_arrival = true`) → chốt tọa độ ngay trước cửa Phòng họp 3.
2. `plan_free_trip` lập đường bám làn phải dọc hành lang chính rồi rẽ trái vào hành lang Bắc. Nếu gặp người đứng chắn giữa đường, bộ nhận thức cập nhật costmap và gọi lại `plan_free_trip` để vòng tránh.
3. Khi tới đúng cửa Phòng họp 3, bộ chào đón (`ArrivalGreeting`) tự động bước ngang ra mép cửa phải `+50 cm`, xoay ngang, cúi chào và gửi lời mời khách vào phòng.

---

## 5. Bảng tra nhanh mã nguồn liên quan

| Thành phần | File | Hàm / Class chính |
|---|---|---|
| Bản đồ sàn trống & Dijkstra | [navigation/free_space.py](navigation/free_space.py) | `FreeSpace.from_mujoco`, `clear`, `FreeSpacePlanner.flood`, `path`, `smooth` |
| Phân vùng & tự dò cửa | [navigation/semantic_zones.py](navigation/semantic_zones.py) | `SemanticZoneMap._detect_all_doorways`, `resolve_goal`, `locate` |
| Cấu hình vùng & làn phải | [configs/semantic_zones.json](configs/semantic_zones.json) | `zones`, `corridor_lanes` |
| Lập kế hoạch chuyến đi tự do | [navigation/free_trip.py](navigation/free_trip.py) | `plan_free_trip`, `inflate` |
| Làn phải & bo cua | [navigation/corridor_lanes.py](navigation/corridor_lanes.py) | `CorridorLanes.apply`, `round_corners` |
| Điều phối & lập lại đường | [navigation/multi_route_controller.py](navigation/multi_route_controller.py) | `navigate_to_location`, `plan_goal`, `replan_free` |
