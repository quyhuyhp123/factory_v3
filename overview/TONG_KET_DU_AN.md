# Tổng kết dự án Unitree G1: các thành phần đã tích hợp

Tài liệu gồm 5 phần lớn đã tích hợp vào robot G1 trong mô phỏng MuJoCo. Mỗi phần nêu nó **làm được gì cho robot** và có **hình ảnh lúc chạy thật**. Toàn bộ ảnh nằm trong thư mục `overview/images/`.

```mermaid
flowchart LR
    U["Người dùng"] --> A["1. AI Agent + Chat UI"]
    A --> F["2. Hàm điều khiển & sự kiện"]
    F --> M["5. Bản đồ semantic"]
    M --> N["Lập đường"]
    Y["3. Nhận diện vật thể"] --> D["4. Né vật cản động"]
    N --> D --> R["Robot G1"]
    R -. sự kiện .-> A
```

---

## 1. Tích hợp AI Agent (Hybrid AI Agent + Chat UI)

### Tác dụng đối với robot
- **Ra lệnh bằng tiếng Việt tự nhiên.** Ví dụ: "đưa khách tới phòng họp 3", "vào trong phòng Debug", "robot đang ở đâu, thấy gì?". Agent hiểu câu và tự chọn đúng hàm điều khiển.
- **Chọn được model:** Gemini (cloud) hoặc Qwen chạy local qua Ollama.
- **Kết nối an toàn với robot** qua Robot Bridge HTTP, chỉ nghe nội bộ trên máy (`127.0.0.1:8765`).
  - Lệnh trùng hoặc lệnh dựa trên trạng thái cũ bị chặn.
  - Bấm STOP thì mọi lệnh đang chờ bị hủy.
  - Lệnh gửi lúc robot đang bận (đang đi, đang chào) được giữ lại, đến khi robot đứng yên thì thực hiện.
- **Một giao diện duy nhất cho người vận hành:**
  - xem trạng thái, vị trí và đích đến của robot;
  - đọc lời robot nói;
  - bấm nút nhanh: tuần tra từng phòng, về thang máy, STOP, thêm/bỏ người hoặc thùng hàng để thử.

### Hình ảnh khi tích hợp
![Chat UI](images/00_chat_ui.png)

*Chat UI lúc chạy cùng mô phỏng: bấm "Phòng 3", robot đi tới cửa Phòng họp 3. Trên đường, robot chào người đứng chắn và đi vòng ("Xin chào anh/chị! Anh/chị vui lòng đứng yên…"), cảm ơn, báo đã đến nơi, rồi mời khách vào phòng.*

---

## 2. Hàm điều khiển và hàm sự kiện của robot

### Tác dụng đối với robot
**Hàm điều khiển** là những việc agent có thể yêu cầu robot làm:

| Hàm | Robot làm gì |
|---|---|
| `navigate_to_location` | Đi tới địa điểm theo tên: đứng trước cửa, vào trong phòng, hoặc ra hành lang |
| `navigate_to_point` | Đi tới một toạ độ bất kỳ, tự lập đường và tự né |
| `start_patrol` | Tuần tra tới cửa phòng họp 1–5 |
| `return_to_elevator` | Về thang máy hoặc dẫn khách về thang máy |
| `describe_surroundings` | Trả lời robot đang ở đâu, thấy người/vật gì, cách bao xa, ở hướng nào |
| `bow_greet` | Cúi chào và đưa tay chào tại chỗ |
| `robot_status`, `check_meeting_rooms` | Xem trạng thái robot và phòng |
| `stop` | Dừng robot |

Ngoài ra: đổi tốc độ khi đang chạy (0.12–1.0 m/s). Khi lái tay, robot vẫn **tự phanh** trước tường, vật hoặc người.

**Hàm sự kiện** giúp robot "lên tiếng" khi có tình huống. Câu nói hiện trên Chat UI:

| Tình huống | Robot nói |
|---|---|
| Người đứng chắn hết lối | "Xin anh/chị nhường đường giúp tôi ạ!" |
| Đi vòng qua người | "Anh/chị vui lòng đứng yên giúp tôi một chút, tôi sẽ đi vòng qua ạ." |
| Người đang đi tới | "Mời anh/chị đi trước ạ." |
| Vật chắn hết lối | "Phía trước có thùng hàng chắn hết lối đi… Ai đó có thể dời giúp tôi được không ạ?" |
| Đường thông | "Cảm ơn anh/chị ạ!" |
| Tới nơi | "Chúng ta đã đến Phòng họp 3." |
| Chờ quá lâu / lỗi an toàn | Báo đường bị chặn hoặc lý do dừng |

Mỗi loại câu có thời gian chờ trước khi nói lại, để robot không lặp một câu liên tục.

### Hình ảnh khi tích hợp
Chuỗi sự kiện thật trong ảnh Chat UI ở mục 1: **đi vòng → cảm ơn → đã đến → mời vào**.

---

## 3. Nhận diện vật thể: camera + YOLO + lidar

### Tác dụng đối với robot
- **Robot "nhìn thấy" người và vật cản** bằng cảm biến của chính nó, không đọc vị trí có sẵn từ mô phỏng.
  - Camera RGB-D trên đầu (thay cho D435i) cho ảnh màu và độ sâu.
  - Lidar 360° (thay cho Livox MID-360).
- **Biết vật đó là gì và ở đâu.**
  - YOLO nhận diện 4 loại: người, ghế, bàn, thùng hàng.
  - Ảnh độ sâu cho biết khoảng cách thật tới từng vật.
- **Costmap cục bộ 10×10 m quanh robot.**
  - Điểm lidar và camera được gộp thành bản đồ ô trống/ô có vật, xung quanh vật có vùng đệm an toàn.
  - Vật bị dời đi thì tự biến mất khỏi bản đồ sau vài giây.
- **Theo dõi vật cản theo thời gian.** Biết người đang đứng yên hay đang đi, và đi nhanh bao nhiêu. Phần né vật cản (mục 4) dùng thông tin này.

> Trong mô phỏng, người là các khối đơn giản nên model YOLO đã train không nhận ra. Vì vậy dẫn đường dùng ảnh phân vùng của camera làm "YOLO lý tưởng". Trên robot thật chỉ cần đổi cấu hình `detector` sang `"yolo"`.

### Hình ảnh khi tích hợp
![Cảnh robot gặp người và thùng hàng](images/01_perception_scene.png)

*Robot đi trên hành lang, phía trước có một người và một thùng hàng.*

![Camera đầu robot nhận diện](images/02_head_camera_detection.png)

*Ảnh camera đầu của robot: nhận ra **người cách 3.0 m** và **thùng hàng cách 5.2 m**. Khoảng cách đo từ ảnh độ sâu.*

![Local costmap](images/03_local_costmap.png)

*Costmap của robot cùng lúc đó.*
- **Mũi tên xanh:** robot và hướng nhìn.
- **Ô đỏ:** người, bao quanh là vùng đệm an toàn màu cam.
- **Vòng tròn trắng:** tia lidar quét trên sàn.
- **Viền tím:** tường từ bản đồ tĩnh.

---

## 4. Né vật cản động (Dynamic Avoidance)

### Tác dụng đối với robot
- **Đi an toàn khi có người và vật trên đường.** Mỗi chu kỳ điều khiển, robot:
  - dự đoán quỹ đạo của chính mình trong 2 giây tới, cộng quãng phanh;
  - kiểm tra quỹ đạo đó với tường, costmap và vị trí sắp tới của người đang đi.
- **Ứng xử như người lịch sự:**
  - **Còn chỗ:** đi vòng qua, chừa rộng khi qua người và chào họ.
  - **Hết lối:** dừng cách người khoảng 1.5 m để xin nhường đường, hoặc cách vật khoảng 1.2 m để nhờ dời.
  - **Người lao thẳng tới:** bước tránh hoặc lùi lại.
  - **Đường thông:** cảm ơn rồi đi tiếp.
  - **Chờ quá 3 phút:** dừng chuyến và báo đường bị chặn.
- **Safety Supervisor kiểm tra lần cuối mọi lệnh.**
  - Không cho robot tiến lại gần người trong vùng phanh.
  - Robot kẹt sát tường thì tự đi chậm ra chỗ thoáng.

### Hình ảnh khi tích hợp
![Robot đi vòng qua người](images/04_avoid_person.png)

*Robot đi tới Phòng họp 3, gặp người đứng giữa làn. Robot nhận ra từ xa và đi vòng sang phía bên kia hành lang.*

![Quỹ đạo né người](images/05_avoid_trajectory.png)

*Nhìn từ trên xuống:*
- *Nét đứt xanh: đường lập ban đầu, đi theo làn bên phải.*
- *Nét đỏ: đường robot đi thật.*

*Thấy người cách khoảng 5 m, robot lập lại đường, đổi sang phía tây hành lang rồi đi tiếp tới cửa phòng. **Lưu ý:** trong lần chạy này, sau khi qua người robot **không quay lại làn phải** mà đi tiếp sát phía tây đến hết hành lang. Xem mục "Còn hạn chế".*

---

## 5. Bản đồ Semantic Location

### Tác dụng đối với robot
- **Robot biết tên các nơi trong văn phòng** (12 địa điểm), không chỉ biết toạ độ. Ví dụ: Phòng họp 1–5, Phòng Debug, Khu Làm việc, Khu Cafe, Phòng trống, Hành lang, Sảnh chính, Thang máy.
  - Mỗi nơi có nhiều cách gọi, ví dụ "Cà phê", "Pantry", "Quầy cafe" đều chỉ Khu Cafe.
- **Bản đồ được chia thành vùng:** hành lang, các phòng, các điểm. Nhờ đó robot trả lời được "đang ở đâu".
- **Tự dò cửa phòng** từ bản đồ quét, không cần cắm waypoint bằng tay.
- **Hiểu đúng ý câu lệnh:**
  - "đứng trước cửa phòng Debug" → dừng ngoài hành lang, trước cửa;
  - "vào trong phòng Debug" → đi vào trong;
  - "ra hành lang" → ra hành lang.
- **Đi làn bên phải hành lang** như luật giao thông: đi thẳng, không cắt chéo, cách tường khoảng 10 cm (đi nhanh thì xa hơn).
- **Đón khách ở cửa phòng họp.** Khi tới cửa Phòng họp 1–5:
  1. Robot bước ngang ra mép cửa bên phải, cách mép 50 cm, để không chắn lối. Bên phải vướng thì sang bên trái.
  2. Xoay ngang.
  3. Cúi chào và đưa tay mời vào.
  4. Gửi lời chào lên Chat UI.

  Các khu khác (Debug, Cafe, Khu làm việc, Thang máy) thì robot không chào.

### Hình ảnh khi tích hợp
![Bản đồ vùng semantic](images/08_semantic_zone_map.png)

*Bản đồ vùng semantic:*
- *Xanh dương: vùng hành lang.*
- *Cam: phòng họp, robot chào khách khi tới.*
- *Xanh lá: các phòng và khu khác.*
- *Ô đỏ: cửa robot tự dò được.*
- *Sao vàng: địa điểm agent gọi theo tên.*

![Robot chào ở cửa Phòng họp 3, nhìn từ trên](images/07_greeting_top.png)

*Robot đã bước ra mép phải cửa Phòng họp 3 và quay ngang. Tay phải đưa vào phía cửa để mời khách.*

![Robot cúi chào](images/06_greeting_bow.png)

*Robot cúi chào và đưa tay mời khách vào phòng, nhìn từ hành lang.*

### Kiểm chứng độ chính xác
Bản đồ semantic đã được đối chiếu với sơ đồ mặt bằng gốc và chạy thật trong MuJoCo. Chi tiết xem tại [KIEM_CHUNG_SEMANTIC_ZONES.md](KIEM_CHUNG_SEMANTIC_ZONES.md).
- Cửa tự dò khớp cửa thật với sai số 0–1 cm.
- Biên vùng nằm trên tường.
- Robot tới 16/16 địa điểm với sai số trung bình 7.5 cm (lớn nhất 10.9 cm) và luôn tự nhận đúng vùng mình đang đứng.

![Kiểm chứng semantic](semantic_validation/val_01_overview.png)

---

## Còn hạn chế

- **Không quay lại làn phải sau khi tránh người từ xa.** Khi tránh người từ xa, robot có thể đổi hẳn sang phía bên kia hành lang và đi tiếp ở đó, thay vì quay lại làn phải (ảnh 05).
- **Vòng qua thùng hàng ở hành lang Bắc hẹp còn chậm.** Robot xoay nhiều lần trước khi qua được.
- **Tốc độ trên đoạn cua còn thấp:** trung bình khoảng 0.2 m/s.
- **YOLO thật chưa nhận ra người mô phỏng.** Cần thử trên robot thật hoặc dùng người mô phỏng giống thật hơn.
- **Chat UI hiển thị sai ô "Né vật cản".** Ô này ghi `UNAVAILABLE` dù robot vẫn né (ảnh 00), nên cần sửa phần hiển thị.
- **Chào ở cửa Phòng họp 5 còn che một phần lối vào.** Robot vẫn chào đúng yêu cầu: đứng ngoài, bên trái, không chắn cửa Phòng họp 4. Nhưng cửa nằm ở đầu hồi hành lang hẹp, nên thân robot che khoảng 20 cm mép cửa P5 (còn trống 82% lối vào).
- **Tính năng "đến một bàn cụ thể" chưa làm.** Bàn cafe và bàn làm việc đang ở giai đoạn thiết kế.
