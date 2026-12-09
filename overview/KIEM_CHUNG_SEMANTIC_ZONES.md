# Kiểm chứng độ chính xác của bản đồ Semantic Zones

Tài liệu này kiểm tra xem bản đồ ngữ nghĩa ([configs/semantic_zones.json](../configs/semantic_zones.json)) có khớp với tòa nhà thật không, và robot có đi tới đúng chỗ mà bản đồ chỉ định không.

## 1. Đối chiếu với cái gì?

**Đáp án chuẩn là sơ đồ mặt bằng gốc của văn phòng** (bản V10: tọa độ từng đoạn tường, vách kính, khe cửa). Sơ đồ này không phụ thuộc vào hai thứ cần kiểm tra:

| Thứ cần kiểm tra | Nguồn gốc |
|---|---|
| Các hình chữ nhật vùng (phòng, hành lang) | Viết tay trong `semantic_zones.json` |
| Vị trí cửa robot tự dò | Robot tự dò từ bản đồ quét (FreeSpace), không khai báo tay |
| Điểm đích ngoài cửa / trong phòng | Tính tự động bởi `SemanticZoneMap.resolve_goal()` |

Kiểm chứng gồm ba lớp:

1. **Hình học:** cửa, biên vùng và ranh giới khớp với sơ đồ đến từng cm.
2. **Điểm đích:** mọi điểm đích được sinh ra đều an toàn, đúng vùng, đúng hướng.
3. **Chạy thật trong MuJoCo:** robot G1 đi tới từng địa điểm. Đo chỗ nó dừng, hướng nó nhìn, vùng mà nó tự nhận, và chỗ nó đứng khi chào.

## 2. Kết quả tổng hợp

| Hạng mục | Kết quả | Tiêu chí |
|---|---|---|
| Cửa robot tự dò | **10/10** khoảng hở thật được dò ra, **0** cửa ma. Sai số tâm cửa **0–1 cm** | ≤ 5 cm |
| Biên vùng so với tường | **56/56** cạnh đạt: 50 cạnh nằm trên tường (49 cạnh lệch 0 cm, 1 cạnh lệch 3.5 cm); 6 cạnh hở đều nối sang vùng đã đặt tên | ≤ 7 cm (nửa bề dày tường) |
| Vùng không lấn qua tường | **10/10** vùng là một mảnh liền | 1 mảnh / vùng |
| Chồng lấn giữa các vùng | **0** | 0 |
| Ranh giới trong phòng / hành lang (`locate`) | **10/10** cửa: nhãn đổi ngay tại vạch cửa (≤ 0.5 cm) | ≤ 2 cm |
| Điểm đích sinh tự động | **21/21** đạt: không va chạm, đúng vùng, chính giữa cửa, nhìn thẳng vào cửa, không chắn cửa phòng khác, đi tới được từ thang máy | xem mục 4 |
| **Robot tới nơi (MuJoCo)** | **16/16**: sai số TB **7.5 cm**, lớn nhất **10.9 cm**; sai hướng lớn nhất **3.0°**; nhận đúng vùng **16/16** | ≤ 16 cm, ≤ 10.3° (ngưỡng của bộ điều hướng) |
| Đứng chào ngoài cửa phòng họp | **5/5** đứng ngoài phòng, bước sang mép cửa, không chắn cửa phòng khác | Yêu cầu đã chốt trước đây |
| Thân robot không che lối vào của chính phòng đó (tiêu chí mới, chặt hơn) | **4/5**: **Phòng họp 5 che khoảng 20 cm mép cửa** (xem mục 6) | Thân robot nằm hẳn ngoài mép cửa |

![Tổng quan](semantic_validation/val_01_overview.png)

*Hình 1: Tường đen và vách kính xanh nhạt lấy từ sơ đồ gốc. Vạch xanh lá là cửa thật, dấu x đỏ là tâm cửa robot tự dò. Tam giác là đích "ngoài cửa", tròn là đích "trong phòng". Mũi tên cam là chỗ và hướng robot dừng thật, vòng tím là thân robot khi cúi chào, đường xám là quỹ đạo đã đi.*

## 3. Lớp 1: Hình học so với sơ đồ gốc

### 3.1 Cửa robot tự dò so với cửa thật

| Vùng | Tâm cửa thật (m) | Rộng thật | Tâm robot dò | Sai số |
|---|---|---|---|---|
| Phòng họp 1 | (16.52, 27.04) | 1.11 m | (16.52, 27.04) | 0 cm |
| Phòng họp 2 | (11.36, 27.04) | 1.11 m | (11.36, 27.04) | 0 cm |
| Phòng họp 3 | (6.20, 27.04) | 1.11 m | (6.20, 27.04) | 0 cm |
| Phòng họp 4 | (1.04, 27.04) | 1.11 m | (1.04, 27.04) | 0 cm |
| Phòng họp 5 | (0.00, 26.00) | 1.11 m | (0.00, 26.00) | 0 cm |
| Phòng Debug | (9.80, 3.52) | 1.19 m | (9.80, 3.52) | 0 cm |
| Khu Làm việc (cửa 1) | (9.80, 10.77) | 1.20 m | (9.80, 10.76) | 0.5 cm |
| Khu Làm việc (cửa 2) | (9.80, 16.53) | 1.19 m | (9.80, 16.52) | 1 cm |
| Phòng trống | (9.80, 21.75) | 1.08 m | (9.80, 21.74) | 0.5 cm |
| Khu vực Cafe | Mặt hở 6.21 m | 6.21 m | 2 lối đi lọt (0.64 m và 3.44 m), nằm trọn trong mặt hở | Đạt |

Một số điểm cần lưu ý khi đọc bảng:
- **Cột "rộng" của robot nhỏ hơn cửa thật là đúng.** Đó là dải mà *tâm* robot đi lọt. Ví dụ với cửa 1.11 m: trừ 2 × 0.38 m bán kính an toàn và khoảng dư khi quét bản đồ, còn khoảng 0.24 m.
- **Ở Cafe, bàn ghế chia mặt hở thành hai lối đi lọt.** Điều này đúng thực tế. Cả hai lối đều nằm trong mặt hở thật, không có cửa ma.

### 3.2 Biên vùng nằm trên tường

Với mỗi cạnh của mỗi hình chữ nhật vùng, phép kiểm tra tìm bức tường song song gần nhất trong sơ đồ gốc và đo độ lệch.
- **Kết quả:** 49 cạnh lệch **0 cm**, 1 cạnh lệch 3.5 cm (vẫn nằm trong bề dày tường 14 cm).
- **6 cạnh không có tường** đều là biên cố ý và nối sang một vùng đã đặt tên: các mảnh hành lang nối nhau, và mặt hở của Cafe.

### 3.3 Lỗi đã tìm ra và đã sửa

Phép kiểm tra "mỗi vùng phải là một mảnh liền" phát hiện **rect hành lang phía Bắc lấn qua tường sang khu WC phía trên**: một dải 5.2 × 0.6 m (khoảng 2.6 m² đi lại được) nằm sau bức tường y = 25.36.
- **Hậu quả trước khi sửa:** robot đứng trong WC sẽ tự báo là "Hành lang".
- **Đã sửa** trong `semantic_zones.json`: tách rect `[0, 24.76, 20.6, 27.04]` thành `[0, 24.76, 15.4, 27.04]` và `[15.4, 25.36, 20.6, 27.04]`. Biên giờ chạy đúng theo tường WC (phần trắng phía dưới, bên phải Hình 2).

### 3.4 Độ phủ

84% sàn đi lại được đã có tên vùng (472 / 562 m²). Phần chưa đặt tên gồm:

| Khu vực | Diện tích |
|---|---|
| Phòng không tên phía Tây Phòng Debug | 49 m² |
| WC dưới (cạnh Cafe) | 17.5 m² |
| WC trên | 12.3 m² |
| Phòng nhỏ phía Đông sảnh thang máy | 9.7 m² |
| Cabin thang máy | 0.9 m² |

Robot đứng ở các khu này sẽ báo "Khu vực khác", tức là không gán nhầm sang phòng bên cạnh. Nếu muốn robot gọi được tên các khu này, chỉ cần thêm vùng vào `semantic_zones.json`. Bộ kiểm chứng sẽ tự kiểm tra các vùng mới.

## 4. Lớp 2: Điểm đích sinh tự động

Có 21 điểm đích (mặc định, ngoài cửa, trong phòng cho từng địa điểm). Tất cả đều đạt:

- **Không va chạm:** khoảng trống tới vật cản gần nhất từ 0.58 đến 1.89 m, trong khi yêu cầu ≥ 0.38 m.
- **Đúng vùng:**
  - Đích ngoài cửa được `locate()` nhận là "Hành lang (trước cửa X)" và đúng phòng X.
  - Đích trong phòng được nhận là phòng X.
- **Chính giữa và nhìn thẳng vào cửa:**
  - Độ lệch ngang so với tâm cửa thật là 0 cm (Khu Làm việc và Phòng trống 0.5 cm).
  - Hướng lệch 0°.
  - Cách vạch cửa đúng 0.85 m theo cấu hình.
- **Không chắn cửa phòng khác,** và **đi tới được từ thang máy** trên bản đồ quét.

## 5. Lớp 3: Chạy thật trong MuJoCo

Robot G1 xuất phát từ thang máy, đi tới từng địa điểm bằng đúng lệnh `navigate_to_location` mà AI Agent sử dụng. Ba chuyến có điểm xuất phát khác: Sảnh chính và Thang máy xuất phát từ hành lang, còn "ra Hành lang" xuất phát từ trong Phòng trống.

![Sai số khi đến](semantic_validation/val_03_arrival_error.png)

| Địa điểm | Kiểu đích | Sai số vị trí | Sai hướng | Robot tự nhận đang ở | Thời gian |
|---|---|---|---|---|---|
| Phòng họp 1 | ngoài cửa | 3.1 cm | 3.0° | Hành lang (trước cửa Phòng họp 1) | 117 s |
| Phòng họp 2 | ngoài cửa | 8.7 cm | 2.7° | Hành lang (trước cửa Phòng họp 2) | 117 s |
| Phòng họp 3 | ngoài cửa | 9.6 cm | 1.4° | Hành lang (trước cửa Phòng họp 3) | 143 s |
| Phòng họp 4 | ngoài cửa | 10.1 cm | 2.2° | Hành lang (trước cửa Phòng họp 4) | 165 s |
| Phòng họp 5 | ngoài cửa | 7.9 cm | 0.2° | Hành lang (trước cửa Phòng họp 5) | 163 s |
| Phòng Debug | ngoài cửa | 10.3 cm | 1.6° | Hành lang (trước cửa Phòng Debug) | 50 s |
| Phòng Debug | trong phòng | 3.4 cm | 2.4° | Phòng Debug | 65 s |
| Khu Làm việc | ngoài cửa | 8.6 cm | 2.9° | Hành lang (trước cửa Khu Làm việc) | 49 s |
| Khu Làm việc | trong phòng | 3.7 cm | 2.0° | Khu Làm việc | 64 s |
| Khu vực Cafe | trong (mặc định) | 4.8 cm | 2.1° | Khu vực Cafe | 81 s |
| Phòng trống | ngoài cửa | 9.0 cm | 1.7° | Hành lang (trước cửa Phòng trống) | 99 s |
| Phòng trống | trong phòng | 9.8 cm | 0.8° | Phòng trống | 112 s |
| Phòng họp 3 | trong phòng (bảo rõ "vào trong") | 3.5 cm | 2.2° | Phòng họp 3 | 159 s |
| Sảnh chính | điểm | 9.3 cm | 2.0° | Hành lang | 114 s |
| Thang máy | điểm | 10.9 cm | 1.7° | Hành lang | 135 s |
| Ra hành lang (từ trong Phòng trống) | hành lang | 7.3 cm | 1.5° | Hành lang (trước cửa Phòng trống) | 20 s |

Suốt 16 chuyến, robot không va chạm lần nào: thân robot luôn cách tường và đồ đạc ít nhất khoảng 10 cm.

### Đứng chào ngoài cửa phòng họp

![Dãy phòng họp](semantic_validation/val_02_meeting_doors.png)

| Phòng | Robot dừng ở | Bước sang | Ngoài phòng, không chắn cửa khác | Tâm robot → mép cửa | Thân robot → mép cửa | Không che lối vào |
|---|---|---|---|---|---|---|
| Phòng họp 1 | Hành lang | phải | ✔ | 0.38 m | +9.7 cm | ✔ |
| Phòng họp 2 | Hành lang | phải | ✔ | 0.36 m | +8.4 cm | ✔ |
| Phòng họp 3 | Hành lang | phải | ✔ | 0.37 m | +9.1 cm | ✔ |
| Phòng họp 4 | Hành lang | phải | ✔ | 0.38 m | +9.5 cm | ✔ |
| Phòng họp 5 | Hành lang | trái (bên phải là tường) | ✔ | 0.08 m | **−20 cm** | ✘ |

Cột "Ngoài phòng, không chắn cửa khác" là yêu cầu đã chốt trước đây, cả 5 phòng đều đạt. Cột "Không che lối vào" là tiêu chí mới thêm trong lần kiểm chứng này.

## 6. Phòng họp 5: vì sao không đạt tiêu chí mới

**Đây không phải lỗi mới phát sinh.** Hành vi chào ở P5 vẫn như trước: chào bên trái để không chắn cửa Phòng họp 4, đúng yêu cầu đã chốt. Lần kiểm chứng này đo thêm phần thân robot che lối vào của chính P5, nên mới thấy con số −20 cm. Việc sửa vùng hành lang trong lần này chỉ chạm phần x > 15.4, không ảnh hưởng tới P5.

Cửa Phòng họp 5 nằm ở **đầu hồi hành lang Bắc**. Đoạn hành lang này chỉ rộng 2.14 m giữa hai mặt tường, còn cửa rộng 1.11 m.

**Phép tính:**
- Muốn thân robot nằm hẳn ngoài mép cửa, tâm robot phải cách tâm cửa ≥ 0.84 m (0.56 + 0.28).
- Đồng thời tâm robot phải cách tường ≥ 0.38 m theo vùng an toàn.
- Phía Nam cửa chỉ còn 0.61 m tới tường, phía Bắc còn 0.41 m. Không phía nào đủ chỗ cho cả hai điều kiện.
- Vì vậy bộ chào thử khoảng cách tới mép cửa lần lượt 0.5 → 0.4 → 0.3 m, đều bị loại vì quá sát tường, và phải dùng mức nhỏ nhất 0.2 m.

**Kết quả:** robot đã chọn phía rộng hơn (bên trái) và đứng sát giới hạn an toàn. Robot vẫn ở ngoài phòng, cách vạch cửa 0.83 m, và **vẫn chừa 0.91 m (82%) lối vào** cho khách. Tuy vậy, thân robot che khoảng 20 cm mép cửa.

**Hướng xử lý có thể chọn:**
1. **Giữ nguyên:** khách vẫn vào được qua 0.91 m còn trống.
2. **Riêng cửa ở đầu hồi:** cho robot lùi xa hơn về phía Đông (khoảng 1.4 m) trước khi bước sang bên, để không đứng chắn trước khe cửa.
3. Giảm khoảng an toàn tới tường khi bước sang bên lúc chào. Cách này không khuyến nghị vì giảm biên an toàn.

## 7. Phạm vi và giới hạn của phép kiểm chứng

- **Phạm vi:** kiểm chứng chứng minh tầng semantic **khớp với sơ đồ tòa nhà** và **dẫn robot tới đúng chỗ trong mô phỏng vật lý**. Cảnh MuJoCo được dựng từ chính sơ đồ này, nên sai số đo được là sai số của bản đồ semantic, bộ dò cửa và bộ điều khiển, chứ không phải sai số của cảm biến định vị.
- **Trên robot thật:** bản đồ sẽ đến từ quét lidar/SLAM. Phương pháp giữ nguyên: đo tay vị trí và bề rộng vài cửa làm đáp án, rồi chạy lại cùng bộ kiểm tra trên bản đồ SLAM. Khi đó sẽ có thêm sai số định vị (thường vài cm đến hơn 10 cm tùy SLAM).
- **Kiểm tra động:** mỗi địa điểm chạy một lần, từ một điểm xuất phát. Muốn có số liệu thống kê chặt hơn, có thể chạy lặp nhiều lần hoặc từ nhiều điểm xuất phát bằng cùng script.

## 8. Cách chạy lại

```bash
# Kiểm tra nhanh (vài giây), nên chạy mỗi khi sửa semantic_zones.json
python -m unittest tests.test_semantic_zone_accuracy

# Báo cáo đầy đủ + 16 chuyến chạy thật trong MuJoCo (khoảng 20 phút)
python scripts/validate_semantic_zones.py
#   --no-sim            chỉ kiểm tra hình học + điểm đích
#   --only Phong_Hop_3  chỉ chạy các địa điểm chỉ định
#   --replot            vẽ lại hình từ kết quả đã lưu
```

Kết quả chi tiết (từng cửa, từng cạnh, từng chuyến kèm quỹ đạo) nằm trong [semantic_validation/semantic_validation.json](semantic_validation/semantic_validation.json). Logic kiểm tra nằm trong [navigation/semantic_zone_check.py](../navigation/semantic_zone_check.py).
