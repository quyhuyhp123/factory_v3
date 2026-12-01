# Nhà xưởng factory_layout_v2 — 2026-11-10

Đã dựng thực tế bằng Blender 5.2.2 LTS tại `D:\Blender\blender.exe`, chạy background script bpy. Blender MCP không kết nối được. Đã xuất USD/GLB, render hai góc nhìn, mở lại source và nhập lại asset. Không chạy Isaac Sim; không sửa code Navigation, launcher, checkpoint, robot hay nhà xưởng cũ (git diff các file tracked rỗng).

## Nguồn và bố cục

Ảnh local yêu cầu ban đầu chưa tồn tại. Đã lấy đúng ảnh nhúng trong Google Docs do người dùng cung cấp, lưu `references/factory_layout_reference_1.jpeg`. SHA256: `b3facddbda9018ec7439ca12f1fe47fb21528b992e7c28c9b4a3cdb8ed63e449`.
Nguồn: https://docs.google.com/document/d/1qkDjujzGoVv_R7ude8n-hE3bo2FFwlfKoBZbatXgEPQ/edit

Đếm trực tiếp trên ảnh: 14 máy = 3 ngoài trái + 3 ngoài phải + 4 trong đảo trái + 4 trong đảo phải. Hai cụm bàn xanh phía bắc, mỗi cụm 1 ghế, 1 mannequin ngồi, màn hình và 3 tờ giấy. Không thêm kệ vì ảnh không có kệ. Máy giữ nguyên thứ tự và footprint vị trí quy đổi từ các bounding rectangle pixel được lưu trong config.

Kích thước: **20 × 30 m**, tường **4 m**, dày 0.16 m; sàn dày 0.20 m, mặt trên **Z=0**. Gốc tại tâm, X sang phải ảnh, Y lên trên ảnh. Cửa nằm trên tường tây gần góc tây nam, rộng 2.5 m, tâm (-10,-13.75,0). Spawn **(-8.85,-13.75,0), yaw 0°**, nhìn vào nhà xưởng theo +X. Đây là marker, chưa phải base height để spawn G1 thật.

Các tọa độ/kích thước bố cục chính nằm trong `factory_dimensions.json`; tọa độ, rotation, dimensions và bounds của toàn bộ object nằm trong manifest. Chi tiết primitive được dựng bởi script.

Sai khác có chủ ý: ảnh không có kích thước kỹ thuật và tỷ lệ khung ảnh khác 20:30, nên quy đổi X/Y độc lập. Đường cong cửa trái dưới được đơn giản thành góc vuông, cửa vật lý dùng 2.5 m. Bàn giữ vị trí/cụm như ảnh nhưng thu độ sâu còn 1.10 m để người ngồi không chắn làn. Máy là primitive đóng kín, không phải CAD nội thất. Isometric preview tạm ẩn tường nam/đông để thấy bố cục; source và USD vẫn đủ bốn tường.

## Geometry và tối ưu

- 208 objects, 180 mesh objects, **2,634 triangles** kể cả proxy.
- 15 material đơn giản, **0 texture**, không subdivision hoặc tài nguyên PBR ngoài.
- Shared box mesh theo nhóm kích thước/vật liệu; object và assembly máy vẫn tách riêng.
- 25 proxy: sàn 1, tường 4, máy 14, bàn 2, ghế 2, người 2. Tất cả là box, không triangle-mesh collider nặng.
- Không collider trên vạch vàng/overlay/marker. Vùng xanh Z=0.006 m và vạch vàng Z=0.009 m chỉ hiển thị; không có mặt sàn physics thứ hai.
- Workbench studio/material colors, cavity, render **1280 × 720**; không Cycles/path tracing, không sensor. Top không bóng để đọc sơ đồ, isometric có bóng cơ bản.
- Đã lấy 15 mẫu: RAM working set Blender tối đa quan sát 474.7 MiB; GPU tổng thiết bị tối đa quan sát 2318 MiB, baseline 2275 MiB. Đây là lấy mẫu, không bảo đảm đỉnh thực tế và không phải VRAM riêng của Blender.
- Blender render thành công **không** bảo đảm Isaac Sim/G1 chạy được trên 12GB. Chưa đo VRAM Isaac cho asset này.

## Walkable / Navigation

Vùng cho phép là một polygon có **hai holes** cho hai đảo máy; vòng ngoài CCW, holes CW. Tổng diện tích khoảng 229.86 m². Mesh xanh được chia thành các rectangle không chồng mặt, không tô kín đảo máy. JSON còn có forbidden polygons, world-space proxy bounds, spawn, cửa, boundary loops và 5 patrol marker.

Chiều rộng hành lang nominal:
- Dọc bên trái: **1.627 m**.
- Dọc trung tâm: **1.627 m**.
- Dọc bên phải: **1.563 m**.
- Ngang phía bắc: **2.434 m**.
- Ngang phía nam: **6.057 m**.

**Các hành lang dọc chưa đạt mục tiêu 2–2.5 m.** Giữ sơ đồ nguyên vị trí tại khổ 20 m buộc phải chấp nhận bề rộng này. Footprint circle radius 0.67 m = 0.45 body + 0.08 sway + 0.04 pose error + 0.10 margin, đường kính 1.34 m. Làn hẹp nhất chỉ dư tổng khoảng 0.223 m sau đường kính footprint; không có dư địa lớn cho sai số động lực.

Grid geometry resolution 0.10 m, mỗi tâm ô thêm half-diagonal cell clearance; kiểm tra ngoài polygon, holes và AABB obstacles. Có 9325 ô an toàn, tất cả cùng component với spawn. Spawn và cả 5 marker đạt kiểm tra footprint/liên thông. Không tạo A* hoặc controller; flood fill chỉ xác minh liên thông hình học, không xuất đường thẳng xuyên đảo.

**Chưa tương thích trực tiếp schema Navigation cũ**: file mới có holes, code cũ chưa được chỉnh để đọc chúng. Bước tích hợp sau phải hỗ trợ polygon holes/union, đổi spawn theo asset mới, tạo physics/semantic mapping và thử locomotion riêng. Không tự thay `navigation_map.json` hiện tại.

## Metadata và export

Tất cả 208 object có semantic_class, object_id, is_static, is_navigation_obstacle, is_walkable, is_interactable. Manifest có transform/world bounds/collection/recommendation và **208 USD prim path đã xác minh** qua `pxr` đi kèm Blender. Tên ký tự '-' của một số bộ phận người được chuẩn hóa khi xuất USD; object_id giữ nguyên để tra cứu.

USD: `metersPerUnit=1.0`, Z-up, đủ 25 proxy. Proxy USD mang purpose=proxy và visibility=invisible; **chưa author UsdPhysics/PhysX Collider API**. Khi tích hợp, kích hoạt static box collider cho từng COL_ tương ứng và để mesh hiển thị không có collider trùng. Box của bàn là proxy bảo thủ, đóng kín cả phần dưới bàn; ghế/người có proxy riêng chồng vùng trong cùng cụm là có chủ ý.

GLB dùng chuẩn glTF Y-up; Blender importer khôi phục Z-up. GLB chỉ có mesh hiển thị, **không có 25 proxy ẩn**. Cần dùng USD và manifest cho physics. Custom property là metadata chuẩn bị; **không tự coi là Isaac semantic labels**.

Blender USD importer có thể đổi tên object theo tên shared mesh data. Đã xác minh object IDs, hierarchy và vị trí trong USD trực tiếp bằng OpenUSD, không dựa vào tên sau importer.

## Kết quả kiểm tra

1. Máy: PASS — 14 máy, tâm từng máy khớp config quy đổi ảnh.
2. Bàn: PASS — 2 cụm phía bắc.
3. Người/giấy: PASS — 2 mannequin ngồi, 6 document mesh.
4. Hai đảo: PASS.
5. Cửa góc dưới trái: PASS.
6. Vùng xanh: PASS — giữ topology và tỷ lệ tọa độ đã quy đổi; khác tỷ lệ ảnh do khổ yêu cầu.
7. Vạch vàng: PASS — vòng ngoài và hai holes, non-collider.
8. Liên thông hành lang: PASS theo grid/circle; chưa thử chuyển động động lực.
9. Spawn không trong vật cản: PASS.
10. Scale/mesh: PASS kiểm tra finite/unit scale, sàn Z=0, không mesh rỗng; không exhaustive triangle-intersection certification. Các bộ phận tiếp giáp/chồng lắp trong cùng máy và cơ thể là assembly có chủ ý.
11. Object riêng: PASS.
12. Metadata: PASS; Isaac semantic labeling NOT TESTED.
13. Navigation polygon: PASS topology đơn giản từ vòng ngoài trực giao, hai rectangle holes không giao nhau; winding và connectivity đã kiểm tra.
14. Proxy: PASS geometry; PhysX behavior NOT TESTED.
15. Mở lại blend: PASS (208 objects).
16. USD/GLB: PASS — mỗi lần nhập lại có 155 visual meshes; không thiếu visual ID/vị trí. USD proxy ẩn bị importer mặc định bỏ qua nhưng có đủ trong USD stage.
17. Hai preview: PASS, đã xem ảnh kiểm tra bố cục.
18. Log cuối: PASS — Blender build và verification exit 0, không traceback/error nghiêm trọng; còn DeprecationWarning Material.use_nodes của Blender 5.2.2.

Lần chạy đầu có lỗi escape đường dẫn, vector 3D trong kiểm tra 2D, và marker sát biên cell; đã sửa rồi dựng lại/kiểm tra bản cuối thành công. Kiểm tra round-trip ban đầu cũng phát hiện GLB trục không chuẩn và proxy bị exporter bỏ qua; bản cuối đã sửa hai vấn đề, không dùng kết quả lỗi làm bằng chứng thành công.

## File

- `blender\factory_layout_v2.blend` — 174,605 bytes
- `assets\factory\factory_layout_v2\factory_layout_v2.usd` — 64,506 bytes
- `assets\factory\factory_layout_v2\factory_layout_v2.glb` — 175,868 bytes
- `assets\factory\factory_layout_v2\object_manifest.json` — 224,222 bytes
- `assets\factory\factory_layout_v2\navigation_allowed_areas.json` — 12,991 bytes
- `assets\factory\factory_layout_v2\factory_dimensions.json` — 3,661 bytes
- `assets\factory\factory_layout_v2\preview_top.png` — 897,092 bytes
- `assets\factory\factory_layout_v2\preview_isometric.png` — 1,076,865 bytes
- `blender/generate_factory_layout_v2.py`: script dựng lại.
- `blender/validate_factory_layout_v2.py`: mở lại và kiểm tra xuất.
- `build_validation.json`, `roundtrip_validation.json`, `acceptance_summary.json`, `memory_samples.json`: bằng chứng kiểm tra, nằm cạnh asset.
- Log cuối: `logs/factory_layout_v2_build.log`, `logs/factory_layout_v2_verify.log` và các file `_error.log` tương ứng.

Dựng lại bằng PowerShell (Blender background, không Isaac):

```powershell
& D:\Blender\blender.exe -b --python-exit-code 1 --python D:\agent_unitree\blender\generate_factory_layout_v2.py
& D:\Blender\blender.exe -b --python-exit-code 1 --python D:\agent_unitree\blender\validate_factory_layout_v2.py
```

Mở source: `D:\Blender\blender.exe D:\agent_unitree\blender\factory_layout_v2.blend`.
