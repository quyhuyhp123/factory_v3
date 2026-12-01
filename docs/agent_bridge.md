# G1 office simulation bridge

Chạy trong PowerShell từ thư mục dự án:

    .\run_sim.bat -Factory v2 -AgentBridge

Trên Linux server: `bash run_sim.sh --factory v2 --agent-bridge --headless` (đặt `ISAAC_SIM_ROOT` nếu Isaac Sim không ở `~/isaacsim`). Port mặc định 8765. Có thể thêm `-AgentBridgePort 8766`. Launcher Python có các cờ `--agent-bridge`, `--agent-bridge-host`, `--agent-bridge-port`, `--agent-command-budget` (1–8, mặc định 1). Server mặc định tắt. Chỉ dùng địa chỉ loopback. Mọi tiến trình trên máy có thể gọi API. Nếu cổng bị chiếm, runtime ghi lỗi và tiếp tục chạy navigation. Chức năng yêu cầu backend multi-route.

## API cho Chat UI và WinForms

    $base = 'http://127.0.0.1:8765'
    Invoke-RestMethod "$base/status"
    Invoke-RestMethod "$base/rooms"
    $receipt = Invoke-RestMethod "$base/command" -Method Post -ContentType 'application/json' -Headers @{'Idempotency-Key'='visit-5-001'} -Body '{"command":"navigate_to","params":{"location_id":"Phong_Hop_5"}}'
    Invoke-RestMethod "$base/events?since=0"

* `GET /status` trả về bản chụp gần nhất với pose, vận tốc, mode, waypoint, route, đích, an toàn và hai đồng hồ. `ready=false` trước bản đầu, `stale=true` sau một giây không cập nhật. `sim_timestamp` là giây mô phỏng. `snapshot_timestamp` và timestamp sự kiện là Unix time. Trong runtime này `emergency_stop` biểu thị fault đã kích hoạt dừng.
* `GET /rooms` trả về `rooms`. Các phòng 1–5 dùng ID `Phong_Hop_1` … `Phong_Hop_5`; sảnh dùng `Sanh_Chinh`; thang máy dùng `Thang_May`. `status_source` là configuration/operator. Cập nhật chỉ có hiệu lực trong phiên, dùng chung registry với semantic navigation. Không suy ra phòng trống từ camera.
* `POST /command` nhận JSON tối đa 8192 byte. Phản hồi 202 có `command_id` và `status=QUEUED`. Để thử lại do mất kết nối, dùng cùng `Idempotency-Key` và nội dung. Bridge nhớ 2048 khóa gần nhất. Mã 400 cho dữ liệu sai, 413 khi sai kích thước, 415 khi sai content type, 429 khi queue đầy. Dùng native HttpClient hoặc backend trên cùng máy cho giao diện web; POST trực tiếp có Origin bị từ chối.
* `GET /events?since=N` trả các sự kiện có ID > N. WinForms có thể polling bằng HttpClient mỗi 100–250 ms trên tác vụ async và chuyển cập nhật sang UI thread. Đối chiếu `metadata.command_id` trong `COMMAND_STATUS` để hiển thị EXECUTING, COMPLETED, FAILED, REJECTED hoặc CANCELLED. Với motion, COMPLETED đợi navigation xác nhận đến đích. Mỗi client giữ cursor riêng. Khi session_id đổi, đọc lại từ 0. Khi history_truncated, đồng bộ /status và /rooms rồi tiếp tục từ latest_event_id. Buffer giữ 1000 sự kiện.

| Command | Params | Hiệu lực |
|---|---|---|
| navigate_to | location_id | Đích khả dụng, có đường đi một chiều đã kiểm tra. `Thang_May` (ENTRY) dùng tuyến về return_1 … return_5 từ mọi cửa phòng/hành lang |
| start_patrol | route_id | room_1 … room_5 trong patrol_routes.json (ENTRY → cửa phòng họp 1–5, một chiều); robot phải ở ENTRY |
| stop | {} | Ưu tiên tại tick kế tiếp, hủy motion tồn đọng |
| set_speed | speed | Từ 0,12 m/s tới trần đã xác minh của controller; giới hạn tuyến vẫn áp dụng |
| update_room_status | location_id, available | Boolean cho phiên hiện tại |
| toggle_avoidance | enabled | Trả REJECTED vì backend hiện tại không có công tắc né tùy chọn |
| spawn_blocker | {} | Chỉ mô phỏng: đặt 1 người mặc đồng phục công ty ở vị trí ngẫu nhiên trên đường robot sắp đi (cách robot ≥ 2,5 m, tối đa 3 người). `reason` của COMPLETED ghi vị trí |
| clear_blockers | {} | Chỉ mô phỏng: bỏ mọi người cản đường; robot đang chờ sẽ tự đi tiếp. `/status` có `blocking_people` |

## Luồng thực thi và giới hạn

Runtime gọi app.update và tick trên luồng sở hữu Isaac/PhysX. before_tick cập nhật đồng hồ, fault và pause. Bridge kiểm tra stop, lấy lệnh giới hạn mỗi tick; worker kiểm tra đường bằng route graph/corridor trên phiên bản lưới đã chụp. Luồng mô phỏng kiểm tra lại stop, trạng thái, pose, bản đồ và khả dụng trước khi controller nhận tuyến. LocalPlanner, CommandSelector, SafetySupervisor và policy step tiếp tục xuất lệnh theo chu trình cũ. Khi controller đang bận, API từ chối motion mới. Khi route trả về từ worker đã cũ, gửi yêu cầu mới sau khi trạng thái ổn định. Patrol vẫn chạy quy trình kiểm tra hình học riêng lúc bắt đầu chu kỳ theo logic có sẵn.

Sau tick, bridge sao chép các trường feedback để HTTP đọc và đưa chuyển trạng thái qua watcher. Thông báo dùng template cục bộ, debounce bằng monotonic time. Người trong camera chỉ là quan sát. HUMAN_BLOCKING đòi hỏi chờ vì an toàn và có hộp người phía trước chồng lên đường đi trong 2,5 giây. YOLO có worker/result riêng; runtime văn phòng đang dùng SceneObstacleDetector và SafetySupervisor. Watcher hiểu ACTIVE → SUCCEEDED nhưng runtime này không xuất trạng thái bypass; /status báo UNAVAILABLE. Không khởi chạy thêm inference.

## Đo hiệu năng

Dùng launcher Python của Isaac chạy scripts/run_factory_g1.py với `--factory v2 --headless --agent-benchmark`. Xem logs/agent_benchmark.json. Mỗi chế độ có 15 chu kỳ làm nóng và 200 chu kỳ đo app.update + runtime.tick. HTTP polling GET /status, tải POST cập nhật trạng thái phòng. CPU là phần trăm thời gian CPU của tiến trình so với wall clock, có thể vượt 100% do nhiều lõi; RSS là bộ nhớ tiến trình tại cuối mỗi pha. Bridge timing đo riêng dispatch và publish. Kết quả không đại diện cho tải lập đường liên tục hoặc hành trình có người chắn đường.

Các giới hạn queue và buffer, thời gian xác nhận người chắn đường và cooldown thông báo được đọc từ `configs/agent_bridge.json` lúc bật bridge. Ví dụ đặt `"event_cooldown_seconds": {"ARRIVED": 2.0}` để dùng cooldown riêng cho sự kiện đến đích. Server giới hạn 32 kết nối được xử lý đồng thời, đóng socket của các client đang đọc dở khi runtime kết thúc.
