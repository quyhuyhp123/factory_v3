# Unitree G1 – Hybrid AI Control Center

## Mở ứng dụng

Cài Python 3.10 trở lên với Tkinter. Từ thư mục dự án, thiết lập môi trường riêng một lần:

    python -m venv agent\.venv
    agent\.venv\Scripts\python -m pip install -r agent\requirements.txt

Double-click **run_chat_ui.bat**. Hoặc chạy `python -m agent.chat_ui` từ gốc dự án bằng môi trường đã cài requests. UI mở độc lập, kể cả khi Isaac Sim và model đang offline.

Để dùng robot mô phỏng trên cùng máy, mở terminal khác và chạy `.\run_sim.bat -Factory v2 -AgentBridge`. Với Linux server, chạy `bash run_sim.sh --factory v2 --agent-bridge --headless` trên server rồi dùng SSH port forwarding từ Windows:

    ssh -N -L 8765:127.0.0.1:8765 -L 11434:127.0.0.1:11434 user@server

Bỏ phần forward 11434 nếu dùng Ollama trên Windows. Có thể đặt riêng ROBOT_BRIDGE_URL và OLLAMA_BASE_URL (Ollama URL kết thúc bằng /v1). Mặc định dùng loopback. Cổng forward phía Windows có thể khác cổng server; bridge chỉ yêu cầu Host là địa chỉ loopback (127.0.0.1, localhost, [::1]). Sửa danh sách model, timeout, chu kỳ polling và giới hạn tin nhắn trong agent/chat_ui_config.json.

## Chat và theo dõi

Gemini cần GEMINI_API_KEY trong môi trường của tiến trình UI. Không đưa khóa vào JSON. Với Qwen, chuẩn bị Ollama và model qwen2.5:3b hoặc qwen2.5:7b trước khi chọn. Dropdown kiểm tra backend trong worker; khi thất bại, model đang hoạt động vẫn phục vụ. Khi đổi từ local sang cloud, ngữ cảnh hội thoại gần nhất sẽ đi cùng lượt chat mới tới Gemini. Nội dung công cụ được gửi tới provider đang xử lý lượt đó. Agent giữ 40 tin nhắn ngữ cảnh, UI mặc định giữ 1000 tin.

Nhập tiếng Việt, nhấn **Enter** để gửi hoặc **Shift + Enter** để xuống dòng. Ví dụ: “Cho tôi biết phòng họp 3 có khả dụng không” hoặc “Đi tới phòng họp 5”. Lượt trả lời mang ID, model phản hồi, độ trễ và số tool call. Mở từng hàng trong khung công cụ; nhấp đúp vào dòng kết quả để đọc chi tiết. Metrics được agent ghi đúng một lần mỗi lượt tại logs/agent_runs/chat_metrics.jsonl, không ghi nội dung chat hay API key.

* **Kiểm tra phòng trống** hiển thị trạng thái cấu hình/cập nhật của người vận hành và thời gian. Dữ liệu này không đo người trong phòng.
* **Tuần tra tới phòng: Phòng 1 … Phòng 5** gửi room_1 … room_5 (đọc từ configs/patrol_routes.json). Mỗi tuyến đi một chiều từ thang máy (ENTRY) tới cửa phòng họp. Controller kiểm tra điểm xuất phát, an toàn và khả dụng; robot phải đứng ở ENTRY.
* **⟲ Về thang máy** (hoặc chat "về thang máy", "dẫn khách về thang máy") đưa robot từ cửa phòng họp bất kỳ hoặc từ hành lang về thang máy qua tuyến về return_1 … return_5 (cửa phòng → NORTH → RIGHT_LANE → LOBBY → ENTRY). Robot dừng ở ENTRY với hướng như lúc reset, nên có thể bấm tuần tra ngay. Nếu robot đang di chuyển, nhấn STOP và chờ đứng yên trước; nếu đã ở thang máy, UI báo luôn mà không gửi lệnh. Từ cửa một phòng cũng có thể chat "đi tới phòng họp 3" để đi thẳng sang phòng khác.
* **Mô phỏng: 👤 Thêm người cản đường / ✕ Bỏ người cản đường** đặt hoặc bỏ người mặc đồng phục công ty (áo xanh nhạt ngắn tay, quần sẫm, bảng tên đỏ ở ngực trái) trên đường robot đang đi hoặc sắp đi, vị trí ngẫu nhiên, cách robot ít nhất 2,5 m, tối đa 3 người. Robot dừng trước người, báo "Phía trước có người đang chắn đường…" và tự đi tiếp khi bỏ người. Nếu đường bị chặn quá 60 giây (`obstacle_wait_timeout_seconds` trong configs/patrol_route_settings.json) robot chuyển FAULT, cần Acknowledge FAULT trên panel. Khi robot đang đứng yên, lệnh đi qua chỗ có người sẽ bị từ chối; nên bấm thêm người sau khi robot đã chạy. Ô **Người cản đường** cho biết số người đang đứng. Màu và chữ bảng tên chỉnh trong configs/blocker_humans.json (ảnh xem trước: docs/blocker_humans_preview.png).
* **STOP** là lệnh dừng phần mềm qua kênh HTTP riêng. QUEUED chỉ xác nhận đã nhận. Sự kiện COMMAND_STATUS / COMPLETED xác nhận controller đã xử lý; theo dõi tốc độ để biết robot đã đứng yên. Mất kết nối hoặc timeout đồng nghĩa chưa xác nhận dừng.
* Sự kiện của watcher đi thẳng vào hội thoại. Polling mặc định cách nhau 500 ms cộng thời gian HTTP và render. Khi mất kết nối, dashboard đánh dấu dữ liệu cũ và thử lại với backoff tối đa 8 giây.
* Đóng UI hủy lượt đang chờ, chặn tool call tiếp theo và kết thúc tiến trình desktop. Các lệnh đã được bridge tiếp nhận có thể tiếp tục. Dùng STOP trước khi đóng nếu muốn dừng chuyển động.

## Kiến trúc và kiểm thử

LLMAgent giữ history và cố định provider cho mỗi lượt chat. Provider dùng API chat completions tương thích OpenAI của Gemini và Ollama. RobotTools là nơi duy nhất gửi lệnh HTTP cho model và nút nhanh. Tk chỉ render kết quả từ queue. Các worker riêng xử lý chat, đổi model, polling, quick action và STOP. Mỗi motion command từ UI kèm token của phiên bridge và thế hệ stop lúc tiếp nhận ý định. Bridge kiểm tra token dưới cùng lock với enqueue, nên gói tin đến muộn từ lượt cũ bị từ chối. Client cũ không gửi header vẫn dùng giao thức cũ. Nếu dùng UI với bridge phiên bản chưa trả motion_token, hãy cập nhật bridge trước khi gửi lệnh chuyển động.

    python -m unittest discover -s tests -p "test_chat_ui*.py"
    python -m unittest discover -s tests

Tài liệu giao thức provider: [Gemini](https://ai.google.dev/gemini-api/docs/openai) · [Ollama](https://docs.ollama.com/api/openai-compatibility).
