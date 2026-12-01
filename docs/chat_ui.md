# Unitree G1 – Hybrid AI Control Center

## Mở ứng dụng

Cài Python 3.10 trở lên với Tkinter. Từ thư mục dự án, thiết lập môi trường riêng một lần:

    python -m venv agent\.venv
    agent\.venv\Scripts\python -m pip install -r agent\requirements.txt

Double-click **run_chat_ui.bat**. Hoặc chạy `python -m agent.chat_ui` từ gốc dự án bằng môi trường đã cài requests. UI mở độc lập, kể cả khi Isaac Sim và model đang offline.

Để dùng robot mô phỏng trên cùng máy, mở terminal khác và chạy `.\run_sim.bat -Factory v2 -AgentBridge`. Với Linux server, dùng SSH port forwarding từ Windows:

    ssh -N -L 8765:127.0.0.1:8765 -L 11434:127.0.0.1:11434 user@server

Bỏ phần forward 11434 nếu dùng Ollama trên Windows. Có thể đặt riêng ROBOT_BRIDGE_URL và OLLAMA_BASE_URL (Ollama URL kết thúc bằng /v1). Mặc định dùng loopback. Với port forward cho bridge, dùng cùng cổng ở hai đầu để tương thích kiểm tra Host. Sửa danh sách model, timeout, chu kỳ polling và giới hạn tin nhắn trong agent/chat_ui_config.json.

## Chat và theo dõi

Gemini cần GEMINI_API_KEY trong môi trường của tiến trình UI. Không đưa khóa vào JSON. Với Qwen, chuẩn bị Ollama và model qwen2.5:3b hoặc qwen2.5:7b trước khi chọn. Dropdown kiểm tra backend trong worker; khi thất bại, model đang hoạt động vẫn phục vụ. Khi đổi từ local sang cloud, ngữ cảnh hội thoại gần nhất sẽ đi cùng lượt chat mới tới Gemini. Nội dung công cụ được gửi tới provider đang xử lý lượt đó. Agent giữ 40 tin nhắn ngữ cảnh, UI mặc định giữ 1000 tin.

Nhập tiếng Việt, nhấn **Enter** để gửi hoặc **Shift + Enter** để xuống dòng. Ví dụ: “Cho tôi biết phòng họp 3 có khả dụng không” hoặc “Đi tới phòng họp 5”. Lượt trả lời mang ID, model phản hồi, độ trễ và số tool call. Mở từng hàng trong khung công cụ; nhấp đúp vào dòng kết quả để đọc chi tiết. Metrics được agent ghi đúng một lần mỗi lượt tại logs/agent_runs/chat_metrics.jsonl, không ghi nội dung chat hay API key.

* **Kiểm tra phòng trống** hiển thị trạng thái cấu hình/cập nhật của người vận hành và thời gian. Dữ liệu này không đo người trong phòng.
* **Tuần tra Route 1 / Route 2** gửi room_1 / room_2 trên bản đồ văn phòng. Controller kiểm tra điểm xuất phát, an toàn và khả dụng.
* **STOP** là lệnh dừng phần mềm qua kênh HTTP riêng. QUEUED chỉ xác nhận đã nhận. Sự kiện COMMAND_STATUS / COMPLETED xác nhận controller đã xử lý; theo dõi tốc độ để biết robot đã đứng yên. Mất kết nối hoặc timeout đồng nghĩa chưa xác nhận dừng.
* Sự kiện của watcher đi thẳng vào hội thoại. Polling mặc định cách nhau 500 ms cộng thời gian HTTP và render. Khi mất kết nối, dashboard đánh dấu dữ liệu cũ và thử lại với backoff tối đa 8 giây.
* Đóng UI hủy lượt đang chờ, chặn tool call tiếp theo và kết thúc tiến trình desktop. Các lệnh đã được bridge tiếp nhận có thể tiếp tục. Dùng STOP trước khi đóng nếu muốn dừng chuyển động.

## Kiến trúc và kiểm thử

LLMAgent giữ history và cố định provider cho mỗi lượt chat. Provider dùng API chat completions tương thích OpenAI của Gemini và Ollama. RobotTools là nơi duy nhất gửi lệnh HTTP cho model và nút nhanh. Tk chỉ render kết quả từ queue. Các worker riêng xử lý chat, đổi model, polling, quick action và STOP. Mỗi motion command từ UI kèm token của phiên bridge và thế hệ stop lúc tiếp nhận ý định. Bridge kiểm tra token dưới cùng lock với enqueue, nên gói tin đến muộn từ lượt cũ bị từ chối. Client cũ không gửi header vẫn dùng giao thức cũ. Nếu dùng UI với bridge phiên bản chưa trả motion_token, hãy cập nhật bridge trước khi gửi lệnh chuyển động.

    python -m unittest discover -s tests -p "test_chat_ui*.py"
    python -m unittest discover -s tests

Tài liệu giao thức provider: [Gemini](https://ai.google.dev/gemini-api/docs/openai) · [Ollama](https://docs.ollama.com/api/openai-compatibility).
