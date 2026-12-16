# Hướng dẫn chạy dự án: mô phỏng MuJoCo + AI Agent (LLM)

## 0. Cách các phần ghép với nhau

```
 MÁY WINDOWS CỦA BẠN                                   LLM (chọn 1 trong 3)
┌──────────────────────────────┐                    ┌─────────────────────────────────┐
│ run_mujoco_sim.bat           │                    │ A. Gemini 3 Flash (Google cloud)│
│  └ mô phỏng G1 + Robot Bridge│◄── 127.0.0.1:8765 ─┤ B. Qwen 2.5 7B trên Colab (GPU) │
│ run_chat_ui.bat              │ ─── HTTPS ───────► │ C. Qwen 2.5 qua Ollama trên máy │
│  └ Chat UI (gõ lệnh)         │                    └─────────────────────────────────┘
└──────────────────────────────┘
```

- **Mô phỏng MuJoCo và Chat UI phải chạy cùng trên một máy Windows có màn hình.** Robot Bridge chỉ nhận kết nối từ chính máy đó (`127.0.0.1`), và cả mô phỏng lẫn Chat UI đều mở cửa sổ giao diện.
- **LLM có thể nằm ở nơi khác:**
  - Gemini trên cloud của Google.
  - Qwen chạy trên GPU của Google Colab.
  - Qwen chạy ngay trên máy bạn.
- Colab **không** chạy được bản mô phỏng có giao diện. Trên Colab chỉ chạy được kiểm thử không giao diện (mục 7).

| Cách | Cần gì | Ưu điểm | Nhược điểm |
|---|---|---|---|
| **A. Gemini 3 Flash** | API key Google (miễn phí) | Dễ nhất, nhanh, hiểu tiếng Việt tốt | Câu lệnh được gửi lên Google; giới hạn số lượt theo gói |
| **B. Qwen trên Colab** | Tài khoản Google, notebook Colab | Không cần GPU ở máy; model mở | URL đổi mỗi lần chạy; Colab tự ngắt khi để lâu |
| **C. Qwen trên máy** | Cài Ollama; nên có GPU | Không gửi dữ liệu ra ngoài | Chỉ dùng trên máy server; test thì dùng cách B (Colab) |

---

## 1. Cài đặt trên Windows (làm một lần)

1. Cài **Python 3.10 trở lên**. Dự án đang chạy với 3.12. Khi cài, tích ô *Add Python to PATH*.
2. Mở PowerShell tại thư mục dự án `factory_v3` và cài thư viện:

```powershell
python -m pip install mujoco numpy scipy onnxruntime pillow requests matplotlib
```

Ghi chú:
- `tkinter` có sẵn trong bản Python cài từ python.org.
- `opencv-python` là tùy chọn; có thì YOLO co ảnh nhanh hơn.

3. Kiểm tra nhanh, khoảng 30 giây, phải báo `OK`:

```powershell
python -m unittest tests.test_semantic_zone_accuracy tests.test_chat_ui_tool_calls
```

---

## 2. Chạy mô phỏng MuJoCo

```powershell
.\run_mujoco_sim.bat
```

- Cửa sổ 3D hiện ra, kèm bảng điều khiển. Dòng `Agent Bridge HTTP : http://127.0.0.1:8765` cho biết Chat UI đã có chỗ để kết nối.
- **Phím tắt:** W/A/S/D hoặc mũi tên để lái tay; Space khóa hoặc mở camera; P tạm dừng; X dừng robot; R đặt lại.
- **Tùy chọn hay dùng:**

| Tùy chọn | Tác dụng |
|---|---|
| `.\run_mujoco_sim.bat --no-perception` | Tắt camera đầu robot và YOLO, chạy nhẹ hơn |
| `.\run_mujoco_sim.bat --no-panel` | Không mở bảng điều khiển |
| `.\run_mujoco_sim.bat --port 8766` | Đổi cổng Bridge. Khi đó phải đặt thêm `$env:ROBOT_BRIDGE_URL = "http://127.0.0.1:8766"` trước khi mở Chat UI |

Giữ cửa sổ mô phỏng mở, rồi chuẩn bị LLM theo **một** trong các mục 3, 4 hoặc 5.

---

## 3. Cách A: dùng Gemini 3 Flash (khuyến nghị)

### 3.1 Lấy API key

API key gắn với tài khoản Google của bạn, nên **bạn phải tự tạo**. Không ai khác tạo hộ được.

1. Vào **Google AI Studio**: <https://aistudio.google.com/app/apikey> và đăng nhập Google.
2. Bấm **Create API key**, chọn hoặc tạo một Google Cloud project, rồi sao chép key (chuỗi bắt đầu bằng `AIza…`).
3. Xem hạn mức của gói miễn phí và điều khoản sử dụng dữ liệu trong AI Studio, trước khi dùng cho nội dung nhạy cảm.

### 3.2 Khai báo key cho dự án

Code đọc biến `GEMINI_API_KEY` ([agent/providers.py](../agent/providers.py)), từ biến môi trường hoặc từ cài đặt người dùng của Windows.

**Cách lưu lâu dài** (khuyến nghị):

```powershell
setx GEMINI_API_KEY "Api...key_cua_ban..."
```

Sau đó **đóng và mở lại** PowerShell cũng như Chat UI.

**Cách chỉ dùng trong cửa sổ PowerShell hiện tại:**

```powershell
$env:GEMINI_API_KEY = "Api...key_cua_ban..."
.\run_chat_ui.bat
```

> ⚠️ Không dán key vào file trong dự án, không commit lên git, không gửi qua chat. Nếu lỡ lộ key, vào AI Studio xóa key đó và tạo key mới.

### 3.3 Chọn model

Trong Chat UI, chọn **"Gemini 3 Flash Preview (Cloud)"** (model `gemini-3-flash-preview`). Chat UI sẽ kiểm tra key và model trước khi dùng.

---

## 4. Cách B: chạy Qwen 2.5 7B trên Google Colab

Notebook: <https://colab.research.google.com/drive/1SAXpPigDPmdhabAONz-wRbS1gvhEzBZa?usp=sharing>

### 4.1 Trên Colab

1. Mở notebook và đăng nhập Google.
2. Chọn **Runtime → Change runtime type → T4 GPU**, rồi Save.
3. Chạy lần lượt các ô:

| Ô | Việc nó làm |
|---|---|
| 1. Kiểm tra GPU | `nvidia-smi` phải hiện **Tesla T4** và `torch.cuda.is_available()` là `True` |
| 2. Cài Ollama | Cài Ollama và khởi động `ollama serve` ở cổng 11434 |
| 3. Tải model + mở đường hầm | `ollama pull qwen2.5:7b` (lần đầu mất vài phút), chạy thử một câu, rồi mở **Cloudflare quick tunnel** ra Internet |

4. Ô cuối in ra hai dòng như sau. URL của bạn sẽ khác, và **đổi mỗi lần chạy**:

```powershell
$env:OLLAMA_BASE_URL = "https://xxxx-xxxx-xxxx.trycloudflare.com/v1"
.\run_chat_ui.bat
```

5. **Để nguyên tab Colab mở** trong suốt lúc dùng. Đóng tab hoặc để quá lâu không thao tác thì Colab ngắt và URL mất hiệu lực.

### 4.2 Trên máy Windows

1. Mở PowerShell tại thư mục `factory_v3`.
2. Dán đúng hai dòng Colab vừa in.
3. Code tự đọc biến `OLLAMA_BASE_URL` ([agent/chat_workers.py](../agent/chat_workers.py)), không cần sửa file cấu hình.
4. Trong Chat UI, chọn **"Qwen 2.5 7B (Ollama Local)"**. Tên ghi "Local", nhưng biến `OLLAMA_BASE_URL` đã trỏ nó tới Colab.
5. URL **phải kết thúc bằng `/v1`**.

### 4.3 Nếu muốn tự viết lại notebook

Dưới đây là phiên bản tóm gọn, tương đương các ô trong notebook:

```python
# Ô 1: kiểm tra GPU
!nvidia-smi

# Ô 2: cài Ollama, khởi động server
!curl -fsSL https://ollama.com/install.sh | sh
import os, subprocess, time
os.environ["OLLAMA_HOST"] = "0.0.0.0:11434"
os.environ["OLLAMA_KEEP_ALIVE"] = "30m"
subprocess.Popen(["ollama", "serve"], stdout=open("/tmp/ollama.log", "w"), stderr=subprocess.STDOUT)
time.sleep(5)

# Ô 3: tải model, mở đường hầm Cloudflare, in lệnh cho Windows
!ollama pull qwen2.5:7b
!wget -q -O cloudflared https://github.com/cloudflare/cloudflared/releases/latest/download/cloudflared-linux-amd64 && chmod +x cloudflared
subprocess.Popen(["./cloudflared", "tunnel", "--url", "http://127.0.0.1:11434",
                  "--http-host-header=localhost:11434"],
                 stdout=open("/tmp/cloudflared.log", "w"), stderr=subprocess.STDOUT)
import re
for _ in range(30):
    time.sleep(1)
    m = re.search(r"https://[a-z0-9-]+\.trycloudflare\.com", open("/tmp/cloudflared.log").read())
    if m: break
print(f'$env:OLLAMA_BASE_URL = "{m.group(0)}/v1"')
print(r'.\run_chat_ui.bat')
```

> ⚠️ **Bảo mật:**
> - Quick tunnel của Cloudflare là **công khai và không có mật khẩu**: ai biết URL đều gọi được model của bạn.
> - Không chia sẻ URL.
> - Dùng xong thì vào **Runtime → Disconnect and delete runtime** để tắt.
> - Câu lệnh chat cũng đi qua Colab và Cloudflare, nên không dùng cho nội dung nhạy cảm.

---

## 5. Cách C: chạy Qwen bằng Ollama ngay trên máy

> **Lưu ý:** Cách C **chỉ chạy trên máy server** (máy chạy chính thức, có GPU đủ mạnh).
> Nếu chỉ để **test**, hãy chạy LLM trên **Colab** theo mục 4, không cài Ollama lên máy cá nhân.

1. Tải và cài Ollama: <https://ollama.com/download>.
2. Tải model và mở Chat UI:

```powershell
ollama pull qwen2.5:7b      # hoặc qwen2.5:3b nếu máy yếu
.\run_chat_ui.bat
```

3. Trong Chat UI, chọn "Qwen 2.5 7B (Ollama Local)" hoặc "Qwen 2.5 3B (Ollama Local)". Cấu hình mặc định đã trỏ tới `http://127.0.0.1:11434/v1`.

---

## 6. Dùng Chat UI

```powershell
.\run_chat_ui.bat
```

1. Chọn model ở ô **Chọn Model** (bấm **Kết nối lại model** nếu cần). Trạng thái phải là **● READY**.
2. Ô trạng thái robot không được báo **ROBOT OFFLINE**. Nếu bị báo vậy, xem lại mục 2: cửa sổ mô phỏng phải đang mở.
3. Gõ lệnh bằng tiếng Việt, ví dụ:

| Câu lệnh | Robot làm gì |
|---|---|
| "Dẫn mọi người đến phòng họp số 3" | Đi tới **ngoài cửa** Phòng họp 3, bước sang mép cửa, cúi chào và mời vào |
| "Đi vào trong phòng Debug" | Đi vào bên trong Phòng Debug |
| "Robot đang ở đâu, thấy gì?" | Báo vùng đang đứng, người và vật quanh robot |
| "Về thang máy" | Quay về thang máy |
| "Cúi chào mọi người" | Cúi chào tại chỗ |
| "Dừng lại" | Dừng ngay |

4. Các nút **👤 Thêm người cản đường** và **📦 Thêm thùng hàng** thả vật cản lên đường đi, để thử khả năng né của robot. Nút **■ STOP · Dừng robot** dừng robot ngay.

---

## 7. Chạy kiểm thử không giao diện trên Colab (tùy chọn)

Colab không có màn hình, nên không chạy được mô phỏng có cửa sổ hay Chat UI. Nhưng có thể chạy test và bộ kiểm chứng bản đồ semantic:

```python
# Repo của dự án. Nếu repo private, cần token GitHub; nhánh đang làm: feature/mujoco-autonomy
!git clone -b feature/mujoco-autonomy https://github.com/quyhuyhp123/factory_v3.git
%cd factory_v3
!pip install -q mujoco onnxruntime
import os; os.environ["MUJOCO_GL"] = "egl"     # render không màn hình bằng GPU

!python -m unittest tests.test_semantic_zone_accuracy          # vài giây
!python scripts/validate_semantic_zones.py --no-sim             # kiểm tra hình học bản đồ
!python scripts/validate_semantic_zones.py --only Phong_Hop_3   # cho robot đi thật 1 chuyến (~2-3 phút)
```

Clone từ GitHub chỉ lấy được những gì **đã commit và push**. Thay đổi chưa commit trên máy sẽ không có trên Colab.

---

## 8. Lỗi thường gặp

| Thông báo | Nguyên nhân | Cách xử lý |
|---|---|---|
| `Thiếu GEMINI_API_KEY` | Chưa khai báo key | Làm mục 3.2. Dùng `setx` thì phải mở lại PowerShell |
| `Model chưa khả dụng với API key này` | Key không có quyền dùng `gemini-3-flash-preview`, hoặc gõ sai key | Kiểm tra key trong AI Studio. Thử tạo key mới |
| `Ollama URL cần kết thúc bằng /v1` | `OLLAMA_BASE_URL` thiếu đuôi `/v1` | Dán lại đúng dòng Colab in ra |
| `Model không hỗ trợ gọi công cụ` | Model Ollama không có chức năng tool-calling | Dùng `qwen2.5:7b` hoặc `qwen2.5:3b` |
| Chat UI không kết nối được robot | Mô phỏng chưa chạy, hoặc khác cổng | Chạy `run_mujoco_sim.bat` trước; khác cổng thì đặt `ROBOT_BRIDGE_URL` |
| Qwen trên Colab đang chạy rồi ngừng trả lời | Colab ngắt phiên, URL hết hạn | Chạy lại ô cuối notebook, dán URL mới, mở lại Chat UI |
| Trả lời chậm hoặc hết thời gian | Model lớn so với máy, hoặc mạng chậm | Dùng Gemini, hoặc `qwen2.5:3b`. Có thể tăng thời gian chờ: `$env:LLM_TIMEOUT_SECONDS = "120"` |

---

*Tài liệu liên quan:*
- [Overview.md](../Overview.md): công nghệ và các hàm của hệ thống.
- [overview/TONG_KET_DU_AN.md](../overview/TONG_KET_DU_AN.md): tổng kết kèm hình ảnh.
- [Huong_dan_them_dia_diem.md](Huong_dan_them_dia_diem.md): cách thêm địa điểm mới cho robot.
