# FastC2

FastC2 là hệ thống cảm biến không tiếp xúc sử dụng **Wi-Fi Channel State
Information (CSI)** để phân tích hoạt động trong không gian. Dữ liệu CSI được
thu từ các node Wi-Fi, gửi về máy chủ qua UDP, xử lý tín hiệu và tổng hợp thành
thông tin hiện diện, chuyển động, nhịp thở và vị trí khi băng thông cho phép.

Hệ thống được viết bằng C++20, chạy trên Linux và cung cấp sẵn giao diện web
cùng REST API/SSE để theo dõi kết quả theo thời gian thực.

## Tính năng chính

- Nhận và xử lý CSI từ nhiều node qua UDP.
- Phát hiện hiện diện và phân loại trạng thái chuyển động.
- Ước lượng nhịp thở từ biến thiên CSI theo thời gian.
- Ghép quan sát của nhiều node thành một mục tiêu thống nhất.
- Ước lượng vị trí 3D khi dữ liệu có đủ độ phân giải cự ly.
- Theo dõi mục tiêu bằng mô hình vận tốc và duy trì ID giữa các lần cập nhật.
- Hỗ trợ ba topology: `shared_ap`, `colocated_tx` và `mesh`.
- Giao diện giám sát 3D chạy trực tiếp trên trình duyệt, không phụ thuộc CDN.
- Công cụ sinh, ghi và phát lại dữ liệu CSI.
- Tự động khởi động lại tiến trình node khi xảy ra lỗi.

## Cách hoạt động

```text
CSI từ thiết bị
      │
      ▼
UDP ingest ──► reassembly ──► DSP từng node
                                  │
                                  ├── hiện diện / chuyển động
                                  ├── nhịp thở
                                  └── độ dài đường truyền
                                           │
                                           ▼
                                  fusion đa node
                                           │
                                           ▼
                               REST API / SSE / Web UI
```

Mỗi node chỉ tạo ra các đại lượng đo được từ tín hiệu. Tọa độ được tính tại tầng
fusion từ nhiều quan sát độc lập. Khi dữ liệu không đủ để xác định vị trí, API
trả về `position: null`.

## Yêu cầu

- Linux
- CMake 3.16 trở lên
- Trình biên dịch hỗ trợ C++20
- POSIX Threads
- `liburing-dev` (không bắt buộc, nhưng được khuyến nghị)

Trên Ubuntu/Debian:

```bash
sudo apt update
sudo apt install build-essential cmake liburing-dev curl
```

Nếu không có `liburing`, FastC2 tự động sử dụng `recvmmsg` làm backend nhận UDP.

## Cài đặt

```bash
git clone https://github.com/an2349/wifi_sensing.git
cd wifi_sensing

cmake --preset release
cmake --build --preset release --parallel
```

Các chương trình sau sẽ được tạo trong `build/release/`:

| Chương trình | Chức năng |
|---|---|
| `fastc2` | Máy chủ xử lý CSI |
| `csi_synth` | Sinh dữ liệu CSI mô phỏng |
| `csi_record` | Ghi luồng UDP CSI thành tệp |
| `csi_replay` | Phát lại một bản ghi CSI |

## Chạy nhanh bằng dữ liệu mô phỏng

### 1. Chuẩn bị cấu hình localhost

Trong `config/site.toml`, đặt:

```toml
[network]
udp_bind = "127.0.0.1"
http_bind = "127.0.0.1"
allowed_udp_sources = ["127.0.0.1/32"]
max_udp_datagrams_per_sec = 10000
```

### 2. Khởi động máy chủ

```bash
./build/release/fastc2 \
  --config config/site.toml \
  --port 9999 \
  --http-port 8765
```

### 3. Phát CSI mô phỏng

Mở terminal khác và chạy:

```bash
./build/release/csi_synth \
  --udp 127.0.0.1:9999 \
  --nodes 3 \
  --rate 50 \
  --duration 300 \
  --speed 6 \
  --subcarriers 1024 \
  --bandwidth 320 \
  --center 6000 \
  --depth 0.15 \
  --node -4.5,2.30,-4.5 \
  --node 4.5,2.50,-4.5 \
  --node 0,2.40,4.5 \
  --ap 0,2.70,0 \
  --person 15,1.0,1.2,-0.5
```

Tọa độ node và AP truyền cho `csi_synth` phải trùng với tọa độ trong
`config/site.toml`.

### 4. Mở giao diện

Truy cập:

```text
http://127.0.0.1:8765
```

Hoặc đọc dữ liệu trực tiếp từ API:

```bash
curl http://127.0.0.1:8765/api/v1/persons
```

## Kết nối node ESP32

Firmware mẫu nằm tại `iot/main.cpp`. Trước khi nạp firmware, cần thay các giá
trị sau cho phù hợp với mạng triển khai:

- `ssid` và `password`
- `serverIP` và `serverPort`
- `NODE_ID` cho từng thiết bị

Trên máy chạy FastC2, cập nhật `config/site.toml`:

```toml
[network]
udp_bind = "192.168.1.10"              # IP LAN của máy chủ
http_bind = "127.0.0.1"
allowed_udp_sources = ["192.168.1.0/24"]
max_udp_datagrams_per_sec = 10000
```

Mỗi node trong `[[nodes]]` phải có đúng `id`, địa chỉ MAC và tọa độ lắp đặt.

> Không commit SSID, mật khẩu Wi-Fi hoặc thông tin mạng thật lên repository.

## Cấu hình hiện trường

Toàn bộ cấu hình runtime nằm trong `config/site.toml`.

### Không gian

```toml
[room]
bounds = { x = [-5.0, 5.0], y = [0.0, 2.8], z = [-5.0, 5.0] }
```

Hệ tọa độ sử dụng mét; `x` và `z` nằm trên mặt sàn, `y` là chiều cao.

### Topology

```toml
[topology]
mode = "shared_ap"
```

| Chế độ | Mô hình triển khai |
|---|---|
| `shared_ap` | Nhiều node thu dùng chung một AP phát |
| `colocated_tx` | Mỗi node thu đi cùng một thiết bị phát đặt gần nó |
| `mesh` | Các node có thể vừa phát vừa thu |

### Khai báo node

```toml
[[nodes]]
id = 1
pos = [-4.5, 2.30, -4.5]
mac = "aa:bb:cc:dd:ee:01"
```

Với `shared_ap`, khai báo thêm AP:

```toml
[ap]
pos = [0.0, 2.70, 0.0]
mac = "02:00:00:aa:bb:cc"
```

Sau khi thay đổi cấu hình, khởi động lại `fastc2` để áp dụng.

## Khả năng theo băng thông

Độ phân giải cự ly phụ thuộc trực tiếp vào băng thông CSI:

| Băng thông | Độ phân giải cự ly lý thuyết | Khả năng sử dụng |
|---|---:|---|
| 20 MHz | 15,00 m | Hiện diện, chuyển động, nhịp thở, vùng gần node |
| 40 MHz | 7,50 m | Phân tích đỉnh trễ và chẩn đoán đường truyền |
| 160 MHz | 1,88 m | Định vị 3D thô |
| 320 MHz | 0,94 m | Định vị 3D với độ phân giải tốt hơn |

FastC2 không suy diễn tọa độ từ dữ liệu 20 MHz nếu phép đo không đủ độ phân giải.

## API

| Endpoint | Nội dung |
|---|---|
| `GET /` | Giao diện giám sát 3D |
| `GET /api/v1/persons` | Danh sách mục tiêu và kết quả cảm biến |
| `GET /api/v1/nodes` | Topology, kích thước phòng và vị trí node |
| `GET /api/v1/health` | Trạng thái máy chủ và độ mới của dữ liệu |
| `GET /api/v1/stream` | Luồng cập nhật Server-Sent Events |

Ví dụ theo dõi SSE:

```bash
curl -N http://127.0.0.1:8765/api/v1/stream
```

## Ghi và phát lại CSI

Ghi luồng CSI từ UDP vào tệp:

```bash
./build/release/csi_record --port 9999 --out capture.csi
```

Phát lại bản ghi:

```bash
./build/release/csi_replay \
  --file capture.csi \
  --host 127.0.0.1 \
  --port 9999 \
  --speed 4
```

Xem đầy đủ tùy chọn của từng chương trình bằng `--help`.

## Cấu trúc thư mục

```text
include/fastc/   Public headers và hợp đồng dữ liệu
src/ingest/      Nhận UDP, kiểm soát nguồn và ghép mảnh
src/node/        DSP, phát hiện hoạt động, nhịp thở và ranging
src/fusion/      Ghép quan sát, giải vị trí, hiệu chuẩn và tracking
src/api/         HTTP API, SSE và giao diện web
src/supervisor/  Quản lý các tiến trình runtime
tools/           Công cụ synth, record và replay
iot/             Firmware mẫu cho ESP32
config/          Cấu hình hiện trường
```

## Bảo mật mạng

Luồng UDP CSI hiện không mã hóa và không xác thực. Chỉ nên triển khai FastC2
trên máy tin cậy hoặc VLAN riêng, giới hạn `allowed_udp_sources` đúng theo IP
của thiết bị và không mở cổng ingest trực tiếp ra Internet.
