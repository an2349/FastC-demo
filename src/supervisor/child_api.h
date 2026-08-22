// Ranh giới module giữa supervisor và hai tiến trình con do module khác viết.
//
// Supervisor phải GỌI được ingest và api, nhưng không được phép biết kiểu nội
// bộ của chúng (ApiServer là class, không forward-declare rồi construct được).
// Nên ở đây chỉ khai báo HÀM TỰ DO: supervisor chỉ cần fd và cổng, phần còn
// lại thuộc về module kia. Không đụng tới các header cố định trong include/.
#pragma once

#include <cstdint>
#include <vector>

#include "fastc/fusion.h"  // SiteConfig

namespace fastc {

// ĐỊNH NGHĨA nằm ở src/ingest/receiver.cpp.
//
// pipe_write_fds[i] là đầu GHI của ống dẫn tới node có id (i + 1) -- supervisor
// bắt buộc cấu hình phải đánh id node liên tục 1..N nên ánh xạ id -> chỉ số
// luôn là (id - 1). Ingest sở hữu các fd này và phải tự đóng khi thoát.
// Trả về mã thoát cho tiến trình con.
int run_ingest_child(uint16_t udp_port, const NetworkPolicy& network,
                     const std::vector<int>& pipe_write_fds);

// ĐỊNH NGHĨA nằm ở src/api/http.cpp.
//
// Fusion chạy NGAY TRONG tiến trình này: nó rẻ và cần đúng dữ liệu mà API phục
// vụ, tách ra chỉ thêm một lần sao chép và một ranh giới đồng bộ vô ích.
// report_read_fds[i] là đầu ĐỌC luồng NodeReport của node id (i + 1).
// Bên trong: tạo Associator + ApiServer, một luồng đọc N ống rồi gọi
// update()/fuse()/publish(), luồng chính chạy ApiServer::start().
int run_api_child(uint16_t http_port, const SiteConfig& site,
                  const std::vector<int>& report_read_fds);

}  // namespace fastc
