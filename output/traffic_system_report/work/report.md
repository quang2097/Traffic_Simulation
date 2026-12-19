:::cover
BÁO CÁO PHÂN TÍCH VÀ THIẾT KẾ HỆ THỐNG
HỆ THỐNG MÔ PHỎNG GIAO THÔNG
VÀ ĐIỀU KHIỂN ĐÈN TÍN HIỆU BẰNG HỌC TĂNG CƯỜNG
TRAFFIC LAB — NATIVE
Tài liệu mô tả hệ thống hiện tại
Khảo sát mã nguồn ngày 19 tháng 12 năm 2026
Tham khảo cấu trúc trình bày của Báo cáo KMA
2026

:::page
# THÔNG TIN TÀI LIỆU VÀ LỜI MỞ ĐẦU
| Thuộc tính | Giá trị |
| Đối tượng khảo sát | Traffic Lab trong kho mã Traffic_Simulation |
| Phiên bản mã nguồn | Commit nền 97c3791acc594bb99ecbdca603379b58f3a8a58d và các sửa đổi hiện có trong working tree ngày 19/12/2026 |
| Phạm vi chính | Ứng dụng desktop, mô phỏng Native, điều khiển tín hiệu, dữ liệu và huấn luyện RL |
| Luồng huấn luyện hiện tại | train 12102026.ipynb; native-20261210-v2 |
| Tài liệu mẫu | Bao_cao_KMA.docx và Bao_cao_KMA.pdf; tham khảo bố cục học thuật |

## Lời mở đầu
Một hệ thống điều khiển đèn cần được đánh giá trong quan hệ với dòng phương tiện, hình học đường, thời gian chuyển pha và điều kiện phát sinh nhu cầu. Traffic Lab cung cấp môi trường để thiết kế các thành phần này, chạy mô phỏng và so sánh bộ điều khiển theo những phép đo có thể lưu lại. Báo cáo tổ chức nội dung theo ba chương: bài toán và yêu cầu; ca sử dụng và hành vi; thiết kế và đánh giá hệ thống.

Nội dung được xây dựng từ mã nguồn và tài liệu của dự án. Tài liệu KMA cung cấp cách tổ chức báo cáo; các chức năng quản lý siêu thị, công nghệ Java và dữ liệu của đề tài mẫu không được sử dụng làm bằng chứng cho Traffic Lab.

## Tóm tắt
Traffic Lab là ứng dụng C++17 trên Windows, có trình biên tập mạng đường, mô phỏng phương tiện, quản lý nhóm đèn và kết nối với quy trình học tăng cường bằng Python. Native là động cơ được phát triển, huấn luyện và kiểm định hiện hành. Bộ điều khiển duy trì xanh tối thiểu và đầy đủ chuỗi Tg, vàng, Tr. Luồng huấn luyện mới dùng dữ liệu schema 9, quan sát camera theo lớp hàng chờ, chọn xanh sau giải phóng giao lộ, và DDQN có lưu trạng thái học đầy đủ. [1–4]

Phạm vi khảo sát không bao gồm thử nghiệm ngoài đường, nhận dạng ảnh camera thật hoặc chứng nhận an toàn thiết bị. Kết quả kiểm tra được nêu rõ phạm vi; báo cáo không suy diễn mức giảm ùn tắc từ kiến trúc hoặc từ giá trị loss của mô hình.

:::page
# MỤC LỤC
:::toc

:::page
# DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT
| Ký hiệu | Diễn giải và cách sử dụng trong báo cáo |
| Native | Động cơ mô phỏng C++ của dự án; động cơ hiện hành |
| RL | Reinforcement Learning, học tăng cường |
| DQN / DDQN | Mạng giá trị hành động; Double-DQN tách chọn hành động và ước lượng mục tiêu |
| CQL | Conservative Q-Learning; bước học ngoại tuyến khởi động có tính bảo thủ |
| UI | Giao diện người dùng của ứng dụng desktop |
| ROI | Vùng quan sát hàng chờ phía trước một tín hiệu |
| Tg | Đếm ngược an toàn khi đèn vẫn xanh trước pha vàng |
| Tr | Khoảng giải phóng giao lộ khi tất cả nhóm được điều khiển đều đỏ |
| G / C | Số nhóm tín hiệu / số camera được ánh xạ |
| Hold | Hành động giữ phục vụ hiện tại; tính hợp lệ tùy trạng thái |
| Mask | Mặt nạ xác định các hành động hợp lệ |
| Seed | Hạt giống ngẫu nhiên; phải đi kèm kịch bản và cấu hình để tái lập |
| Episode | Một lượt mô phỏng với điểm bắt đầu và ranh giới kết thúc rõ ràng |
| Replay | Bộ nhớ các chuyển tiếp phục vụ cập nhật mô hình |
| TorchScript / ONNX | Định dạng xuất mô hình dùng để suy luận |
| JSONL / CSV | Dữ liệu JSON mỗi dòng / bảng dữ liệu phân cách bằng dấu phẩy |
| Checkpoint | Trạng thái học gồm mô hình, optimizer, replay, tiến độ và các bộ sinh ngẫu nhiên |
| Schema / contract | Phiên bản cấu trúc dữ liệu / hợp đồng đầy đủ về đầu vào, hành động và ý nghĩa |

Khoảng cách dùng mét, vận tốc dùng m/s, thời gian điều khiển dùng giây mô phỏng. Thời gian thực trên máy tính được ghi riêng. Nhãn nhóm trên giao diện bắt đầu từ 1; chỉ số nhóm trong dữ liệu bắt đầu từ 0. [3, 5]

:::page
# CHƯƠNG 1. BÀI TOÁN VÀ YÊU CẦU HỆ THỐNG
## 1.1. Bài toán và mục tiêu
Trong mô phỏng giao thông, một bộ đèn có thể làm giảm hàng chờ ở hướng này nhưng kéo dài chờ đợi ở hướng khác. Một chính sách có thông lượng cao cũng có thể che giấu việc một nhóm ít xe thường xuyên không được phục vụ. Do đó, bài toán của Traffic Lab gồm xây dựng môi trường chuyển động có ràng buộc vật lý, kiểm soát trình tự đèn và đo đồng thời chi phí chờ, lượng xe hoàn thành, can thiệp bắt buộc và các sự kiện xóa xe.

Ứng dụng cho phép người dùng tạo mạng đường, xác định điểm sinh và đích, gán kết nối làn, cấu hình phương tiện và ánh xạ tín hiệu vào các nhóm phục vụ. Trên cùng môi trường đó, người dùng có thể chạy lịch cố định, thu thập dữ liệu hoặc sử dụng chính sách học tăng cường. Quy trình đánh giá cần giữ nguyên những điều kiện liên quan trước khi so sánh bộ điều khiển. [1, 3]

## 1.2. Phạm vi hệ thống hiện tại
Native là mục tiêu duy nhất cho phát triển và tối ưu hóa đang diễn ra, theo định hướng dự án ngày 10/12/2026. Mã SUMO và TraCI còn trong kho để lưu tương thích lịch sử. Chúng không phải thành phần cần cài cho quy trình Native được trình bày ở đây. Huấn luyện trực tiếp, chọn mô hình bằng validation và kiểm thử chính sách trong luồng mới đều dùng Native. [1–4]

Các chức năng đã có gồm trình biên tập mạng đường, làn và đèn; mô phỏng nhiều loại xe; thu thập dữ liệu hàng chờ; bộ điều khiển Hold/chuyển nhóm; huấn luyện và xuất mô hình; lưu cấu hình đóng gói; chạy so sánh và xuất kết quả. Nhận dạng camera ảnh thật, kết nối tủ điều khiển vật lý và vận hành giao lộ thực nằm ngoài phạm vi hiện thực hóa hiện nay. [3]

## 1.3. Mục tiêu phân tích
Báo cáo làm rõ dữ liệu đi từ trạng thái mô phỏng đến đầu vào chính sách, cách một yêu cầu đổi nhóm đi qua các pha an toàn, cách chi phí chờ được ghi nhận trong thời gian kéo dài của hành động và cách trọng số được đưa trở lại ứng dụng. Việc phân tích ưu tiên mã nguồn hiện hành khi tài liệu cũ mô tả giá trị mặc định khác. Các đề xuất phát triển được tách khỏi chức năng đã tồn tại.

:::page
## 1.4. Tác nhân và nhóm chức năng
Các tác nhân sau thể hiện vai trò công việc. Đây không phải các vai trò phân quyền tài khoản, vì dự án hiện là ứng dụng desktop và không triển khai mô hình tài khoản như hệ thống web trong báo cáo mẫu.

| Tác nhân | Mục tiêu | Chức năng trực tiếp |
| Người thiết kế kịch bản | Tạo mạng đường và tín hiệu hợp lệ | Vẽ đường, sửa làn, xác định đích, gán hướng rẽ, nhóm và bộ định thời |
| Người vận hành mô phỏng | Quan sát và kiểm tra hành vi | Start, Pause, Step, đặt seed, cấu hình loại xe và theo dõi thống kê |
| Người huấn luyện chính sách | Xây dựng bộ điều khiển theo dữ liệu | Thu thập episode, chạy notebook, kiểm tra hợp đồng dữ liệu, xuất mô hình |
| Người đánh giá | So sánh kết quả có kiểm soát | Chọn seed, nhu cầu, điều kiện dừng, chạy thử theo cặp và xuất CSV |
| Lập trình viên | Bảo trì tính đúng đắn | Biên dịch, chạy hồi quy, đối chiếu metadata và kiểm tra tương thích |

## 1.5. Yêu cầu chức năng
| Mã | Yêu cầu đã được hệ thống hỗ trợ |
| F01 | Tạo và chỉnh sửa bản đồ, node, đường, số làn, chiều rộng và kết nối làn |
| F02 | Thiết lập điểm sinh, đích đến, tỷ lệ loại xe và phân bố tham số chuyển động |
| F03 | Chạy Native, tạm dừng, bước thời gian và quan sát trạng thái xe, hàng chờ |
| F04 | Gán tín hiệu vào nhóm; lịch cố định hoặc Hold/chuyển nhóm có mask |
| F05 | Ghi dữ liệu có metadata, phiên ghi, chuyển tiếp, camera và vết chi phí |
| F06 | Huấn luyện mới trên Native, validation riêng và khôi phục trạng thái học |
| F07 | Tải TorchScript/ONNX cùng hợp đồng camera, bộ định thời và hành động |
| F08 | Lưu/mở cấu hình .traffic; thử nghiệm, giữ kết quả và xuất CSV |

Các yêu cầu này được đối chiếu với README, các lớp điều khiển, bộ ghi dữ liệu, notebook mới và các mô-đun kiểm thử. Phụ lục A chỉ ra vị trí mã nguồn để lần theo từng chức năng. [1, 3–7]

:::page
## 1.6. Yêu cầu phi chức năng và bất biến
| Nhóm | Ràng buộc và ý nghĩa kiểm chứng |
| An toàn pha | Tối đa một nhóm của bộ điều khiển ở xanh; không rút ngắn Tg, vàng hoặc Tr |
| An toàn chuyển động | Quyết định vận tốc và kiểm tra chuyển động cuối phải bảo vệ khoảng hở thân xe, làn và vùng đường hợp lệ |
| Tái lập | Lưu seed, hình học, nhu cầu, cấu hình phương tiện, camera, bộ điều khiển và phiên bản thực thi |
| Toàn vẹn dữ liệu | Mỗi episode có ranh giới; tệp gộp không làm mất bản ghi từng phiên; lỗi ghi không được phát lại hành động mô phỏng |
| Tương thích | Giữ cách diễn giải của hợp đồng mô hình/dữ liệu cũ; không đổi nhãn schema để ép tương thích |
| Độ quan sát | Tách chi phí chờ, thông lượng, va chạm, can thiệp bắt buộc và xóa xe |
| Khả năng phục hồi | Tệp cấu hình được kiểm tra trước khi thay thế; checkpoint lưu đầy đủ trạng thái học |

Xanh tối thiểu là thời gian phục vụ tính từ khi nhóm thực sự chuyển xanh. Tg là khoảng vẫn xanh sau yêu cầu chuyển đã được chấp nhận. Hai đại lượng này có vai trò khác nhau. Nếu chỉ kiểm tra tổng thời gian có màu xanh mà bỏ qua ranh giới chấp nhận yêu cầu, bộ điều khiển có thể bị mô tả sai. [3, 5]

## 1.7. Tiêu chí chấp nhận theo luồng công việc
Một kịch bản đạt yêu cầu thiết kế khi các làn tiếp tục có đích hoặc lối ra hợp lệ, điểm sinh có đường tới đích và tín hiệu gắn đúng hướng. Một lần ghi đạt yêu cầu dữ liệu khi observation, action, mask, thời lượng và reward cùng diễn giải được bằng metadata của phiên. Một mô hình chỉ đủ điều kiện nạp khi hình dạng và ý nghĩa đầu vào, ánh xạ camera/nhóm và hợp đồng điều khiển đều phù hợp.

Một kết quả thử chính sách chỉ có giá trị so sánh khi điều kiện phát sinh xe và cách tính hoàn thành được kiểm soát. Số xe giảm sau khi xóa phương tiện không được dùng thay cho số xe đến đích. Tính hợp lệ của mặt nạ hành động cũng không chứng minh rằng các chuyển động cùng nhóm đã được thiết kế an toàn cho một giao lộ ngoài thực địa. [3, 6]

:::page
## 1.8. Công nghệ và tổ chức thực thi
| Thành phần | Công nghệ và trách nhiệm |
| Lõi mô phỏng | C++17; thư viện CMake traffic; trạng thái, chuyển động, hình học và tín hiệu |
| Giao diện desktop | Dear ImGui, Win32 và OpenGL; target traffic_ui, tên đầu ra cấu hình được |
| Môi trường không giao diện | traffic_training; chạy Native để ghi dữ liệu và tương tác với Python |
| Huấn luyện | Python, PyTorch; notebook mới và native_training_20261210.py |
| Suy luận | Tiến trình Python tồn tại qua nhiều yêu cầu; TorchScript hoặc ONNX Runtime |
| Dữ liệu | PNG, .nodes, .signals, JSON/JSONL, CSV và gói .traffic |
| Xây dựng và kiểm tra | CMake 3.20 trở lên; hướng dẫn chính dùng MSYS2 UCRT64 GCC và Ninja |

Không có cơ sở dữ liệu quan hệ hay REST API nghiệp vụ tương tự đề tài siêu thị. Dữ liệu bền vững được lưu bằng tệp kịch bản, chỉ mục dataset, cấu hình đóng gói và checkpoint. Quan hệ giữa các thực thể được bảo đảm bởi mã đọc/ghi, metadata và kiểm tra hợp đồng. [1, 3, 7]

## 1.9. Phương pháp khảo sát
Khảo sát bắt đầu từ README và tài liệu bàn giao, sau đó theo luồng thực thi qua Simulation, TrainingData, TrainingRunner, PolicyRuntime và bộ huấn luyện mới. Các mô tả quan trọng về bộ định thời, observation và reward được đối chiếu trực tiếp với mã nguồn. Tài liệu chuyên đề hỗ trợ giải thích nhưng không thay thế mã khi có chênh lệch giá trị.

Các ca kiểm tra Native nhỏ được biên dịch và chạy để xác nhận một phần hành vi nền. Báo cáo không chạy ngân sách học 60.000 quyết định, không thử mạng đường ngoài phạm vi các fixture và không thu thập dữ liệu thực địa. Các phép đo hiệu năng lưu trong kho chỉ được trích dẫn kèm thời điểm và điều kiện ban đầu. [8–12]

:::page
# CHƯƠNG 2. CA SỬ DỤNG VÀ HÀNH VI HỆ THỐNG
## 2.1. Tổng quan ca sử dụng
![Hình 2.1. Các vai trò và ca sử dụng chính của Traffic Lab](usecases.png)

| Mã | Ca sử dụng | Kết quả chính |
| UC01 | Thiết kế và lưu kịch bản | Mạng đường, tín hiệu và cấu hình có thể mở lại |
| UC02 | Chạy Native và lịch cố định | Diễn tiến giao thông và thống kê có thể quan sát |
| UC03 | Thu thập dữ liệu | Episode có chuyển tiếp và metadata nhất quán |
| UC04 | Huấn luyện chính sách mới | Trạng thái học và mô hình được chọn bằng validation |
| UC05 | Nạp và điều khiển bằng chính sách | Hành động đi qua bộ điều khiển an toàn |
| UC06 | So sánh và lưu kết quả | Kết quả theo seed, bộ điều khiển và cấu hình thử |

Các vai trò có thể do cùng một người đảm nhiệm. Mỗi ca sử dụng mô tả điều kiện đầu vào và đầu ra, vì tên tệp hoặc số chiều mạng riêng lẻ chưa đủ xác định một thí nghiệm. Những thao tác thay đổi hình học thường làm dừng hoặc đặt lại giao thông; chúng không phải thao tác sửa nóng một thí nghiệm đang diễn ra. [1, 3, 6, 7]

:::page
## 2.2. UC01 — Thiết kế và lưu kịch bản
| Thuộc tính | Đặc tả |
| Tác nhân | Người thiết kế kịch bản |
| Tiền điều kiện | Ứng dụng mở; có nền PNG hoặc vùng biên tập; xác định đơn vị mét/pixel |
| Kích hoạt | Tạo mới hoặc mở kịch bản để sửa |
| Hậu điều kiện | Mạng có đường tới đích, lối ra làn rõ ràng và cấu hình được lưu |

1. Nạp bản đồ nền hoặc chọn mạng có sẵn; kiểm tra tỷ lệ vật lý.
2. Tạo node và vẽ đường hoặc từng làn; đặt chiều, số làn và chiều rộng theo điểm hình học.
3. Gán điểm sinh, tốc độ phát sinh và đích. Với mỗi làn tiếp tục, chọn các làn đích cho phép trong trình sửa kết nối.
4. Đặt tín hiệu đúng hướng tiếp cận, chia dải làn và gán các tín hiệu cần phục vụ đồng thời vào nhóm.
5. Kiểm tra đường đi và cấu hình bộ định thời. Lưu các tệp thành phần kèm .signals hoặc lưu một gói .traffic hoàn chỉnh.

## Luồng ngoại lệ
Khi một làn không có đích và không có lối ra được khai báo, hệ thống từ chối Play, Step hoặc sinh xe và báo vị trí cần sửa. Một kết nối có ý nghĩa logic vẫn có thể không khả thi về hình học: đường cho phép không làm xe đi qua tường, vạch chia hoặc một khoảng quay không đủ chỗ. Khi cấu hình bị hỏng hoặc thiếu trường hợp lệ, thao tác nạp phải bị từ chối trước khi thay thế thiết lập hiện tại. [7, 9]

## Dữ liệu và ràng buộc
Mạng .nodes chứa định danh, hình học, chiều đường và kết nối. Tín hiệu, vùng quan sát và ánh xạ nhóm đi trong tệp .signals tương ứng. Gói .traffic nhúng cả bản đồ và mạng, giảm phụ thuộc vào đường dẫn tệp cũ. Mở gói chuẩn bị một lượt mới đang tạm dừng ở thời gian 0; nó không khôi phục vị trí đội xe đang chạy. [3, 7]

:::page
## 2.3. UC02 — Chạy Native và lịch đèn cố định
| Thuộc tính | Đặc tả |
| Tác nhân | Người vận hành mô phỏng |
| Tiền điều kiện | Mạng và đích hợp lệ; cấu hình loại xe, điểm sinh, tín hiệu đã xác định |
| Kích hoạt | Start hoặc Step trong workspace Simulate |
| Hậu điều kiện | Thời gian mô phỏng tăng theo bước được chấp nhận; thống kê cập nhật |

1. Chọn Native và seed; kiểm tra tỷ lệ phương tiện, giới hạn số xe và tốc độ sinh.
2. Với lịch cố định, gán tín hiệu vào cùng nút liên kết và các nhóm phục vụ. Đặt xanh cơ sở, Tg, vàng và Tr.
3. Áp dụng lịch xoay nhóm. Trong một chu kỳ, nhóm hiện tại xanh cơ sở, tiếp tục xanh trong Tg, chuyển vàng, rồi tất cả đỏ trong Tr trước nhóm tiếp theo.
4. Start để chạy, Pause để dừng hoặc Step để quan sát khoảng thời gian ngắn. Theo dõi xe dừng, xe hoàn thành, can thiệp an toàn và các sự kiện loại bỏ.
5. Lưu kết quả cần giữ trước khi đóng ứng dụng; lưu cấu hình riêng để tái tạo thiết lập.

## Điều kiện và hành vi cần phân biệt
Thay đổi tốc độ phát lại ảnh hưởng thời gian thực để quan sát, không thay đổi đơn vị của bộ định thời. Các lớp bước thời gian cũng khác nhau: lời gọi ngoài có thể là 0,1 giây nhưng Native chia chuyển động thành các bước không quá 0,01 giây. Việc chờ suy luận chính sách không phải thời gian giao thông tiếp tục chạy. [3, 10]

Lịch xoay nhóm cố định và baseline cyclic của bộ huấn luyện là hai quy tắc riêng. Baseline cyclic chọn nhóm đủ điều kiện có hàng chờ sau thời gian phục vụ cấu hình; nó nhạy với nhu cầu và không tái hiện hoàn toàn lịch cố định của giao diện. Báo cáo so sánh phải ghi rõ loại baseline đã sử dụng. [4]

:::page
## 2.4. UC03 — Thu thập dữ liệu schema 9
| Thuộc tính | Đặc tả |
| Tác nhân | Người huấn luyện chính sách |
| Tiền điều kiện | Kịch bản Native chạy được; nhóm/camera và bộ định thời nhất quán |
| Đầu vào | Thư mục dataset, seed, camera, cấu hình reset và kiểu lựa chọn nhóm |
| Đầu ra | Bản ghi từng phiên, metadata, CSV chẩn đoán và chỉ mục JSONL |

1. Kiểm tra từng signal_id, camera và nhóm. Nếu cần đầu vào camera hiện hành qua runner, yêu cầu observation-schema cameras-timed và bật đúng hợp đồng chọn xanh muộn.
2. Chọn camera theo lớp, thời gian đổi lớp, lịch sử xanh và reward V3. Không dựa vào mặc định của API cấp thấp để suy ra đây là schema 9.
3. Chọn thư mục mới hoặc chế độ nối thêm. Đặt thời lượng episode, giới hạn xe, seed và tham số sinh ngẫu nhiên.
4. Bắt đầu ghi. Bộ điều khiển xác định mask hợp lệ, mô phỏng thực thi hành động và bộ ghi lưu trạng thái trước/sau, thời lượng, chi phí, hành động và dấu can thiệp.
5. Kết thúc hoặc reset episode qua quy trình hoàn tất. Kiểm tra metadata và chỉ mục đã được công bố; giữ bản ghi từng phiên để có thể kiểm toán.

## Ngoại lệ và tiêu chí hoàn tất
Nếu hợp đồng camera/nhóm thay đổi, nên thu một dataset tách biệt thay vì nối dữ liệu chỉ vì số cột bằng nhau. Nếu công bố chỉ mục gộp thất bại, bản ghi từng phiên còn lại phục vụ phục hồi; không chạy lại một STEP đã có thể được thực thi. Một episode bị ngắt không được ghép với episode mới như một chuỗi thời gian liên tục. [3, 5]

Can thiệp maximum-red được ghi theo sự kiện thực. Luồng native-20261210-v2 giữ hậu quả và chi phí của can thiệp trong return của hành động gốc. Không áp dụng nguyên quy tắc lọc forced của trainer CQL cũ cho luồng v2. Đây là khác biệt quan trọng khi dùng lại dữ liệu thô. [4]

:::page
## 2.5. UC04 — Huấn luyện chính sách Native mới
| Thuộc tính | Đặc tả |
| Tác nhân | Người huấn luyện chính sách |
| Điểm vào | training script/train 12102026.ipynb |
| Tiền điều kiện | traffic_training được biên dịch; Python có phụ thuộc; mạng và camera hợp lệ |
| Hậu điều kiện | Có training_state.pt và mô hình triển khai được chọn bằng validation |

1. Chạy các ô nhập và định nghĩa; cấu hình 3A–3E về đường dẫn, camera/bộ định thời, lưu lượng, học và đánh giá.
2. Chạy preflight để kiểm tra tệp, runner, schema, ánh xạ và các ràng buộc. Giữ seed validation/test tách khỏi dữ liệu học.
3. Thu thập demonstration mới hoặc nhập dữ liệu thô đúng hợp đồng đã hoàn tất. Chạy warm start CQL nhỏ nếu được cấu hình.
4. Chạy DDQN với Native. Mỗi episode dùng seed mới và các điều kiện giao thông được ghi lại; cập nhật từ replay theo quyết định thực sự có thể điều khiển.
5. Chạy greedy validation ở các mốc quy định, chọn mô hình theo chi phí giao thông trên các trường hợp cố định.
6. Thử cuối trên seed chưa dùng để chọn mô hình; xuất trọng số, hợp đồng, đồ thị và báo cáo.

## Khôi phục và giới hạn
training_state.pt lưu mô hình online/target, optimizer, replay/priorities, RNG, tiến độ, lịch sử và mô hình tốt nhất. Để tiếp tục cần cấu hình cùng hợp đồng. Có thể tăng tổng ngân sách quyết định trong giới hạn được hỗ trợ, nhưng không đổi camera hoặc quy tắc giao thông giữa chừng rồi coi đó là cùng lượt học. Episode vật lý đang dở được reset mới khi phục hồi. [4]

Checkpoint v1 không được tiếp tục trong v2 vì replay cũ bỏ mất hậu quả can thiệp. Dữ liệu thô schema 9 còn hợp lệ có thể được đọc lại theo manifest và dựng return mới; trọng số, optimizer và replay v1 không vì thế trở thành tương thích. [4]

:::page
## 2.6. UC05 — Nạp mô hình và điều khiển đèn
| Thuộc tính | Đặc tả |
| Tác nhân | Người vận hành hoặc người đánh giá |
| Tiền điều kiện | Có TorchScript/ONNX và metadata phù hợp kịch bản hiện tại |
| Kích hoạt | Load policy trong RL controller và bật điều khiển |
| Hậu điều kiện | Hành động hợp lệ được áp dụng qua HoldSignalController |

1. Chọn interpreter Python và loại mô hình Auto; chọn tệp trọng số dùng suy luận.
2. Kiểm tra số nhóm, camera, signal_id, thứ tự đặc trưng, các bộ định thời và chế độ group_order.
3. Kiểm tra hiệu chuẩn ROI. Khi muốn dùng đúng hiệu chuẩn đã huấn luyện, chọn rõ việc sử dụng cấu hình camera từ trọng số.
4. Khởi động điều khiển. PolicyRuntime chuyển observation cho worker Python, nhận kết quả và kiểm tra ngữ cảnh yêu cầu.
5. Bộ điều khiển kiểm tra yêu cầu. Một yêu cầu chuyển được chấp nhận chạy đủ Tg, vàng, Tr; ở ranh giới chọn xanh muộn, dữ liệu hàng chờ được lấy lại.

## Sai lệch và xử lý
Số chiều bằng nhau không bảo đảm hai mô hình có cùng hợp đồng. Schema 8 và 9 có thể cùng 36 giá trị nhưng khác thời điểm chọn nhóm xanh. Camera cũng có thể khác ánh xạ dù cùng số lượng. Mô hình phải được kiểm tra bằng metadata chứ không sửa thứ tự đầu vào đến khi chạy được. [3, 5]

Worker là tiến trình được duy trì qua nhiều yêu cầu. Ở ranh giới suy luận, thời gian mô phỏng chờ phản hồi; độ trễ theo thời gian thực vẫn cần quan sát nhưng không được cộng vào chờ giao thông. Phản hồi thuộc epoch hoặc loại quyết định đã cũ bị bỏ qua. Khi cấu hình hình học/nhóm thay đổi, cần dừng và cấu hình lại bộ điều khiển. [3, 10]

:::page
## 2.7. UC06 — So sánh và lưu kết quả
| Thuộc tính | Đặc tả |
| Tác nhân | Người đánh giá |
| Tiền điều kiện | Kịch bản Native hợp lệ; mô hình đã nạp nếu thử RL |
| Kích hoạt | Start test batch trong Testing |
| Hậu điều kiện | Kết quả từng lượt có cấu hình, điều kiện dừng và thống kê |

1. Chọn lịch cố định, RL hoặc so sánh theo cặp fixed time + RL. Đặt thời gian mô phỏng và/hoặc số xe hoàn thành làm điều kiện dừng.
2. Chọn seed, số lặp, cách tăng seed, giới hạn xe và dải tốc độ phát sinh. Giữ cùng nhu cầu cung cấp cho hai lượt trong một cặp.
3. Bắt đầu batch. Mỗi lượt đặt lại xe, thống kê và thời gian; các chỉnh sửa kịch bản/bộ điều khiển bị khóa trong khi chạy.
4. Xem kết quả trong Results; mở snapshot để đọc cả cấu hình và các bộ đếm riêng.
5. Xuất CSV kết quả thử. Nếu chỉ dừng theo số xe hoàn thành, nên cân nhắc thêm giới hạn thời gian để tránh lượt không kết thúc khi kẹt.

## Nhu cầu cung cấp và xe thực sự chèn
Ở chế độ Testing, một giá trị đỉnh R được lấy mẫu trong từng khoảng; tốc độ tại node i bằng R nhân tỷ lệ tốc độ gốc của node đó so với node lớn nhất. Thời điểm xe được cung cấp dựa trên các dòng ngẫu nhiên có seed và độc lập với lựa chọn bộ điều khiển. Khi đạt cap, yêu cầu vẫn được tính vào offered arrivals nhưng không thành một hàng đợi ẩn. Vì vậy cần báo cả offered, inserted và completed. [6]

Kết quả giữ trong bộ nhớ qua các lượt trong cùng phiên ứng dụng; cần xuất CSV trước khi đóng để lưu bền vững. Thống kê xe hoàn thành có thể gồm cơ chế green-completion nếu bật, nên phải đọc riêng số đến đích, hoàn thành do quy tắc khác và xóa xe. [6]

:::page
## 2.8. Biểu đồ hoạt động của chu trình dữ liệu và học
![Hình 2.2. Luồng từ kiểm tra kịch bản đến xuất mô hình được chọn](activity.png)

Preflight kiểm tra cấu hình trước khi tốn ngân sách học. Nhánh dữ liệu nhập lại chỉ chấp nhận episode hoàn tất đúng hợp đồng. Dữ liệu validation và final test đi vào báo cáo đánh giá, không đi vào replay. Khi có nhiều checkpoint, mô hình triển khai là bản tốt nhất trên validation; trạng thái khôi phục giữ mô hình đang học mới nhất. [4]

Tách hai loại trạng thái này giúp tiếp tục học mà không làm mất mô hình đã được chọn. Các đường lỗi ghi hoặc timeout cần kết thúc có kiểm soát và bảo toàn checkpoint. Đặc biệt, không gửi lại một STEP không rõ đã tiến thời gian hay chưa, vì có thể tạo một chuyển tiếp khác với chuyển tiếp mà phía Python tin đã quan sát.

:::page
## 2.9. Biểu đồ tuần tự của một quyết định điều khiển
![Hình 2.3. Suy luận bất đồng bộ và thực thi yêu cầu qua bộ điều khiển](sequence.png)

Observation được tạo từ trạng thái Native và các đồng hồ điều khiển. PolicyRuntime quản lý trao đổi với worker; worker trả điểm số/hành động theo mô hình đã nạp. Quyết định đầu tiên khi đang xanh là yêu cầu bắt đầu giải phóng giao lộ, không phải lệnh bỏ qua các pha. [3, 10]

Ở free order với late_green_v1, sau Tr bộ điều khiển đưa ra trạng thái select_green mới. Nếu vẫn có hàng chờ, mô hình chọn trong các nhóm đủ điều kiện theo dữ liệu lúc đó. Hold không hợp lệ ở ranh giới này. Nếu mọi hàng chờ đã biến mất, mask cho một đích dự phòng xác định để không giữ tất cả đỏ vô hạn. Nhánh fixed order và can thiệp bắt buộc phục vụ đích đã quy định.

Việc chờ worker diễn ra ở ranh giới suy luận. Nó không làm thời gian mô phỏng tăng trong lúc chưa có quyết định và không rút ngắn Tg, vàng hoặc Tr đã chạy. Kiểm tra timeout và nhận diện phản hồi cũ thuộc cơ chế điều phối, còn các ràng buộc vật lý do bộ điều khiển và Native thực thi.

:::page
# CHƯƠNG 3. THIẾT KẾ VÀ ĐÁNH GIÁ HỆ THỐNG
## 3.1. Kiến trúc tổng thể
![Hình 3.1. Các khối thực thi của hệ thống Native hiện tại](architecture.png)

Giao diện và runner dùng chung các thành phần lõi nhưng phục vụ hai cách làm việc: tương tác qua desktop và trao đổi chương trình với Python. Nhánh học tạo mô hình rồi xuất sang worker suy luận; nhánh worker trả hành động về bộ điều khiển chứ không thay thế động cơ mô phỏng. [1, 3, 4]

| Thành phần | Trách nhiệm chính |
| Simulation / đồ thị đường | Trạng thái xe, bước mô phỏng, mạng làn và hình học |
| Tracker / controller | Quan sát hàng chờ, đồng hồ, mask và pha tín hiệu |
| Recorder / dataset | Chuyển tiếp có thời lượng, vết chi phí và công bố phiên ghi |
| Trainer / evaluator | Replay, cập nhật mạng, validation và chọn mô hình |
| PolicyRuntime / worker | Nạp hợp đồng, suy luận và trả quyết định đúng ngữ cảnh |

:::page
## 3.2. Mô hình miền và quan hệ dữ liệu
![Hình 3.2. Mô hình miền rút gọn, không phải sơ đồ cơ sở dữ liệu quan hệ](domain.png)

Một mạng đường có node, đường có hướng và các làn. Kết nối xác định từ một làn nguồn đến làn đích được phép. Xe được sinh vào mạng với đích và tham số chuyển động. Tín hiệu liên kết với vùng tiếp cận, camera và nhóm điều khiển. Một nhóm có thể gồm nhiều đầu đèn vật lý. [3, 9]

Observation thuộc một thời điểm quyết định; transition nối observation trước/sau với hành động, mask, thời lượng và chi phí. Episode chứa chuỗi chuyển tiếp và ngữ cảnh chung. Metadata phiên ghi mô tả cách diễn giải chuỗi, còn hợp đồng triển khai mô tả cách mô hình nhận đầu vào và trả hành động.

Không nên dùng vị trí trong bảng giao diện làm định danh bền vững. signal_id ổn định, thứ tự camera và ánh xạ nhóm cần đi cùng nhau qua ghi dữ liệu, huấn luyện và xuất trọng số. Việc gán lại nhóm đòi hỏi biến đổi nhất quán quan sát, mask và hành động; chỉ hoán đổi tên nhóm có thể làm sai ý nghĩa chuyển tiếp. [3, 5]

:::page
## 3.3. Động cơ Native và chuyển động phương tiện
Simulation::tick chia khoảng thời gian yêu cầu thành các bước không quá 0,01 giây. Trong bước Native, trạng thái quan sát trước chuyển động được dùng cho các quyết định bám xe; thao tác chấp nhận chuyển động cuối vẫn kiểm tra hình học thân xe. Đây là hai tầng bảo vệ có trách nhiệm khác nhau. [3, 8]

Mô hình bám xe sử dụng vận tốc an toàn kiểu Krauss xác định, khoảng hở khi dừng, thời gian bám, khả năng phanh của xe sau và xe trước. Khoảng cách mong muốn cũ được giữ cho tương thích hoặc nhánh so sánh, không mô tả đầy đủ bộ điều khiển sản xuất hiện tại. Nếu chỉ một phần chuyển động đề xuất vừa với khoảng hở, hệ thống có thể chấp nhận phần đó thay vì mất toàn bộ bước.

## Làn, giao lộ và đích
Làn có bề rộng vật lý, hướng và tập lối ra được khai báo. Đường đổi làn phải đáp ứng hướng, đích, hành lang và khoảng hở dự đoán. Giao lộ có hướng dẫn và vùng giao tự do dùng cách điều phối khác nhau; trong cả hai trường hợp, quyền đi về mặt logic không bỏ qua khả thi hình học. Xe phải đạt đích chuyến đi; chuyển giao giữa các phần đường không tự động là hoàn thành.

## Chỉ số cần đọc riêng
| Chỉ số | Ý nghĩa |
| Compressed gap | Khoảng hở dọc bị nén; không đồng nhất với xuyên thân xe |
| Emergency braking | Tình huống phải phanh khẩn cấp |
| Safety-step limit | Bước chuyển động bị giới hạn bởi kiểm tra cuối |
| Physical collision | Sự kiện chồng lấn thân xe theo kiểm tra vật lý |
| Cleanup / removal | Xe bị loại theo quy tắc cấu hình; phải tách khỏi đến đích |

Các biện pháp phục hồi không được diễn giải thành quyền xuyên xe, tường, vạch chia hoặc đèn đỏ. Một tắc nghẽn không có đường thoát vật lý có thể còn dừng hoặc cần quy tắc xóa xe riêng đã công khai. [8]

:::page
## 3.4. Máy trạng thái tín hiệu và chuỗi an toàn
![Hình 3.3. Chuỗi đổi nhóm và điểm chọn xanh sau Tr](signals.png)

| Pha / trạng thái | Ràng buộc chính |
| Xanh đang phục vụ | Chỉ nhận yêu cầu tự nguyện khi xanh tối thiểu đã đủ và nhóm đỏ có hàng chờ |
| Tg | Nhóm hiện tại vẫn xanh; yêu cầu mới không hủy hoặc rút ngắn đếm ngược |
| Vàng | Chạy hết khoảng vàng được cấu hình |
| Tr | Tất cả nhóm đỏ đủ thời gian tính từ khi thực sự vào all-red |
| select_green | Free order, không forced: lấy quan sát mới; Hold bị cấm |
| Xanh kế tiếp | Kích hoạt nhóm hợp lệ; đặt lại mốc bắt đầu xanh |

Maximum-red tạo cơ chế can thiệp khi một nhóm đỏ quá ngưỡng. Can thiệp vẫn phải qua chuỗi an toàn; thời điểm thực sự được xanh có thể muộn hơn ngưỡng vì còn thời gian giải phóng. Đặt max_red_s = 0 tắt cơ chế này, nhưng không tắt xanh tối thiểu, Tg, vàng hoặc Tr. [3–5]

Mặc định của notebook mới là xanh tối thiểu 5 giây, Tg 5 giây, vàng 3 giây, Tr 8 giây và maximum-red 120 giây. Đây là cấu hình của luồng mới, không phải cam kết về mọi API thấp hoặc mọi mô hình cũ. Không gán cùng một giá trị mặc định cho tất cả điểm vào của hệ thống. [4]

:::page
## 3.5. Quan sát camera và hợp đồng đầu vào
Mô phỏng tổng hợp lớp hàng chờ từ xe dừng trong vùng quan sát; nó chưa chạy bộ phân loại ảnh camera thật. Lớp hàng chờ gồm 0: không có, 1: ngắn, 2: vừa, 3: dài. Một xe đang di chuyển có thể xuất hiện trong vùng nhưng chưa tạo hàng xe dừng. [3–5]

Với C camera và G nhóm, observation traffic_queue_cameras_v4 có 2C + 5G giá trị, theo thứ tự dưới đây.

| Khối | Nội dung | Ví dụ C = 8, G = 4 |
| C giá trị đầu | queue_code của từng camera theo signal_id tăng dần | Chỉ số 0–7 |
| C giá trị kế | queue_age_s của đúng thứ tự camera đó | Chỉ số 8–15 |
| Mỗi nhóm 5 giá trị | phase, phase_age_s, tr_remaining_s, tg_remaining_s, time_since_green_s | Nhóm 0: 16–20; nhóm 3: 31–35 |

phase nhận đỏ 0, vàng 1, xanh 2; nhóm không hoạt động có mã -1. Timer không hoạt động dùng -1, trong khi mốc Tr hoàn tất ở trạng thái chọn xanh dùng 0. Không được chuẩn hóa mất dấu rồi coi hai trường hợp này tương đương. queue_age_s là thời gian từ lần camera đổi lớp; time_since_green_s tính từ lần nhóm bắt đầu xanh, kể cả khi sau đó nhóm vẫn đang xanh.

## Ánh xạ ví dụ Map/4_Lanes
| signal_id | Chỉ số nhóm dữ liệu | Nhãn trên giao diện |
| 1 và 3 | 0 | 1 |
| 2 và 4 | 1 | 2 |
| 5 và 7 | 2 | 3 |
| 6 và 8 | 3 | 4 |

Chuỗi nhóm theo signal_id là 0,1,0,1,2,3,2,3. Với cấu hình này có 36 đầu vào và 5 hành động, gồm bốn yêu cầu nhóm và Hold. Không có seed, số xe, tốc độ sinh, thời gian tuyệt đối hoặc thống kê chờ của từng xe được đưa trực tiếp vào mạng mới. [4]

:::page
## 3.6. Chi phí chờ và phần thưởng có thời lượng
Reward V3 là âm của chi phí vật lý gồm phần xe dừng nhìn thấy qua camera, mức khẩn cấp của thời gian chờ lớn nhất và một chi phí chuyển nhóm tùy cấu hình. Xe trùng trong các camera cùng nhóm được khử trùng khi tích lũy phần trễ nhìn thấy. Thành phần maximum-wait dùng thống kê hiện tại của mô phỏng, không chỉ vùng camera. [3, 5]

:::formula
cost = ΔD_visible + ΔP_max + switch_penalty × Δswitches
reward_raw = −cost
P_max ≈ ∫ (W_max(t) / s_wait)² dt

Trong mã Native hiện tại, adaptiveWaitScaleSeconds bằng 6 giây. Mỗi khoảng dt tích lũy mức chờ bình phương bằng nội suy giữa W trước và sau: dt × (W0² + W0×W1 + W1²) / (3×6²). Reward thực được tạo từ chênh lệch các đại lượng tích lũy. Chi phí đã phát sinh không được hoàn lại khi một xe vượt vạch và đồng hồ cục bộ được đặt lại. [12]

## Chênh lệch cần xử lý khi diễn giải metadata
Tại bản khảo sát, hàm export_policy của native_training_20261210.py ghi max_wait_scale_s = 10 trong reward_profile, trong khi TrainingData.hpp và bộ tích lũy C++ dùng 6. Một số mô tả bàn giao cũng dùng mẫu số 10. Vì vậy không thể khẳng định metadata xuất mới mô tả đúng hệ số vật lý chỉ từ tên sum_max_wait_v3. Báo cáo ghi nhận sự không thống nhất này; không thay đổi mã nguồn trong quá trình lập tài liệu. [11, 12]

## Chiết khấu theo thời gian
Hold ngắn và chuyển nhóm dài phải được đánh giá bằng thời gian thực sự mô phỏng. Vết chi phí lưu offset, duration và positive_cost, giúp tích phân chi phí với gamma theo từng giây bên trong hành động; phần tiếp diễn dùng gamma mũ tổng thời lượng. Luồng mới mặc định gamma = 0,997 và reward_scale = 100 để điều kiện hóa số học. Chờ trong Tg, vàng và Tr vẫn được tính đầy đủ. [4]

:::page
## 3.7. Kiến trúc mạng chính sách hiện hành
![Hình 3.4. Mạng camera/nhóm chia sẻ và đầu ra có mặt nạ](network.png)

Mỗi camera cung cấp one-hot của lớp hàng chờ và tuổi lớp đã biến đổi log. Camera encoder dùng chung tham số, sau đó tổng hợp camera trong từng nhóm theo kiểu Deep Sets. Group encoder kết hợp thông tin camera với pha, timer, lịch sử xanh, số camera và tỷ lệ camera có hàng chờ. Group attention đưa thêm bối cảnh các nhóm đang cạnh tranh. [4, 11]

Các đầu dueling tạo điểm số theo nhóm và Hold; lợi thế được lấy tâm trên các hành động hợp lệ. Mask được áp dụng trước chọn hành động. Mạng mới mặc định dùng biểu diễn nhóm rộng 128 và không có embedding tùy ý gắn ý nghĩa học vào số thứ tự nhóm.

Trong free order, khi hoán vị camera/nhóm và ánh xạ một cách nhất quán, điểm số nhóm được hoán vị tương ứng còn Hold giữ nguyên. Tính chất này được kiểm tra số học. Nó không chứng minh hai giao lộ khác hình học có động lực học tương đương và không tạo ra các kịch bản giao thông độc lập mới. [4]

:::page
## 3.8. DDQN, replay và sửa thiên lệch Hold
Một khó khăn của dữ liệu điều khiển đèn là Hold thường ngắn, còn đổi nhóm chứa nhiều giây giải phóng. Nếu chỉ nhìn hậu quả tức thì, chính sách có thể đánh giá thấp thiệt hại của việc giữ xanh lặp lại. Phiên bản v2 giữ các chi phí can thiệp có quan hệ nhân quả và xây return nhiều quyết định trên thời gian đã quan sát. [4, 11]

## Chuỗi xử lý hiện tại
1. Gộp những đoạn chỉ có hành động bắt buộc vào quyết định có thể điều khiển đứng trước; giữ nguyên reward, thời lượng và ranh giới episode.
2. Tích lũy các quyết định tiếp theo đến chân trời thời gian mặc định 60 giây, tối đa 64 quyết định hoặc hết episode. Không cắt giữa một hành động an toàn đã bắt đầu.
3. Lưu return vào replay theo tầng sparse/busy và Hold/switch/select; dùng priority và trọng số hiệu chỉnh bên trong mỗi tầng.
4. Dùng mạng online chọn hành động kế tiếp hợp lệ, mạng target ước lượng giá trị; cập nhật bằng Huber loss, gradient clipping và soft target update.
5. Mỗi episode thứ năm chạy greedy trên seed học mới; xen kẽ dùng cap nhỏ nhất để quan sát hậu quả Hold trong giao thông thưa.

:::formula
a* = argmax Q_online(s_next, a), với a thuộc mask_next
y = R_discounted / reward_scale
    + gamma^duration × (1 − terminated) × Q_target(s_next, a*)

Return chỉ gồm hậu quả thật đã quan sát của chính sách hành vi; đây không phải dự báo phản thực về những hành động chưa xảy ra. True termination tắt bootstrap, còn đuôi do time limit giữ phần tiếp diễn. Dữ liệu validation/test không tham gia replay. CQL chỉ là bước warm start nhỏ và ngắn; live DDQN không giữ phạt bảo thủ của CQL. [4]

Việc giảm TD loss hoặc đạt một tỷ lệ Hold mong muốn chưa đủ chứng minh chất lượng giao thông. Cần xem greedy validation, chờ cực đại, nhóm không được phục vụ và số lần bắt buộc cứu hộ trên các điều kiện cố định.

:::page
## 3.9. Lưu trữ dataset và hợp đồng phiên ghi
:::code
dataset/
  transitions.jsonl
  .training-dataset.lock
  run-...-seed-.../
    metadata.json
    transitions.jsonl
    groups.csv
    lights.csv
    camera_queue_changes.csv
    camera_groups.csv
    map.png
    network.nodes
    network.nodes.signals

Tệp JSONL ở gốc là chỉ mục gộp đã chứa các dòng của phiên con; không đọc nó rồi lại đọc đệ quy tất cả bản sao từng phiên để huấn luyện. session_id nối mỗi dòng với metadata phù hợp. Định danh xe và thời gian trong episode có phạm vi cục bộ, không nên dùng riêng làm khóa toàn dataset. [3, 5]

| Dữ liệu | Nội dung bắt buộc cần bảo toàn |
| Metadata | Thứ tự feature, camera_layout, ROI, nhóm, bộ định thời, order, reward và controller |
| Transition | observation, next_observation, action, hai mask, reward, duration và ranh giới |
| Reward trace | Vị trí thời gian, thời lượng và chi phí dương của các đoạn |
| Chẩn đoán | Hàng chờ, đồng hồ, can thiệp, nhu cầu, hoàn thành và xóa xe |
| Kịch bản | Bản đồ, mạng, tín hiệu và hồ sơ môi trường/phương tiện liên quan |

TrainingDataset điều phối khóa ghi và công bố chỉ mục theo thao tác nguyên tử. Trainer kiểm tra cả lô nhập trước khi cập nhật replay và seed đã dùng; phiên lỗi ở cuối không để lại các dòng đầu lô. Bộ kiểm tra xác nhận thời gian hữu hạn, bắt đầu từ 0, duration bằng độ tăng thời gian, hành động nguyên hợp lệ, hai decision_kind và vết chi phí kể cả bước bắt buộc. Hai phiên nối thành công về lưu trữ vẫn có thể không đủ điều kiện học chung. [3, 4, 11]

:::page
## 3.10. Cấu hình, xuất mô hình và tương thích
| Tài sản | Mục đích | Không được nhầm với |
| .traffic | Bản đồ, mạng, đèn, tham số, tùy chọn giao diện và có thể cả trọng số | Snapshot vị trí đội xe hoặc trạng thái optimizer |
| training_state.pt | Tiếp tục đầy đủ quá trình học v2 | Trọng số chỉ suy luận trong RL panel |
| traffic_policy.pt / .onnx | Mô hình triển khai cùng hợp đồng nhúng | Bằng chứng về chất lượng trên mọi giao lộ |
| training_report.json | Lịch sử, đánh giá, seed, liên kết bản ghi và replay audit | Toàn bộ dữ liệu thô hoặc môi trường Python |

Gói .traffic có phiên bản và checksum cho từng mục; thao tác nạp kiểm tra dữ liệu trước khi thay thế. Khi chia sẻ, bản đồ và mạng nhúng không cần tệp nguồn ở đường dẫn cũ. Tuy nhiên interpreter và các gói suy luận vẫn phải có trên máy nhận. Khôi phục cấu hình chuẩn bị lượt mới đang tạm dừng. [7]

## Xuất và kiểm tra mô hình
Trainer xuất bản mô hình tốt nhất theo greedy validation. TorchScript và ONNX được so với dự đoán Python trên các trạng thái an toàn và kích cỡ batch khác nhau trước khi công bố tên tệp cuối. Ánh xạ camera/nhóm của metadata còn được đối chiếu với buffer membership thật của mạng. Cần giữ preprocessing signed_timers_v1, controller, calibration và quy tắc cleanup trong hợp đồng. [4, 11]

## Ranh giới tương thích
Ứng dụng còn các nhánh nạp mô hình cũ theo hợp đồng ban đầu. Luồng mới native-20261210-v2 không nhập trọng số cũ hoặc chuyển đổi schema cũ chỉ để bắt đầu học. Schema 8 và 9 có thể cùng số chiều; khác biệt chọn xanh muộn làm chúng khác ý nghĩa hành động. Chính sách cũ vẫn giữ hành vi đã học, không tự nhận được đặc tính của chính sách mới khi đổi nhãn tệp. [3, 4]

:::page
## 3.11. Kiểm tra Native tại thời điểm lập báo cáo
:::test_summary

| Nhóm kiểm tra | Nguồn kiểm tra | Nội dung được kiểm tra |
| Chuỗi chuyển pha | TgTrainingTests.cpp | Tg, vàng, Tr và hành động không rút ngắn pha |
| Maximum-red | MaxRedTrainingTests.cpp | Can thiệp bắt buộc và khả năng tắt maximum-red |
| Thứ tự nhóm | GroupOrderTests.cpp | Free/fixed và ràng buộc chuyển theo chu kỳ |
| Chọn xanh muộn | LateSelectionTests.cpp | Ranh giới select_green và lựa chọn theo quan sát mới |
| Ghi dữ liệu | TrainingDataTests.cpp | Đặc trưng, hành động và dữ liệu ghi theo các fixture |
| Camera | CameraObservationTests.cpp | Thứ tự, ánh xạ và quan sát camera |
| Cấu hình | ConfigurationBundleTests.cpp | Lưu/nạp, toàn vẹn và phục hồi cấu hình |

Kết quả trên xác nhận các trường hợp cụ thể đã được mã hóa trong bộ kiểm tra; không phải phép đo hiệu quả RL hoặc chứng nhận an toàn giao lộ. Không suy ra rằng mọi tổ hợp geometry, mọi policy hoặc mọi mức nhu cầu đều không tắc từ việc các kiểm tra này qua. [12]

## Các nhóm kiểm tra có trong kho nhưng chưa chạy ở đợt này
Bộ kiểm tra Python của trainer mới có các ca collection/learning thực bằng Native, mask parity, tính đối xứng, xuất TorchScript/ONNX, tiếp tục trạng thái học và từ chối hiệu chuẩn thay đổi. Ngoài ra còn các ca về reward theo thời gian, tốc độ/nhu cầu ngẫu nhiên, độ trễ worker và dữ liệu augmentation. Chúng là nguồn chỉ dẫn bảo trì; báo cáo không tính chúng vào số ca vừa thực thi. [3, 4]

:::page
## 3.12. Thiết kế đánh giá chính sách và giới hạn kết luận
Luồng mới chọn checkpoint bằng các trường hợp greedy Native cố định. Mỗi trường hợp tính tỷ lệ (cost_policy/s + 0,01) / (cost_cyclic/s + 0,01), rồi lấy trung bình đồng trọng số. Thêm 0,01 giữ ổn định khi chi phí gần 0; giá trị bằng 1 biểu thị bằng baseline theo tiêu chí này. Chi phí vật lý gốc vẫn được báo riêng. [4]

| Vai trò | Seed | Cap xe hoạt động | Thời lượng mặc định |
| Validation thưa | 10001 | 1 | 600 giây mô phỏng |
| Validation vừa | 10002 | 20 | 600 giây mô phỏng |
| Validation khó | 730824140 | 70 | 600 giây mô phỏng |
| Final test | 20001 | 1 | 600 giây mô phỏng |
| Final test | 20002 | 70 | 600 giây mô phỏng |
| Final test | 20003 | 130 | 600 giây mô phỏng |

Các seed cuối không tham gia chọn checkpoint hoặc replay. Kết quả final test có thể thấp hơn baseline; báo cáo cần chấp nhận kết quả đó. Ngoài chi phí trung bình phải xem từng seed, chờ lớn nhất, throughput, số nhóm không được phục vụ, can thiệp và cleanup. [4]

## Bằng chứng hiệu năng lưu trữ
PERFORMANCE.md ghi phép đo Windows Release ngày 02/12/2026: tăng tốc 1,78 lần ở hàng xe thẳng, 3,53 lần ở đường lấy mẫu dày và 1,43 lần ở giao lộ thử, với digest từng bước khớp trong chín cặp. Đây là số liệu lịch sử trên compiler và workload được nêu trong nguồn, không phải benchmark mới của checkout ngày 19/12 hoặc dự báo FPS. [8]

Giới hạn khảo sát hiện tại gồm chưa huấn luyện dài để đo cải thiện chính sách, chưa kiểm định ngoài thực địa và chưa xác nhận khả năng tổng quát sang mạng đường khác. Chênh lệch hệ số reward giữa Native và metadata xuất cần được giải quyết trước khi dùng metadata làm mô tả chuẩn của mục tiêu học.

:::page
## 3.13. Giao diện và quy trình vận hành hiện tại
| Workspace | Chức năng người dùng tìm tại đây |
| Design | Thiết kế đường, node, đèn và liên kết làn |
| Simulate | Chạy Native, cấu hình phương tiện và quan sát diễn tiến |
| Train | Ghi dữ liệu, đặt camera/nhóm và nạp bộ điều khiển RL |
| Evaluate | Thử nghiệm và xem kết quả so sánh |
| Project | Cấu hình, tệp và các mục tích hợp legacy |

Giao diện nhóm các công việc theo tiến trình thay vì yêu cầu người dùng tìm trực tiếp tên lớp hoặc tệp mã nguồn. Thanh chia cạnh biểu mẫu có thể kéo để đổi chiều rộng; các biểu mẫu huấn luyện/chính sách mở rộng hơn. Checklist thiết lập dẫn tới phần thiếu như lối ra làn, đèn hoặc nhóm. Chú giải và tooltip giải thích bộ định thời hỗ trợ quan sát. [1]

## Quan sát mô hình và hiệu chuẩn
Biểu đồ mật độ nhóm trong RL panel là chẩn đoán giao diện, không đồng nghĩa với vector đầu vào của camera model. Khi kiểm tra nạp mô hình cần đọc riêng số nhóm, camera, chiều đầu vào, số hành động, thứ tự signal_id và hiệu chuẩn. Với camera 50 m, ranh giới ngắn/vừa mặc định của notebook mới là 15/35 m; cần bảo đảm 0 < short < moderate < range. [3, 4]

## Giữ thông tin thí nghiệm
Một cấu hình có thể lưu lại cả chỉnh sửa bản đồ chưa ghi riêng, tùy chọn mô phỏng, nhu cầu và trọng số. Một bảng Results cần được xuất để giữ sau khi đóng ứng dụng. Chỉ lưu ảnh giao diện không đủ tái tạo seed, tốc độ sinh và chính sách đã chạy. Nên lưu .traffic, hợp đồng mô hình, CSV kết quả và phiên bản runner cùng nhau. [6, 7]

Mục Project có mã/tính năng SUMO lịch sử không làm thay đổi định hướng Native của quy trình hiện hành. Hướng dẫn triển khai trong phụ lục không yêu cầu kết nối TraCI hay cài runtime SUMO.

:::page
# KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN
## 1. Kết quả hệ thống hiện tại
Traffic Lab đã kết nối các khâu thiết kế kịch bản, chuyển động Native, điều khiển đèn, ghi dữ liệu, học chính sách, suy luận và thử nghiệm trong cùng một chuỗi công việc. Bộ điều khiển cứng giữ các ràng buộc an toàn độc lập với điểm số mạng. Schema 9 mô tả rõ camera, đồng hồ và lựa chọn xanh sau giải phóng; luồng v2 sử dụng return theo thời gian, replay phân tầng và chọn checkpoint bằng giao thông validation. [1, 3–5]

Việc lưu .traffic, metadata phiên, dữ liệu thô và checkpoint đầy đủ tạo cơ sở kiểm tra lại thiết lập và tiếp tục quá trình học. Các ca Native vừa chạy kiểm tra một phần bất biến về pha, thứ tự, camera, dữ liệu và cấu hình. Chúng không thay thế phép so sánh chính sách được thiết kế trên seed tách biệt.

## 2. Hạn chế được xác định
Hệ thống hiện không xử lý ảnh camera thật hoặc điều khiển thiết bị giao thông. Quan sát theo lớp hàng chờ có thể chưa phản ánh một xe đang tiến tới mà chưa dừng. Maximum-red có thể làm việc quá nhiều nếu ngưỡng không phù hợp số nhóm và tổng thời gian an toàn. Cleanup có thể ảnh hưởng throughput nếu không đọc bộ đếm riêng. Một số tài liệu và metadata vẫn chưa đồng nhất với mã, cụ thể hệ số maximum-wait 6 so với 10 tại bản khảo sát. [3, 11, 12]

## 3. Định hướng đề xuất
Trước hết cần đồng bộ mô tả reward và metadata với công thức thực thi, bổ sung kiểm tra hợp đồng xuyên C++–Python và đánh giá trên bộ trường hợp cố định. Sau đó có thể mở rộng độ phủ kịch bản Native, theo dõi công bằng phục vụ theo nhóm và thử nghiệm khả năng chuyển sang hình học/nhu cầu mới. Các cải tiến hiệu năng cần giữ nguyên quỹ đạo và bộ định thời trong các phép so sánh có kiểm soát.

Nhận dạng ảnh thật và kết nối thiết bị là hướng nghiên cứu riêng, đòi hỏi kiểm chuẩn và kiểm định an toàn ngoài phạm vi mô phỏng. Không coi đầu ra mô hình hiện tại là bằng chứng đủ để vận hành một giao lộ thực.

:::page
# TÀI LIỆU THAM KHẢO
Các nguồn [1]–[12] là tài liệu và mã nguồn nội bộ được khảo sát ngày 19/12/2026 trong kho Traffic_Simulation. Đường dẫn tính từ thư mục gốc dự án; số dòng trong mô tả chỉ dùng cho bản khảo sát. Các bảng và sơ đồ trong báo cáo được tổng hợp từ những nguồn này.

[1] README.md. Tổng quan Traffic Lab, hướng dẫn build Windows, điều hướng giao diện và chức năng hiện hành.

[2] AGENTS.md. Định hướng Native duy nhất cho phát triển, huấn luyện và kiểm định hiện hành, xác nhận ngày 10/12/2026.

[3] docs/AI_SYSTEM_HANDOFF.md. Kiến trúc, bộ điều khiển, camera, dữ liệu, tương thích và giới hạn; ưu tiên mã hiện hành khi giá trị không thống nhất.

[4] docs/NATIVE_TRAINING_12102026.md. Luồng notebook Native mới, phiên bản v2, return nhiều bước, replay, validation và checkpoint.

[5] docs/TRAINING_DATA.md. Quan sát, lớp camera, đồng hồ, schema, phiên ghi và các chế độ ghi; một số mô tả Stage 1 thuộc trainer cũ.

[6] docs/SIMULATION_TESTING.md; src/SimulationTesting.cpp; src/SimulationResults.cpp. Nhu cầu theo cặp, điều kiện dừng và kết quả. Tên executable cũ trong tài liệu được đối chiếu README.

[7] docs/SIMULATION_CONFIGURATION.md; src/ConfigurationBundle.cpp. Cấu hình .traffic, nội dung nhúng, kiểm tra toàn vẹn và hành vi mở lại.

[8] docs/CAR_FOLLOWING.md; docs/PERFORMANCE.md; src/Simulation.cpp. Bám xe Native, bước thời gian, giới hạn kiểm định và phép đo hiệu năng lịch sử.

[9] docs/LANE_CONNECTIONS.md; src/NodeGraph.cpp; src/LaneConnections.cpp. Ngữ nghĩa kết nối làn, định danh và tín hiệu theo hướng; phiên bản tệp được đối chiếu mã hiện hành.

[10] docs/POLICY_INFERENCE_TIMING.md; src/PolicyRuntime.cpp. Worker suy luận, thời gian chờ và ngữ cảnh quyết định.

[11] scripts/native_training_20261210.py; scripts/native_runner.py. VERSION, CameraGroupQNetwork, import dữ liệu theo giao dịch, kiểm tra thời gian và export_policy; hàm xuất khai báo max_wait_scale_s = 10. Bộ tìm runner phân biệt build đơn cấu hình và build/Release.

[12] include/traffic/TrainingData.hpp, dòng 75; src/TrainingData.cpp, vùng dòng 513–514 và 1002–1005; CmakeLists.txt; tests/. Hệ số adaptiveWaitScaleSeconds = 6, tích lũy reward và các ca kiểm tra.

Nguồn định dạng: Bao_cao_KMA.docx và Bao_cao_KMA.pdf do người dùng cung cấp. Chỉ dùng bố cục, hệ thống chương và phong cách trình bày; không dùng làm nguồn chức năng Traffic Lab.

:::page
# PHỤ LỤC A. CẤU TRÚC MÃ NGUỒN
| Thư mục / tệp | Nội dung cần tra cứu |
| include/traffic/Simulation.hpp; src/Simulation.cpp | Trạng thái mô phỏng, API, bước thời gian, xe và thống kê |
| src/Geometry.cpp; Motion.cpp; CarFollowing.cpp | Hình học thân xe, chuyển động và vận tốc bám xe |
| src/NodeGraph.cpp; LaneConnections.cpp; RoadBuilder.cpp | Biên dịch mạng có hướng, làn và lối ra |
| src/Lanes.cpp; JunctionPriority.cpp; TrafficFlow.cpp | Theo làn, đổi làn, ưu tiên và luồng giao thông |
| src/UiMain.cpp; SimulationView.cpp | Khung desktop, hiển thị và thao tác thiết kế |
| src/TrainingView.cpp; SignalLearningView.cpp | Thu thập dữ liệu và giao diện chính sách |
| include/traffic/TrainingData.hpp; src/TrainingData.cpp | Tracker, máy trạng thái, observation, reward và bộ ghi |
| src/TrainingDataset.cpp; TrainingEpisodes.cpp | Nối phiên ghi, chỉ mục, lựa chọn episode và reset |
| src/TrainingRunner.cpp | Runner Native không giao diện |
| scripts/native_training_20261210.py | Luồng huấn luyện v2 độc lập và xuất mô hình |
| scripts/traffic_rl_env.py; camera_observations.py | Môi trường Python và biểu diễn camera/mask dùng chung |
| src/PolicyRuntime.cpp; scripts/rl_policy_worker.py | Kết nối suy luận C++–Python |
| src/SimulationTesting.cpp; SimulationResults.cpp | Chạy batch và snapshot/CSV kết quả |
| src/ConfigurationBundle.cpp; ConfigurationView.cpp | Lưu/mở cấu hình đóng gói và giao diện |
| training script/; tests/; docs/ | Notebook, hồi quy, fixture và tài liệu chuyên đề |
| Map/; examples/; configs/ | Bản đồ, mạng mẫu và cấu hình ví dụ |

Khi sửa một hợp đồng dữ liệu cần lần theo cả đường: trạng thái C++ → observation/metadata → transition → loader/model → export → worker → controller. Sửa riêng một trường giao diện hoặc một nhãn schema chưa hoàn thành thay đổi. Không chạy lại các script sinh notebook như một phép kiểm tra chỉ đọc vì chúng có thể ghi đè ô và cấu hình người dùng. [3]

:::page
# PHỤ LỤC B. TỪ ĐIỂN DỮ LIỆU
## B.1. Chuyển tiếp và metadata
| Trường | Ý nghĩa và quy tắc |
| session_id / seed | Liên kết phiên và điều kiện ngẫu nhiên; seed không thay thế kịch bản |
| schema / observation_schema | Phiên bản dữ liệu và ý nghĩa thứ tự đầu vào |
| group_count / camera_layout | Số nhóm và ánh xạ camera có thứ tự |
| observation / next_observation | Trạng thái trước và sau quyết định |
| action | Yêu cầu gốc được chọn; không đổi nhãn theo đích của can thiệp |
| action_mask / next_action_mask | Các hành động hợp lệ ở hai đầu chuyển tiếp |
| reward / duration_s | Phần thưởng vật lý gốc và thời lượng mô phỏng đã trôi |
| reward_trace | Các đoạn offset, duration, positive_cost để chiết khấu theo thời gian |
| decision_kind | green, locked hoặc select_green |
| forced_switch | Dấu can thiệp bắt buộc được ghi trong dữ liệu thô |
| terminated / truncated | Kết thúc hấp thụ / giới hạn hoặc ngắt; khác ý nghĩa bootstrap |
| controller_mode | late_green_v1 hoặc hợp đồng cũ được khai báo |
| group_order | free hoặc fixed; không trộn tùy tiện trong một lượt học |

## B.2. Tệp kịch bản và đơn vị
Mã/tài liệu bàn giao hiện hành mô tả .nodes phiên bản 11, mạng làn TRAFFIC_LANES 9 và .signals phiên bản 9. Một số hướng dẫn cũ còn nêu .signals 7. Bộ đọc giữ các phiên bản tương thích; cần kiểm tra header của tệp thực trước khi viết bộ nhập. [3, 9]

PNG dùng tỷ lệ mét/pixel rõ ràng. Camera lưu camera_range_m, short_limit_m và moderate_limit_m theo tên, tránh suy đoán ý nghĩa một con số trong định dạng cũ. phase_age_s là tuổi pha, queue_age_s là tuổi lớp riêng từng camera, còn time_since_green_s là lịch sử từ lúc vào xanh. Các trường chẩn đoán CSV không tự động là đầu vào mạng.

:::page
# PHỤ LỤC C. CÀI ĐẶT VÀ KHỞI CHẠY NATIVE
## C.1. Biên dịch ứng dụng và runner
Hướng dẫn chuẩn trong README dùng Windows 64-bit, MSYS2 UCRT64 GCC, Ninja và CMake 3.20 trở lên. Khởi tạo submodule ImGui nếu chưa có. Chạy từ thư mục gốc của checkout. [1]

:::code
git submodule update --init --recursive
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
  -DTRAFFIC_BUILD_UI=ON -DTRAFFIC_UI_OUTPUT_NAME=traffic_lab
cmake --build build --target traffic_ui traffic_training --parallel 4
.\build\traffic_lab.exe

Dòng cmake cấu hình được trình bày thành hai dòng để dễ đọc; khi nhập cần ghép thành một lệnh hoặc dùng ký hiệu nối dòng đúng shell. Tên target là traffic_ui dù tên executable được đặt traffic_lab. Đóng executable đang chạy trước khi ghi đè nó. Không dùng lại thư mục cache của generator/compiler khác; khi cần dùng thư mục build mới.

## C.2. Python cho suy luận và huấn luyện
:::code
py -3.13 -m venv .venv-rl313
.\.venv-rl313\Scripts\python.exe -m pip install -r requirements-training.txt

Chọn đúng interpreter trong RL controller hoặc kernel notebook. Chạy notebook mới theo thứ tự preflight, baseline, demonstration/CQL, DDQN, final test và export. GPU là tùy chọn cho mạng; vật lý Native vẫn chạy trên CPU. Mặc định 60.000 quyết định là ngân sách học, không phải số giây chạy máy.

## C.3. Kiểm tra ngắn không cần SUMO
:::code
ctest --test-dir build --output-on-failure -j 1
  -R "^(tg_training|max_red_training|training_data)$"

Ghép hai dòng thành một lệnh. Với generator nhiều cấu hình như Visual Studio, thêm -C Release và build các target cần thiết với --config Release. Không cần runtime SUMO hoặc kết nối TraCI cho các kiểm tra Native này. [1, 2]

:::page
# PHỤ LỤC D. QUY TRÌNH SỬ DỤNG VÀ BẰNG CHỨNG
## D.1. Chuẩn bị một lượt thử có thể tái tạo
1. Mở .traffic hoặc bộ PNG, .nodes và .signals đúng cặp; ghi tỷ lệ bản đồ và phiên bản checkout/runner.
2. Kiểm tra lối ra, đích, nhóm, camera và toàn bộ Tg, vàng, Tr, xanh tối thiểu, maximum-red.
3. Đặt seed, nhu cầu, cap, hồ sơ phương tiện và quy tắc cleanup. Lưu cấu hình trước thử.
4. Nếu chạy RL, kiểm tra hợp đồng và hiệu chuẩn thực tế; giữ bản trọng số đã dùng cùng metadata.
5. Chạy Testing với điều kiện dừng có thời gian chặn, số lặp và chế độ so sánh phù hợp.
6. Xuất CSV, giữ snapshot và đọc riêng arrival, insertion, destination completion, green-completion và removal.

## D.2. Xử lý một số tình huống thường gặp
| Biểu hiện | Điểm cần kiểm tra |
| Không chạy được Play/Step | Thiếu lối ra ở làn không phải đích; checklist chỉ vị trí cần sửa |
| Mô hình đúng số chiều nhưng nạp lỗi | signal_id, camera_layout, schema, controller, timer và preprocessing |
| Giữ xanh quá nhiều | Tách hold-only khỏi quyết định tự nguyện; xem replay, sparse coverage và validation |
| Chờ tất cả đỏ sau Tr | Marker 0/-1, mask select_green, phản hồi worker và epoch quyết định |
| Throughput tăng sau đổi thiết lập | Số xóa xe, green-completion, giới hạn cap và nhu cầu cung cấp |
| Không khôi phục được học | Dùng training_state.pt v2 đúng hợp đồng; không dùng trọng số inference |

## D.3. Dấu vết kiểm tra kèm báo cáo
Nhật ký biên dịch và CTest của bảy kiểm tra Native nằm trong thư mục work của bộ tạo báo cáo. Ngày kiểm tra, danh sách và kết luận được phản ánh ở mục 3.11. Không chạy huấn luyện mặc định dài, không chạy SUMO và không chỉnh sửa logic ứng dụng để viết báo cáo. Các sơ đồ là mô hình hóa từ mã nguồn, không phải ảnh chụp giao diện hoặc bằng chứng đã triển khai thiết bị thực.

Khi bàn giao, cung cấp báo cáo cùng kịch bản, trọng số/metadata và dữ liệu thực nghiệm liên quan nếu có. Báo cáo này mô tả bản hệ thống được khảo sát, không chứa một mô hình mới đã được huấn luyện hoặc kết quả cải thiện RL chưa đo.
