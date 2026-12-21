# LỜI MỞ ĐẦU
Traffic Lab hỗ trợ thiết kế mạng đường, mô phỏng chuyển động phương tiện, tổ chức nhóm đèn tín hiệu và nghiên cứu chính sách điều khiển bằng học tăng cường. Thay vì chỉ xem hình ảnh xe chạy, người sử dụng có thể lưu cấu hình, ghi dữ liệu quyết định, thực hiện những lượt thử có điều kiện xác định và đối chiếu chi phí chờ với số xe được phục vụ. Các chức năng này tạo thành một quy trình từ thiết kế kịch bản đến đánh giá bộ điều khiển. [1, 3]

Đề tài có hai yêu cầu gắn chặt với nhau. Mô phỏng phải bảo toàn các ràng buộc về hình học, tín hiệu và thời gian; đồng thời dữ liệu học phải mô tả đúng quá trình vật lý đã xảy ra. Một yêu cầu đổi nhóm không làm đèn xanh ngay mà khởi động chuỗi Tg, vàng và Tr. Một hành động kéo dài nhiều giây không thể được đánh giá giống một lần giữ xanh ngắn nếu bỏ qua thời lượng và chi phí phát sinh trong lúc chuyển pha. Chính những mối liên hệ đó là trọng tâm của báo cáo.

Báo cáo được mở rộng theo cấu trúc học thuật của tài liệu KMA: khảo sát bài toán và yêu cầu; phân tích ca sử dụng và hành vi; thiết kế, hiện thực hóa và đánh giá; sau cùng là các phụ lục về mã nguồn, dữ liệu, giao diện, cài đặt và kiểm chứng. Trang bìa giữ mẫu KMA đã được lựa chọn. Nội dung nghiệp vụ bên trong được xây dựng từ Traffic_Simulation, không chuyển các chức năng siêu thị hoặc công nghệ web của đề tài mẫu sang mô tả hệ thống giao thông.

Native là động cơ duy nhất được nhắm tới trong phát triển, tối ưu hóa, huấn luyện trực tiếp và đánh giá hiện hành. Phần mã tích hợp SUMO còn trong kho được xem là tài sản tương thích lịch sử. Mọi hướng dẫn chạy mô phỏng, thu thập dữ liệu và thực nghiệm trong báo cáo này đều sử dụng Native. [2]

Phạm vi kết luận được giới hạn theo bằng chứng. Các sơ đồ biểu diễn kiến trúc hoặc mô hình phân tích từ mã; ví dụ số học được ghi rõ là minh họa. Những phép đo hiệu năng lưu trữ được phân biệt với kiểm tra vừa thực hiện. Báo cáo không coi loss giảm, số lần Hold giảm hoặc một vài fixture vượt qua là bằng chứng đủ về hiệu quả tại giao lộ thực. Nhận dạng ảnh camera thật, kết nối tủ đèn và chứng nhận vận hành ngoài đường chưa nằm trong phạm vi hiện thực hóa của dự án.

# TÓM TẮT VÀ PHẠM VI KHẢO SÁT
Traffic Lab là ứng dụng desktop C++17 trên Windows, sử dụng Dear ImGui, Win32 và OpenGL để biên tập và quan sát. Thư viện mô phỏng dùng chung cung cấp mạng đường có hướng, làn có bề rộng, phương tiện nhiều loại, điều phối giao lộ, bộ định thời tín hiệu và thống kê. Chương trình traffic_training khai thác Native ở chế độ không giao diện; Python thực hiện huấn luyện và suy luận mô hình. [1, 3]

Luồng học mới đi qua training script/train 12102026.ipynb và scripts/native_training_20261210.py, phiên bản native-20261210-v2. Quan sát hiện hành dùng schema 9, traffic_queue_cameras_v4, late_green_v1 và sum_max_wait_v3. Với C camera và G nhóm, mạng nhận 2C + 5G giá trị; ví dụ tám camera, bốn nhóm sử dụng 36 đầu vào và năm hành động. Đầu vào gồm lớp hàng chờ, tuổi lớp và trạng thái/đồng hồ nhóm, còn thống kê chờ chi tiết dùng cho reward và đánh giá. [4]

Chính sách mới kết hợp mã hóa camera dùng chung, tổng hợp camera theo nhóm, attention giữa các nhóm và đầu dueling có mặt nạ hành động. Việc học dùng DDQN, return nhiều quyết định theo thời gian và replay phân tầng để giữ độ phủ giao thông thưa/đông và các loại quyết định. Validation greedy trên các seed riêng chọn checkpoint; final test tách biệt cung cấp đánh giá sau lựa chọn. Trạng thái khôi phục chứa cả optimizer, replay, RNG và tiến độ, khác với trọng số triển khai. [4, 11]

| Nội dung | Bản khảo sát của báo cáo |
| Mã nền | 97c3791acc594bb99ecbdca603379b58f3a8a58d, ngày 19/12/2026 |
| Phạm vi mã | Working tree tại lúc mở rộng báo cáo; gồm các sửa đổi đang có về hợp đồng reward, camera age và runner |
| Động cơ chính | Native; không khởi chạy SUMO hoặc kết nối TraCI |
| Tài liệu đầu vào | README, hướng dẫn huấn luyện, tài liệu chuyên đề, header/API và mã thực thi |
| Kiểm tra trực tiếp | Tám kiểm tra C++ Native, cấu hình Release; kết quả tại mục 3.17 |
| Dữ liệu thực địa | Chưa thu thập trong nhiệm vụ lập báo cáo |
| Trọng số mới | Không huấn luyện một mô hình dài hạn để tạo báo cáo |

Một cập nhật quan trọng so với bản báo cáo ngắn là metadata reward hiện được lấy từ hồ sơ dữ liệu đã kiểm tra. Hệ số Native hiện tại là 6 giây; dữ liệu lịch sử dùng 10 giây có thể được giữ theo đúng hợp đồng riêng. Không trộn hai mục tiêu chỉ vì cùng tên reward_version. Tuổi lớp camera được đặt lại ở mọi lần đổi lớp, kể cả giữa các lớp có xe và khi chuyển về None. [4, 11, 12]

# MỤC LỤC
:::toc

# DANH MỤC KÝ HIỆU VÀ CHỮ VIẾT TẮT
| Ký hiệu | Giải thích |
| Native | Động cơ mô phỏng C++ hiện hành của Traffic Lab |
| RL | Reinforcement Learning, học tăng cường từ tương tác và phần thưởng |
| DQN | Deep Q-Network, mạng xấp xỉ giá trị hành động |
| DDQN | Double-DQN, tách mạng chọn hành động và mạng ước lượng mục tiêu |
| CQL | Conservative Q-Learning, bước học ngoại tuyến có phạt bảo thủ |
| SMDP | Mô hình quyết định bán Markov; hành động có thể khác thời lượng |
| ROI | Vùng quan sát được hiệu chuẩn về khoảng cách vật lý |
| Tg | Khoảng đếm ngược an toàn khi nhóm hiện tại vẫn xanh |
| Tr | Khoảng tất cả nhóm được điều khiển đều đỏ để giải phóng giao lộ |
| Hold | Yêu cầu giữ phục vụ; không hợp lệ ở ranh giới select_green |
| Mask | Mặt nạ xác định tập hành động hợp lệ tại một trạng thái |
| C, G | Số camera được ánh xạ, số nhóm tín hiệu |
| Seed | Hạt giống sinh ngẫu nhiên; phải đi kèm cấu hình để tái lập |
| Episode | Một lượt mô phỏng có thời điểm bắt đầu và ranh giới kết thúc |
| Transition | Chuyển tiếp trạng thái, hành động, reward và thời lượng |
| Replay | Bộ nhớ chuyển tiếp dùng để cập nhật mạng |
| RNG | Trạng thái của bộ sinh số ngẫu nhiên |
| Checkpoint | Trạng thái phục hồi đầy đủ của một lượt học |
| TorchScript | Định dạng mô hình PyTorch dùng cho suy luận đã xuất |
| ONNX | Định dạng trao đổi đồ thị mô hình dùng với runtime tương ứng |
| JSONL | Mỗi dòng là một đối tượng JSON, dùng cho chuyển tiếp |
| CSV | Định dạng bảng văn bản dùng cho chẩn đoán và kết quả |
| Contract | Hợp đồng về thứ tự, kích thước và ý nghĩa dữ liệu/mô hình |
| Schema | Phiên bản cấu trúc ghi dữ liệu, không thay thế toàn bộ contract |
| Throughput | Lượng chuyến hoàn thành trên một đơn vị thời gian |
| Cleanup | Quy tắc loại bỏ xe bị dừng theo cấu hình, phải đếm riêng |
| Preflight | Kiểm tra điều kiện chạy trước khi thu dữ liệu hoặc học |
| Greedy | Chọn hành động có giá trị cao nhất trong tập hợp lệ, không khám phá ngẫu nhiên |
| UI | Giao diện người dùng của ứng dụng desktop |

Khoảng cách và kích thước dùng mét; vận tốc dùng m/s; gia tốc, giảm tốc dùng m/s². Đồng hồ pha, thời lượng episode và duration_s là giây mô phỏng. Thời gian suy luận và thời gian chạy phép đo trên máy tính là thời gian thực. Nhãn nhóm trên giao diện bắt đầu từ 1, trong khi chỉ số nhóm và hành động dữ liệu bắt đầu từ 0. [3, 5]

# DANH MỤC HÌNH VÀ BẢNG
:::figures
:::tables

# CHƯƠNG 1. BÀI TOÁN MÔ PHỎNG GIAO THÔNG VÀ YÊU CẦU HỆ THỐNG
## 1.1. Tổng quan và lý do lựa chọn đề tài
Điều khiển tín hiệu tác động tới nhiều dòng phương tiện đồng thời. Giữ xanh lâu có thể giải phóng một hướng đông xe nhưng khiến hướng ít xe chờ rất lâu. Chuyển quá thường xuyên lại làm tăng phần thời gian dành cho vàng và tất cả đỏ. Mô phỏng cho phép quan sát sự đánh đổi này trong điều kiện kiểm soát được hình học, nhu cầu và loại phương tiện, trước khi đưa ra một kết luận về bộ điều khiển.

Vấn đề không chỉ nằm ở lựa chọn thuật toán học. Một đường rẽ thiếu khả thi, một điểm đích bị gán sai, một dòng phát sinh bị giới hạn khác nhau hoặc một quy tắc xóa xe không được báo cáo có thể làm thay đổi kết quả nhiều hơn bản thân chính sách. Vì vậy, hệ thống cần quản lý toàn bộ chuỗi thiết kế, thực thi, ghi dữ liệu và đánh giá. Traffic Lab đã tổ chức những khâu này trong cùng ứng dụng và các runner liên quan. [1, 3]

Trong môi trường nhiều loại xe, kích thước thân xe, tham số bám xe và cách đi qua giao lộ cũng ảnh hưởng đến thời gian phục vụ hiệu quả. Hai nhóm có cùng lớp hàng chờ chưa chắc có số xe hoặc khả năng giải phóng giống nhau. Việc mô hình chỉ dùng lớp camera là một lựa chọn về khả năng quan sát; reward và đánh giá vẫn cần các phép đo vật lý để biết điều gì đã xảy ra.

Ý nghĩa của đề tài nằm ở khả năng nghiên cứu và kiểm chứng. Người dùng có thể dựng kịch bản có chủ đích, giữ seed và cấu hình để chạy lại, so sánh bộ điều khiển trên cùng nhu cầu cung cấp và lưu cả trường hợp không cải thiện. Phạm vi này phù hợp với học tập, phân tích thuật toán và phát triển mô phỏng. Nó không đồng nghĩa với hệ thống đã được triển khai điều khiển giao lộ thật.

## 1.2. Mục tiêu tổng quát và mục tiêu cụ thể
Mục tiêu tổng quát là mô tả và sử dụng một môi trường Native thống nhất để thiết kế giao thông, điều khiển đèn và đánh giá chính sách theo dữ liệu có thể truy xuất. Tính đúng của chuyển động và an toàn pha là điều kiện nền, không phải phần thưởng mà mô hình có thể tùy ý đánh đổi.

| Mã | Mục tiêu | Dấu hiệu kiểm chứng trong hệ thống |
| M01 | Biểu diễn mạng đường có hướng và lối ra làn rõ ràng | NodeGraph, LaneTurnRule, kiểm tra làn thiếu lối ra |
| M02 | Mô phỏng nhiều loại phương tiện trong hành lang vật lý | VehicleProfile, bám xe, kiểm tra hình học và telemetry |
| M03 | Điều khiển nhóm đèn giữ đủ thời gian an toàn | HoldSignalController, minimum green, Tg, vàng, Tr |
| M04 | Tạo dữ liệu học có hợp đồng và thời gian rõ ràng | Metadata, observation, mask, duration_s, reward_trace |
| M05 | Học và chọn mô hình trên tương tác Native | Notebook mới, DDQN, validation và final test tách seed |
| M06 | Tái sử dụng thiết lập và trọng số đúng ngữ nghĩa | .traffic, model contract, camera mapping và checkpoint |
| M07 | So sánh công bằng và lưu bằng chứng | Testing, Results, offered/inserted/completed và CSV |

Trong nghiên cứu chính sách, mục tiêu giảm chi phí chờ phải được đọc cùng các chỉ số phụ. Một chính sách có chi phí trung bình nhỏ nhưng thường xuyên dùng maximum-red để cứu một hướng chưa thể được coi là học phục vụ công bằng. Tương tự, throughput cao hơn nhờ xóa xe hoặc hoàn thành theo quy tắc đặc biệt cần được tách khỏi tăng số xe đến đích. [3, 4, 6]

## 1.3. Đối tượng, phạm vi và ranh giới hệ thống
Đối tượng khảo sát gồm trình biên tập mạng, động cơ Native, bộ điều khiển tín hiệu, lớp quan sát camera, bộ ghi dữ liệu, pipeline Python, runtime suy luận và cơ chế lưu kết quả/cấu hình. Mã nguồn được đọc theo trạng thái working tree tại ngày 19/12/2026, trên commit nền được ghi ở phần tóm tắt. Các thay đổi đang có được phản ánh bằng manifest nguồn đi kèm bản dựng tài liệu.

Định hướng dự án xác định Native là mục tiêu hiện hành cho huấn luyện, validation và phát triển. Báo cáo không bổ sung đường lui SUMO khi Native lỗi. Nếu thiếu runner, sai hợp đồng hoặc không khớp mask thì luồng phải dừng với thông tin lỗi đủ kiểm tra. Việc đổi engine để tiếp tục sẽ làm thay đổi môi trường nghiên cứu và không đáp ứng định hướng này. [2]

| Trong phạm vi đã hiện thực hóa | Ngoài phạm vi hiện tại |
| Thiết kế PNG, node, đường, làn, đích và tín hiệu | Thu thập video camera giao thông thật |
| Tổng hợp lớp hàng chờ từ trạng thái mô phỏng | Mô hình thị giác phân loại ảnh triển khai ngoài đường |
| Giữ pha và mặt nạ hành động bằng controller C++ | Kết nối tủ đèn, mạng truyền thông và thiết bị hiện trường |
| Huấn luyện trực tiếp bằng Native và xuất mô hình | Chứng nhận vận hành an toàn cho một giao lộ thực |
| Lưu cấu hình, dữ liệu và thử nghiệm có seed | Khẳng định hiệu quả trên mọi mạng đường hoặc mọi nhu cầu |

Các giới hạn này giúp lựa chọn bằng chứng phù hợp. Một kiểm tra export chỉ cho biết các đồ thị cho kết quả tương đương trên các trạng thái thử, không xác nhận camera thật đã được hiệu chuẩn. Một kiểm tra một nhóm xanh không xác nhận mọi hướng rẽ gộp trong nhóm đều tương thích về xung đột ngoài thực địa.

## 1.4. Phương pháp khảo sát và tổ chức bằng chứng
Khảo sát bắt đầu từ README và tài liệu bàn giao để xác định các điểm vào thực thi. Tiếp theo, báo cáo lần theo đường dữ liệu: trạng thái C++ → quan sát/metadata → chuyển tiếp → loader và replay → mạng/loss → export → worker → controller. Các header được dùng để lập từ điển kiểu dữ liệu; mã triển khai được dùng để xác nhận các quy tắc về thời gian, mask và lưu tệp. [3]

Thứ tự ưu tiên khi nguồn khác nhau là mã hiện hành và các kiểm tra liên quan, sau đó đến hướng dẫn mới, cuối cùng là ghi chú lịch sử. Ví dụ, một số tài liệu vẫn nêu tên executable từ bản cũ hoặc mô tả schema 5/6. Báo cáo dùng traffic_ui/traffic_training và hợp đồng camera schema 9 cho luồng mới, đồng thời giải thích các nhánh tương thích trong phần riêng.

Tám kiểm tra C++ Native nhỏ được chạy để ghi nhận tình trạng của nhóm hành vi cơ sở. Không sửa mã ứng dụng để đạt kết quả kiểm tra, không tạo một job huấn luyện dài và không chạy backend legacy. Bằng chứng hiệu năng đã lưu trong kho được nêu kèm thời điểm, workload và compiler, thay vì gán thành phép đo mới. [8, 12]

Các con số minh họa về tỷ lệ nhu cầu, thời gian pha và reward được chọn để có thể tính tay. Chúng không đại diện cho lưu lượng của một thành phố. Khi cần kết luận về chất lượng chính sách, phải chạy bộ trường hợp đánh giá được thiết kế riêng và lưu đầy đủ cấu hình, dữ liệu thô, trọng số và kết quả từng seed.

## 1.5. Phân tích các tác nhân hệ thống
Các tác nhân dưới đây là vai trò sử dụng phần mềm. Ứng dụng desktop hiện không triển khai tài khoản ADMIN/MANAGER/STAFF hay dịch vụ web nghiệp vụ tương tự tài liệu mẫu.

| Tác nhân | Mục tiêu | Thao tác tiêu biểu |
| Người thiết kế | Dựng kịch bản hợp lệ về mạng và tín hiệu | Tạo node, đường, bề rộng, lối ra, hướng rẽ, nhóm đèn và ROI |
| Người vận hành | Chạy và quan sát diễn tiến | Start, Pause, Step, thay cấu hình xe, theo dõi hàng chờ và sự kiện |
| Người thu thập dữ liệu | Tạo episode có thể diễn giải | Đặt thư mục, nhóm, camera, timer, randomization và kết thúc ghi |
| Người huấn luyện | Xây dựng chính sách và giữ trạng thái học | Preflight, nhập dữ liệu đúng hợp đồng, CQL, DDQN, validation, resume |
| Người đánh giá | So sánh bộ điều khiển | Chọn seed, offered demand, cap, điều kiện dừng và xuất kết quả |
| Lập trình viên | Bảo trì hành vi và tương thích | Build đúng runner, kiểm tra mã, mask parity, export và hồi quy |

Một người có thể đảm nhiệm nhiều vai trò nhưng cần giữ ranh giới quy trình. Người vừa huấn luyện vừa đánh giá vẫn không được dùng seed final test để điều chỉnh checkpoint. Người sửa kịch bản giữa hai lượt so sánh cần xem đó là một thí nghiệm khác và lưu lại cấu hình mới.

Các tác nhân kỹ thuật gồm tiến trình Native runner, worker Python và hệ thống tệp. Runner nhận lệnh RESET/STEP/QUIT và trả phản hồi JSON. Worker nhận observation theo contract suy luận; nó không trực tiếp thao tác các đèn mà trả kết quả cho bộ điều khiển C++. Hệ thống tệp giữ dataset, cấu hình và checkpoint, đồng thời có thể phát sinh lỗi quyền truy cập, tệp đang mở hoặc thiếu dung lượng. [3, 7, 10]

## 1.6. Yêu cầu chức năng
| Mã | Yêu cầu | Kết quả người dùng nhận được |
| F01 | Tạo/mở bản đồ và xác định tỷ lệ mét/pixel | Một nền có đơn vị vật lý xác định |
| F02 | Tạo node, đường một chiều/hai chiều và hình học biến thiên | Mạng đường có thể biên dịch thành làn có hướng |
| F03 | Gán đích, điểm sinh và lối ra từng làn | Tập hành trình được phép và có thể tới đích |
| F04 | Chia dải làn theo tín hiệu, xác định hướng và nhóm | Tín hiệu điều khiển đúng luồng và tập nhóm |
| F05 | Cấu hình loại xe, phân bố vận tốc và tham số bám | Hồ sơ phương tiện có thể lưu cùng kịch bản |
| F06 | Chạy Native, tạm dừng và bước thời gian | Quan sát có kiểm soát ở các thời điểm cần thiết |
| F07 | Áp dụng lịch cố định hoặc Hold/chuyển nhóm | Pha đi qua controller và đầy đủ timer |
| F08 | Tạo camera, lớp hàng chờ và đồng hồ trạng thái | Observation và chẩn đoán có nguồn gốc rõ ràng |
| F09 | Ghi/chốt episode và nối thêm dataset | Phiên ghi, metadata, CSV và JSONL gộp |
| F10 | Randomize điều kiện và reset theo episode | Chuỗi episode có seed và biến đã thực sự dùng |
| F11 | Huấn luyện mới bằng Native v2 | Mạng, replay, lịch sử và mô hình được validation |
| F12 | Nhập dữ liệu và khôi phục trạng thái học | Kiểm tra hợp đồng, không nhập dở hoặc nhân đôi lô lỗi |
| F13 | Xuất và kiểm tra TorchScript/ONNX | Trọng số triển khai cùng hợp đồng nhúng |
| F14 | Nạp mô hình, kiểm tra calibration và suy luận | Hành động theo quan sát thực tế hiện hành |
| F15 | Chạy thử cố định, RL và theo cặp | Kết quả theo từng lượt, seed và điều kiện dừng |
| F16 | Lưu snapshot và CSV kết quả | Bản ghi bền vững sau phiên ứng dụng |
| F17 | Lưu/mở gói .traffic có thể mang trọng số | Thiết lập đóng gói mở lại ở trạng thái tạm dừng |
| F18 | Cung cấp kiểm tra và chẩn đoán vận hành | Vị trí lỗi, PID/độ trễ worker, chỉ số an toàn và dữ liệu |

Các ca sử dụng ở Chương 2 diễn giải thao tác đầu-cuối cho từng nhóm yêu cầu. Ma trận tại Phụ lục E nối yêu cầu với thành phần mã, dữ liệu và ca kiểm tra. Không yêu cầu nào được coi là đáp ứng chỉ vì xuất hiện một nhãn trên giao diện; đường thực thi và dữ liệu đi qua nó phải có ý nghĩa tương ứng. [1, 3]

## 1.7. Yêu cầu phi chức năng và các bất biến
| Mã | Yêu cầu | Ràng buộc quan sát được |
| N01 | An toàn tín hiệu | Tối đa một nhóm của controller xanh; timer không bị hủy bởi yêu cầu mới |
| N02 | An toàn hình học | Quyền rẽ hoặc ưu tiên không bỏ qua thân xe, mặt đường và vạch chia |
| N03 | Nhất quán thời gian | duration_s khớp next_time − time; phân biệt thời gian thực/mô phỏng |
| N04 | Tái lập thí nghiệm | Lưu kịch bản, seed, nhu cầu, hồ sơ xe và phiên bản runner |
| N05 | Toàn vẹn phiên ghi | Không nối qua reset; giữ bản gốc phiên khi công bố chỉ mục lỗi |
| N06 | Nhập dữ liệu an toàn | Kiểm tra cả lô trước khi cam kết replay và used seeds |
| N07 | Đúng hợp đồng mô hình | Kiểm tra camera/nhóm thực, timer, mask, reward và preprocessing |
| N08 | Khả năng phục hồi | Checkpoint chứa đầy đủ trạng thái học; không đoán lại STEP bị mất phản hồi |
| N09 | Khả năng quan sát | Tách chờ, hoàn thành, xóa xe, va chạm và can thiệp bắt buộc |
| N10 | Tương thích có kiểm soát | Giữ ngữ nghĩa schema cũ, không đổi nhãn để ép dữ liệu vào luồng mới |
| N11 | Hiệu năng không làm đổi hành vi | So sánh quỹ đạo/digest và timer khi tối ưu vật lý |
| N12 | Đọc và chia sẻ được | Tệp có phiên bản, kiểm tra đầu vào và hướng dẫn môi trường cần thiết |

Các yêu cầu này có thể xung đột với mong muốn nhìn mô phỏng trôi chảy ở tốc độ phát cao. Khi suy luận chưa trả lời, controller cần chờ ở ranh giới quyết định; cho xe chạy tiếp sẽ làm độ trễ tính toán thay đổi tình huống mà mô hình điều khiển. Giữ thời gian mô phỏng tại ranh giới là lựa chọn bảo toàn ý nghĩa thí nghiệm. [10]

Tái lập cũng có phạm vi. Một seed giống nhau nhưng hình học, compiler, runner hoặc quy tắc cleanup khác nhau không đủ tạo cùng phép thử. Khi so sánh hiệu năng tới mức digest bit, nguồn yêu cầu giữ cả compiler và tùy chọn build. Với so sánh chính sách giao thông, ít nhất cần giữ cùng quy tắc phát sinh và ghi rõ các khác biệt đầu vào. [6, 8]

## 1.8. Lựa chọn công cụ và kiến trúc thực thi
Lõi C++17 giữ trạng thái mô phỏng và những kiểm tra được gọi nhiều lần trong bước vật lý. Thư viện traffic được dùng chung bởi ứng dụng giao diện và chương trình traffic_training. Nhờ đó, live learning tương tác với động cơ Native thật, thay vì một mô hình hàng đợi xấp xỉ được viết lại riêng trong Python. [1, 3]

Giao diện Dear ImGui phù hợp với trình biên tập có nhiều biểu mẫu, bảng và tương tác bản đồ. Win32/OpenGL cung cấp khung thực thi desktop của bản Windows. Python, PyTorch và ONNX Runtime đảm nhiệm học và suy luận; một tiến trình worker tồn tại qua nhiều yêu cầu giúp tránh nạp lại trọng số ở mỗi quyết định. Native vật lý vẫn chạy trên CPU dù lựa chọn CUDA có thể được dùng cho mạng trong lúc học.

| Lớp chức năng | Thành phần | Sản phẩm trao đổi |
| Trình bày và biên tập | UiMain, SimulationView, các view chuyên đề | Thao tác, cấu hình và trạng thái hiển thị |
| Mô phỏng và điều khiển | Simulation, mạng làn, tracker, controller | Trạng thái vật lý, pha, observation và chi phí |
| Học và suy luận | Trainer Python, worker, PolicyRuntime | Lệnh môi trường, chuyển tiếp, mô hình và hành động |
| Lưu trữ và đánh giá | Recorder, Dataset, Bundle, Results | Tệp kịch bản, metadata, JSONL, CSV, checkpoint |

Đây là cách phân chia trách nhiệm để phân tích, không phải mô hình dịch vụ web ba tầng với cơ sở dữ liệu quan hệ. Dự án không cần PostgreSQL, REST API hoặc tài khoản máy chủ để chạy Native. Các giao tiếp trọng tâm là lời gọi C++, pipe tiến trình và hợp đồng tệp. Vì thế, Phụ lục B dùng từ điển dữ liệu và cấu trúc lưu trữ thay cho việc gán một ERD cơ sở dữ liệu không có trong mã.

## 1.9. Yêu cầu đối với mạng đường và hành trình
PNG cung cấp nền/mặt nạ đường và các vùng vật lý. Đồ thị .nodes bổ sung ngữ nghĩa: node nào sinh xe, node nào là đích, đường nào có chiều và tập làn nào có thể nối với nhau. Một đường nhìn như liên tục trên ảnh chưa chắc đã có liên kết có hướng đúng; ngược lại, một liên kết được khai báo chưa bảo đảm xe có thể quay mà không chạm vùng cấm. [3, 9]

Mỗi làn tiếp tục cần lối ra hợp lệ hoặc kết thúc tại một đích được đánh dấu. Điểm trung gian, đầu nối và đường cho phép ra của tín hiệu không tự động là đích chuyến đi. Kiểm tra missingLaneExits giúp phát hiện những làn chưa được gán. Khi có đường đi về mặt đồ thị, phần biên dịch và chuyển động vẫn kiểm tra bề rộng, hướng, các vùng giao và khả thi của quỹ đạo.

Ví dụ, làn rẽ phải được gán sang một làn ra ở đúng đường nhưng nhầm chiều có thể làm hành trình không hợp lệ. Số làn giống nhau không giúp phát hiện lỗi đó; định danh đường đích và direction phải được ghi cùng nhau. Hệ thống hiện hỗ trợ tối đa 32 làn mỗi chiều trong mô hình đường. Chỉ số làn nội bộ bắt đầu từ 0; giao diện có thể trình bày thứ tự cho người dùng bắt đầu từ 1. [9, 13]

Thay hình học thường dừng và đặt lại giao thông để tránh ép các thân xe đang có vào một hành lang mới. Đây là hành vi phải tính đến khi sử dụng trình biên tập trong thử nghiệm: nếu muốn so trước/sau một thiết kế, hãy lưu hai cấu hình độc lập và bắt đầu hai lượt mới, không xem việc sửa đường giữa lượt là cùng một điều kiện ban đầu.

## 1.10. Yêu cầu điều khiển nhóm và các khoảng thời gian
Một nhóm có thể gồm nhiều đầu đèn cùng phục vụ. Bộ điều khiển HoldSignalController duy trì tối đa một nhóm xanh; những tín hiệu trong cùng nhóm nhận trạng thái phối hợp. Việc xác định các chuyển động nào được gộp vẫn thuộc người thiết kế kịch bản. Controller không tự chứng minh rằng mọi hướng trong một nhóm là không xung đột đối với giao lộ ngoài đời. [3, 12]

Xanh tối thiểu tính từ lúc nhóm thực sự vào xanh. Khi nhận yêu cầu chuyển hợp lệ, nhóm hiện tại tiếp tục xanh trong Tg, rồi vàng, rồi tất cả đỏ trong Tr. Tr chỉ bắt đầu từ khi thực sự bước vào all-red. Nếu cập nhật điều khiển muộn, khoảng thời gian có thể dài hơn danh định; không được lùi mốc thời gian để làm Tr ngắn đi.

| Đại lượng | Vai trò | Nhầm lẫn cần tránh |
| Minimum green | Bảo đảm phục vụ ban đầu trước yêu cầu tự nguyện | Không cộng gộp tùy tiện với Tg để bỏ một bước |
| Tg | Xanh đếm ngược sau khi cam kết chuyển | Không phải Tr và không phải trạng thái all-red |
| Yellow | Giai đoạn vàng đủ thời lượng cấu hình | Không bỏ qua khi mô hình muốn đổi nhanh |
| Tr | Giải phóng giữa hai nhóm xanh | Không tính từ thời điểm yêu cầu ban đầu |
| Maximum red | Bảo vệ phục vụ khi quá hạn đỏ | Không bảo đảm xanh tức thì ngay tại ngưỡng |

Trong free order và late_green_v1, lựa chọn cuối cùng được thực hiện lại sau Tr theo hàng chờ mới. Fixed order và can thiệp maximum-red giữ đích theo quy tắc. Quyền Hold thay đổi theo trạng thái: hợp lệ khi giữ phục vụ hoặc bị khóa timer, nhưng bị cấm tại ranh giới select_green. [4, 5]

## 1.11. Ranh giới dữ liệu quan sát, reward và đánh giá
Mạng mới được giới hạn đầu vào ở những đại lượng có thể duy trì từ lớp camera và controller: lớp hàng chờ, tuổi lớp, pha, tuổi pha, timer và lịch sử vào xanh. Seed, số lượng xe chi tiết, tốc độ phát sinh hoặc thời gian tuyệt đối của episode không đi trực tiếp vào mạng. Cách giới hạn này giảm phụ thuộc vào thông tin chỉ có trong mô phỏng. [4]

Mô phỏng vẫn biết nhiều hơn mô hình. Thời gian dừng của từng xe được dùng để tích lũy chi phí và tạo chỉ số đánh giá. camera-visible stopped-vehicle seconds đếm tổng thời gian các xe dừng quan sát được, còn current_max_stop_s lấy mức chờ tích lũy từ lần vượt đèn gần nhất của xe đang có mặt. Hai đại lượng khác nhau về tập quan sát, nên reward không thể được suy ngược hoàn toàn chỉ từ một lớp hàng chờ.

Việc đưa chẩn đoán lên giao diện không biến nó thành đầu vào học. Thanh mật độ nhóm, số xe và biểu đồ waiting có thể được hiển thị bên cạnh mô hình camera; hợp đồng feature_names mới là nơi xác định thứ tự mạng thực nhận. Đây là lý do cần đọc metadata thay vì chép các cột CSV hoặc các nhãn UI vào một vector tự tạo. [3, 5]

Một số chỉ tiêu đánh giá tích lũy theo chuyến, một số phản ánh hiện tại. Khi xe chờ lâu vừa qua vạch, current_max_stop_s có thể giảm; maximum stopped time của lịch sử chuyến vẫn còn. Nếu trộn hai ý nghĩa, người đọc có thể tưởng chính sách đã xóa được một chi phí quá khứ. Hệ thống không hoàn lại chi phí đã tích lũy khi đặt lại đồng hồ cục bộ.

## 1.12. Phân tích tình huống gián đoạn
| Tình huống | Dấu vết cần đọc | Cách xử lý phù hợp |
| Không nhận được phản hồi STEP | Timeout, stderr, thư mục recording và checkpoint | Không gửi lại STEP không rõ đã thực thi; kết thúc phiên có kiểm soát |
| Lô nhập có phiên lỗi ở cuối | Thông báo contract và trạng thái replay trước nhập | Sửa nguồn rồi thử lại; cả lô không được cam kết dở |
| Hết dung lượng khi chốt dataset | Bản ghi phiên, lỗi flush/copy/publish | Bảo toàn phiên gốc, giải quyết lỗi tệp trước khi công bố lại |
| Nạp .traffic hỏng | Kiểm tra phiên bản, checksum và nội dung | Từ chối trước khi thay thế thiết lập đang mở |
| Người dùng sửa camera | Calibration hiện tại và contract trọng số | Xác định rõ dùng cấu hình nào; không coi số chiều đủ chứng minh phù hợp |
| Python worker trả lời chậm | PID, số suy luận và milliseconds | Đợi ở ranh giới thời gian mô phỏng; timer vật lý vẫn giữ đúng nghĩa |
| Mất tiến trình học | training_state.pt gần nhất | Khôi phục trạng thái; episode vật lý đang dở reset mới |
| Dùng nhầm runner cũ | CMakeCache, đường dẫn đã in và fingerprint | Chọn output đúng build/Release hoặc build đơn cấu hình |

Mất phản hồi và không thực thi là hai sự kiện khác nhau. Nếu lệnh STEP đã tới Native nhưng Python hết thời gian chờ, gửi lại sẽ tiến môi trường thêm một lần. Bộ học khi đó gắn observation và reward vào hành động không đúng với chuỗi vật lý. Tương tự, một bản export thất bại không làm trạng thái học mất giá trị; hệ thống vẫn cần lưu checkpoint để có thể sửa đường xuất và thử lại. [4, 7]

## 1.13. Thiết kế phép đo và tiêu chí đánh giá
| Chỉ tiêu | Mốc hoặc tập đo | Cách diễn giải |
| Offered arrivals | Nhu cầu được cung cấp theo lịch sinh | Tách khỏi xe chèn thành công khi cap hoặc hình học cản trở |
| Inserted vehicles | Yêu cầu được nhận vào môi trường | Dùng làm mẫu số phù hợp khi phân tích hành vi xe đã tham gia |
| Destination completion | Xe hoàn thành tại đích chuyến đi | Phân biệt green-completion và hoàn thành thủ công |
| Camera delay | Tích phân số xe dừng nhìn thấy | Chỉ tiêu cộng, không bị pha loãng bởi xe mới có thời gian dừng 0 |
| Current maximum stop | Cực đại hiện tại từ lần qua đèn gần nhất | Có thể giảm khi xe qua vạch hoặc rời môi trường |
| Trip mean/max stopped time | Thống kê dừng của các chuyến được tính | Cần đọc tập gồm active/completed/removed theo snapshot |
| Forced switches | Sự kiện can thiệp an toàn thực | Không đồng nhất với số return có chứa can thiệp trong replay |
| Physical collisions/removals | Sự kiện vật lý và loại bỏ | Luôn báo riêng với throughput |

Ví dụ minh họa, hai node có tốc độ gốc 2 và 4 xe/giây. Khi Testing rút đỉnh R = 3, tốc độ cung cấp tương ứng là 1,5 và 3. Nếu hai bộ điều khiển chèn được số xe khác nhau do ùn tắc, phép thử vẫn có cùng offered demand. Dùng số xe đã chèn làm nguồn sinh lại cho lượt thứ hai sẽ làm bộ điều khiển thay đổi chính môi trường đối chứng. [6]

Trong một ví dụ khác, 50 chuyến có tổng thời gian dừng 500 giây, rồi thêm 50 xe mới chưa dừng. Trung bình tức thời trên 100 xe giảm dù 500 giây chờ đã xảy ra không biến mất. Reward V3 dùng tổng trễ và thành phần khẩn cấp cực đại để không thưởng cho chính sự thay đổi mẫu số đó. Con số minh họa không phải kết quả của một mô hình đã huấn luyện.

## 1.14. Lựa chọn kịch bản và tiêu chí nghiệm thu
Kịch bản đánh giá nên bao phủ giao thông thưa, vừa, đông và bất đối xứng giữa các hướng. Trường hợp chỉ có một xe ở nhóm đỏ rất cần thiết: nó kiểm tra việc phục vụ trong điều kiện tín hiệu hàng chờ yếu, không bị những trường hợp đông xe lấn át. Kịch bản nhiều camera cùng nhóm kiểm tra ánh xạ, khử trùng và khả năng lớp hàng chờ ở từng camera thay đổi độc lập. [4]

Để thử ranh giới, có thể chọn thời điểm ngay trước và sau khi đủ xanh tối thiểu, Tg kết thúc, vàng kết thúc và Tr hoàn tất. Camera cần các trường hợp None ổn định, short→moderate, moderate→long và trở về None. Dữ liệu cần một episode hoàn tất, một truncation do time limit, một phiên sai thời gian và một lô có lỗi ở phiên cuối. Các tập này kiểm tra những quan hệ mà một lượt chạy dài ngẫu nhiên có thể không đi qua.

Tiêu chí nghiệm thu về chức năng là kịch bản hợp lệ chạy được, observation/action/reward diễn giải đúng, controller giữ đủ timer, tệp có thể mở lại và các trường hợp sai bị từ chối tại ranh giới phù hợp. Tiêu chí về chất lượng chính sách cần một thí nghiệm riêng: seed dành riêng, baseline được định nghĩa rõ, điều kiện giao thông cố định và kết quả từng trường hợp. Báo cáo không đặt trước một tỷ lệ cải thiện bắt buộc khi chưa chạy phép đo.

Khi hoàn tất, bộ bằng chứng tối thiểu gồm .traffic hoặc tài sản tương đương, phiên bản runner, contract trọng số, seed và điều kiện thử, CSV/snapshot, cùng kết quả kiểm tra liên quan. Đó là nền tảng để người khác xem lại một kết luận mà không phải suy đoán từ ảnh giao diện hoặc từ tên tệp mô hình.

# CHƯƠNG 2. PHÂN TÍCH CA SỬ DỤNG VÀ HÀNH VI HỆ THỐNG
## 2.1. Ca sử dụng tổng quát và quy ước đặc tả
![Hình 2.1. Vai trò và nhóm ca sử dụng của Traffic Lab](uc_overview.png)

Mỗi đặc tả xác định tác nhân, mục tiêu, điều kiện ban đầu, luồng thành công, ngoại lệ, dữ liệu và điều kiện hoàn tất. Trình bày theo cùng cấu trúc giúp nối thao tác người dùng với ràng buộc của mã. Các bước thể hiện hành vi đã có trong dự án; tiêu chí thử được nêu như cách kiểm chứng, không tự động được tính là kết quả vừa chạy. [1, 3]

| Ca sử dụng | Nội dung | Nhóm yêu cầu |
| UC01 | Mở dự án và bản đồ có tỷ lệ | F01, F17 |
| UC02 | Thiết kế node, đường và làn | F02, F03 |
| UC03 | Gán kết nối làn, đích và ưu tiên | F03, F18 |
| UC04 | Đặt tín hiệu, nhóm và lịch cố định | F04, F07 |
| UC05 | Cấu hình phương tiện và nhu cầu | F05, F10 |
| UC06 | Chạy, tạm dừng và Step Native | F06, F18 |
| UC07 | Hiệu chuẩn camera và ghi dữ liệu | F08, F09 |
| UC08 | Chốt, nối và reset các episode | F09, F10 |
| UC09 | Huấn luyện mới Native v2 | F11 |
| UC10 | Nhập dữ liệu đúng hợp đồng | F12 |
| UC11 | Khôi phục quá trình học | F12 |
| UC12 | Xuất và kiểm tra mô hình | F13 |
| UC13 | Nạp policy và điều khiển an toàn | F14, F07 |
| UC14 | Thử nghiệm theo cặp | F15 |
| UC15 | Đọc, lưu và xuất kết quả | F16 |
| UC16 | Đóng gói và chia sẻ cấu hình | F17 |

Các quan hệ giữa ca sử dụng là quan hệ công việc, không nhất thiết là lời gọi trực tiếp. Chẳng hạn, nạp policy cần một kịch bản có nhóm/camera hợp lệ nhưng không bắt buộc người nạp là người đã vẽ bản đồ. Người đánh giá có thể dùng một .traffic và bundle đã chuẩn bị, miễn là kiểm tra đúng hợp đồng và giữ nguyên điều kiện cần so sánh.
