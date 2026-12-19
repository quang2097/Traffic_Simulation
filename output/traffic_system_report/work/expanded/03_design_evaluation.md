# CHƯƠNG 3. THIẾT KẾ, HIỆN THỰC HÓA VÀ ĐÁNH GIÁ HỆ THỐNG
## 3.1. Kiến trúc tổng thể và ranh giới trách nhiệm
![Hình 3.1. Các khối thực thi và đường dữ liệu chính của Native](architecture.png)

Kiến trúc có hai đường thực thi sử dụng chung mô phỏng. Desktop cung cấp thao tác thiết kế, quan sát và thử nghiệm. traffic_training cung cấp chế độ không giao diện cho bộ thu thập và môi trường Python. Giữa hai đường, các thành phần Simulation, tracker, controller và recorder bảo toàn những định nghĩa trọng tâm thay vì viết lại vật lý ở notebook. [1, 3]

PolicyRuntime là client C++ của worker suy luận. Nó quản lý tiến trình và yêu cầu đang chờ, còn worker đọc contract, chuẩn bị observation theo mô hình và tính đầu ra. Hành động trở lại controller C++, nơi có các ràng buộc pha. Vì vậy mô hình không phải chủ sở hữu duy nhất của an toàn tín hiệu; giá trị Q cao không cho phép bỏ qua Tg/vàng/Tr.

| Khối | Trạng thái sở hữu | Đầu vào và đầu ra chính |
| Simulation | Xe, làn, đồng hồ vật lý, counters | Cấu hình + pha → chuyển động và telemetry |
| SignalWaitTracker | Clock camera/nhóm và chi phí tích lũy | Trạng thái xe/đèn → TrainingSnapshot |
| HoldSignalController | Stage, nhóm hiện tại/đích, mốc timer | Yêu cầu + thời gian → pha và mask |
| TrainingRecorder | Stream và vết chi phí theo quyết định | Snapshot → CSV, JSONL, metadata |
| TrainingDataset | Khóa và công bố phiên | Recording hoàn tất → chỉ mục gộp |
| Trainer | Online/target, replay, optimizer và RNG | Chuyển tiếp → cập nhật, đánh giá, checkpoint |
| PolicyRuntime/worker | Kết nối và model đã nạp | Observation → điểm số/hành động đúng ngữ cảnh |

Phân chia trạng thái giải thích cách xử lý lỗi. Lỗi ghi CSV không được sửa bằng cách tiến lại mô phỏng; lỗi xuất model không làm quyền sở hữu optimizer chuyển sang runtime; lưu .traffic không biến bundle thành checkpoint. Mỗi loại sản phẩm giữ một phạm vi riêng và cần được bàn giao đúng với công việc muốn tiếp tục.

## 3.2. Mô hình miền và các nhóm lớp
![Hình 3.2. Mô hình miền giao thông, quan sát và học](domain.png)

NodeGraph mô tả thiết kế: RoadNode biểu diễn vị trí và vai trò, RoadConnection biểu diễn đường có hình dạng, chiều và số làn, LaneTurnRule/LaneExit xác định kết nối ngữ nghĩa. compileRoads tạo các DirectedLane dùng trong mô phỏng. Entity biểu diễn một phương tiện có hồ sơ, tuyến, tiến độ và trạng thái chuyển động. [13]

TrafficLight giữ tín hiệu vật lý và các liên kết cần thiết; SignalRegion xác định vùng tiếp cận/camera và group. TrainingSnapshot tập hợp quan sát nhóm/camera, mask và chi phí tại một thời điểm. Transition không phải một object Entity được tuần tự hóa: nó chỉ giữ dữ liệu cần để mô tả một bước quyết định và các chẩn đoán tương ứng. Session/episode cung cấp ngữ cảnh chung để diễn giải chuỗi đó. [5, 12]

![Hình 3.3. Các lớp cốt lõi của thu thập dữ liệu và controller](classes_training.png)

Mô hình lớp rút gọn trong sơ đồ dùng tên lớp và phương thức công khai có trong header. Các mũi tên biểu diễn sử dụng theo luồng; chúng không khẳng định mọi đối tượng có quan hệ kế thừa hoặc mọi container có cùng thời gian sống. Controller nhận lights/regions khi bắt đầu, tracker cập nhật snapshot và recorder ghi dữ liệu dưới sự điều phối của view hoặc runner.

Ba loại định danh cần đi cùng nhau là node/road/lane trong hình học, signal_id của tín hiệu vật lý và chỉ số group của điều khiển. Định danh xe cục bộ episode lại phục vụ thống kê chuyến. Không nên dùng một chỉ số hiển thị thay cho khóa bền vững hoặc nối lịch sử hai episode bằng một vehicle id tình cờ giống nhau.

## 3.3. Biên dịch mạng đường và kiểm tra hình học
![Hình 3.4. Từ thiết kế đường đến hành lang chuyển động được phép](road_compile.png)

Đường tác giả có thể là một chiều, hai chiều hoặc nhánh tương thích centerline. Khi biên dịch, mỗi chiều tạo các làn có points, width/speedLimit, hướng và chỉ số làn. Các pointWidths cho phép chiều rộng biến thiên, changeSections giới hạn khả năng đi vào/ra theo đoạn, còn successors và explicit turns mô tả nơi được đi tiếp. [13]

Tập đích cần được giữ riêng với endpoints của hình học. Một endpoint có thể chỉ là vị trí chuyển sang vùng giao hoặc làn tiếp theo. NodeGraph dùng explicitDestinations để nêu chủ ý điểm kết thúc. Khi một làn không có lối tiếp và không phải đích, thiếu khai báo là một lỗi thiết kế; không suy ra tự động rằng xe được tính là hoàn thành ở đó.

| Cổng kiểm tra | Câu hỏi cần trả lời | Ví dụ lỗi |
| Cấu trúc | Node, road, lane và chỉ số có tồn tại không? | Đích tham chiếu làn bị xóa |
| Hướng và ngữ nghĩa | Từ làn nguồn có quyền vào đúng chiều đích không? | Chọn nhầm reverse direction |
| Tới được đích | Có tuyến cho chuyến đi được yêu cầu không? | Đích bị cô lập bởi quy tắc rẽ |
| Mặt nạ đường | Hành lang/quỹ đạo có nằm trong vùng được phép không? | Làn nở ra cắt vạch chia |
| Thân xe và quỹ đạo | Loại xe có vừa và quay được không? | Bus không đủ bán kính qua đoạn nối |

Những cổng này giải quyết các loại lỗi khác nhau. Chọn một ưu tiên cao không chữa thiếu khoảng ra; tăng tốc độ đường không tạo khả thi hình học. Khi tối ưu hoặc sửa editor, cần kiểm tra cả mạng được biên dịch và hành vi chứ không chỉ các nét vẽ trên bản đồ.

## 3.4. Bước thời gian Native và quan sát đồng bộ
Simulation::tick nhận khoảng giây dương trong phạm vi API và chia thành ceil(seconds / 0,01) bước. Mỗi bước advance nhận seconds/steps nên không vượt 10 ms. Lớp runner có thể gọi các quantum ngoài tới 0,1 giây; Step thủ công còn có cách chia để giao diện có thể ngắt. Các lớp thời gian này không thay thế nhau. [8, 12]

![Hình 3.5. Các lớp thời gian và xử lý trong một lượt Native](native_tick.png)

Trước khi chấp nhận chuyển động, các quyết định bám xe sử dụng driving snapshot được chuẩn bị chung. Điều đó hạn chế việc một xe nhìn vị trí đã di chuyển của xe trước trong khi xe khác nhìn trạng thái cũ. Kiểm tra commit cuối vẫn theo thứ tự bảo vệ hình học; snapshot đồng bộ không có nghĩa mọi phép cập nhật ghi vào trạng thái hoàn toàn đồng thời. [8]

Các đồng hồ pha/queue và thống kê cần được cập nhật với thời gian mô phỏng đã thực sự trôi. Ở ranh giới suy luận, không có quantum mới được chấp nhận khi action chưa sẵn sàng. Đo milliseconds của worker là phép đo thời gian máy; nó không nên xuất hiện trong duration_s của chuyển tiếp vật lý. [10]

Một ví dụ minh họa là một yêu cầu tick 0,1 giây: nó tạo mười bước khoảng 0,01 giây, không phải một phép kiểm tra thân xe duy nhất ở đầu/cuối 0,1. Với yêu cầu không chia hết, bước thực tế có thể nhỏ hơn 0,01. Khi đánh giá tốc độ, số quantum ngoài và số bước vật lý cũng cần được phân biệt để không báo một đơn vị công việc mơ hồ.

## 3.5. Bám xe, đổi làn và an toàn thân xe
Mã bám xe hiện hành tính vận tốc thỏa bất đẳng thức dừng rời rạc. Gọi B(v,b,h) là quãng đường phanh theo Euler bán ẩn, khoảng h là bước vật lý, tau là thời gian bám và gap đã trừ minGap của xe sau. Ý tưởng kiểm tra trong mã là: [8, 18]

:::formula
v × tau + B(v, b, h) ≤ gap + B(v_leader, max(b, b_leader), h)

Hàm safeFollowingSpeed tìm vận tốc an toàn bằng đảo điều kiện này; giới hạn mong muốn, tiếp cận đèn và các kiểm tra khác tiếp tục tham gia quyết định chuyển động. minGap là khoảng hở dọc trong bài toán bám, không phải bán kính loại trừ thân xe theo mọi hướng. Khoảng hở ngang và footprint có cơ chế kiểm tra riêng.

Một phương án chuyển động cuối có thể chỉ được chấp nhận một phần khi phần còn lại không vừa. Thiết kế đó khác với việc hủy cả bước rồi đặt tốc độ về 0, vốn có thể làm dòng xe giật cục. Tuy vậy, khoảng hở bị nén, phanh khẩn cấp, giới hạn bước cuối và chồng lấn thân xe vẫn được đếm riêng. Không gộp chúng thành một chỉ số “collision” duy nhất. [8]

Đổi làn xét mục tiêu tuyến, khả năng tăng tốc, hợp tác và quay về vị trí phù hợp theo các cơ chế Native. Làn ngược hướng không trở thành làn vượt tự do. Quỹ đạo chuyển cần nằm trong hành lang, có khoảng hở dự đoán, không xung đột với các sweep đang hoạt động và còn đủ đoạn làn đích. Những nhánh tương thích/phục hồi trong kho không cho phép mô tả toàn bộ hệ thống như một bản sao chính xác của một engine khác.

Đối với giao lộ, admission cần chỗ vào, chỗ ra và tính tương thích của chuyển động. Xe đang ra khỏi vùng điều khiển không nên bị một phép kiểm tra sweep phía sau bắt dừng lại trước đèn mà nó đã vượt theo đúng hướng. Kiểm tra tín hiệu vì vậy cần cả hình học thân xe và phía tiếp cận. Các fixture về signal compliance, lane change và junction phục vụ những trường hợp riêng đó. [8, 9]

## 3.6. Tín hiệu, nhóm và máy trạng thái an toàn
![Hình 3.6. Máy trạng thái đổi nhóm của controller hiện hành](signals.png)

| Stage trong mã | Ý nghĩa | Đặc điểm cần giữ |
| 0 | Green held | Minimum green áp dụng; có thể nhận yêu cầu hợp lệ |
| 1 | Yellow sau yêu cầu chuyển | Hết vàng mới vào all-red |
| 2 | All-red clearance | Tr tính từ thời điểm thực sự vào stage |
| 3 | Startup yellow guard | Hòa giải đèn đang có trước khi bắt đầu điều khiển |
| 4 | Tg countdown | Nhóm hiện tại vẫn xanh |
| 5 | Chờ chọn xanh sau clearance | Free order/unforced; observation mới, Hold bị cấm |

begin không tùy ý bật một nhóm xanh từ trạng thái tín hiệu đang có. Nó lưu lịch gốc, chuẩn bị các nhóm và bắt đầu guard cần thiết. Khi update thấy thời gian đi ngược hoặc geometry/định danh thay đổi trong lúc control hoạt động, đây là lỗi ngữ cảnh; tiếp tục với binding cũ sẽ không còn diễn giải đúng request. [12]

Trong ví dụ cấu hình notebook mới, xanh tối thiểu 5 s, Tg 5 s, vàng 3 s và Tr 8 s. Nếu một yêu cầu được chấp nhận sau min-green, phần giải phóng danh định là 16 s trước khi chọn/giải phóng nhóm kế tiếp. Con số này không phải thời gian mọi macro action trong dữ liệu bắt buộc phải có, vì còn điểm lấy mẫu, startup, forced và ranh giới quyết định. Chuyển tiếp phải dùng duration thực ghi, không thay bằng một hằng 16.

Maximum-red đặt giới hạn khởi động phục vụ theo quy tắc an toàn. Một nhóm đến hạn có thể còn đợi clearance trước khi xanh; do đó không diễn giải ngưỡng 120 s thành một cam kết “không xe nào chờ hơn 120 s”. Khi tắt maximum-red, minimum green và các timer vẫn hoạt động. Việc policy phải dùng ít hay nhiều forced relief là một câu hỏi đánh giá riêng.

## 3.7. Mặt nạ hành động, free/fixed và late selection
Trong trạng thái xanh bình thường, một yêu cầu tự nguyện tới nhóm g cần nhóm đỏ, có ít nhất một camera báo hàng chờ, nhóm xanh đã đủ minimum service và không có timer đang khóa. Fixed order thêm điều kiện g là nhóm được gán tiếp theo theo vòng số. Hold là phần tử cuối của vector G + 1 hành động. [4, 5, 12]

Ở select_green, tất cả nhóm vẫn đỏ nhưng clearance đã xong. Nhóm đích tạm thời có tr_remaining_s đúng 0 để đánh dấu ranh giới; countdown không hoạt động là -1. Tr đang chạy còn dương, kể cả kẹp nhỏ ở gần hết trong cách biểu diễn late contract. Việc đổi -1 thành 0 hàng loạt có thể làm mạng nhận nhầm một stage, dù số chiều vẫn đúng.

| Trạng thái minh họa | Nhóm được yêu cầu | Hold | Giải thích |
| Chưa đủ min-green | Không | Có | Chờ đủ phục vụ tối thiểu |
| Tg/vàng/Tr đang chạy | Không có lựa chọn hủy chuỗi | Có | Hành động bắt buộc, không đảo timer |
| Xanh trưởng thành, nhóm đỏ có queue | Các nhóm đỏ đủ điều kiện | Có | Free order cho chọn trong tập đó |
| Fixed order | Chỉ nhóm tiếp theo nếu hợp lệ | Có | Không nhảy qua nhóm khác theo điểm Q |
| select_green, còn queue | Các nhóm đỏ có queue theo contract | Không | Phải hoàn tất chọn xanh |
| select_green, hết queue | Một fallback xác định | Không | Không cho all-red vô hạn |

Mã C++, NumPy, Torch, worker và các bộ kiểm tra dữ liệu đều có vai trò ở ranh giới mask. Thay một nơi mà không cập nhật nơi khác có thể khiến một model export được nhưng không chạy cùng Native. Luồng mới dừng khi quan sát thực cho mask không khớp, thay vì tự nới tập hành động để tiếp tục. [3, 4]

## 3.8. Quan sát camera, đồng hồ và vector đặc trưng
![Hình 3.7. Thứ tự các khối đầu vào của camera model](features.png)

Vector traffic_queue_cameras_v4 bắt đầu bằng C queue_code theo signal_id tăng dần, tiếp theo C queue_age_s cùng thứ tự, cuối cùng mỗi nhóm năm giá trị: phase, phase_age_s, tr_remaining_s, tg_remaining_s và time_since_green_s. Nhóm không hoạt động có phase -1; đỏ/vàng/xanh tương ứng 0/1/2. [4, 5]

| Trường | Mốc bắt đầu/đặt lại | Điều không được suy nhầm |
| queue_age_s | Camera vừa đổi lớp, kể cả về None | Không chỉ là tuổi một hàng chờ có xe |
| phase_age_s | Nhóm vào pha thực hiện tại | Không luôn bằng tuổi đỏ |
| tg_remaining_s | Chỉ hoạt động trên xanh đang đếm ngược | Không là thời gian tới xanh của nhóm đỏ |
| tr_remaining_s | Countdown/marker theo nhóm đích | -1, 0 và dương có ngữ nghĩa khác nhau |
| time_since_green_s | Lần nhóm bắt đầu xanh gần nhất | Vẫn tăng khi nhóm đang xanh; không phải red age |
| last_green_at_s | Timestamp chẩn đoán vào xanh | Không phải một input thời gian tuyệt đối bổ sung |

![Hình 3.8. Ví dụ tuổi lớp độc lập giữa hai camera](camera_clocks.png)

Ví dụ trong hình là dữ liệu minh họa để giải thích clock, không phải log của một lần thử thực. Khi camera A đổi short→moderate, tuổi A trở về 0 dù cả hai lớp đều không rỗng. B giữ lớp riêng nên đồng hồ B không bị reset vì A đổi. Một lần đổi pha đèn cũng không tự reset queue age nếu lớp camera giữ nguyên. [4, 12]

Với ví dụ Map/4_Lanes có signal IDs 1–8, membership 0,1,0,1,2,3,2,3, các offset 0–7 là lớp, 8–15 là tuổi camera, 16–20 thuộc group 0, 21–25 group 1, 26–30 group 2 và 31–35 group 3. Tám camera không tạo tám hành động nhóm độc lập; đầu ra vẫn là bốn group scores và Hold.

## 3.9. Reward vật lý và chiết khấu theo thời gian
Reward V3 dùng âm của tổng trễ nhìn thấy, phần khẩn cấp maximum wait bình phương và chi phí chuyển tùy cấu hình. Các xe bị nhìn trùng trong camera cùng nhóm được khử trùng khi tích lũy camera delay. Phần maximum wait lấy current since-light wait của xe đang có mặt, có thể gồm các xe ngoài ROI của một camera cụ thể. [5, 12]

:::formula
cost = ΔD_visible + ΔP_max + switch_penalty × Δswitches
reward_raw = −cost
P_max ≈ ∫ (W_max(t) / s_wait)² dt

Ở Native hiện tại, adaptiveWaitScaleSeconds = 6. Với hai mức chờ W0 và W1 ở đầu/cuối khoảng dt, mã cộng dt × (W0² + W0×W1 + W1²) / (3×6²). Công thức tích phân đoạn nội suy làm chi phí tăng theo thời gian đã mô phỏng; nó không hoàn lại phần quá khứ khi xe vượt vạch hoặc rời tập hiện tại. Phạt mean wait có thành phần bằng 0 trong V3, và switch penalty mặc định ở luồng mới bằng 0.

Ví dụ minh họa một giây có 3 xe dừng nhìn thấy tạo 3 stopped-vehicle seconds. Nếu maximum wait không đổi ở 12 s và s_wait = 6 s, phần khẩn cấp danh định là 4 trong một giây. Tổng cost của ví dụ đơn giản là 7 khi không có switch cost. Đây là phép tính để giải thích trọng số, không phải cách mô phỏng một chuyển tiếp có W(t) thực sự luôn cố định.

Vết reward ghi các đoạn [offset_s, duration_s, positive_cost]. Với gamma theo giây và chi phí coi là rate trung bình trong mỗi đoạn, đóng góp được tính bằng tích phân của gamma mũ thời gian. Khi gamma = 1 hoặc đoạn có thời lượng 0, tỷ số tích phân có giới hạn bằng 1. Hàm discounted_cost kiểm tra các giá trị hữu hạn, không âm, không hở/chồng thời gian và tổng cost khớp raw reward. [11]

:::formula
R_segment = −gamma^offset × cost × expm1(log(gamma) × dt) / (log(gamma) × dt)

Luồng mới dùng gamma_per_second = 0,997 và divisor reward_scale = 100 theo mặc định. Divisor là điều kiện hóa số học, khác với s_wait quyết định độ nặng tương đối của maximum wait. Mã xuất hiện hành lấy reward profile từ metadata đã kiểm tra, không chép cứng một hệ số khác vào Python. Dữ liệu lịch sử dùng 10 s cần giữ đúng hồ sơ đó; cùng tên V3 không cho phép trộn hai tỷ lệ. [4, 11]

## 3.10. Mạng camera/nhóm và tính đối xứng
![Hình 3.9. Mã hóa camera, attention nhóm và đầu dueling có mask](network.png)

Camera encoder nhận one-hot bốn lớp và tuổi lớp đã biến đổi log, dùng các lớp chia sẻ tham số cho mọi camera. Camera trong mỗi group được tổng hợp theo kiểu Deep Sets. Group token bổ sung mã pha, tuổi pha, giá trị timer và cờ timer hoạt động, lịch sử xanh, số camera và tỷ lệ camera không rỗng. Việc giữ cờ timer hoạt động bảo vệ phân biệt dấu sau biến đổi số. [11]

Attention dùng biểu diễn các nhóm để tạo context cạnh tranh. Các đầu state value, group advantage và Hold advantage hình thành giá trị Q; phần lợi thế được lấy tâm trên hành động hợp lệ rồi mask đầu ra. Nhóm inactive được loại khỏi các phần tổng hợp tương ứng. Mặc định width của group representation là 128, trong khi camera encoder dùng biểu diễn 32 chiều theo mã hiện hành.

| Khối | Dữ liệu quan tâm | Ý nghĩa thiết kế |
| Camera encoder | Class và class age | Tránh một mạng riêng cho từng camera |
| Pool theo membership | Tập camera của từng nhóm | Bảo toàn ánh xạ thay vì giả định camera liền nhau |
| Group encoder | Camera summary và controller state | Phối hợp queue với khả năng hành động |
| Attention | Context các nhóm đang hoạt động | Phản ánh cạnh tranh giữa các hướng |
| Dueling/mask | State value và ưu thế lựa chọn | Chỉ cho chọn các hành động hợp lệ |

Không có learned embedding tùy ý gắn group ID vào một ý nghĩa cố định. Với free order, hoán vị nhất quán nhóm/camera và bindings làm group scores hoán vị tương ứng, còn Hold giữ nguyên; đây là tính chất đã được kiểm tra số học. Nó không tạo ra tính tương đương hình học giữa mọi giao lộ. Chuyển từ một góc rẽ hẹp sang một giao lộ rộng vẫn thay đổi môi trường mà cùng lớp queue không mô tả hết. [4]

## 3.11. Decision returns, replay và cập nhật DDQN
Phiên bản v2 giữ hậu quả thật của can thiệp maximum-red dưới hành động gốc đã được yêu cầu. Các đoạn chỉ có hành động bắt buộc được gộp về quyết định có thể điều khiển trước đó, cùng toàn bộ chi phí và thời lượng. Startup không có quyết định tự nguyện được đo nhưng không bịa một nhãn Hold học cho phần đó. [4, 11]

![Hình 3.10. Gộp thời gian và tích lũy return qua các quyết định](decision_returns.png)

DecisionReturns tiếp tục tích lũy các chuyển tiếp quan sát được tới chân trời mặc định 60 s, tối đa 64 quyết định hoặc ranh giới episode. Nó giữ trọn khoảng cuối thay vì cắt một chuỗi an toàn ở giữa. Các cửa sổ có thể chồng nhau; vì vậy replay_audit đếm return chứa can thiệp không phải số lần physical switch. Khi episode hết, những đuôi ngắn còn lại được flush.

Replay có sáu tầng sparse/busy × hold/switch/select. Sparse theo camera classes được xác định từ số camera không rỗng và mức lớp, không dùng số xe privileged. Các tầng hiện có nhận tỷ trọng ngang nhau; bên trong mỗi tầng dùng priorities và importance correction. Điều này bảo vệ các ví dụ phục vụ ít gặp khỏi bị hàng loạt trạng thái đông xe nuốt hầu hết cập nhật. [11]

:::formula
a_next = argmax Q_online(s_next, a), với a thuộc mask_next
target = R_discounted / reward_scale
       + gamma^duration × (1 − terminated) × Q_target(s_next, a_next)

Cập nhật dùng Huber loss, gradient clipping và soft target update. True terminated tắt phần tiếp diễn; truncated vì time limit vẫn bootstrap. Không có return qua reset. Một return nhiều bước mô tả hậu quả thật của chính sách hành vi sau quyết định gốc, không phải dự báo phản thực “nếu đã chuyển thay vì Hold”. CQL là warm start nhỏ, còn live DDQN không giữ phạt CQL. [4]

Mỗi episode thứ năm có thể chạy greedy trên seed học mới; xen kẽ dùng cap nhỏ nhất để quan sát lặp Hold trong giao thông thưa. Đây vẫn là dữ liệu training, khác với seed validation/test bị dành riêng. Một tỷ lệ Hold thấp tự nó không là mục tiêu thành công: đổi quá thường xuyên cũng tạo nhiều clearance cost.

## 3.12. Pipeline học, nhập dữ liệu và checkpoint
Preflight kiểm tra tài sản, contract và đường dẫn runner. scripts/native_runner.py đọc CMakeCache để phân biệt build đơn cấu hình với Visual Studio/Ninja Multi-Config. Build nhiều cấu hình dùng build/Release/traffic_training.exe; sự tồn tại của một executable cũ ở root không cho phép chọn nó thay thế. Binary thật được in và đưa vào fingerprint. [4, 11, 17]

Demonstrations mặc định dùng 12 episode, heuristic queue/green-age kết hợp 20% khám phá hợp lệ. Reset rút seed mới, cap và speed factor; xác suất 0,25 tập trung vào cap 1–5 trong giới hạn. Những giá trị mặc định tạo độ phủ ban đầu, không phải số đo lưu lượng Việt Nam hoặc bảo đảm đủ dữ liệu cho mọi giao lộ.

![Hình 3.11. Các tài sản khác nhau của học, khôi phục và triển khai](checkpoint_assets.png)

Import dữ liệu là một giao dịch ở mức trạng thái bộ học. Bản sao container replay/priorities/strata và used seeds chỉ được cam kết khi toàn lô đạt. Thời gian, action type, decision kinds, mask và mọi reward trace đều được kiểm tra. Một số bước không tạo nhãn học vẫn ảnh hưởng chi phí của những bước khác, nên chúng không được bỏ khỏi xác minh. [11]

Checkpoint v2 chứa state online/target, optimizer, replay, priorities, RNG học/traffic, counters, history, seed đã dùng và best model. Đổi đường dẫn hoặc thiết bị trong phạm vi hỗ trợ khác với đổi calibration hay timer. Trạng thái vật lý đang dở không được tái hiện khi resume; rollout mới reset môi trường, tránh lặp một action không chắc đã diễn ra.

Một checkpoint v1 từng lọc mất hậu quả forced không thể được coi là v2 chỉ bằng thay trường VERSION. Có thể dùng lại raw recording hiện hành theo manifest khi hợp đồng phù hợp và dựng lại return, nhưng đó là một quá trình học mới. Các notebook cũ vẫn có nhánh riêng và phải đồng bộ các helper nhúng khi bảo trì chúng. [3, 4]

## 3.13. Tổ chức dataset, metadata và kiểu lưu trữ
Phiên ghi giữ metadata và các tệp chẩn đoán riêng, còn transitions.jsonl ở gốc là chỉ mục gộp. session_id liên kết dòng gộp với calibration và môi trường của phiên. Khóa ghi của TrainingDataset giảm nguy cơ nhiều recorder đồng thời làm hỏng cùng thư mục; công bố nguyên tử bảo vệ chỉ mục đã hoàn tất trước đó. [5, 14]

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
    wait_episodes.csv
    spawn_rates.csv
    spawn_attempts.csv
    environment.json
    vehicle_profiles.csv
    map.png
    network.nodes
    network.nodes.signals

Không phải mọi đường thu thập đều có cùng tập CSV mở rộng hoặc cùng trường chẩn đoán. Phụ lục B phân biệt dữ liệu cốt lõi của contract với tài sản bổ sung. Khi viết importer, cần đọc mã ghi của đúng điểm vào và giữ snapshot kịch bản, không đoán một thiếu metadata bằng giá trị mặc định từ UI khác.

| Thế hệ schema | Observation chính | Điểm khác biệt |
| 2/3 | traffic_v2 và biến thể nhóm | Luồng lịch sử 14 feature/nhóm |
| 4 | Practical liên tục đời trước | Luồng dữ liệu/đầu ra tương thích riêng |
| 5 | traffic_queue_class_v1 | Lớp queue và controller theo nhóm |
| 6 | traffic_queue_cameras_v1 | C + 4G, từng camera riêng |
| 7 | traffic_queue_cameras_v2 | 2C + 4G, thêm tuổi lớp |
| 8 | Camera v3 hoặc group v2 | Thêm lịch sử xanh; controller committed |
| 9 | Camera v4 hoặc group v3 | Chọn xanh muộn; có thể cùng width với schema 8 |

Tên hàm loader lịch sử có thể chứa schema5 nhưng hỗ trợ nhiều classifier schema. Tên hàm không thay thế ma trận hợp đồng. Luồng fresh v2 chỉ nhận bộ contract hiện hành đã nêu; luồng tương thích của ứng dụng có thể nhận trọng số cũ theo ý nghĩa ban đầu. Cần giữ khác biệt này khi hướng dẫn người dùng chọn notebook hoặc model family. [3, 5]

## 3.14. Lưu cấu hình và suy luận triển khai
.traffic là bundle nhị phân có magic/phiên bản, bảng entry và checksum, không phải một ZIP tùy ý có thể trích xuất theo đường dẫn người dùng cung cấp. Tên entry được giới hạn và bộ đọc kiểm tra kích thước trước khi đọc. Cơ chế lưu viết tệp tạm rồi thay thế; bộ nạp chuẩn bị/kiểm tra trước khi áp dụng thiết lập mới. [7, 16]

![Hình 3.12. Nội dung và ranh giới của gói cấu hình](configuration_bundle.png)

Include policy weights có thể mang trọng số và companions phù hợp; nó không mang interpreter hay package. Cấu hình đã lưu giữ camera/timer overrides của lượt thiết kế theo quy tắc khôi phục. Việc mở lại model từ tài sản nhúng không được làm cho người dùng hiểu rằng calibration luôn bị ép theo model; giá trị thực sau nạp cần được kiểm tra theo lựa chọn/override.

Worker suy luận giữ model nạp trong một tiến trình lâu dài. PolicyRuntime có pending future để không chặn các phần giao diện không cần chờ; ranh giới tiến thời gian vẫn phải đợi action. Chỉ số connected PID, completed inferences và round-trip ms giúp phân biệt một kết nối tồn tại với một request đang hoạt động. [10]

Export theo model mới kiểm tra membership thật, tạo probe ở nhiều stage và so TorchScript/ONNX với Python. Metadata mang hồ sơ reward thực. Một bộ trọng số đứng riêng vẫn cần contract; một bundle cấu hình đứng riêng vẫn cần môi trường phần mềm. Phân biệt này làm quy trình chia sẻ có thể kiểm tra được thay vì chỉ chuyển một tệp .pt qua máy khác.

## 3.15. Thiết kế đánh giá và đọc kết quả
![Hình 3.13. Phân tách seed học, validation và final test](evaluation_sets.png)

Trainer dùng các trường hợp validation mặc định (10001, cap 1), (10002, cap 20), (730824140, cap 70), mỗi lượt 600 s. Final test giữ riêng (20001, cap 1), (20002, cap 70), (20003, cap 130). Các seed này không được dùng trong demonstration/import/replay. Thay bộ validation giữa chừng làm thay tiêu chí lựa chọn và bị kiểm tra như thay hợp đồng. [4]

Mỗi case validation lấy tỷ lệ (policy_cost_per_s + 0,01)/(cyclic_cost_per_s + 0,01). Trung bình các tỷ lệ đồng trọng số chọn model; trường hợp thưa không bị chi phí lớn của case đông xe lấn át hoàn toàn. Đường cyclic reference bằng 1. Phần cộng 0,01 giữ ổn định khi cost gần 0; cost vật lý gốc và các số đo chờ vẫn được báo riêng.

Ví dụ minh họa, ba tỷ lệ là 0,8; 1,1; 0,9 thì score trung bình khoảng 0,933. Điều đó không có nghĩa mọi case đều cải thiện: case thứ hai kém baseline. Bảng theo seed và max wait cần được giữ để đọc điểm yếu đó. Nếu baseline cost bằng 0 trong cách tính cải thiện cuối, tỷ lệ cải thiện không nên được bịa thành một phần trăm hữu hạn. [11]

| Đối chứng | Cách chọn phục vụ | Khi dùng |
| Fixed-time UI | Lịch thiết kế và xoay nhóm cố định | Testing fixed time/RL theo cùng kịch bản UI |
| Cyclic trainer | Nhóm tiếp theo đủ điều kiện sau thời gian phục vụ | Chuẩn đối chiếu của validation/final test mới |
| Actuated heuristic | Ưu tiên dựa queue và green age | Baseline hoặc demonstrations theo cấu hình |

Các đường cong training thay đổi epsilon, seed, cap và nhu cầu không có cùng phân bố với greedy validation. Loss giảm chỉ cho thấy bài toán hồi quy theo dữ liệu đang cập nhật; nó không đảm bảo giảm chờ vật lý. Khi phân tích fairness cần thêm số nhóm có queue nhưng chưa từng phục vụ, forced relief và chờ cực đại. [4]

## 3.16. Phân tích bằng chứng hiệu năng đã lưu
PERFORMANCE.md ghi phép đo Native Windows Release với GCC 16.1.0 ngày 02/12/2026. Mỗi dòng là median thời gian thực qua các seed 7, 42, 123 của workload được mô tả trong nguồn. Chín cặp trước/sau có state_digest từng bước khớp. Những số liệu này được trích dẫn như bằng chứng lịch sử, không phải benchmark vừa chạy trong nhiệm vụ báo cáo. [8]

| Workload | Bước vật lý | Trước | Sau | Tăng tốc |
| Hàng thẳng | 500 | 1,115 s | 0,626 s | 1,78 lần |
| Đường lấy mẫu dày | 500 | 11,644 s | 3,303 s | 3,53 lần |
| Giao lộ tắc thử nghiệm | 3.000 | 16,489 s | 11,560 s | 1,43 lần |

Digest ghi trạng thái từng bước, gồm pose, tốc độ, stopped time, tiến độ và counters. Chỉ so final fleet size không đủ phát hiện đường đi hoặc thời điểm phanh đã thay đổi giữa lượt. Digest cũng chỉ có ý nghĩa trong điều kiện compiler, cấu hình, workload, seed và số bước tương ứng. Nó không phải một cam kết cùng bit cho mọi máy hoặc mọi build.

Nguồn car-following-validation/results.md lưu sáu cặp synthetic free/guided theo seed 7, 42, 123. Tổng completed của các cặp được báo 229→320, weighted mean stopped time 27,16→7,54 s; các lượt ghi không có physical collision hoặc deletion trong phạm vi này. Hai controller nhận cùng 360 offered requests nhưng admitted khác nhau. Không được coi bảng đó là so sánh với một engine SUMO đang chạy hoặc là kết quả RL. [18]

Kết quả tổng cũng không biểu thị mọi chỉ tiêu đều tốt hơn. Nguồn nêu early throughput có thể thấp hơn ở một số guided case, maximum individual wait có thể nhỉnh hơn ở một số free case. Khi viết kết luận, cần giữ các hạn chế đó thay vì chỉ nêu một phần trăm tăng tổng số đến đích.

## 3.17. Kiểm tra Native và ma trận kiểm chứng
Tám kiểm tra C++ Native đã được chạy trong nhiệm vụ mở rộng, cấu hình Release, tuần tự và không khởi chạy SUMO. CTest báo 8/8 đạt, 0 thất bại; tổng thời gian thực ghi là 0,66 s. Đây là kiểm tra hành vi trong các fixture, không là phép đo chất lượng policy học dài. Nhật ký được giữ cùng bộ tạo báo cáo. [12]

| Tên CTest | Phạm vi trọng tâm | Kết quả đợt này |
| tg_training | Tg, vàng, Tr và cam kết chuỗi pha | Đạt |
| max_red_training | Can thiệp maximum-red và tùy chọn tắt | Đạt |
| group_order | Free/fixed và yêu cầu nhóm tiếp theo | Đạt |
| camera_observations | Thứ tự, layout và biểu diễn camera | Đạt |
| camera_timing | Đổi lớp, None và đồng hồ độc lập | Đạt |
| late_selection | Marker, mask và chọn xanh sau Tr | Đạt |
| configuration_bundle | Round-trip, tệp hợp lệ và lỗi toàn vẹn | Đạt |
| training_data | Feature, reward và dữ liệu ghi trong fixture | Đạt |

Các bộ Python như native_training_20261210, live_validation và late_decision_training có trong CMake để kiểm tra hợp đồng học/export. Chúng không được tính vào tám kiểm tra vừa chạy. Khi sửa implementation training/import/export, AGENTS yêu cầu bộ nhãn native-training, đúng interpreter và xác nhận bài kiểm tra trainer đã được đăng ký; việc -N liệt kê không đồng nghĩa đã thực thi. [2, 4]

| Rủi ro cần kiểm chứng | Cách thiết kế ca | Dấu hiệu sai |
| Mất dấu timer | So inactive -1, completed 0 và Tr dương | Mask nhận sai select_green |
| Camera age sai | short→moderate→None, camera khác giữ nguyên | Clock không reset hoặc reset đồng loạt |
| Nhập lô dở | Phiên đầu đúng, phiên cuối sai | Replay/used seeds bị đổi sau từ chối |
| Export gán sai nhóm | Hoán vị metadata nhưng giữ membership | Số chiều đúng mà binding sai vẫn qua |
| Runner cũ | Có root exe cũ nhưng thiếu Release output | Tự chọn root để tiếp tục |
| Reward khác scale | Cùng V3, scale 6 và 10 | Replay được trộn dù mục tiêu khác |
| Timeout STEP | Phản hồi không tới sau khi có thể đã tiến | Caller gửi lại và nhân đôi bước |

Ma trận đầy đủ hơn tại Phụ lục E nối các rủi ro với tệp kiểm tra và yêu cầu. Một test qua chỉ xác nhận các assertion của fixture tương ứng. Các điều kiện geometry tùy ý, stress dài, mọi mô hình cũ và thiết bị thực vẫn cần chương trình kiểm định riêng.

## 3.18. Hạn chế hiện tại và hướng hoàn thiện kỹ thuật
Quan sát camera theo lớp làm giảm độ chi tiết. Hai hàng chờ khác chiều dài trong cùng lớp có thể giống input, và một xe đang tới chưa dừng có thể chưa làm queue_code khác 0. Camera range/cutoffs phải được hiệu chuẩn theo kịch bản; độ rộng/tầm nhìn không thể khôi phục chỉ từ tensor trọng số. [3, 4]

Maximum-red có thể cứu nhóm ít được phục vụ nhưng cũng che một policy thiên Hold. Ngưỡng quá nhỏ so với số nhóm và tổng timer có thể khiến can thiệp chiếm phần lớn mẫu. Bật/tắt guard là thay đổi thí nghiệm có ý nghĩa; không tắt chỉ để đồ thị forced trông tốt hơn mà vẫn dùng cùng kết luận.

Cleanup và các cơ chế completion đặc biệt có thể làm mạng trông thông thoáng. Cần giữ số lần loại bỏ, completed_on_green, manually_completed và destination_completed riêng. Một chính sách được đánh giá trên setup cleanup khác setup huấn luyện không tự nhiên có cùng contract môi trường. Thông lượng tăng mà không đọc các bộ đếm này có thể là một diễn giải sai.

Công việc tiếp theo nên tập trung vào độ phủ Native, giữ hợp đồng C++–Python–notebook và kiểm tra các ranh giới hiếm gặp. Một chương trình đánh giá tốt cần seed giữ riêng, kịch bản bất đối xứng và đọc các thất bại thay vì chỉ tối ưu một score tổng. Tích hợp camera thật hoặc tủ đèn là hướng nghiên cứu khác, đòi hỏi đồng bộ thời gian, hiệu chuẩn và an toàn hiện trường ngoài phạm vi kho hiện tại.

# KẾT LUẬN VÀ HƯỚNG PHÁT TRIỂN
## 1. Các kết quả đã đạt được
Traffic Lab đã hiện thực hóa một chuỗi công việc liên tục từ thiết kế mạng đường đến chạy Native, điều khiển nhóm tín hiệu, thu thập dữ liệu, học chính sách, xuất/nạp mô hình và so sánh kết quả. Điểm quan trọng của thiết kế là bộ điều khiển cứng giữ các ràng buộc pha, trong khi mạng chỉ chọn hành động trong ngữ cảnh được phép. Những bước Tg, vàng và Tr vừa là ràng buộc an toàn vừa là thời gian vật lý thực được tính chi phí. [1, 3]

Schema 9 làm rõ tuổi lớp camera, lịch sử xanh và ranh giới chọn nhóm sau clearance. Trainer v2 dùng return theo thời gian, giữ hậu quả can thiệp dưới hành động gốc và phân tầng replay để bảo vệ độ phủ những tình huống ít gặp. Các guard hiện hành kiểm tra giao dịch nhập, thời gian, action type, membership, reward profile và runner, giúp một mô hình có đúng số chiều còn phải có đúng ý nghĩa. [4, 11]

Việc lưu .traffic, metadata phiên, dữ liệu thô, CSV và checkpoint đầy đủ giúp người khác lần lại một thí nghiệm. Bản báo cáo mở rộng mô tả 16 ca sử dụng, kiến trúc và dữ liệu, các quy tắc xử lý, tiêu chí kiểm chứng cùng quy trình cài đặt/vận hành. Tám kiểm tra C++ Native vừa chạy đạt, trong phạm vi fixture được nêu ở mục 3.17.

## 2. Những điểm còn hạn chế
Mô phỏng chưa phải hệ thống điều khiển giao thông hiện trường. Lớp camera được tổng hợp từ trạng thái xe, chưa từ video thật; các groups do người thiết kế khai báo, chưa là kết luận tự động về mọi xung đột vật lý. Các phép kiểm tra hữu hạn không chứng minh không có tắc nghẽn hoặc va chạm trong mọi geometry và nhu cầu. [3, 8]

Chưa có một lượt huấn luyện đầy đủ mới để báo một phần trăm cải thiện RL trong nhiệm vụ lập tài liệu này. Số liệu hiệu năng và bám xe lưu trong kho có phạm vi riêng, không được dùng thay kết quả validation của model mới. Những mô hình cũ vẫn cần giữ contract cũ; thay nhãn schema hoặc đọc một tệp .pt bằng Auto không tự cải thiện hành vi đã học.

## 3. Định hướng phát triển được đề xuất
Ưu tiên tiếp tục là hoàn thiện độ phủ kiểm tra Native ở ranh giới contract và các trường hợp giao thông bất đối xứng. Cần duy trì equivalence của mask giữa C++, NumPy, Torch và worker; giữ reward scales thực qua loader/export; kiểm tra clock camera và không rò seed đánh giá vào replay. Khi tối ưu engine, giữ cả timer và quỹ đạo trong phép đối chiếu đã kiểm soát. [2, 3]

Về nghiên cứu chính sách, nên theo dõi đồng thời cost, max wait, throughput, forced relief, nhóm chưa phục vụ và removals. Các thí nghiệm thay camera, order hoặc cleanup cần có bộ dữ liệu/mô hình và đối chứng phù hợp. Một bản chạy kém baseline là dữ liệu cần phân tích, không phải một dòng nên bỏ để làm đẹp báo cáo.

Tích hợp camera và thiết bị thực cần một dự án kiểm định riêng. Báo cáo này chỉ kết luận trong phạm vi mô phỏng.

# TÀI LIỆU THAM KHẢO
Các nguồn [1]–[18] là tài liệu và mã nội bộ trong Traffic_Simulation, khảo sát ngày 19/12/2026. Đường dẫn tính từ root; manifest của bản mở rộng lưu hash các nguồn đọc để phân biệt với những chỉnh sửa đến sau. Ưu tiên mã hiện hành khi tài liệu lịch sử nêu mặc định hoặc tên executable khác.

[1] README.md. Tổng quan Traffic Lab, build Windows, chức năng và điều hướng giao diện hiện tại.

[2] AGENTS.md. Định hướng Native và các guardrails về training/import/export, camera clock, reward profile và runner.

[3] docs/AI_SYSTEM_HANDOFF.md. Kiến trúc, dữ liệu, controller, tương thích và các giới hạn khảo sát.

[4] docs/NATIVE_TRAINING_12102026.md. Notebook mới, native-20261210-v2, demonstrations, returns, replay, validation, checkpoint và các bảo vệ hợp đồng.

[5] docs/TRAINING_DATA.md; include/traffic/TrainingData.hpp; src/TrainingData.cpp. Camera, đồng hồ, reward, schema và bộ ghi.

[6] docs/SIMULATION_TESTING.md; include/traffic/SimulationTesting.hpp; src/SimulationTesting.cpp. Nhu cầu theo cặp, kế hoạch lượt và điều kiện dừng.

[7] docs/SIMULATION_CONFIGURATION.md; src/ConfigurationView.cpp. Lưu/mở .traffic, nội dung nhúng và quy tắc khôi phục.

[8] docs/CAR_FOLLOWING.md; docs/PERFORMANCE.md; src/Simulation.cpp. Mô hình chuyển động, giới hạn kiểm định và hiệu năng Native lịch sử.

[9] docs/LANE_CONNECTIONS.md; docs/NATIVE_LANES.md. Định danh làn, kết nối ngữ nghĩa, editor và tín hiệu theo hướng; phiên bản định dạng đối chiếu mã.

[10] docs/POLICY_INFERENCE_TIMING.md; include/traffic/PolicyRuntime.hpp; src/PolicyRuntime.cpp. Worker, ngữ cảnh quyết định và thời gian chờ suy luận.

[11] scripts/native_training_20261210.py; scripts/camera_observations.py; scripts/classification_notebook.py; scripts/export_notebook_weights.py. Mạng, return, replay, import, reward contract và export.

[12] CmakeLists.txt; tests/TgTrainingTests.cpp; MaxRedTrainingTests.cpp; GroupOrderTests.cpp; CameraObservationTests.cpp; CameraTimingTests.cpp; LateSelectionTests.cpp; TrainingDataTests.cpp; ConfigurationBundleTests.cpp; NativeTraining20261210Tests.py. Tổ chức và nội dung kiểm tra.

[13] include/traffic/NodeGraph.hpp; include/traffic/Simulation.hpp; src/NodeGraph.cpp; LaneConnections.cpp; RoadBuilder.cpp; TrafficFlow.cpp; Lanes.cpp. Mạng đường, làn, tín hiệu và định dạng.

[14] include/traffic/TrainingDataset.hpp; TrainingEpisodes.hpp; src/TrainingDataset.cpp; TrainingEpisodes.cpp. Khóa ghi, công bố dữ liệu và reset episode.

[15] include/traffic/SimulationResults.hpp; src/SimulationResults.cpp; src/TestingView.cpp. Snapshot, định nghĩa chỉ số và xuất CSV.

[16] include/traffic/ConfigurationBundle.hpp; src/ConfigurationBundle.cpp. Cấu trúc bundle, giới hạn, đọc/ghi và tài sản trích xuất.

[17] scripts/native_runner.py; scripts/traffic_rl_env.py; src/TrainingRunner.cpp. Chọn binary, lệnh tương tác và môi trường Native.

[18] src/CarFollowing.cpp; docs/car-following-validation/results.md và các log liên quan. Bất đẳng thức dừng, snapshot và bằng chứng so sánh Native đã lưu.

Nguồn hình thức trình bày: Bao_cao_KMA.docx và Bao_cao_KMA.pdf do người dùng cung cấp. Bìa KMA được giữ theo yêu cầu, tên đề tài đã đổi sang mô phỏng giao thông. Những chức năng, dữ liệu siêu thị và công nghệ Java của tài liệu mẫu không được dùng như bằng chứng về Traffic Lab.
