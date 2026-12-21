## 2.2. UC01 — Mở dự án và bản đồ có tỷ lệ
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thiết kế hoặc người vận hành |
| Mục tiêu | Chuẩn bị một không gian thiết kế có đơn vị vật lý đúng |
| Tiền điều kiện | Ứng dụng mở; có PNG/mạng thành phần hoặc gói .traffic |
| Kích hoạt | Tạo thiết lập mới, chọn tệp hoặc mở cấu hình đã lưu |
| Đầu vào | Tệp bản đồ, tỷ lệ mét/pixel, mạng và tín hiệu đi kèm |
| Hậu điều kiện | Bản đồ và mạng hợp lệ được mở; một lượt mới sẵn sàng ở trạng thái tạm dừng |

### Luồng thành công
1. Người dùng xác định sẽ mở một gói .traffic hay các tệp thành phần. Với bộ thành phần, kiểm tra tên PNG, .nodes và .signals để tránh ghép những bản khác nhau.
2. Ứng dụng đọc nội dung, kiểm tra định dạng và những giới hạn hợp lệ trước khi áp dụng.
3. Với bản đồ, người dùng kiểm tra meters_per_pixel. Một khoảng dài 100 pixel ở tỷ lệ 0,5 m/pixel phải tương ứng 50 m, không phải 100 m.
4. Hệ thống chuẩn bị mạng và tín hiệu theo ngữ nghĩa lưu trong tệp. Các node sinh/đích, camera và nhóm cần được kiểm tra lại trước khi chạy.
5. Người dùng quan sát tổng thể bằng Fit map view, phóng to các làn và vùng giao để phát hiện ghép sai tỷ lệ hoặc hướng.
6. Thiết lập được lưu dưới tên kịch bản riêng nếu sẽ chỉnh sửa, tránh ghi đè bản dùng làm đối chứng khi chưa chủ định.

### Luồng thay thế và lỗi
| Điều kiện | Hành vi và việc cần làm |
| Tệp .traffic bị cắt hoặc hỏng | Từ chối nạp; thiết lập đang mở không được thay bằng dữ liệu dở |
| Đường dẫn nguồn cũ không còn | Gói có tài sản nhúng vẫn dùng được; interpreter và output cần chỉnh theo máy nhận |
| Tỷ lệ PNG không phù hợp | Dừng thiết lập và sửa đơn vị trước khi đánh giá hình học hoặc camera |
| Đang ghi hoặc Testing | Kết thúc quy trình đang hoạt động trước khi nạp một thiết lập khác |

### Ràng buộc dữ liệu và kiểm chứng
Mở .traffic không khôi phục vị trí từng xe hoặc một action đang dở. Nó tạo lượt mới tại thời gian 0 với seed lưu và chuẩn bị điều khiển trong trạng thái tạm dừng. Dùng cùng gói để tái tạo thiết lập không có nghĩa là phát lại một snapshot vật lý đã chụp giữa lượt. [7]

Kiểm chứng gồm mở một gói hợp lệ từ vị trí mới, so sánh tỷ lệ và mạng, rồi thử một bản sao bị hỏng để xác nhận từ chối trước khi thay thế. Không đánh giá thành công chỉ bằng việc tên tệp xuất hiện trên giao diện; cần đối chiếu các thành phần đã thực sự nạp. Mã liên quan: ConfigurationBundle, ConfigurationView, PngMap và NodeGraph. [7, 13]

## 2.3. UC02 — Thiết kế node, đường và làn
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thiết kế kịch bản |
| Mục tiêu | Biểu diễn hình học và hướng chuyển động của mạng |
| Tiền điều kiện | Bản đồ và tỷ lệ đã đúng; chưa có lượt thử cần giữ nguyên |
| Đầu vào | Điểm hình học, số làn theo chiều, bề rộng, tốc độ và các thuộc tính node |
| Đầu ra | NodeGraph có thể biên dịch thành các DirectedLane |
| Hậu điều kiện | Hình học được áp dụng; giao thông được dừng/đặt lại khi thay đổi cần thiết |

### Luồng thành công
1. Tạo các node có vai trò rõ: điểm sinh, đích, điểm điều khiển hoặc vùng giao. Không coi mọi điểm đổi hình dạng đường là một nút rẽ cần giảm tốc.
2. Chọn vẽ từng làn khi các đường đi có hình học riêng, hoặc sketch road khi cần một trục chung với nhiều làn kề nhau.
3. Đặt chiều đường và số làn thuận/ngược riêng biệt. Làn 1 được hiểu theo phía trái khi nhìn cùng chiều đi trên giao diện; mã lưu chỉ số từ 0.
4. Thiết lập bề rộng tại các điểm hình dạng. Với đường hẹp dần, kiểm tra các dải hành lang nội suy không cắt vùng cấm hoặc vạch chia.
5. Đặt tốc độ đường và đánh dấu turn ở nơi cần điều khiển giảm tốc rẽ; điều chỉnh bán kính ảnh hưởng theo kịch bản.
6. Áp dụng thay đổi, kiểm tra preview và biên dịch làn. Chuyển tiếp sang UC03 để xác định kết nối và đích.

### Luồng thay thế và lỗi
Đường có hình dạng trùng lặp, quá hẹp hoặc đi qua mặt nạ không lái được có thể thất bại ở bước biên dịch/kiểm tra hình học. Cần sửa bản thiết kế, không dùng một quyền kết nối logic để cho phép xuyên qua vật cản. Nếu sửa đường khi còn xe, việc đặt lại mô phỏng bảo vệ ý nghĩa hình học thay vì cố giữ các thân xe trong một hành lang đã thay đổi. [8, 9, 13]

### Quy tắc và tiêu chí hoàn tất
RoadConnection giữ shape, shapeWidths và các tập chiều rộng làn theo hướng; chúng không phải một bề rộng duy nhất chung cho mọi điểm. Một node có thể có openRadius hoặc internalRadius cho các dạng giao khác nhau. Các trường này cần được đọc theo kiểu mô phỏng đang sử dụng, không suy ra từ một vòng tròn vẽ trang trí trên PNG.

Một mạng đạt bước này khi nhìn rõ hướng, số làn và bề rộng vật lý đúng với mục tiêu thiết kế. Chưa có lối ra và đích thì chưa đủ điều kiện chạy. Các ca về variable lanes, turn controls và road sections trong tests là nguồn kiểm tra chuyên đề cho những thao tác này. [13]

## 2.4. UC03 — Gán kết nối làn, đích và ưu tiên
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thiết kế kịch bản |
| Mục tiêu | Xác định mỗi làn có thể đi tiếp vào làn nào và kết thúc ở đâu |
| Tiền điều kiện | Các đường, chiều và chỉ số làn đã tồn tại |
| Kích hoạt | Lane exits và Edit lane connections on map |
| Đầu ra | LaneTurnRule/LaneExit và các cờ đích hợp lệ |
| Hậu điều kiện | Không còn làn tiếp tục thiếu lối ra; các điểm sinh có hành trình khả thi |

### Luồng thành công
1. Chọn node cuối của đường nguồn, vào công cụ nối làn và chọn đúng chiều tiếp cận.
2. Chọn một làn nguồn. Giao diện tập trung tô sáng làn này và những kết nối của nó để giảm nhầm lẫn giữa nhiều luồng.
3. Chọn các làn đích được phép trên một hoặc nhiều đường ra. Hướng của đường hai chiều là một phần của địa chỉ đích.
4. Khi cần, đặt priority cho từng chuyển động; số nhỏ hơn có mức ưu tiên cao hơn theo quy tắc hiện hành.
5. Apply lane exits hoặc bỏ các chỉnh sửa chưa áp dụng. Không rời một làn đang sửa rồi coi các nét preview là dữ liệu đã lưu.
6. Đánh dấu các node thực sự kết thúc chuyến là destination; chạy kiểm tra thiếu lối ra và thử tuyến từ điểm sinh tới đích.

### Luồng thay thế và lỗi
| Tình huống | Hậu quả và xử lý |
| Danh sách lối ra rỗng ở làn tiếp tục | Không được coi là tự nối; bổ sung lối ra hoặc sửa vai trò đích |
| Đích tồn tại nhưng không tới được | Yêu cầu sinh có thể bị từ chối; kiểm tra chiều và đồ thị cho phép |
| Đường đích đúng nhưng làn/chiều sai | Chọn lại địa chỉ gồm road, direction và lane |
| Chuyển động có quyền nhưng thiếu chỗ quay | Sửa hình học hoặc lựa chọn đích; quyền không bỏ qua kiểm tra vật lý |

### Ý nghĩa thiết kế và kiểm chứng
Semantic connection có thể nối các làn không chung một node hoặc vùng giao đơn giản. Quyền này giúp mô tả ý định tuyến nhưng vẫn cần chuyển động Native khả thi qua khoảng giao. Không phải đường nối logic nào cũng tạo một connector hình học mà mọi xe đều vừa. Xe dài, xe rộng hoặc các hướng rẽ gắt là những trường hợp cần kiểm tra thêm. [9, 13]

Nghiệm thu gồm thử một làn có lối ra đúng, một làn thiếu lối ra, một đích không tới được và trường hợp đảo chiều đường đích. Kiểm tra cần đọc thông báo chi tiết node/road/direction/lane. Việc xe biến mất ở một đầu nối không được xem là đã tới destination nếu bộ đếm hoàn thành hoặc quy tắc kịch bản không xác nhận điều đó.

## 2.5. UC04 — Đặt tín hiệu, nhóm và lịch cố định
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thiết kế hoặc vận hành |
| Mục tiêu | Tạo tín hiệu điều khiển đúng tiếp cận và chu kỳ nhóm an toàn |
| Tiền điều kiện | Có đường, chiều, dải làn và điểm điều khiển hợp lệ |
| Đầu vào | signal_id, dải làn, nhóm, xanh cơ sở, Tg, vàng và Tr |
| Hậu điều kiện | Tín hiệu được gán, lịch nhóm được áp dụng và lưu cùng kịch bản |

### Luồng thành công
1. Đặt signal station trên đường, chọn tiếp cận OUT cần được điều khiển và kiểm tra hướng mũi tên.
2. Chọn số timer/dải làn theo công cụ. Mỗi dải liên tiếp, không rỗng và cùng nhau phủ tiếp cận đã chọn.
3. Kiểm tra stop line chỉ cắt phần đường vào cần kiểm soát, không áp nhầm cho luồng ra hoặc làn ngược hướng.
4. Trong Linked light groups, chọn cùng nút liên kết và gán các tín hiệu phục vụ đồng thời vào một nhóm.
5. Đặt xanh cơ sở, Tg, vàng và Tr rồi áp dụng fixed-time rotation. Quan sát ít nhất một lần chuyển qua đủ các giai đoạn.
6. Lưu .signals đúng cặp với map/network hoặc lưu .traffic. Nếu số làn/bề rộng đổi, kiểm tra lại phạm vi tín hiệu và áp dụng lại khi cần.

### Ngoại lệ và khác biệt điều khiển
Một nhóm trống theo nghĩa không có đầu đèn được gán khác với một nhóm đã có đèn nhưng hiện không có hàng chờ. Bộ lập lịch cố định bỏ qua nhóm chưa được cấu hình theo quy tắc của nó; baseline cyclic của trainer kiểm tra nhu cầu đủ điều kiện. Hai trường hợp không nên được gộp thành một câu “bỏ mọi nhóm rỗng”. [3, 4, 9]

Trong lịch xoay nhóm, offsets độc lập không được tạo thêm một khoảng xanh chồng lấn với điều phối chung. Minimum green của controller RL và xanh cơ sở của lịch cố định cũng là hai trường cấu hình phục vụ các luồng khác nhau. Khi đổi chế độ, cần kiểm tra giá trị thực được áp dụng, không suy từ số giây đã nhìn ở một panel khác.

### Dữ liệu và tiêu chí hoàn tất
signal_id là định danh bền vững dùng cho camera và dữ liệu; chỉ số chọn L trên giao diện không thay thế nó. Cấu hình nhóm phải giữ ổn định qua ghi, học và nạp mô hình. Kiểm chứng gồm hướng tiếp cận, dải làn, một nhóm xanh tại một thời điểm và toàn bộ Tg/vàng/Tr trước nhóm kế tiếp. Các kiểm tra Tg, normal signal Tr và directional signals cung cấp fixture cho từng phần. [12, 13]

## 2.6. UC05 — Cấu hình phương tiện và nhu cầu
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thiết kế, thu thập dữ liệu hoặc đánh giá |
| Mục tiêu | Xác định điều kiện giao thông thay vì để mặc định không được ghi nhận |
| Tiền điều kiện | Mạng có điểm sinh và đích tới được |
| Đầu vào | Tỷ lệ loại xe, phân bố kích thước/chuyển động, cap, tốc độ sinh và seed |
| Hậu điều kiện | Các thông số đã áp dụng, lưu được và được ghi khi thu thập/thử nghiệm |

### Luồng thành công
1. Chọn các tỷ lệ loại Bike, Motorbike, Car, Truck, Bus và phân bố chuyển động phù hợp kịch bản nghiên cứu.
2. Kiểm tra đơn vị m/s của vận tốc. Nếu mong muốn dùng km/h, quy đổi trước khi nhập thay vì nhập trực tiếp con số theo đơn vị khác.
3. Đặt minGap, tau, giảm tốc thoải mái/khẩn cấp và khoảng hở ngang trong phạm vi được hỗ trợ.
4. Đặt giới hạn xe đang hoạt động và tốc độ phát sinh tại các node. Giới hạn đồng thời không phải tổng số xe được cung cấp trong cả episode.
5. Với training, chọn khoảng randomize và các giá trị được rút ở ranh giới reset. Với Testing, dùng nhu cầu tỷ lệ theo các tốc độ gốc.
6. Lưu thiết lập và khi chạy kiểm tra log/environment để xác nhận các giá trị thực dùng, bao gồm speed factor và cap đã rút.

### Quy tắc quan trọng
Mặc định của notebook mới không phải mặc định của mọi struct C++ hoặc mọi panel. Chẳng hạn TrainingEpisodeSettings cấp thấp có một khoảng xe riêng, còn trainer mới đặt cap 1–130 và xác suất lấy trường hợp thưa. Báo cáo ghi rõ điểm vào khi nêu một giá trị. [4, 14]

Random demand của training rút tốc độ node theo cấu hình độc lập; proportional demand của Testing dùng cùng một đỉnh và các trọng số gốc. Vì thế một seed ở hai chế độ không đủ bảo đảm cùng lịch cung cấp. Khi so sánh policy với baseline cần giữ cùng cơ chế demand của phép thử đã chọn. [5, 6]

### Lỗi và nghiệm thu
Một yêu cầu sinh có thể không chèn được do cap hoặc thiếu khoảng hở. Hệ thống cần ghi offered/requested và inserted riêng, không tự suy tổng xe sinh từ số đang có mặt. Kiểm tra cấu hình gồm tệp hợp lệ, nhu cầu có node dương, tham số hữu hạn và log reset khớp thiết lập. Để cô lập ảnh hưởng tốc độ, giữ bề rộng, loại xe, seed và điều khiển không đổi trong cặp cần so sánh.

## 2.7. UC06 — Chạy, tạm dừng và Step Native
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người vận hành |
| Mục tiêu | Quan sát hệ thống tiến thời gian trong điều kiện đã cấu hình |
| Tiền điều kiện | Mạng hợp lệ; Native sẵn sàng; nếu chạy RL thì policy đã nạp |
| Kích hoạt | Start/Play, Pause hoặc Step |
| Hậu điều kiện | Chỉ thời gian mô phỏng được chấp nhận mới được tiêu thụ bởi lượt chạy/bước thủ công |

### Luồng thành công
1. Xác nhận động cơ Native và trạng thái paused của lượt mới; kiểm tra checklist chưa thiếu lối ra, đèn hoặc nhóm cần dùng.
2. Start để chạy liên tục; quan sát thời gian mô phỏng, số xe và những overlay cần cho mục đích kiểm tra.
3. Pause tại ranh giới muốn quan sát. Đọc pha, hàng chờ và trạng thái xe trước khi thay đổi thiết lập.
4. Step một khoảng ngắn để đi qua một sự kiện như đủ xanh tối thiểu hoặc vượt vạch. Native tự chia phần chuyển động thành substep không quá 0,01 giây.
5. Nếu policy cần suy luận, giao diện chờ phản hồi trước khi tiếp tục nhận thời gian mô phỏng. Thời lượng Step còn lại được giữ trong lúc chờ.
6. Kết thúc lượt theo mục tiêu, lưu kết quả/cấu hình cần thiết và bắt đầu lượt mới khi thay đổi điều kiện ban đầu.

### Ngoại lệ và quan sát
Mô phỏng không chạy khi mạng thiếu khai báo làn cần tiếp tục. Policy không trả lời không được xử lý bằng cách cho xe tiến mãi với hành động cũ, vì như vậy độ trễ máy tính sẽ trở thành biến của giao thông. Một worker chậm có thể làm phát lại chậm theo thời gian thực nhưng không cộng thêm chờ giao thông tại ranh giới quyết định. [10]

Một xe dừng không tự chứng minh lỗi engine. Nó có thể bị đèn đỏ, thiếu khoảng ra, xung đột quỹ đạo hoặc vật cản kín. Cần đọc loại sự kiện và điều kiện vật lý trước khi bật một tùy chọn phục hồi. Các bộ đếm emergency brake, contact limit và physical collisions có ý nghĩa riêng; xóa xe không phải một phương pháp chứng minh không va chạm. [8]

### Nghiệm thu
So sánh thời gian trước/sau Step với khoảng đã được chấp nhận, kiểm tra Pause không làm thời gian mô phỏng trôi ngoài ý muốn, và xác nhận các timer an toàn qua đủ pha. Việc đổi playback speed phải được ghi khi đo tốc độ chạy máy, nhưng không được dùng để đổi nghĩa một giây trong bộ định thời vật lý.

## 2.8. UC07 — Hiệu chuẩn camera và ghi dữ liệu
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thu thập dữ liệu |
| Mục tiêu | Tạo chuyển tiếp có thể diễn giải đúng bằng camera/controller contract |
| Tiền điều kiện | Kịch bản Native hợp lệ; signal_id, nhóm và ROI đã được xác định |
| Đầu vào | Thư mục dataset, calibration, timer, group_order, schema và lựa chọn khám phá |
| Đầu ra | Metadata, chuyển tiếp, reward trace và các CSV chẩn đoán |

### Luồng thành công
1. Kiểm tra thứ tự signal_id tăng dần và chuỗi nhóm gắn với từng camera. Với Map/4_Lanes, chuỗi ví dụ là 0,1,0,1,2,3,2,3.
2. Đặt camera_range_m, short_limit_m và moderate_limit_m; bảo đảm 0 < short < moderate < range.
3. Chọn observation theo camera riêng có tuổi lớp/lịch sử xanh và hợp đồng chọn xanh muộn. Nếu dùng runner, truyền cấu hình cameras-timed rõ ràng thay vì giả định API mặc định.
4. Đặt Tg, vàng, Tr, minimum green, maximum-red và free/fixed order. Chọn chế độ ghi mới hoặc nối vào thư mục hợp lệ.
5. Bắt đầu thu. Tracker cập nhật lớp và tuổi từng camera; controller cung cấp mask; recorder tích lũy chi phí và ghi thời lượng thực.
6. Kết thúc đúng luồng để đánh dấu ranh giới, đóng các stream và công bố chỉ mục. Đọc một phiên đầu tiên để xác nhận metadata và kích thước đầu vào.

### Ví dụ kiểm tra camera
Giả sử camera A giữ lớp short từ t = 10 đến t = 14 rồi chuyển moderate. Tuổi lớp trước đổi là khoảng 4 giây; ngay sau đổi là 0. Camera B không đổi lớp trong khoảng đó tiếp tục có tuổi riêng. Nếu A về None thì đồng hồ của A cũng reset, và nếu None ổn định thì tuổi vẫn tăng. Đây là tuổi lớp, không phải thời gian đã có hàng chờ liên tục. [4, 12]

### Ngoại lệ và ràng buộc
Không sửa metadata để “chữa” dữ liệu đã ghi sai đồng hồ. Cần thu lại các episode bị ảnh hưởng bởi một hợp đồng quan sát khác. Camera thật, nếu tích hợp sau này, phải cung cấp lớp và đơn vị hiệu chuẩn tương ứng; dự án hiện tổng hợp lớp từ mô phỏng chứ chưa làm phân loại ảnh. [3, 4]

Một phiên thành công phải có trạng thái trước/sau, hai mask, hành động gốc, duration_s, reward và dấu forced/boundary nhất quán. Các cột thống kê chờ được giữ để kiểm toán reward; không đưa tất cả cột của lights.csv thành input của camera model.

## 2.9. UC08 — Chốt, nối dataset và reset episode
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thu thập dữ liệu |
| Mục tiêu | Thu nhiều episode mà vẫn giữ phiên và ranh giới rõ ràng |
| Tiền điều kiện | Thư mục đầu ra có thể ghi; cấu hình reset và append hợp lệ |
| Đầu vào | Base seed, khoảng cap, speed factor, thời lượng và mode nối |
| Hậu điều kiện | Phiên cũ hoàn tất, phiên mới bắt đầu sạch; chỉ mục không nhân đôi dữ liệu |

### Luồng thành công
1. Chọn append nếu muốn bảo toàn những phiên đã ghi; chọn thư mục trống khi yêu cầu dataset mới.
2. Đặt khoảng thời gian reset theo giây mô phỏng và các biến được randomize ở mỗi episode.
3. Khi đạt ranh giới, recorder ghi phần kết thúc của episode, đóng dữ liệu và TrainingDataset hoàn tất phiên.
4. Chỉ mục gộp được công bố sau khi các tệp cần thiết đã sẵn sàng. Phiên con giữ định danh session riêng và metadata của chính nó.
5. Đội xe, thời gian và các đồng hồ được reset; lượt kế tiếp nhận seed/cap/speed factor đã lựa chọn theo chuỗi.
6. Theo dõi log và số phiên; xác nhận không nối observation cuối của episode cũ với đầu episode mới thành một transition học liên tục.

### Ngoại lệ và phục hồi
Khi lỗi công bố chỉ mục xảy ra, bản ghi phiên còn lại là bằng chứng phục hồi. Trước khi thử hoàn tất lại, cần biết lỗi nằm ở ghi stream, sao chép hay thay thế tệp cuối. Hệ thống có thử lại một số lỗi I/O ngắn hạn; điều đó không đồng nghĩa với được chạy lại hành động môi trường. [3, 5]

Thành công của append là bảo đảm lưu trữ cơ bản, không chứng minh mọi phiên có cùng contract để học chung. Hai bộ dữ liệu free/fixed, camera khác hiệu chuẩn hoặc reward khác hệ số cần được kiểm tra ở loader. Không đọc cả transitions.jsonl gộp và mọi bản sao phiên con để tăng số mẫu, vì cách đó nhân đôi cùng một quá trình vật lý.

### Kiểm chứng
Thử hai episode nối liên tiếp, xác nhận session_id khác nhau, time bắt đầu lại từ 0 và số dòng gộp bằng tổng dữ liệu đúng một lần. Thử chặn một đường dẫn công bố trong fixture để kiểm tra bảo toàn phiên gốc, rồi bỏ chặn và hoàn tất. Những ca tương ứng có trong TrainingDatasetTests và TrainingEpisodeTests. [12, 14]

## 2.10. UC09 — Huấn luyện mới bằng Native v2
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người huấn luyện |
| Mục tiêu | Tạo chính sách theo hợp đồng hiện hành và chọn bằng giao thông validation |
| Điểm vào | training script/train 12102026.ipynb |
| Tiền điều kiện | Runner Native đúng build; Python có phụ thuộc; cấu hình và tài sản hợp lệ |
| Đầu ra | Trạng thái học, lịch sử, validation và trọng số triển khai đã kiểm tra |

### Luồng thành công
1. Chạy các ô định nghĩa rồi cấu hình 3A–3E; dùng thư mục output mới và ghi rõ dataset/resume có được sử dụng hay không.
2. Chạy preflight. Bộ tìm runner đọc kiểu build; huấn luyện in và fingerprint đúng binary được chọn.
3. Tạo baseline trên những trường hợp cố định, sau đó thu demonstrations mới hoặc nhập dữ liệu thô hiện hành đã được chấp nhận.
4. Chạy warm start CQL theo ngân sách nhỏ được cấu hình. Validation thực đo giúp theo dõi chọn mô hình từ giai đoạn này.
5. Chạy live DDQN trên Native với seed học mới và điều kiện episode đã rút. Replay lưu quyết định có khả năng điều khiển cùng hậu quả đầy đủ theo thời gian.
6. Sau các mốc validation tại ranh giới episode, lưu mô hình tốt nhất theo tỷ lệ chi phí đã định nghĩa. Giữ checkpoint gần nhất riêng với best model.
7. Chạy final test trên các seed chưa dùng để chọn và xuất bundle/báo cáo. Đọc cả trường hợp kém baseline thay vì loại khỏi tổng hợp.

### Ràng buộc và ngoại lệ
Luồng mới không dùng trọng số cũ làm bước chuyển đổi ngầm và không chạy backend khác khi Native thiếu. Sai mask giữa model và C++ dừng lượt. Loss không hữu hạn, contract sai hoặc timeout cần bảo toàn trạng thái học khi có thể và báo nguyên nhân. Ngân sách mặc định 60.000 quyết định không phải một cam kết thời gian chạy hoặc chất lượng. [4]

### Kiểm chứng và điều kiện hoàn tất
Một buổi học hoàn tất về mặt quy trình khi có manifest về các rollout, các trường hợp validation, best selection và kết quả cuối/exports tương ứng. Để kết luận cải thiện giao thông, phải đọc greedy trên các điều kiện cố định, không dùng trực tiếp đường cong các episode đang khám phá với cap và nhu cầu khác nhau. Các bước học ngắn trong test không thay thế thí nghiệm chính sách dài hạn.

## 2.11. UC10 — Nhập dữ liệu đúng hợp đồng
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người huấn luyện |
| Mục tiêu | Dùng lại quá trình Native thô mà không làm sai replay hoặc trộn tập đánh giá |
| Tiền điều kiện | Dataset/manifest có metadata từng phiên, episode hoàn tất và contract phù hợp |
| Kích hoạt | Đặt dataset_dir cho một lượt mới rồi chạy bước bootstrap/import |
| Hậu điều kiện | Toàn lô được thêm đúng một lần hoặc không thay đổi replay/used seeds khi lỗi |

### Luồng thành công
1. Xác định nguồn là dataset phiên hiện hành hay training_report.json. Với report, chỉ lấy các episode demonstration/training đã hoàn tất.
2. Loại các role validation/test và kiểm tra seed dành riêng không xuất hiện trong nguồn học.
3. Đọc metadata: schema, controller, camera layout, timer, order, reward đầy đủ, tỷ lệ map và cleanup phải phù hợp cấu hình hiện tại.
4. Kiểm tra từng episode bắt đầu ở time 0, thời gian hữu hạn, duration khớp độ tăng, quan sát liên tục và ranh giới done hợp lệ.
5. Xác nhận action là số nguyên trong khoảng, hai decision_kind tương ứng hai mask và vết chi phí hợp lệ, kể cả đoạn startup/locked không tạo nhãn replay.
6. Dựng lại decision returns trên dữ liệu thô vào vùng chứa tạm. Chỉ khi tất cả phiên được chấp nhận mới cam kết replay, priorities, vị trí vòng và used seeds.

### Luồng lỗi và tính giao dịch
Nếu phiên cuối sai nhưng các phiên trước hợp lệ, toàn lô vẫn phải bị từ chối mà không để những dòng đầu ở replay. Nếu không có tính chất này, sửa nguồn rồi chạy lại sẽ nhân đôi phần đã nhập trước đó. Bảo vệ này áp dụng cho các container và seed, không chỉ danh sách rows. [4, 11]

Không đổi số schema, thay tên reward hoặc chép calibration từ một phiên khác để vượt kiểm tra. Hai reward cùng tên nhưng khác scale làm thay đổi mục tiêu học; dữ liệu 6 giây và 10 giây cần được giữ theo hồ sơ đúng, không trộn thành một tập. Raw traffic từ v1 có thể được tái dựng return khi hợp đồng vật lý vẫn phù hợp, nhưng replay v1 bị thiếu hậu quả không trở thành replay v2 hợp lệ chỉ nhờ đổi VERSION.

### Nghiệm thu
Chuẩn bị một lô hợp lệ, một lô có hành động -1/boolean và một lô lỗi ở phiên sau. So sánh toàn bộ replay và used seeds trước/sau từ chối; sau khi sửa, nhập lại không được tạo bản sao của những phiên đầu. Đây là các điều kiện hồi quy đã được thể hiện trong bộ kiểm tra trainer mới. [11, 12]

## 2.12. UC11 — Khôi phục quá trình học
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người huấn luyện |
| Mục tiêu | Tiếp tục đúng trạng thái thuật toán thay vì khởi động lại từ trọng số đơn thuần |
| Tiền điều kiện | Có training_state.pt của trainer v2 và cùng hợp đồng |
| Đầu vào | Resume checkpoint, cấu hình, map/network/signals và runner |
| Hậu điều kiện | Online/target, optimizer, replay, RNG và tiến độ được phục hồi; episode vật lý mới bắt đầu |

### Luồng thành công
1. Chọn checkpoint trước lần gián đoạn hoặc trước một thao tác nhập lỗi cần loại bỏ. Phân biệt nó với export/traffic_policy.pt.
2. Khởi tạo notebook đúng phiên bản và đặt resume_checkpoint; giữ các trường mang ý nghĩa học/giao thông không đổi.
3. Kiểm tra fingerprint tài sản và runner, cấu trúc mạng, camera và lịch đánh giá.
4. Nạp model/target, optimizer, replay/priorities, RNG, seed đã dùng, history và best model theo checkpoint.
5. Khởi tạo episode Native mới. Không tái dựng vị trí từng xe hoặc lặp lại STEP cuối cùng khi không có bằng chứng chắc chắn về trạng thái môi trường.
6. Tiếp tục tiến độ và lịch khám phá từ trạng thái đã lưu. Tổng ngân sách có thể được tăng theo quy tắc cho phép, không được hiểu thành số bước bổ sung vô điều kiện.

### Thay đổi được và không được phép
Đường dẫn dự án/output có thể chuyển khi tài sản tương ứng vẫn đúng; CPU/GPU và lựa chọn hiển thị có thể thay đổi theo khả năng hỗ trợ. Camera, timer, mục tiêu reward, điều kiện đánh giá hoặc fingerprint runner khác là thay đổi hợp đồng có ý nghĩa. Mã từ chối nhằm ngăn một lượt học được gắn cùng tên nhưng thực chất đã thay môi trường. [4]

Checkpoint lưu mới nhất và best validated model có thể khác nhau. Việc tiếp tục từ online model mới nhất giữ đúng quá trình học; việc triển khai best model giữ đúng lựa chọn trên validation. Thay online model bằng best rồi giữ nguyên optimizer/replay mà không theo quy trình hỗ trợ có thể làm sai trạng thái thuật toán.

### Kiểm chứng
Một kiểm tra resume phù hợp so sánh những thành phần trạng thái sau nạp, số bước, lịch epsilon và khả năng từ chối một calibration bị đổi. Không yêu cầu quỹ đạo của episode vật lý đang dở xuất hiện lại, vì ranh giới phục hồi được thiết kế là reset. Chưa có một mô hình học dài mới nào được tạo chỉ để viết báo cáo này.

## 2.13. UC12 — Xuất và kiểm tra mô hình
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người huấn luyện |
| Mục tiêu | Tạo trọng số suy luận tương đương mô hình đã chọn và mang đúng contract |
| Tiền điều kiện | Có model theo kiến trúc hỗ trợ, metadata và cấu hình thống nhất |
| Đầu ra | TorchScript, ONNX, metadata nhúng/đi kèm và báo cáo sai khác số |
| Hậu điều kiện | Tên tệp cuối được công bố sau kiểm tra; lỗi không được coi là export thành công |

### Luồng thành công
1. Chọn best validated model theo quy trình, không mặc định xuất online model mới nhất nếu nó chưa được chọn.
2. So số nhóm/camera, minimum green, fixed/free và camera_layout với membership buffer thật trong mạng.
3. Tạo contract gồm feature_names, signed_timers_v1, late_green_v1, calibration, controller, cleanup và reward lấy từ metadata đã kiểm tra.
4. Xuất tệp tạm TorchScript và ONNX; nhúng JSON contract, đồng thời chuẩn bị metadata đi kèm.
5. So dự đoán Python với hai dạng xuất trên các trạng thái xanh, chưa đủ min-green, Tg, vàng, Tr, select_green và hết hàng chờ. Kiểm tra batch động theo các probe được triển khai.
6. Nếu đạt các ngưỡng kiểm tra, thay tên tệp cuối theo thao tác công bố; ghi maximum output difference và vị trí sản phẩm.

### Ngoại lệ và ràng buộc
Cùng số chiều và cùng tổng số camera chưa đủ phát hiện metadata gán nhầm nhóm. Membership của mạng phải khớp layout được xuất. Các timer không hoạt động -1 và marker 0 cần giữ nguyên ý nghĩa qua preprocessing và đồ thị. Kiểm tra sai mask không được che bằng cách dùng một mask rộng hơn để export “chạy được”. [4, 11]

Hệ số reward vật lý không được viết cứng thêm một bản sao Python rồi coi luôn đúng với Native. Mã hiện hành lấy hồ sơ đã xác thực; điều này bảo toàn cả recording lịch sử 10 giây và recording Native 6 giây đúng theo nguồn riêng. Kiểm tra tương đương số xác nhận tính toán của đồ thị, còn hiệu quả phục vụ xe phải được đo bằng rollout riêng.

### Nghiệm thu
Mở lại từng sản phẩm bằng runtime tương ứng, đọc contract và chạy probe. Cần giữ cả trọng số, companions có liên quan và manifest chọn model. Nếu export thất bại, checkpoint học vẫn cần được giữ; không xóa trạng thái học chỉ vì bước tạo một định dạng triển khai bị lỗi.

## 2.14. UC13 — Nạp policy và điều khiển an toàn
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người vận hành hoặc đánh giá |
| Mục tiêu | Suy luận theo observation hiện tại và áp dụng qua controller |
| Tiền điều kiện | Kịch bản có nhóm/camera hợp lệ; Python và trọng số suy luận sẵn sàng |
| Kích hoạt | Load policy rồi bật điều khiển trong RL controller |
| Hậu điều kiện | Hành động được áp dụng đúng epoch/decision kind; timer an toàn luôn giữ |

### Luồng thành công
1. Chọn interpreter phù hợp, Model family Auto và tệp .pt/.onnx đã xuất cho suy luận.
2. Đọc số nhóm, camera, đầu vào/hành động; kiểm tra thứ tự signal_id và membership với kịch bản.
3. Xác nhận calibration hiện dùng. Khi cần tái hiện training, chọn rõ việc dùng camera từ trọng số; các chỉnh sửa sau nạp không được bị âm thầm ghi đè khi bắt đầu lại.
4. PolicyRuntime khởi động worker và nạp model. PID, completed inferences và thời gian phản hồi giúp quan sát đời sống kết nối.
5. Tại ranh giới quyết định, gửi observation; giữ thời gian mô phỏng cho tới khi nhận được phản hồi phù hợp.
6. Kiểm tra epoch/decision kind và chuyển yêu cầu cho HoldSignalController. Nếu là yêu cầu chuyển hợp lệ, chạy hết chuỗi pha; sau Tr lấy quan sát mới khi hợp đồng quy định.

### Ngoại lệ và trạng thái
Một phản hồi cũ sau khi dừng/nạp lại không được áp dụng sang policy epoch mới. Việc sửa layout hoặc hình học khi controller đang hoạt động yêu cầu dừng/cấu hình lại để tránh stale bindings. Mô hình không xác nhận đầy đủ metadata cần được xử lý theo nhánh tương thích và các giá trị còn thiếu phải được người dùng kiểm tra, không được gán những giả định mới chỉ từ tensor shape. [3, 10]

Tại select_green trong free order không forced, Hold bị cấm. Nếu các hàng chờ đã biến mất thì mask cấp một fallback xác định. Bước chọn này không tạo thêm chuỗi giải phóng hoặc một lần switch mới; chuỗi an toàn đã hoàn tất trước đó. Fixed order và can thiệp maximum-red phục vụ đích ràng buộc.

### Kiểm chứng
Theo dõi phase history để xác nhận đủ Tg/vàng/Tr, thử các phản hồi chậm theo fixture và đối chiếu observation/action thực. Độ trễ suy luận có thể giảm tốc độ phát theo thời gian máy nhưng không được làm thay đổi số giây giao thông trôi lúc đang chờ. Không dùng một bộ trọng số thử deterministic để suy ra hiệu quả của policy đã học. [10]

## 2.15. UC14 — Thực hiện so sánh theo cặp
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người đánh giá |
| Mục tiêu | So fixed time và RL dưới cùng nhu cầu cung cấp |
| Tiền điều kiện | Kịch bản Native hợp lệ; policy nạp đúng nếu thử RL |
| Đầu vào | Stop rule, seed, số lặp, cap, peak rate bounds và khoảng đổi rate |
| Đầu ra | Hai lượt mỗi cặp và snapshot kết quả gắn cùng điều kiện cung cấp |

### Luồng thành công
1. Chọn Paired: fixed time + RL trong Testing. Với phép thử chỉ một controller, chọn rõ chế độ tương ứng.
2. Chọn dừng theo simulated time, completed vehicles hoặc whichever comes first; nhập các giới hạn liên quan.
3. Chọn seed, repeats và increment seed. Đặt cap, đỉnh nhu cầu min/max và rate interval.
4. Khởi chạy batch. Mỗi lượt reset xe, thống kê, thời gian và các dòng RNG liên quan; các sửa kịch bản bị khóa trong khi thử.
5. Lượt fixed và RL trong cùng cặp nhận cùng offered demand. Thành công chèn, hàng chờ và số đến đích có thể khác vì đó là kết quả điều khiển.
6. Đọc snapshot từng lượt và hiệu số theo cặp, sau đó tổng hợp các seed. Dừng batch sớm cần giữ nhãn partial/stop reason thay vì trộn với lượt đủ thời lượng.

### Điều kiện biên
Dừng theo completed count có thể vượt ngưỡng một ít khi nhiều xe hoàn thành cùng tick. Nếu không đặt thời gian tối đa, một lượt bị chặn có thể không kết thúc. Dừng theo thời gian trong Native kẹp bước cuối để không vượt giới hạn đã chọn. Các chi tiết này cần đi cùng cách tính throughput và mẫu số thời lượng. [6]

Giới hạn cap làm giảm số inserted khi offered demand cao. Những yêu cầu không chèn vì cap không tạo một hàng đợi ẩn để phát bù về sau. Nếu bỏ offered khỏi báo cáo, người đánh giá có thể tưởng hai bộ điều khiển đã nhận số xe đầu vào bằng nhau chỉ vì cùng cap. Phụ lục B mô tả các bộ đếm riêng.

### Nghiệm thu
So cùng lịch offered giữa các lượt cặp theo fixture, kiểm tra authored rates được khôi phục sau batch, kết quả mỗi lượt có seed/config và CSV không trộn schema. Baseline cyclic trong trainer mới là một phép so sánh khác với lịch fixed-time của UI; tên baseline phải xuất hiện đúng trong kết luận. [4, 6]

## 2.16. UC15 — Đọc, lưu và xuất kết quả
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người vận hành hoặc đánh giá |
| Mục tiêu | Giữ được kết quả và diễn giải các chỉ số theo đúng tập đo |
| Tiền điều kiện | Có snapshot hoặc các lượt Testing đã hoàn thành/được dừng |
| Kích hoạt | Mở Results, chọn lượt và xuất CSV |
| Hậu điều kiện | Dòng kết quả được lưu với cấu hình; tệp cũ khác schema không bị sửa |

### Luồng thành công
1. Chọn lượt cần đọc theo run id, seed và controller. Mở full snapshot để xem các thiết lập và quy tắc completion/cleanup.
2. Đọc duration, offered, inserted, active, completed và destination completion trước khi so thông lượng.
3. Đối chiếu all-trips stopped statistics với active/current statistics; xác định tập xe và mốc chờ đang dùng.
4. Đọc physical collisions, emergency brake, contact limit và removals riêng, không suy chúng từ hình ảnh xe đã thông thoáng.
5. Chọn đường dẫn CSV phù hợp loại kết quả. Header đã tồn tại phải đúng schema và dòng cuối phải hoàn chỉnh.
6. Xuất và kiểm tra tệp. Với Testing, công cụ append trong cùng phiên bỏ qua các lượt đã xuất tới cùng đường dẫn theo cơ chế quản lý của nó.

### Ngoại lệ và giới hạn lưu trữ
CSV manual snapshot và CSV Testing có thêm trường khác nhau; không dùng chung chỉ vì cả hai cùng đuôi .csv. Hệ thống từ chối header không khớp trước khi sửa tệp. Khi tệp đang mở hoặc không ghi được, cần xử lý lỗi và giữ các kết quả trong phiên để xuất lại, không coi một nút bấm không báo thành công là đã lưu bền vững. [6, 15]

Results giữ các lượt qua reset trong cùng phiên ứng dụng nhưng không thay thế việc xuất trước khi đóng. Một ảnh chụp bảng rút gọn cũng không chứa hết tham số và chỉ số. Khi chia sẻ kết luận, nên gắn CSV với .traffic, model contract và manifest phiên bản runner.

### Tiêu chí kiểm chứng
Kiểm tra ký tự đặc biệt, Unicode và dấu nháy trong label/notes; kiểm tra tệp khác header và dòng cuối thiếu newline bị từ chối; mở lại CSV để so số cột với số giá trị. Đối chiếu công thức completed_trips_per_hour = completed × 3600 / simulated_seconds khi thời lượng dương. Các phép thử này xác nhận xuất số liệu, không chứng minh chất lượng chính sách. [15]

## 2.17. UC16 — Đóng gói và chia sẻ cấu hình
| Thuộc tính | Đặc tả |
| Tác nhân chính | Người thiết kế, huấn luyện hoặc đánh giá |
| Mục tiêu | Chuyển một thiết lập hoàn chỉnh sang lần chạy/máy khác |
| Tiền điều kiện | Đã kết thúc hoặc hủy thao tác biên tập chưa áp dụng |
| Đầu vào | Tên .traffic, tùy chọn Include policy weights và cấu hình hiện tại |
| Hậu điều kiện | Gói hợp lệ được lưu; máy nhận mở lại một lượt mới paused |

### Luồng thành công
1. Mở Configuration, chọn tên .traffic và kiểm tra các thiết lập hiện tại sẽ được lưu.
2. Quyết định có Include policy weights hay không. Nếu bật, giữ cả companions phù hợp; nếu tắt, đường dẫn model chỉ là tham chiếu cần tồn tại trên máy nhận.
3. Hệ thống thu bản đồ, mạng, tín hiệu, camera, hồ sơ xe, nhu cầu, tùy chọn training/testing, RL và view theo cấu trúc hỗ trợ.
4. Kiểm tra dữ liệu, ghi tệp tạm và thay thế đích theo cơ chế lưu an toàn. Lỗi không được làm mất bản hợp lệ trước đó.
5. Trên máy nhận, chọn interpreter/output tương ứng môi trường; mở gói và kiểm tra bản đồ, nhóm, calibration và policy đã chuẩn bị.
6. Start lượt mới từ seed được lưu. Lưu kết quả và checkpoint học riêng nếu nhiệm vụ còn yêu cầu những tài sản đó.

### Ranh giới của gói
.traffic không cài Python, các package suy luận hoặc một compiler. Nó cũng không mang optimizer/replay và không khôi phục đội xe đang chạy. Nếu muốn tiếp tục học, cần training_state.pt và hợp đồng phù hợp; nếu muốn chạy lại phép thử, cần seed và quy tắc thí nghiệm. [7]

Một thiết lập đang dùng controller tạm thời phải được lưu theo lịch gốc thiết kế ở những phần tương ứng, thay vì lấy một màu đèn bị giữ giữa lượt làm lịch mới. Các override camera/timer lưu trong cấu hình có thể có ưu tiên khi khôi phục; cần đọc giá trị thực sau mở, đặc biệt khi gói có model mang calibration riêng.

### Kiểm chứng
Mở gói từ một thư mục khác, thử tên Unicode, đối chiếu round-trip và một bản bị hỏng. Kiểm tra mô hình được mở từ bản sao trích xuất riêng khi được nhúng, không phụ thuộc việc tệp gốc còn ở đường dẫn cũ. Các mục dữ liệu của bundle là nội dung, không được dùng như đường dẫn trích xuất tùy ý. [7, 16]

## 2.18. Biểu đồ hoạt động của các quy trình trọng tâm
![Hình 2.2. Thiết kế, kiểm tra kết nối và lưu một kịch bản](activity_design.png)

Trong luồng thiết kế, kiểm tra hình học và kiểm tra ngữ nghĩa là hai cổng khác nhau. Sửa hình học không tự bổ sung lối ra; chọn lối ra không tự làm một đường quay trở nên đủ chỗ. Nhánh quay lại trình sửa biểu thị công việc phải giải quyết trước khi Play hoặc thu thập. Một cấu hình chỉ nên trở thành mẫu đối chứng sau khi các cổng liên quan đã đạt. [9, 13]

![Hình 2.3. Ghi, chốt và bắt đầu episode tiếp theo](activity_record.png)

Ranh giới hoàn tất không chỉ là đóng cửa sổ. Recorder cần ghi boundary và đóng stream, Dataset công bố chỉ mục, sau đó môi trường mới reset những đồng hồ vật lý. Các tệp phiên vẫn được giữ khi công bố gộp thất bại. Nhánh lỗi đi tới xử lý tệp, không quay lại phát một hành động mô phỏng đã có thể được thực thi. [5, 14]

![Hình 2.4. Huấn luyện và lựa chọn mô hình trên Native](activity_train.png)

Validation được đặt ngoài cập nhật replay và khám phá. CQL và DDQN có thể tạo nhiều checkpoint tốt ở những thời điểm khác nhau; kết quả cuối dùng mô hình được chọn theo cùng bộ trường hợp validation. Final test chỉ đọc chất lượng sau lựa chọn. Mở rộng ngân sách học không cho phép âm thầm thay các seed đánh giá giữa chừng. [4]

![Hình 2.5. Kế hoạch thử theo cặp và lưu kết quả](activity_test.png)

## 2.19. Biểu đồ tuần tự và các ranh giới trao đổi
![Hình 2.6. RESET, STEP và phản hồi giữa Python với runner Native](sequence_env.png)

Một phản hồi STEP nối với trạng thái đã có trước đó. Python kiểm tra duration và contract trước khi xây return. Runner trả một lỗi JSON thì caller xử lý nguyên nhân; lỗi không có nghĩa là có thể đoán trạng thái rồi tiếp tục. Các dòng stderr được giữ riêng với giao thức stdout, giúp một thông báo chẩn đoán không bị hiểu nhầm thành observation. [11, 17]

![Hình 2.7. Suy luận policy và thực thi qua bộ điều khiển tín hiệu](sequence_policy.png)

Một vòng policy gồm gửi observation, nhận phản hồi đúng ngữ cảnh và controller chấp nhận/yêu cầu theo trạng thái. Những chuyển động phương tiện và timer vật lý vẫn thuộc Native. Khi tới select_green sau Tr, quan sát được làm mới; quyết định này không được nhầm với yêu cầu bắt đầu clearance trước đó. [10, 12]

Các sơ đồ tuần tự là biểu diễn rút gọn của trách nhiệm giữa thành phần, không thay cho đặc tả wire format mọi nhánh tương thích. Phụ lục B giữ tên lệnh và trường phản hồi của runner; phần model contract giữ giao thức suy luận riêng để không gộp hai loại tiến trình thành một dịch vụ duy nhất.

![Hình 2.8. Nhập nhiều phiên như một giao dịch của replay](sequence_import.png)

Sơ đồ nhập minh họa quyền sở hữu trạng thái: bộ nhập làm việc với vùng chứa tạm, còn replay đang dùng chỉ đổi sau khi mọi kiểm tra đạt. Những hàng bắt buộc không được thêm làm nhãn tự nguyện vẫn phải được xác minh thời gian và reward trace. Việc bỏ qua học một hàng không tạo quyền bỏ qua tính đúng của chi phí vật lý đã xảy ra trong hàng đó. [4, 11]

![Hình 2.9. Lưu và mở gói cấu hình](sequence_config.png)
