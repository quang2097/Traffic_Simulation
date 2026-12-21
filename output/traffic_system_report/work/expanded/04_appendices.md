# PHỤ LỤC A. TỔ CHỨC MÃ NGUỒN VÀ CÁC GIAO DIỆN NỘI BỘ
## A.1. Bản đồ mô-đun theo trách nhiệm
| Thư mục hoặc tệp | Trách nhiệm | Khi cần đọc |
| include/traffic/Simulation.hpp; src/Simulation.cpp | Trạng thái xe, cấu hình, bước Native và counters | Hành vi vật lý hoặc thống kê không phù hợp |
| src/CarFollowing.cpp; Geometry.cpp; Motion.cpp | Bám xe, footprint, quỹ đạo và chấp nhận chuyển động | Khoảng hở, phanh hoặc va chạm |
| include/traffic/NodeGraph.hpp; src/NodeGraph.cpp | Thiết kế node/road, kết nối và tuần tự hóa | Mạng không có lối ra hoặc đọc/ghi .nodes |
| src/RoadBuilder.cpp; LaneConnections.cpp; Lanes.cpp | Biên dịch làn, successors, đổi làn và kết nối | Sai hướng, sai làn đích hoặc tuyến |
| src/DirectionalSignals.cpp; NormalSignalTr.cpp | Tín hiệu theo tiếp cận và lịch nhóm bình thường | Stop line hoặc lịch cố định |
| src/TrafficMonitoring.cpp; JunctionGreenCompletion.cpp | Clock dừng, telemetry và quy tắc completion | Phân biệt chờ và hoàn thành |
| src/TrainingData.cpp | Tracker, HoldSignalController, observation và reward | Mask, timer, camera age và CSV/JSONL |
| src/TrainingDataset.cpp; TrainingEpisodes.cpp | Khóa, append, công bố phiên và reset | Mất/nhân đôi recording hoặc seed sequence |
| src/TrainingRunner.cpp | Chương trình môi trường Native | Giao thức RESET/STEP/QUIT hoặc tham số CLI |
| scripts/native_training_20261210.py | Trainer v2, replay, return, validation, checkpoint và export | Hành vi học hoặc hợp đồng hiện hành |
| scripts/native_runner.py; traffic_rl_env.py | Chọn executable và wrapper môi trường | Nhầm root/Release hoặc cài đặt Python |
| scripts/camera_observations.py | Layout, feature names và mặt nạ NumPy | Camera/group binding hoặc parity |
| scripts/rl_policy_worker.py; src/PolicyRuntime.cpp | Suy luận tiến trình và client C++ | Nạp trọng số hoặc phản hồi chậm/cũ |
| src/UiMain.cpp; SimulationView.cpp | Desktop, bản đồ và điều phối | Điều hướng hoặc ranh giới tiến thời gian |
| src/TrainingView.cpp; SignalLearningView.cpp | Panel thu thập và chính sách | Calibration, nhóm và lựa chọn model |
| src/SimulationTesting.cpp; TestingView.cpp | Kế hoạch thử và nhu cầu theo cặp | Không cùng offered demand hoặc stop rule |
| src/SimulationResults.cpp | Snapshot và định dạng kết quả | Sai mẫu số, schema CSV hoặc trường thiếu |
| src/ConfigurationBundle.cpp; ConfigurationView.cpp | Bundle và thiết lập ứng dụng | Round-trip, corruption hoặc tài sản nhúng |
| tests/; docs/ | Fixture, hồi quy, hướng dẫn và bằng chứng lưu | Phạm vi đã được kiểm tra |

Các tệp còn mang tên SUMO không làm toàn bộ đường thực thi trở thành SUMO. Ví dụ executable sumo_ui_smoke có mode Native. Khi chọn một phép kiểm tra, cần xem mode và các tham số thực sự được chạy. Luồng Native không được thêm fallback legacy chỉ vì còn tệp nguồn tương thích trong thư mục. [2, 3]

## A.2. Giao diện C++ trọng tâm
| Giao diện | Vai trò | Ràng buộc sử dụng |
| Simulation::tick(seconds) | Tiến Native theo khoảng dương | Không quá phạm vi API; nội bộ chia bước ≤ 0,01 s |
| NodeGraph::lanes(); compileRoads(graph) | Tạo làn thực thi từ đồ thị tác giả | Không đồng nhất với chỉ đọc pixels |
| NodeGraph::missingLaneExits() | Liệt kê khai báo tiếp tục còn thiếu | Sửa nguyên nhân trước Play/ghi |
| NodeGraph::setLaneTurnRule(...) | Gán tập đích của một làn theo hướng | Chỉ số và địa chỉ đích phải tồn tại |
| HoldSignalController::begin(...) | Bắt đầu kiểm soát có guard | Lights/regions ổn định trong lúc chạy |
| HoldSignalController::request(group) | Yêu cầu nhóm hoặc hold ở API | API C++ dùng -1 cho hold, khác mã dữ liệu G |
| HoldSignalController::update(lights, now) | Cập nhật stage theo thời gian | Clock hữu hạn, không đi ngược |
| HoldSignalController::annotate(snapshot, ...) | Đưa timer/mask vào snapshot | Dùng cùng contract quan sát |
| SignalWaitTracker::update(...) | Cập nhật queue, clock và cost | Cùng hệ đơn vị/thời gian của Native |
| TrainingRecorder::transition(...) | Ghi quyết định và hậu quả | Action hợp lệ, mask và reward trace khớp |
| TrainingDataset::begin/finish/cancel | Điều phối phiên dữ liệu | begin xác định append/new; finish công bố |
| PolicyRuntime::load/requestPractical/poll | Nạp và suy luận không chặn UI | Phân biệt loaded, busy và reply kind |
| save/loadConfigurationBundle | Ghi/đọc các entry nhị phân | Version, kích thước, tên và toàn vẹn |
| capture/appendSimulationResult | Tạo và xuất snapshot | Cột/giá trị khớp, header CSV tương thích |

Một chi tiết dễ sai là mã Hold. Ở API request nội bộ, -1 là giữ. Trong transition practical và output mạng joint, Hold được mã hóa là chỉ số G, phần tử cuối của G + 1 lựa chọn. Caller Python hiện hành từ chối negative và boolean trước khi gửi STEP, tránh việc cú pháp index âm của Python vô tình trỏ vào phần tử cuối. [11, 12]

## A.3. Quy trình bảo trì một thay đổi xuyên hệ thống
1. Xác định hành vi và điểm vào bị ảnh hưởng: desktop, runner, trainer mới hay nhánh notebook tương thích.
2. Đọc contract hiện tại và các test liên quan trước khi thay một trường; ghi rõ ý nghĩa, đơn vị, thứ tự và giá trị inactive.
3. Sửa nơi tạo trạng thái/metadata, nơi ghi transition và nơi đọc tương ứng; không chỉ đổi một label trên UI.
4. Kiểm tra mask C++, NumPy/Torch, worker và bộ xác minh dữ liệu vẫn tương đương ở xanh, locked, fixed, selection và all-empty.
5. Nếu helper được nhúng trong notebook cũ, cập nhật phiên bản nhúng mà không làm mất thiết lập hoặc output người dùng.
6. Chạy bộ Native liên quan; với training/import/export thực hiện suite native-training theo AGENTS và kiểm tra nó được đăng ký.
7. Khi thay hiệu năng, so hành vi dưới cùng workload trước khi diễn giải thời gian chạy; lưu bằng chứng cùng điều kiện đo.
8. Cập nhật tài liệu và compatibility matrix; ghi rõ dữ liệu/trọng số cũ nào vẫn hợp lệ hoặc cần thu lại/học mới.

Không dùng script sinh notebook như một phép kiểm tra chỉ đọc. Một generator có thể thay các ô cấu hình và output. Trong luồng mới notebook nhập module trainer; những notebook classifier cũ còn nhúng helper và cần cách bảo trì khác. Xem file sinh thực tế trước khi chạy lệnh ghi. [3, 4]

# PHỤ LỤC B. TỪ ĐIỂN DỮ LIỆU, CONTRACT VÀ CẤU HÌNH
## B.1. Quy ước đọc từ điển
Phụ lục phân biệt ba loại: kiểu dữ liệu nội bộ C++, tệp/contract bền vững và cấu hình một điểm vào. Tên trường giống nhau ở hai loại không bảo đảm có cùng mặc định. Giá trị trong bảng cấu hình notebook mới lấy từ dataclass hiện hành tại lúc lập báo cáo; giá trị trong bảng C++ mô tả ý nghĩa kiểu, không ép thành mặc định của ứng dụng. [4, 11–17]

Phần lớn chỉ số nhóm/làn trong dữ liệu bắt đầu từ 0. signal_id là định danh dương ổn định và có thứ tự trong camera_layout. Thời gian mô phỏng thường là số thực; các sentinel như -1 phải được giữ đúng trường có quy định. Không áp dụng quy tắc “mọi số âm đều lỗi” cho timer inactive, cũng không cho một clock vật lý âm chỉ vì có sentinel ở trường khác.

## B.2. Dữ liệu hình học và phương tiện nội bộ
| Kiểu và trường | Ý nghĩa | Ghi chú sử dụng |
| RoadNode.position | Vị trí node theo đơn vị thế giới | Khác tọa độ pixel khi scale không bằng 1 |
| RoadNode.spawn, rate | Quyền sinh xe và tốc độ tác giả | rate không phải số inserted thực |
| RoadNode.destination | Node kết thúc chuyến có chủ đích | Endpoint trung gian không tự thành destination |
| RoadNode.signal, roadStation | Vai trò điều khiển/tín hiệu trên đường | Cần đọc cùng road/signal binding |
| RoadNode.openRadius, internalRadius | Quy mô dạng vùng giao | Không thay thế toàn bộ kiểm tra quỹ đạo |
| RoadNode.turn, braking, turnRadius | Điều khiển giảm tốc rẽ ở vị trí được đánh dấu | Không làm mọi đường qua node đều rẽ |
| RoadNode.excludeOwnDestination, allowUTurn | Các lựa chọn tuyến/đích và quay đầu | Giữ cùng kịch bản khi so sánh |
| RoadConnection.from, to | Hai đầu của đường tác giả | Chỉ số phải tồn tại trong graph |
| RoadConnection.roadType | Loại đường/nhánh centerline tương thích | Điều khiển cách biên dịch làn |
| RoadConnection.laneCount, reverseLaneCount | Số làn theo hai chiều | Không có nghĩa một tổng chung cho mọi hướng |
| RoadConnection.width, forwardWidths, reverseWidths | Bề rộng cơ sở và các làn | Mét; cần phù hợp thân xe và mask |
| RoadConnection.shape, shapeWidths | Điểm hình dạng và chiều rộng theo điểm | Cho phép nở/hẹp dần |
| RoadConnection.speed, smoothing | Giới hạn tốc độ và hình học nối | m/s cho tốc độ |
| RoadConnection.lateralOffset, endWidth | Bố trí ngang và thay đổi cuối đường | Đọc theo editor/serialization hiện hành |
| LaneTurnRule.direction, lane | Địa chỉ làn nguồn | Hướng và chỉ số không được lược bỏ |
| LaneExit.node, road, direction, lanes | Tập địa chỉ đích | road = -1 giữ nhánh địa chỉ tương thích cũ |
| LaneExit.priorities | Ưu tiên tương ứng đích được chọn | Số nhỏ hơn ưu tiên cao hơn |
| RoadLaneSection.begin, end | Đoạn theo mét từ from-node của đường tác giả | Khác quy chiếu DirectedLane sau biên dịch |
| RoadLaneSection.direction, lane | Phạm vi áp dụng đoạn | -1 có ý nghĩa mọi chiều/làn trong kiểu này |
| RoadLaneSection.allowEnter, allowExit | Cho phép đổi làn theo đoạn | Không làm bỏ qua khoảng hở vật lý |

RoadNode và RoadConnection là dữ liệu thiết kế. DirectedLane được biên dịch lại khi chỉnh hình học, nên địa chỉ tạm của làn thực thi không phải một khóa kịch bản có thể tùy ý giữ qua mọi lần sửa. Tệp .nodes lưu ngữ nghĩa tác giả và phiên bản để đọc lại đúng. [13]

| Kiểu và trường | Ý nghĩa | Đơn vị hoặc ràng buộc |
| DirectedLane.points, pointWidths | Hành lang theo điểm | Mét; phải kiểm tra cùng mặt nạ đường |
| DirectedLane.speedLimit, spawnRate | Giới hạn tốc độ và thuộc tính sinh | m/s, xe/s |
| DirectedLane.successors, explicitTurns | Các làn tiếp theo và chế độ rẽ | Không phải tập đích chuyến đi |
| DirectedLane.roadGroup, travelDirection, roadLane | Liên kết về đường tác giả | Giữ để hiểu đúng làn theo chiều |
| DirectedLane.sourceNode, destinationNode | Liên kết đầu cuối ngữ nghĩa | Không mặc định cả hai đều trip destination |
| DirectedLane.allowTripEnd, destination | Quyền hoàn thành chuyến | Phân biệt với handoff |
| VehicleProfile.weight | Trọng số tỷ lệ loại xe | Chuẩn hóa theo cấu hình sinh |
| VehicleProfile.length, width | Phân bố kích thước thân | Gaussian, mét |
| VehicleProfile.motion.speedMean, speedStdDev | Phân bố vận tốc mong muốn | m/s; còn chịu giới hạn đường |
| VehicleProfile.motion.accelerationMean/stdDev | Phân bố gia tốc | m/s² |
| VehicleProfile.minGap | Khoảng hở khi dừng dùng bám xe | Mét, không phải bán kính thân |
| VehicleProfile.tau | Thời gian bám mong muốn | Giây |
| VehicleProfile.deceleration, emergencyDeceleration | Khả năng giảm tốc | m/s² |
| VehicleProfile.lateralMinGap | Khoảng hở kế hoạch ngang | Mét; khác gap dọc |
| Entity.spawnLane, spawnNode | Nguồn chuyến không đổi | Không đồng nhất làn hiện tại |
| Entity.networkRoute, networkStage | Tuyến và tiến độ mạng | Liên quan DirectedLane của lượt |
| Entity.signalStopSeconds | Tích lũy dừng từ lần vượt đèn trước | Giữ khi lăn tiếp, reset theo quy tắc vượt vạch |
| Entity.laneChanges, junctionCrossings | Counters của chuyến | Không phải số quyết định policy |

## B.3. Camera, nhóm và snapshot
| Kiểu hoặc trường | Nội dung | Điều kiện cần giữ |
| QueueConfig.horizon | Tầm camera | Mặc định kiểu 50 m |
| QueueConfig.shortLimit, moderateLimit | Ngưỡng lớp theo chiều dài | Mặc định kiểu 15/35 m; thứ tự tăng |
| QueueConfig.stoppedSpeed | Ngưỡng xe dừng của bộ queue | Giá trị kiểu 0,05 m/s; không suy từ hình ảnh |
| QueueFeatures.category | Mã 0–3 | Lớp camera, không phải vehicle count |
| QueueFeatures.metres, vehicles | Chẩn đoán queue | Không tự thêm vào input camera model |
| QueueFeatures.phase, phaseAge | Pha và tuổi pha | -1 inactive; đỏ/vàng/xanh 0/1/2 |
| QueueFeatures.countdown, tgCountdown | Tr/marker và Tg | Sentinel có ý nghĩa theo contract |
| QueueFeatures.queueAge, queueChanged | Tuổi và mốc đổi lớp | Từng camera độc lập |
| QueueFeatures.sinceGreen, lastGreenAt | Tuổi từ lần bắt đầu xanh và mốc | Không phải thời gian từ kết thúc xanh |
| QueueFeatures.visibleVehicles, density, flowRate | Chẩn đoán vùng quan sát | Tách khỏi feature contract mạng mới |
| WaitSummary.count/minimum/maximum/median/mean | Thống kê tập wait tương ứng | Tập đo quyết định cách diễn giải |
| TrainingSnapshot.time | Đồng hồ snapshot | Giây mô phỏng, không phải timestamp máy |
| TrainingSnapshot.groups, lights | Theo group và signal_id | Dữ liệu camera có định danh ổn định |
| TrainingSnapshot.actionMask | G + 1 cờ lựa chọn | Phải có tập hợp lệ theo stage |
| TrainingSnapshot.decisionReady, selectingGreen | Khả năng quyết định và selection | Không suy chỉ từ mọi đèn đang đỏ |
| TrainingSnapshot.observedDelay, maxStopPenalty | Tích lũy cost | Chênh lệch giữa snapshot dùng cho reward |
| TrainingSnapshot.switches | Số switch vật lý | Không tăng lại chỉ vì chọn xanh muộn |
| TrainingSnapshot.removedOpenJunctionVehicles | Counter cleanup | Phải tách khỏi arrivals/completions |

WaitEpisode ghi liên kết episode, vehicle, light, group, firstStop/end, wait, bursts và outcome. QueueChange ghi light, group, previous/current, time và previousDuration. Hai loại sự kiện này giúp kiểm toán các clock khác nhau: một lần đổi lớp không phải một chuyến xe hoàn thành, và một xe nhiều lần dừng không tạo ra một camera độc lập mới. [5, 12]

## B.4. Metadata phiên và hợp đồng dữ liệu học
| Trường hoặc nhóm | Ý nghĩa | Kiểm tra cần làm |
| session_id, seed | Phiên và điều kiện ngẫu nhiên | Định danh không xung đột; seed đánh giá không vào học |
| schema, observation_schema | Cấu trúc và family quan sát | Luồng mới chỉ đúng schema 9/camera v4 |
| controller_mode | Cách hiểu yêu cầu chuyển và selection | late_green_v1 khác committed_v1 |
| group_count, camera_count | Kích thước logic | Khớp vector và layout, không đủ nếu đứng riêng |
| camera_layout | signal_id và group theo thứ tự | ID duy nhất/tăng; group trong phạm vi |
| feature_names, observation_size | Tên và chiều thật | 2C + 5G với camera v4 |
| features_per_camera/group | Số khối theo hợp đồng | Không gán mặc định từ schema khác |
| Tg_s, yellow_s, Tr_s, min_green_s | Thời gian controller | Giây mô phỏng; giữ toàn pipeline |
| max_red_s, max_red_enabled | Guard can thiệp | Tắt có giá trị 0 và cờ tương ứng |
| decision_interval_s | Khoảng quyết định danh định | Không thay duration thực của macro |
| group_order | free hoặc fixed | Chọn một hợp đồng cho một lượt học |
| camera_range_m, short_limit_m, moderate_limit_m | Calibration | 0 < short < moderate < range |
| reward_version, curve, scale, weights | Hồ sơ reward đầy đủ | Tên V3 một mình không đủ |
| reward_discounting | Cách dùng vết chi phí | continuous_rate_trace_v1 cho luồng mới |
| green_history_rule | Mốc lịch sử xanh | since_last_green_start |
| switch_penalty | Cost chuyển bổ sung | Mặc định 0 ở notebook mới |
| episode_index/base_seed và randomization | Bối cảnh reset | Đọc giá trị thực và khoảng đã yêu cầu |
| environment engine/scale/cleanup | Hợp đồng môi trường | Native và quy tắc completion/removal tương ứng |

Metadata không được dùng như một nhãn trang trí để đổi ý nghĩa dữ liệu. Nếu camera age đã được ghi theo thời gian occupied thay vì thời gian đổi lớp, sửa observation_schema không khôi phục các lần reset bị thiếu. Nếu raw reward dùng scale 6, một export ghi scale 10 là mô tả mục tiêu khác. Mã hiện tại đã bảo vệ việc lấy scale từ hồ sơ thực và so đầy đủ khi dùng lại live/offline replay. [2, 4, 11]

## B.5. Bản ghi transition
| Trường | Kiểu/khối | Ý nghĩa và ràng buộc |
| session_id, seed | Định danh/số nguyên | Nối về phiên và điều kiện môi trường |
| time, next_time | Số thực hữu hạn | Không âm, không đi ngược |
| duration_s | Số thực không âm | Bằng next_time − time trong tolerance kiểm tra |
| observation, next_observation | Mảng số | Cùng contract, thứ tự và kích thước |
| action | Số nguyên | 0..G; G là Hold trong joint contract |
| action_mask, next_action_mask | Mảng cờ dài G + 1 | Action hiện tại hợp lệ; mask next ứng với next state |
| decision_kind, next_decision_kind | green/locked/select_green | Selection khớp Hold bị cấm |
| reward | Số thực | Âm của cost thực, chưa thay bằng learning target |
| rewards | Mảng theo group | Phân chia các thành phần, tổng theo thiết kế |
| reward_trace | Danh sách đoạn | offset, duration, positive_cost |
| forced_switch | Boolean | Sự kiện can thiệp trong hậu quả đã ghi |
| terminated, truncated, done | Boolean | done nhất quán với ranh giới; bootstrap khác nhau |
| queue_code/next_queue_code | Theo group | Dùng chẩn đoán/eligibility theo contract |
| camera_queue_code/next_* | Theo camera | Giữ thứ tự camera_layout |
| camera_queue_age_s/next_* | Theo camera | Tuổi lớp, không reset theo pha nếu lớp không đổi |
| camera_queue_changed_at_s/next_* | Timestamp mô phỏng | Chẩn đoán mốc đổi lớp |
| time_since_green_s/next_* | Theo group | Tăng từ lần bắt đầu xanh |
| last_green_at_s/next_* | Mốc theo group | -1 nếu chưa có lần vào xanh theo recording |
| reward_components | Đối tượng số | Trễ nhìn thấy, maximum-wait và switch cost |
| removed_open_junction_vehicles/next_* | Counter | Không suy thành số xe tới đích |
| max_vehicles, episode_index, speed_factor | Bối cảnh thực dùng | Không phải input mạng mới |

Hàng đóng ranh giới có thời lượng 0 không có cùng vai trò với quyết định vật lý có hậu quả. Loader kiểm tra trace và flags trước khi quyết định có tạo nhãn replay không. Transition cuối bị truncated vì thời lượng không được tùy ý biến thành terminated để tắt bootstrap. Khi lọc hoặc gộp cần bảo toàn ranh giới episode và hành động gốc.

## B.6. Tệp CSV và các sản phẩm của một phiên
| Tệp | Nội dung | Cách sử dụng |
| metadata.json | Contract và bối cảnh phiên | Đọc trước khi diễn giải JSONL |
| transitions.jsonl | Chuỗi quyết định và hậu quả | Chọn gộp hoặc từng phiên đúng một lần |
| groups.csv | Mẫu queue/pha/timer/wait theo nhóm | Chẩn đoán, không là vector mạng tự động |
| lights.csv | Chẩn đoán theo signal_id | Đối chiếu camera riêng |
| camera_groups.csv | Mapping và cấu hình vùng quan sát | Giữ cùng metadata |
| camera_queue_changes.csv | Sự kiện đổi lớp | Kiểm tra tuổi lớp và khoảng trước |
| wait_episodes.csv | Đoạn chờ theo xe/tín hiệu | Đọc outcome và số burst |
| spawn_rates.csv | Thời điểm đổi rate theo node | Kiểm tra điều kiện random demand |
| spawn_attempts.csv | Thời gian xử lý sinh, node, rate, inserted | Tách requested và inserted |
| environment.json | Engine, scale, thời lượng và giới hạn | Đối chiếu Native và cleanup |
| vehicle_profiles.csv | Hồ sơ vận tốc/loại theo điểm ghi | Đọc schema của đúng recorder/runner |
| map.png, network.nodes, companions | Snapshot kịch bản | Tái dựng geometry và signals |

Tên tệp chẩn đoán chi tiết và các cột mở rộng cần được đọc từ đúng recorder. Hướng dẫn lịch sử có thể minh họa hai nhóm nhưng một phiên hiện tại có nhiều nhóm hơn. Nếu viết một công cụ thống kê, ưu tiên group_count và feature_names trong metadata thay vì lặp cứng hai group hoặc tám camera. [3, 5]

## B.7. Kết quả mô phỏng và công thức chỉ số
| Trường CSV snapshot | Ý nghĩa | Lưu ý diễn giải |
| schema_version | Phiên bản kết quả, hiện capture ghi 3 | Khác schema training 9 |
| saved_utc, run_id, run_label, notes | Thời điểm lưu và nhận diện | saved_utc là clock máy |
| engine, controller, seed | Điều kiện bộ chạy | Không bỏ khi gộp nhiều lượt |
| map_path, network_path, meters_per_pixel | Nguồn geometry và tỷ lệ | Đường dẫn không thay fingerprint tài sản |
| simulated_seconds | Thời lượng đã thực hiện | Mẫu số của throughput |
| accepted_spawn_requests | Yêu cầu được chấp nhận theo context | Đọc thêm trường Testing offered/inserted |
| active_vehicles, pending_vehicles | Dân số tại snapshot | Pending có ý nghĩa theo backend; không suy là hidden queue Native |
| completed_trips | Tổng hoàn thành theo thiết lập | Có thể gồm quy tắc đặc biệt |
| completed_on_green | Hoàn thành theo green-completion | Không là destination completion |
| manually_completed_trips | Hoàn thành thủ công | Tách khi đánh giá chính sách |
| destination_completed_trips | completed trừ hai loại trên | Chỉ tiêu đến đích theo snapshot |
| removed_vehicles, removed_open_junction_vehicles | Loại bỏ theo các quy tắc | Báo riêng với hoàn thành |
| completed_trips_per_hour | completed × 3600 / seconds nếu seconds > 0 | Không suy bằng cap/giờ |
| all_trips_count, all_trips_that_stopped | Tập thống kê và số từng dừng | Gồm các trạng thái chuyến theo API thống kê |
| all_trips_total/mean/min/max_stopped_s | Thống kê dừng theo chuyến | Khác current since-light wait |
| active_trips_mean_stopped_s | Trung bình tập đang có mặt | Mẫu có thể đổi theo nhập/xuất |
| active_mean_speed_m_per_s | Trung bình tốc độ xe đang có | 0 khi tập rỗng theo mã |
| active_stopped_vehicles | Số xe dưới ngưỡng dừng | Không đồng nhất một queue class |
| native_physical_collision_events | Sự kiện chồng lấn vật lý | Tách compressed gap |
| emergency_brake_events, contact_limit_events | Can thiệp bảo vệ chuyển động | Không mặc định mọi lần đều collision |
| lane_changes, replans, recovery_repairs | Counters hành vi | Cần đọc tùy chọn đang bật |
| native_* và remove_* settings | Cấu hình flow, phục hồi, timeout | Giữ trong so sánh cleanup |
| vehicle_k_* | Hồ sơ từng loại xe | k theo thứ tự VehicleKind của chương trình |

ResultContext còn có các trường phục vụ tích hợp legacy; sự tồn tại của cột đó không có nghĩa lượt Native dùng runtime khác. CSV Testing bổ sung kế hoạch batch, stop rule, demand và policy. Header kết quả manual và Testing có thể khác; một công cụ đọc cần xác minh schema trước khi nối bảng. [6, 15]

## B.8. Giao thức runner Native
| Lệnh | Cú pháp và phạm vi | Hậu quả cần lưu ý |
| RESET | RESET seed và các key=value episode được hỗ trợ | Kết thúc episode cũ, chuẩn bị lượt mới và trả trạng thái |
| STEP | STEP action trong khoảng hợp lệ | Tiến tới ranh giới theo cấu hình và trả reward/duration/state |
| QUIT | QUIT | Hoàn tất phiên nếu cần và kết thúc tiến trình |
| Phản hồi lỗi | Một đối tượng JSON có error | Caller dừng/xử lý; không đoán môi trường đã chưa đổi |

NativeSession chạy executable với --interactive, truyền đầy đủ map, nodes, signals, cameras-timed, late selection và reward. stdout phục vụ phản hồi theo dòng; stderr được thu riêng vào chẩn đoán có giới hạn. Khi khởi tạo, wrapper gửi RESET và kiểm tra environment.json ghi engine Native. [11, 17]

Trước STEP, action âm và boolean bị từ chối để tránh alias của Python; số phải nằm trong vector mask và là lựa chọn hợp lệ. Sau phản hồi, duration khớp clock thực. Nếu timeout, lệnh không được phát lại vì runner có thể đã tiến. Đóng môi trường gửi QUIT, đợi kết thúc trong giới hạn và giải phóng pipe/reader theo cơ chế hiện hành.

Giao thức worker suy luận là một ranh giới khác. PolicyReply biểu diễn Ready, Action, SelectModel, Error hoặc HoldAction, cùng thông tin contract phù hợp. Nó không phải bản ghi transition và không nên được trộn vào dataset JSONL như một bước môi trường.

## B.9. Cấu hình notebook Native mới
:::config_dictionary

## B.10. Checkpoint và contract triển khai
| Tài sản | Nội dung | Có dùng trong RL panel không? |
| training_state.pt | Model/target, optimizer, replay/priorities, RNG, tiến độ, history, best model | Không; dùng resume của trainer |
| best_policy/selection.json | Giai đoạn, epoch/decision và score chọn mô hình | Tham chiếu nguồn gốc bản triển khai |
| export/traffic_policy.pt | TorchScript và JSON contract nhúng | Có, theo định dạng suy luận |
| export/traffic_policy.onnx | Graph ONNX và metadata | Có, qua runtime tương ứng |
| <weights>.json, model_meta.json | Companion mô tả contract/version | Đi cùng model nếu dùng ở nhánh cần nó |
| training_report.json | Rollout manifest, history, evaluation, replay audit | Báo cáo; không là trọng số |
| native_policy_bundle.zip | Gói sản phẩm/report theo quy trình | Giải nén và dùng đúng loại tệp |
| .traffic | Thiết lập có thể nhúng model/companions | Mở ứng dụng, bắt đầu lượt paused |

Contract export hiện hành có observation_schema, camera_layout, feature_names, group_count, observation_size, controller_mode, input_preprocessing, controller, reward_profile và simulation. Cấu hình mạng xác thực với membership buffer trước xuất; probe so đồ thị không thay thế kiểm tra ánh xạ này. Khi chuyển model, không giữ lại một model_meta.json của trọng số khác chỉ vì cùng tên file. [4, 11]

## B.11. Định dạng kịch bản và bundle
| Định dạng | Bản hiện hành được mã ghi | Ngữ nghĩa |
| .nodes | TRAFFIC_NODES 11 | Đồ thị tác giả, đường, làn, kết nối và thuộc tính node |
| Mạng làn lưu | TRAFFIC_LANES 9 | Mạng thực thi và thông tin tương thích |
| .signals | TRAFFIC_SIGNALS 9 | Tín hiệu, grouping và calibration theo tên |
| .traffic | TRAFFIC_SETUP, phiên bản bundle 1 | Tập entry có kích thước và checksum |

Bundle giới hạn số entry và tổng kích thước theo mã, kiểm tra tên và độ dài trước khi đọc, từ chối bản hỏng hoặc phiên bản không hỗ trợ. Checksum phục vụ phát hiện hư hỏng dữ liệu trong cơ chế này; báo cáo không coi đó là một quy trình ký hay chứng thực nguồn phát hành. Tài sản được trích xuất qua ConfigurationAssets quản lý nội bộ, không diễn giải key thành đường dẫn tùy ý. [16]

Một số tệp cũ vẫn đọc được trong phạm vi bộ đọc. Không suy rằng ứng dụng đời trước đọc được mọi định dạng mới. Khi chia sẻ từng thành phần, cần giữ đúng .signals đi kèm map/network; một tệp cùng tên ở thư mục khác có thể chứa calibration khác. Gói .traffic giúp giảm nhầm cặp nhưng không thay việc xác nhận môi trường Python và contract model.

# PHỤ LỤC C. GIAO DIỆN VÀ HƯỚNG DẪN VẬN HÀNH
## C.1. Bố trí workspace và trình tự công việc
![Hình C.1. Điều hướng các workspace theo công việc](ui_workflow.png)

| Workspace | Chức năng chính | Nên kiểm tra trước khi chuyển bước |
| Design | Roads, nodes, traffic lights và liên kết làn | Tỷ lệ, hướng, đích và thiếu exits |
| Simulate | Native, Vehicles và điều khiển phát lại | Seed, cap, loại xe, cleanup và trạng thái paused |
| Train | Training data, RL controller | Camera/group contract, output và model |
| Evaluate | Testing, Results | Baseline, nhu cầu, điều kiện dừng và tệp xuất |
| Project | Configuration, Files và mục legacy | Tài sản đúng cặp và cấu hình chia sẻ |

Sơ đồ là hướng dẫn điều hướng từ tài liệu/mã, không phải ảnh chụp một phiên thực nghiệm. Thanh chia giữa form và bản đồ có thể kéo để đổi chiều rộng; các biểu mẫu training/policy mở rộng hơn theo thiết kế. Checklist giúp tìm điều kiện thiếu, các phần hướng dẫn có thể mở rộng và tooltip giải thích ý nghĩa timer. [1]

Người dùng nên hoàn tất một thiết lập trước khi bắt đầu thu hoặc Testing. Điều này giảm nguy cơ thấy một kết quả lạ rồi sửa geometry ngay giữa lượt mà không lưu nguồn gốc. Các thay đổi có reset cần được coi là một lượt mới. Khi cần đối chiếu, đặt label/notes rõ ràng và xuất kết quả trước khi đóng ứng dụng.

## C.2. Thiết kế mạng mẫu bốn hướng
![Hình C.2. Bản đồ PNG đầu vào Map/4_Lanes của dự án](map_4_lanes.png)

Hình trên là tài sản bản đồ đầu vào có trong kho, không phải ảnh đã chạy một policy. Khi mở cùng .nodes và .signals, đồ thị, đích và đèn bổ sung ngữ nghĩa mà PNG không tự thể hiện đầy đủ. Không chọn scale chỉ bằng cảm giác hình ảnh; đọc giá trị đã lưu và xác nhận kích thước làn/camera theo mét. [1, 3]

1. Mở bộ Map/4_Lanes đúng cặp hoặc .traffic tương ứng nếu đã chuẩn bị. Dùng Fit map view, sau đó phóng to từng tiếp cận.
2. Xem điểm sinh và destination; kiểm tra hai chiều và các làn rẽ trước khi nhìn vào thời gian đèn.
3. Kiểm tra Lane exits từng làn nguồn. Những ribbon preview không được coi là đã áp dụng nếu còn thay đổi chưa commit.
4. Chọn từng signal_id để xác nhận hướng, dải làn và camera. Chuỗi group ví dụ được ghi ở Chương 3 chỉ đúng cho layout này.
5. Lưu một bản thiết lập trước thử. Nếu chỉnh hình học hoặc nhóm, đặt tên kịch bản mới khi cần giữ nguyên bản đối chứng.

Nếu ảnh nền và mạng không khớp, không sửa một phía cho tới khi mọi thứ “trông gần đúng” rồi tiếp tục học. Cần xác định tài sản nào là bản chuẩn và giữ được định danh/đơn vị; thay đổi không có manifest sẽ khó kiểm toán trong dataset về sau.

## C.3. Tín hiệu, camera và đọc lớp hàng chờ
Trong Traffic lights, xác nhận hướng điều khiển trước khi sửa timer. Stop line của một tiếp cận hai chiều phải phủ phần đường đi vào được chọn. Khi dải làn thay đổi, kiểm tra lại timer coverage. Allowed-exit line cấp quyền chuyển động, không tạo một destination hoặc tự sinh một tuyến khả thi. [9]

Trong Training data, camera 50 m với ngưỡng 15/35 m là mặc định của notebook mới; preset 25 m dùng 10/20 m cũng được tài liệu mô tả. Chọn preset nào phải thu dữ liệu và xuất đúng preset đó. Camera range không phải occupancy percentage hoặc một ngưỡng số lượng xe cùng mang giá trị 50 trong tệp cũ. [3, 5]

| Dấu hiệu quan sát | Câu hỏi kiểm tra |
| Lớp None dù thấy một xe | Xe có đang dừng trong ROI và hướng tiếp cận không? |
| Tuổi lớp không reset khi lớp đổi | Có dùng bản Native đã sửa và recording đúng contract không? |
| Các camera cùng nhóm có lớp khác nhau | Điều này hợp lệ; model nhận từng camera riêng |
| Calibration đổi sau nạp model | Đọc lựa chọn camera-on-load và override của cấu hình |
| Chỉ số density khác vector model | Density là chẩn đoán, xem feature_names của contract |

Khi bật policy, kiểm tra số camera và thứ tự ID chứ không chỉ thấy bốn nhóm hoặc 36 inputs. Hai kịch bản có cùng số camera nhưng khác signal_id có thể không thể dùng cùng binding. Tốt nhất giữ calibration, layout và model_meta cùng trọng số trong gói bàn giao.

## C.4. Thu dữ liệu và theo dõi episode
Trước một phiên ghi, xác định thư mục đích là mới hay append. Ghi chú các lựa chọn order, maximum-red, timer và cleanup. Đặt reset/demand theo mục đích bao phủ; đừng xem random exploration là expert demonstration. Những hành động ngẫu nhiên hợp lệ cung cấp trải nghiệm, không mặc nhiên là mẫu tối ưu để bắt chước. [5]

Trong khi ghi, đọc thời gian mô phỏng, thư mục phiên và trạng thái bộ ghi. Khi dừng/đặt lại, chờ hoàn tất công bố trước khi đóng hoặc chuyển kịch bản. Sau phiên đầu, kiểm tra nhanh metadata, observation_size, directory assets và một vài ranh giới time/next_time. Kiểm tra này giúp phát hiện một cấu hình sai trước khi tạo nhiều giờ dữ liệu khó dùng.

Khi append, mỗi phiên có session_id và metadata riêng. Có thể giữ nhiều phiên trong một dataset về lưu trữ nhưng loader vẫn phải từ chối những hợp đồng không phù hợp một model. Nếu cần hai order hoặc camera presets, tổ chức thư mục và tên experiment riêng là cách dễ kiểm soát hơn là nối chung rồi lọc theo nhớ lại.

Nếu lỗi I/O xảy ra, giữ thông báo nguyên nhân và thư mục run. Không xóa dữ liệu gốc trước khi xác định phiên đã hoàn tất hay chỉ index chưa được thay thế. Một bản JSONL gộp tồn tại không tự chứng minh mọi recording mới nhất đã được công bố; metadata và manifest cần được kiểm tra cùng nhau.

## C.5. Dùng notebook và nạp chính sách
Mở train 12102026.ipynb bằng kernel đúng environment. Chạy định nghĩa, chỉnh các nhóm cấu hình 3A–3E rồi preflight. Khi preflight in đường dẫn runner, đối chiếu với generator CMake. Mô hình có thể chạy trên CUDA hoặc CPU theo cấu hình, nhưng native traffic không chuyển sang GPU vì chọn CUDA. [4]

Trong quá trình học, đọc các trường hợp validation cố định để theo dõi phục vụ thật, đồng thời xem loss/replay để chẩn đoán học. Một khoảng im lặng theo thời gian thực có thể do rollout Native hoặc export; dùng progress và timeout, không chạy lại ô có tác dụng thu thập chỉ để mong hiện thêm output khi chưa biết trạng thái.

Khi huấn luyện hoàn tất, dùng bản export được chỉ ra bởi selection/report. Trong RL controller chọn interpreter, Auto và trọng số inference; không chọn training_state.pt. Kiểm tra camera và timer trước Start. Nếu muốn dùng camera từ model, chọn rõ tùy chọn đó; nếu đã chủ ý override, ghi lại override khi đánh giá.

Mở lại một notebook cũ có thể giữ kernel và module đã import trước sửa. Chỉ nhìn dòng VERSION trong tệp trên đĩa không bảo đảm kernel đang dùng mã đó. Với thay đổi yêu cầu học mới hoặc sửa contract, làm theo hướng dẫn restart/recollect tương ứng; không đổi metadata trong một file cũ để né ranh giới tương thích.

## C.6. Testing, Results và bộ bàn giao một phép thử
Chọn một cấu hình Native đã lưu và một baseline được gọi tên đúng. Trong Testing đặt thời gian và/hoặc mục tiêu completed, seed, số lặp, cap và demand. Với kịch bản có thể kẹt, dùng whichever comes first để giữ chặn thời gian. Ghi lại stop reason của lượt dừng thủ công hoặc incomplete. [6]

Sau mỗi batch, đọc từng cặp trước khi đọc số tổng. Chênh lệch offered cần giải thích; chênh inserted có thể là một hậu quả của flow. Xem destination completion, green completion, manual completion và removal riêng. Đừng lấy đồ thị một đường giảm số xe active làm bằng chứng các xe đã đến đích.

# PHỤ LỤC D. CÀI ĐẶT, KHỞI CHẠY VÀ XỬ LÝ SỰ CỐ
## D.1. Chuẩn bị build Native trên Windows
README hướng dẫn Windows 64-bit, MSYS2 UCRT64 GCC, CMake 3.20 trở lên và Ninja. ImGui là submodule; một thư mục libs/imgui rỗng không phải lỗi của Native engine. Chạy lệnh từ root checkout để các tài sản và script có đường dẫn như hướng dẫn. [1]

:::code
git submodule update --init --recursive
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release `
  -DTRAFFIC_BUILD_UI=ON -DTRAFFIC_UI_OUTPUT_NAME=traffic_lab
cmake --build build --target traffic_ui traffic_training --parallel 4
.\build\traffic_lab.exe

Dấu nối dòng trong ví dụ là backtick của PowerShell. Nếu chạy trong shell MSYS2, ghép dòng cấu hình thành một lệnh hoặc dùng cú pháp nối dòng của shell đó. Target UI vẫn là traffic_ui khi tên đầu ra được đặt traffic_lab. Đóng executable đang chạy trước khi build ghi đè; khi dùng generator/compiler khác, chọn thư mục build mới để tránh cache không tương thích.

Với Visual Studio hoặc Ninja Multi-Config, build cùng cấu hình Release; output runner được tìm trong build/Release. Script native_runner.py đọc CMakeCache, không tự chọn bản root cũ cho một build nhiều cấu hình. Không sao chép một executable lịch sử vào root chỉ để làm preflight hết báo thiếu. [4, 17]

## D.2. Python và notebook
:::code
py -3.13 -m venv .venv-rl313
.\.venv-rl313\Scripts\python.exe -m pip install -r requirements-training.txt

Chọn đúng interpreter này trong panel RL và kernel notebook khi dùng môi trường đó. CMake chỉ đăng ký các kiểm tra Python tùy chọn nếu TRAFFIC_RL_PYTHON tồn tại lúc configure; vì thế sau khi tạo environment cần configure lại nếu muốn suite xuất hiện. Có thể chỉ định một interpreter khác qua đường dẫn CMake phù hợp. [1, 4]

Trình tự notebook mới là các ô định nghĩa, cấu hình 3A–3E, preflight, baselines, fresh data/CQL, DDQN, final tests và export. Đặt output mới khi bắt đầu một contract khác. Native runner cần được build khi mã C++ có thay đổi; đổi module Python không tự cập nhật binary vật lý, và build UI đơn lẻ không tự build traffic_training.

Không cài SUMO hoặc mở TraCI để giải quyết lỗi của luồng Native. Dependency cho huấn luyện/suy luận được lấy từ requirements-training và environment được chọn. GPU không bắt buộc; cấu hình device không thay vị trí thực thi CPU của engine.

## D.3. Thu thử một episode ngắn bằng runner
Ví dụ dưới đây minh họa lệnh, không được tự chạy như một job trong lúc đọc báo cáo. Điều chỉnh đường output thành thư mục mới và dùng đúng executable theo kiểu build. Calibration, groups và timers phải phù hợp bộ Map/4_Lanes đang có. [5, 17]

:::code
.\build\traffic_training.exe --map Map/4_Lanes.png `
  --nodes Map/4_Lanes.nodes --signals Map/4_Lanes.nodes.signals `
  --groups 0,1,0,1,2,3,2,3 --output build/example-native-data `
  --duration 10 --episodes 1 --seed 42 --max-vehicles 20 `
  --observation-schema cameras-timed --late-selection true `
  --reward-profile sum_max_wait_v3 --group-order free `
  --tg 5 --yellow 3 --tr 8 --min-green 5 --max-red 120

Một episode quá ngắn có thể chủ yếu chứa startup/clearance; nó phù hợp kiểm tra I/O ban đầu chứ chưa đủ độ phủ hành động để học. Đừng tăng số epoch trên vài đoạn bắt buộc rồi kết luận policy đã học tốt. Khi chuẩn bị dữ liệu thật, cần thời lượng và nhu cầu đủ để có các quyết định ở nhiều nhóm/stage.

Sau ghi, kiểm tra metadata và environment ghi Native, thứ tự camera, duration thực và assets. Nếu thu từ UI có các tùy chọn khác, không ép hai loại recording giống nhau chỉ vì cùng nằm trong một thư mục. Dùng loader/audit đúng hợp đồng trước khi đưa vào học.

## D.4. Kiểm tra Native và xác nhận suite
:::code
ctest --test-dir build -C Release -N -L native-training
ctest --test-dir build -C Release --output-on-failure -j 1 `
  -L native-training

Khi sửa training/import/export, cần build traffic_training và các safety test targets được hướng dẫn. Danh sách -N phải có native_training_20261210; vắng bài đó thường cần kiểm tra interpreter/configure, không được báo “suite pass” chỉ vì không có test nào chạy. Bộ fixture có ngân sách rõ ràng và không chạy notebook 60.000 quyết định mặc định. [2, 4]

Trong nhiệm vụ báo cáo này chỉ tám C++ tests tại mục 3.17 được thực thi. Lệnh suite ở đây là hướng dẫn bảo trì, không là một kết quả chạy bổ sung. Một kiểm tra Native có tên executable legacy không yêu cầu khởi động backend legacy nếu mode của nó là Native.

## D.5. Bảng chẩn đoán vận hành
| Biểu hiện | Nguyên nhân cần kiểm tra | Hành động phù hợp |
| Play/Step bị chặn | Làn tiếp tục thiếu exits hoặc đích không hợp lệ | Dùng checklist và sửa node/road/direction/lane được nêu |
| Không tìm thấy runner | CMake generator và Release output | Build đúng target/config, đọc đường dẫn preflight |
| Thiếu DLL khi chạy | Terminal chưa có toolchain runtime trong PATH | Dùng UCRT64 hoặc PATH theo README |
| Model đúng width nhưng không nạp | Layout, IDs, timer, controller, preprocessing | So metadata đầy đủ, không đổi nhãn để ép qua |
| Camera đổi sau load/start | Lựa chọn calibration và override .traffic | Kiểm tra giá trị thực và lưu thiết lập |
| Tuổi camera không theo đổi lớp | Binary hoặc recording theo clock khác | Rebuild và recollect theo hướng dẫn hiện hành |
| Import lỗi rồi số rows tăng | Tính giao dịch hoặc replay đã dở từ mã cũ | Trở về checkpoint trước lỗi hoặc dựng lại từ raw đúng |
| Hold áp đảo | Tách locked/idle khỏi voluntary; xem sparse coverage | Đọc replay audit và validation, không tự thêm phạt tùy ý |
| Select_green chờ mãi | Marker, mask, reply epoch và worker | Giữ log; không bỏ Tr hoặc cấp Hold sai để che lỗi |
| Throughput cao bất thường | Xóa xe, green/manual completion, offered demand | Đọc các counters riêng và giữ cùng cleanup |
| CSV không append | Header khác hoặc cuối dòng chưa hoàn chỉnh | Chọn tệp đúng schema/mới; giữ tệp cũ |
| .traffic không ghi đè | Tệp đang được mở hoặc không có quyền ghi | Lưu dưới tên khác hoặc giải quyết khóa tệp |
| Resume bị từ chối | Thay tài sản, runner hoặc contract | Xác định có phải một thí nghiệm mới; không né fingerprint |

Chẩn đoán nên bắt đầu từ một seed/kịch bản nhỏ lặp lại được. Ghi thông báo lỗi nguyên văn và tài sản liên quan. Tránh bật nhiều tùy chọn phục hồi, thay camera và đổi trọng số cùng lúc, vì khi kết quả đổi sẽ không biết yếu tố nào giải thích. Sau khi xác định nguyên nhân, chạy kiểm tra chuyên đề và một lượt đối chiếu phù hợp.

# PHỤ LỤC E. MA TRẬN TRUY VẾT VÀ KẾ HOẠCH KIỂM CHỨNG
## E.1. Truy vết yêu cầu tới mã và ca kiểm tra
| Yêu cầu | Ca sử dụng | Thành phần/bằng chứng cần đối chiếu |
| F01–F03, N02 | UC01–03 | NodeGraph, compileRoads, map authoring, semantic lane và destination tests |
| F04, F07, N01 | UC04, UC13 | DirectionalSignals, NormalSignalTr, Tg/max-red/group-order/late-selection tests |
| F05–F06, N02–N04 | UC05–06 | VehicleProfile, Simulation, car-following, StepBatch và telemetry |
| F08–F10, N03–N05 | UC07–08 | TrainingData, camera timing/observation, dataset append và episodes |
| F11–F12, N06–N08 | UC09–11 | Native trainer, transactional import, return parity, checkpoint fixtures |
| F13–F14, N07 | UC12–13 | Membership checks, export parity, worker và policy latency |
| F15–F16, N04/N09 | UC14–15 | SimulationTesting, paired demand và Results schema |
| F17, N08/N12 | UC16 | ConfigurationBundle/Assets, round-trip và corruption |
| F18, N10/N11 | Nhiều ca | Notebook/source drift, compatibility, state_digest và log |

Ma trận xác định nơi phải kiểm chứng khi thay đổi. Nó không là bảng kết quả “tất cả đã chạy”. Các tên test có trong kho cần được đọc để biết fixture, dependency và budget, đặc biệt khi một notebook có cấu hình dữ liệu người dùng hoặc đường dẫn output thực. [2, 3]

## E.2. Bộ tình huống chấp nhận đề xuất
| Mã | Chuẩn bị và thao tác | Kết quả cần kiểm tra |
| A01 | Mở một .traffic từ vị trí mới | Geometry/signals/calibration khớp; lượt paused time 0 |
| A02 | Làm hỏng bản sao gói | Từ chối, thiết lập đang có không bị thay dở |
| A03 | Một làn tiếp tục không có exits | Thông báo đúng địa chỉ; không tự suy tuyến |
| A04 | Chọn đích sai chiều | Không chèn một chuyến không có tuyến khả thi |
| A05 | Gửi switch trước min-green | Không bỏ thời gian phục vụ tối thiểu |
| A06 | Gửi thêm request trong Tg/vàng/Tr | Chuỗi hiện tại không bị hủy/rút ngắn |
| A07 | Free select_green còn queue/hết queue | Hold bị cấm; tập queued hoặc fallback phù hợp |
| A08 | Tắt maximum-red | Không còn forced deadline; các timer khác giữ |
| A09 | Hai camera đổi lớp ở các thời điểm khác nhau | Tuổi lớp reset độc lập, kể cả None |
| A10 | Ghi hai episode vào cùng dataset | Boundary và session riêng, chỉ mục đúng một lần |
| A11 | Lô import có phiên cuối sai | Replay, priority, vị trí và used seeds không đổi |
| A12 | Action -1 hoặc True ở NativeSession | Bị từ chối trước STEP |
| A13 | Metadata layout khác membership | Export bị từ chối dù width giống |
| A14 | V3 scale 6 và 10 | Không học chung qua cùng version name |
| A15 | Checkpoint khác camera/runner | Resume từ chối khác contract/fingerprint |
| A16 | Worker thêm độ trễ có kiểm soát | Simulated time không tăng trong pending action |
| A17 | Cặp controller có cùng demand | Offered schedule giữ; inserted có thể khác |
| A18 | CSV khác schema hoặc dòng cuối dở | Tệp cũ không bị sửa |

Các trường hợp chấp nhận cần lưu cả setup và outcome, không chỉ một chữ pass. Khi có lỗi, giữ seed, tài sản, lệnh, interpreter/binary và log để người khác lặp lại. Nếu một case cần graph hoặc model thử chuyên biệt, ghi rõ nó không đại diện cho chất lượng policy đã học.

## E.3. Phân biệt kết quả kiểm tra và kế hoạch thí nghiệm
Tám kết quả vừa chạy kiểm tra các ràng buộc cơ sở như controller, camera và tệp. Những kiểm tra Python có thể dùng real Native collection/learning với budget nhỏ nhưng chưa nằm trong lượt thực thi được báo ở đây. Benchmark lịch sử về physics/bám xe có những workload riêng. Các loại bằng chứng này không được cộng thành một tổng “mọi kiểm thử của hệ thống” nếu chúng chưa cùng phiên bản và điều kiện. [4, 8, 12]

Để đánh giá một model mới, chuẩn bị nhiều seed đã giữ riêng, cùng tài sản/demand/cleanup, ghi baseline và policy theo case, rồi báo từng kết quả cùng các chỉ số bảo vệ. Có thể tổng hợp score theo quy tắc trainer nhưng vẫn phải lưu max wait, forced, nhóm chưa phục vụ, collisions và removals. Chênh lệch theo thời gian máy cần được đo ngoài thời gian mô phỏng.

Không lập trước một bảng phần trăm cải thiện rồi điền số giả cho đủ báo cáo. Một thí nghiệm có policy kém baseline hoặc chưa đủ số lượt vẫn có thể được trình bày có giá trị nếu mô tả rõ điều kiện và giới hạn. Bản báo cáo này cung cấp cấu trúc và quy trình kiểm chứng để đi tới thí nghiệm đó, không thay thế nó bằng những đồ thị minh họa.

## E.4. Bộ hồ sơ nên giữ khi nghiệm thu
1. Tên và phiên bản thí nghiệm, commit nền và manifest các nguồn/binary có sửa đổi.
2. Gói cấu hình hoặc bộ tài sản đúng cặp, tỷ lệ bản đồ và toàn bộ tùy chọn ảnh hưởng chuyển động/cleanup.
3. Model, contract, companions và dấu vết chọn best trên validation khi có policy.
4. Danh sách seed và vai trò training/validation/final test, với cam kết không trộn replay.
5. Metadata, recording thô và report/checkpoint cần cho tái kiểm toán hoặc tiếp tục học.
6. CSV/snapshot từng lượt, stop reason và các phép tổng hợp được giải thích công thức.
7. Lệnh kiểm tra và log đạt/thất bại cùng dependency và phạm vi fixture.
8. Các giới hạn còn lại: geometry chưa thử, dữ liệu chưa hiệu chuẩn, budget học và thiếu bằng chứng thực địa.

Hồ sơ này giúp việc bàn giao tập trung vào một kết quả có thể xem lại. Một ảnh đẹp, một file trọng số hoặc một giá trị score đơn lẻ không đủ mô tả cùng lúc kịch bản, dữ liệu và bộ điều khiển đã tạo kết quả đó.
