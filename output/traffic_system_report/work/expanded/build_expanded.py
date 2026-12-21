from pathlib import Path
from copy import deepcopy
from io import BytesIO
import re, json, ast, sys, importlib.util, hashlib, shutil, subprocess, math, time
from zipfile import ZipFile, ZIP_DEFLATED
from lxml import etree
from docx import Document
from docx.shared import Cm, Pt, RGBColor
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from PIL import Image, ImageDraw
from pypdf import PdfReader, PdfWriter
import pypdfium2 as pdfium

sys.stdout.reconfigure(encoding='utf-8')
HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[3]
OUT=HERE.parents[1]
BASE=OUT/'Bao_cao_he_thong_mo_phong_giao_thong_bia_KMA.docx'
BASE_PDF=BASE.with_suffix('.pdf')
DOCX=OUT/'Bao_cao_mo_phong_giao_thong_mo_rong_bia_KMA.docx'
PDF=DOCX.with_suffix('.pdf')
SOFFICE=Path(r'C:\Program Files\LibreOffice\program\soffice.com')
spec=importlib.util.spec_from_file_location('report_helpers',HERE.parent/'build_report.py')
b=importlib.util.module_from_spec(spec);spec.loader.exec_module(b)
ASSETS=HERE/'assets';ASSETS.mkdir(exist_ok=True)
RENDER=HERE/'rendered';RENDER.mkdir(exist_ok=True)

def save_figure(name,im):im.save(ASSETS/name)
def flow(name,labels,side=None):
    width=1500;height=140+len(labels)*150
    im=Image.new('RGB',(width,height),'white');dr=ImageDraw.Draw(im)
    left,right=(75,1000) if side else (200,1300)
    for i,label in enumerate(labels):
        y=35+i*150;b.box(dr,(left,y,right,y+105),label,35)
        if i:b.arrow(dr,((left+right)/2,y-45),((left+right)/2,y))
    if side:
        for i,label in side:
            y=35+i*150;b.box(dr,(1080,y,1470,y+105),label,29,fill='#f5f5f5')
            b.arrow(dr,(right,y+52),(1080,y+52))
    save_figure(name,im)
def sequence(name,actors,messages):
<<<<<<< HEAD
    from uml_sequence import draw_sequence, RETURN_MESSAGES
    save_figure(name,draw_sequence(actors,messages,RETURN_MESSAGES.get(name,())))
=======
    width=1650;height=200+115*len(messages)
    im=Image.new('RGB',(width,height),'white');dr=ImageDraw.Draw(im)
    xs=[150+i*(width-300)/(len(actors)-1) for i in range(len(actors))]
    for x,label in zip(xs,actors):
        b.box(dr,(x-140,25,x+140,112),label,29,True)
        for y in range(115,height-15,24):dr.line((x,y,x,y+12),fill='#999999',width=2)
    for i,(a,c,label) in enumerate(messages):b.arrow(dr,(xs[a],180+i*115),(xs[c],180+i*115),label,29)
    save_figure(name,im)
>>>>>>> 0805818a04309cb52f7ebf25f06cd408828eecc0
def grid(name,labels,cols=2,links=None):
    rows=math.ceil(len(labels)/cols);w=1500;h=rows*225+50
    im=Image.new('RGB',(w,h),'white');dr=ImageDraw.Draw(im);centres=[]
    for i,label in enumerate(labels):
        col=i%cols;row=i//cols;x=40+col*750;y=30+row*225
        b.box(dr,(x,y,x+670,y+145),label,33);centres.append((x+335,y+72))
    if links:
        for a,c in links:
            p=centres[a];q=centres[c]
            if p[1]==q[1]:b.arrow(dr,(p[0]+335,p[1]),(q[0]-335,q[1]))
            elif p[0]==q[0]:b.arrow(dr,(p[0],p[1]+73),(q[0],q[1]-73))
    save_figure(name,im)

def figures():
    for name in ['architecture.png','domain.png','signals.png','network.png']:
        shutil.copy2(HERE.parent/name,ASSETS/name)
    im=Image.new('RGB',(2000,1420),'white');dr=ImageDraw.Draw(im)
    dr.rounded_rectangle((400,30,1600,1380),radius=18,outline='black',width=3)
    b.center_text(dr,'TRAFFIC LAB',(650,38,1350,110),43,True)
    labels=['UC01–03  Dự án, mạng đường và kết nối','UC04–06  Tín hiệu, phương tiện và chạy Native','UC07–08  Camera, recording và episode','UC09–11  Huấn luyện, import và resume','UC12–13  Export, nạp và điều khiển policy','UC14–15  So sánh và lưu kết quả','UC16  Đóng gói cấu hình']
    for i,label in enumerate(labels):
        y=135+i*170;b.box(dr,(505,y,1495,y+115),label,41,ellipse=True)
    for x,y,label in [(170,200,'Người thiết kế'),(170,930,'Người vận hành'),(1830,200,'Người huấn luyện'),(1830,930,'Người đánh giá')]:
        dr.ellipse((x-25,y,x+25,y+50),outline='black',width=4);dr.line((x,y+50,x,y+135),fill='black',width=4)
        dr.line((x-50,y+82,x+50,y+82),fill='black',width=4)
        dr.line((x,y+135,x-45,y+195),fill='black',width=4);dr.line((x,y+135,x+45,y+195),fill='black',width=4)
        b.center_text(dr,label,(x-160,y+205,x+160,y+305),38)
    for actor,targets in [((230,285),[0,1,6]),((230,1015),[1,2,4]),((1770,285),[2,3,4]),((1770,1015),[4,5,6])]:
        for i in targets:dr.line((actor[0],actor[1],505 if actor[0]<1000 else 1495,192+i*170),fill='#666666',width=2)
    save_figure('uc_overview.png',im)
    flow('activity_design.png',['Mở bản đồ và xác nhận tỷ lệ','Vẽ node, đường và làn theo chiều','Gán destination và lane exits','Kiểm tra cấu trúc, tuyến và hình học','Đặt tín hiệu, camera và nhóm','Lưu kịch bản hợp lệ để thử'],[(3,'Sai: quay lại\nphần thiết kế')])
    flow('activity_record.png',['Kiểm tra camera, timer, schema và output','Bắt đầu phiên ghi với seed/điều kiện','Native thực thi, recorder ghi cost/time','Đạt ranh giới episode hoặc dừng ghi','Đóng recording và công bố chỉ mục','Reset đồng hồ/đội xe; phiên kế tiếp'],[(4,'Lỗi I/O: giữ\nrecording gốc')])
    flow('activity_train.png',['Preflight Native và fingerprint','Demonstration mới / import đúng hợp đồng','Warm start CQL theo cấu hình','Live DDQN, return và replay phân tầng','Greedy validation, chọn best checkpoint','Final test riêng và export đã kiểm tra'],[(4,'Không đưa\nvalidation vào replay')])
    flow('activity_test.png',['Chọn Native, controller và stop rule','Cố định seed, cap và offered demand','Reset và chạy lượt fixed-time','Reset và chạy lượt RL cùng offered demand','Lưu từng snapshot, kể cả lượt partial','Đọc theo cặp và xuất CSV'])
    sequence('sequence_env.png',['Trainer','NativeSession','Runner Native','Recorder'],[(0,1,'khởi tạo cấu hình và seed'),(1,2,'RESET seed'),(2,3,'mở phiên, metadata, trạng thái đầu'),(2,1,'observation + mask + contract'),(1,2,'STEP action đã kiểm tra'),(2,3,'chi phí, duration và boundary'),(2,1,'JSON state/reward/time'),(1,0,'kiểm tra contract rồi dựng return')])
    sequence('sequence_policy.png',['UI / Native','PolicyRuntime','Worker','Controller'],[(0,1,'observation và loại quyết định'),(1,2,'yêu cầu trên pipe đã mở'),(2,1,'điểm số / hành động'),(1,3,'reply đúng epoch và decision kind'),(3,0,'Tg → vàng → Tr đầy đủ'),(0,1,'quan sát mới ở select_green'),(1,3,'lựa chọn xanh hợp lệ'),(3,0,'bật nhóm và reset mốc xanh')])
    sequence('sequence_import.png',['Trainer','Importer','Vùng tạm','Replay gốc'],[(0,1,'yêu cầu nhập lô'),(1,2,'sao container replay và used seeds'),(1,2,'kiểm tra từng phiên / dựng return'),(2,1,'toàn bộ lô hợp lệ'),(1,3,'cam kết containers mới'),(1,0,'số return đã thêm và manifest')])
    sequence('sequence_config.png',['Người dùng','View cấu hình','Bundle I/O','Tài sản'],[(0,1,'Save .traffic và lựa chọn model'),(1,3,'thu map, network, signals và model'),(1,2,'kiểm tra rồi ghi tệp tạm'),(2,1,'thay thế đích thành công'),(0,1,'Load .traffic'),(1,2,'đọc/version/checksum/validate'),(1,3,'chuẩn bị tài sản và thiết lập'),(1,0,'lượt mới paused, time = 0')])
    grid('classes_training.png',[
        'SignalWaitTracker\nupdate(), snapshot(), reset()',
        'HoldSignalController\nbegin(), request(), update(), annotate()',
        'TrainingRecorder\nsample(), transition(), accrue(), close()',
        'TrainingDataset\nbegin(), finish(), cancel()',
        'TrainingEpisodeSequence\nbegin(), next()',
        'TrainingSnapshot\ngroups, lights, mask, time, costs'],links=[(0,1),(0,2),(1,3)])
    flow('road_compile.png',['PNG + NodeGraph + .signals','Kiểm tra IDs, chiều, làn và khai báo exits','Biên dịch DirectedLane và kết nối','Kiểm tra mask, bề rộng và tuyến tới đích','Lập hành trình và xác nhận quỹ đạo','Chèn xe khi có khoảng hở thực'])
    grid('native_tick.png',[
        'Lời gọi ngoài\nví dụ tick(0,1 s)',
        'Chia Native\n10 bước khoảng 0,01 s',
        'Quan sát chung trước di chuyển\npose, speed, leader và approach',
        'Quyết định và quỹ đạo\nbám, rẽ, tín hiệu, admission',
        'Chấp nhận chuyển động cuối\nkiểm tra thân xe và mặt đường',
        'Đồng hồ và thống kê\nchỉ thời gian đã thực sự trôi'],links=[(0,1),(0,2),(1,3),(2,3),(2,4),(3,5),(4,5)])
    grid('features.png',[
        'C giá trị đầu\nqueue_code theo signal_id',
        'C giá trị tiếp\nqueue_age_s cùng thứ tự',
        'Mỗi nhóm: 5 giá trị\nphase, phase_age, Tr, Tg, since-green',
        'Tổng: 2C + 5G\n8 camera, 4 nhóm → 36 inputs'],links=[(0,1),(0,2),(1,3),(2,3)])
    grid('camera_clocks.png',[
        't = 10: camera A = short, age = 0\ncamera B = None, age = 0',
        't = 14: A → moderate, age = 0\nB giữ None, age = 4',
        't = 18: A giữ moderate, age = 4\nB → short, age = 0',
        't = 20: A → None, age = 0\nB giữ short, age = 2'],links=[(0,1),(0,2),(1,3),(2,3)])
    flow('decision_returns.png',['Quyết định có thể điều khiển và hậu quả đầu','Gộp các khoảng chỉ có hành động bắt buộc','Giữ mọi chi phí Tg / vàng / Tr và thời lượng','Tích lũy tới 60 s / 64 decisions / boundary','Flush đuôi; không vượt reset; giữ terminated','Thêm return vào tầng replay tương ứng'])
    grid('checkpoint_assets.png',[
        'Trạng thái đang học\nonline, target, optimizer, replay và RNG',
        'training_state.pt\nresume đầy đủ, model mới nhất',
        'Best validation state\nscore trên các trường hợp cố định',
        'traffic_policy.pt / .onnx\ntriển khai, không optimizer/replay'],links=[(0,1),(0,2),(2,3)])
    grid('configuration_bundle.png',[
        'Geometry nhúng\nPNG, network, signals và scale',
        'Cấu hình\nxe, nhu cầu, timer, camera, view',
        'Model tùy chọn\nweights và companions phù hợp',
        '.traffic versioned bundle\nchecksums, kiểm tra và mở paused',
        'Cần cài trên máy nhận\nPython và package suy luận',
        'Không phải checkpoint physics/học\nkhông đội xe đang chạy hoặc optimizer'],links=[(0,1),(0,2),(1,3),(2,3)])
    grid('evaluation_sets.png',[
        'Training / demonstrations\nseed mới; có thể vào replay',
        'Validation\n10001 / 10002 / 730824140',
        'Chọn best theo cost ratio\nkhông TD loss hoặc % Hold',
        'Final test giữ riêng\n20001 / 20002 / 20003'],links=[(0,1),(1,3),(0,2),(2,3)])
    flow('ui_workflow.png',['Design — roads, nodes, lights, exits','Simulate — Native và vehicles','Train — data, camera và RL controller','Evaluate — Testing và Results','Project — files và configuration'])
    shutil.copy2(ROOT/'Map/4_Lanes.png',ASSETS/'map_4_lanes.png')

CONFIG_HELP={
'project_root':'Root checkout chứa tài sản và build. Bộ tìm runner xác định đúng output theo CMake.',
'output_dir':'Thư mục cho một lượt v2. Dùng thư mục mới khi thay contract; giữ report/checkpoint cùng nhau.',
'map':'PNG tác giả của kịch bản; đi cùng network/signals.',
'nodes':'Mạng .nodes tác giả có điểm sinh, đích, làn và giới hạn đường.',
'signals':'Tệp tín hiệu đúng cặp, gồm camera và nhóm. Calibration runtime được ghi nhất quán.',
'groups':'Chỉ số nhóm từng signal theo ID tăng dần, bắt đầu từ 0. Đây không phải đường dẫn tệp.',
'dataset_dir':'Nguồn raw schema-9 hoặc report/manifest phù hợp; rỗng là mặc định thu mới.',
'resume_checkpoint':'Chỉ checkpoint đầy đủ của trainer v2, không là tệp suy luận cũ.',
'tg_s':'Giây xanh đếm ngược sau khi chấp nhận chuyển, trước vàng.',
'yellow_s':'Giây vàng đầy đủ. Chi phí giao thông vẫn được ghi.',
'tr_s':'Giây all-red sau vàng, tính từ lúc thực sự vào clearance.',
'min_green_s':'Giây phục vụ tối thiểu từ khi nhóm thật sự vào xanh, khác Tg.',
'max_red_s':'Ngưỡng guard đỏ theo giây; 0 tắt can thiệp, không tắt clearance.',
'decision_interval_s':'Khoảng quyết định danh định theo giây mô phỏng; không thay duration thực.',
'group_order':'free cho tập nhóm đủ điều kiện; fixed hạn chế nhóm kế tiếp theo vòng.',
'camera_range_m':'Độ sâu ROI theo mét. Được ghi/nhúng trong trọng số.',
'short_limit_m':'Ngưỡng trên lớp short theo mét; None vẫn lớp 0.',
'moderate_limit_m':'Ngưỡng trên lớp moderate; queue dài hơn thuộc lớp long.',
'meters_per_pixel':'Tỷ lệ vật lý của bản đồ, mét cho một pixel.',
'seed':'Seed cho bộ sinh của nhóm cấu hình tương ứng; traffic và learning có RNG riêng.',
'episode_seconds':'Thời lượng episode demo/training theo giây mô phỏng.',
'min_vehicles':'Cap xe hoạt động nhỏ nhất có thể lấy ở reset, không phải tổng arrivals.',
'max_vehicles':'Cap lớn nhất được lấy cho episode; đọc cùng sparse_probability.',
'sparse_probability':'Xác suất dành riêng lần lấy cap 1–5 trong khoảng cho phép để giữ độ phủ thưa.',
'min_rate':'Cận dưới rate dương tại node, xe/giây; training lấy theo cơ chế riêng.',
'max_rate':'Cận trên rate dương tại node, xe/giây.',
'rate_change_min_s':'Khoảng giây mô phỏng nhỏ nhất trước lần rút lại rate của node.',
'rate_change_max_s':'Khoảng giây mô phỏng lớn nhất trước lần rút lại rate.',
'zero_probability':'Xác suất rate vừa rút là 0, mô tả giai đoạn yên tĩnh.',
'speed_means_m_s':'Vận tốc mong muốn trung bình theo thứ tự Bike, Motorbike, Car, Truck, Bus; m/s.',
'speed_stds_m_s':'Độ lệch chuẩn vận tốc theo cùng thứ tự, m/s.',
'speed_factor_min':'Cận dưới hệ số áp cho mean/std vận tốc của episode.',
'speed_factor_max':'Cận trên hệ số; hai cận bằng nhau tắt biến thiên.',
'road_speed_limit_m_s':'0 giữ giới hạn tác giả; số dương thay giới hạn theo m/s.',
'open_junction_timeout_s':'Thời gian dừng để cleanup vùng giao theo cấu hình mới; removal báo riêng.',
'device':'cpu hoặc cuda khi có; engine Native vẫn chạy CPU.',
'hidden_width':'Chiều biểu diễn nhóm chia sẻ của mạng mới.',
'gamma_per_second':'Chiết khấu theo từng giây, gồm mọi thời gian Tg/vàng/Tr.',
'reward_scale':'Divisor dương cố định cho learning target, khác hệ số vật lý s_wait.',
'learning_rate':'Bước học AdamW cho warm start và DDQN.',
'batch_size':'Số return replay trong một cập nhật gradient.',
'replay_capacity':'Số phần tử tối đa của bộ nhớ vòng được lưu trong checkpoint.',
'replay_warmup':'Số phần tử tối thiểu trước cập nhật live; demo có thể đóng góp.',
'return_horizon_s':'Chân trời tối thiểu theo thời gian quan sát cho multi-step return.',
'return_max_decisions':'Giới hạn số quyết định trong một return; boundary có thể kết thúc sớm.',
'greedy_episode_interval':'Mỗi N episode học chạy greedy trên seed học mới; 0 tắt. Không là validation.',
'priority_alpha':'Số mũ priority bên trong từng tầng; 0 là đều trong tầng.',
'importance_beta_start':'Mức hiệu chỉnh replay ban đầu, tăng dần về 1 theo lịch.',
'tau':'Hệ số soft target update mỗi cập nhật, khác VehicleProfile.tau bám xe.',
'grad_clip':'Giới hạn norm gradient; giá trị/loss không hữu hạn làm dừng có kiểm soát.',
'total_decisions':'Tổng mục tiêu quyết định học; resume coi là ngân sách tổng, không cộng thêm.',
'epsilon_start':'Xác suất khám phá hành động hợp lệ lúc đầu live DDQN.',
'epsilon_end':'Xác suất khám phá cuối; validation greedy luôn bằng 0.',
'epsilon_decay_decisions':'Số quyết định của lịch epsilon và hiệu chỉnh, độc lập tăng tổng budget.',
'demonstration_episodes':'Số demo Native mới. Có thể đặt 0 khi chủ ý thuần online/đã có dữ liệu đúng.',
'demonstration_exploration':'Tỷ lệ random legal action trong demo bên cạnh heuristic.',
'cql_epochs':'Số epoch warm start; 0 bỏ giai đoạn này.',
'cql_alpha':'Phạt bảo thủ nhỏ trong CQL; live DDQN không giữ phạt này.',
'updates_per_decision':'Số cập nhật DDQN cho một quyết định sau warmup.',
'progress_every':'Chu kỳ in/lưu theo quyết định; còn lưu ở các ranh giới khác.',
'validation_seeds':'Seed cố định để chọn checkpoint, dành riêng khỏi replay/import.',
'validation_caps':'Cap tương ứng từng validation seed, theo cùng thứ tự.',
'test_seeds':'Seed cuối chưa dùng để chọn checkpoint.',
'test_caps':'Cap tương ứng final test seeds.',
'seconds':'Thời lượng mỗi case validation/test theo giây mô phỏng.',
'every_decisions':'Mốc validation live; chạy ở episode boundary sau khi vượt mốc.',
'every_cql_epochs':'Khoảng validation CQL, còn gồm epoch đầu/cuối.',
'baseline_green_s':'Phục vụ cơ sở của cyclic demand-aware/heuristic; sau đó vẫn chạy safety timers.',
'request_timeout_s':'Timeout thời gian thực của yêu cầu Native. Không gửi lại STEP bị timeout.',
'show_plots':'Cập nhật hình inline. Tệp graph/CSV/report vẫn lưu theo cơ chế trainer.'}

def config_blocks():
    tree=ast.parse((ROOT/'scripts/native_training_20261210.py').read_text(encoding='utf-8-sig'))
    names={'Paths':'Đường dẫn và tài sản','Signals':'Tín hiệu và camera','Traffic':'Điều kiện giao thông','Learning':'Thuật toán học','Evaluation':'Đánh giá'}
    result=[]
    for cls in tree.body:
        if not isinstance(cls,ast.ClassDef) or cls.name not in names:continue
        result.append(('h3',names[cls.name]))
        rows=[['Tên biến','Mặc định','Ý nghĩa và đơn vị']]
        for stmt in cls.body:
            if not isinstance(stmt,ast.AnnAssign):continue
            key=stmt.target.id;val=stmt.value
            if not isinstance(val,ast.Call):continue
            try:default=repr(ast.literal_eval(val.args[0]))
            except Exception:default=ast.unparse(val.args[0]).replace('str(ROOT / ','str(ROOT / ')
            if key in ['project_root','output_dir','map','nodes','signals']:
                default={'project_root':'ROOT của checkout','output_dir':'build/native-training-12102026/run2-hold-fix','map':'Map/4_Lanes.png','nodes':'Map/4_Lanes.nodes','signals':'Map/4_Lanes.nodes.signals'}[key]
            if key=='device':default='cuda nếu có; nếu không cpu'
            rows.append([cls.name+'.'+key,default,CONFIG_HELP[key]])
        result.append(('table',rows))
    return result

def parse():
    blocks=[]
    for path in sorted(HERE.glob('0[1-4]_*.md')):
        content=path.read_text(encoding='utf-8')
        content=re.sub(r'\[(\d+(?:[,\s–-]+\d+)*)\]',lambda m:'['+m.group(1).replace(' ','\u00a0')+']',content)
        content=re.sub(r' (?=\[\d+(?:[,\s–-]+\d+)*\])','\u00a0',content)
        lines=content.splitlines();i=0
        while i<len(lines):
            line=lines[i].strip()
            if not line:i+=1;continue
            if line.startswith(':::'):
                kind=line[3:];i+=1
                if kind=='config_dictionary':blocks.extend(config_blocks());continue
                if kind in ['toc','figures','tables']:blocks.append((kind,None));continue
                ls=[]
                while i<len(lines) and lines[i].strip():ls.append(lines[i]);i+=1
                blocks.append((kind,'\n'.join(ls)));continue
            if line.startswith('|'):
                rows=[]
                while i<len(lines) and lines[i].strip().startswith('|'):
                    rows.append([s.strip() for s in lines[i].strip().strip('|').split('|')]);i+=1
                blocks.append(('table',rows));continue
            if line.startswith('!['):
                m=re.fullmatch(r'!\[(.*?)\]\((.*?)\)',line);blocks.append(('figure',(m[1],m[2])));i+=1;continue
            if line.startswith('#'):
                depth=len(line)-len(line.lstrip('#'));blocks.append(('h'+str(depth),line[depth:].strip()));i+=1;continue
            if re.match(r'^\d+\. ',line):blocks.append(('li',re.sub(r'^\d+\. ','',line)));i+=1;continue
            p=[line];i+=1
            while i<len(lines) and lines[i].strip() and not lines[i].startswith(('#','|',':::','![')) and not re.match(r'^\d+\. ',lines[i]):p.append(lines[i].strip());i+=1
            blocks.append(('p',' '.join(p)))
    # Stable bookmarks are tied to semantic order, never guessed PDF pages.
    headings=[];figlist=[];tablist=[];chapter='0';count={};last=''
    annotated=[];last_h2=''
    for kind,data in blocks:
        if kind in ['h1','h2','h3']:
            key='exp_sec_'+str(len(headings)+1);headings.append((kind,data,key));data=(data,key)
            title=data[0]
            if kind=='h1':
                m=re.match(r'CHƯƠNG (\d+)',title) or re.match(r'PHỤ LỤC ([A-E])',title)
                chapter=m[1] if m else '0'
            if kind=='h2':last_h2=title
            last=title
        elif kind=='figure':
            cap,name=data;key='exp_fig_'+str(len(figlist)+1);figlist.append((cap,key));data=(cap,name,key)
        elif kind=='table':
            count[chapter]=count.get(chapter,0)+1
            prefix=f'Bảng {chapter}.{count[chapter]}' if chapter!='0' else f'Bảng {count[chapter]}'
            desc=re.sub(r'^(?:\d+(?:\.\d+)*|[A-E]\.\d+)\.\s*','',last)
            uc=re.search(r'UC\d+',last_h2)
            if uc and last in ['Luồng thay thế và lỗi','Luồng ngoại lệ']:desc=uc[0]+': '+desc
            if len(desc)>115:desc=desc[:112]+'…'
            cap=prefix+'. '+desc;key='exp_tab_'+str(len(tablist)+1);tablist.append((cap,key));data=(data,cap,key)
        annotated.append((kind,data))
    return annotated,headings,figlist,tablist

def bookmark(p,name,n):
    st=OxmlElement('w:bookmarkStart');st.set(qn('w:id'),str(n));st.set(qn('w:name'),name)
    en=OxmlElement('w:bookmarkEnd');en.set(qn('w:id'),str(n));p._p.insert(0,st);p._p.append(en)
def field(p,instruction,value='0',size=11):
    el=OxmlElement('w:fldSimple');el.set(qn('w:instr'),instruction)
    r=OxmlElement('w:r');rp=OxmlElement('w:rPr');sz=OxmlElement('w:sz');sz.set(qn('w:val'),str(round(size*2)));rp.append(sz);r.append(rp)
    t=OxmlElement('w:t');t.text=value;r.append(t);el.append(r);p._p.append(el)

def widths_for(rows):
    cols=len(rows[0]);head=rows[0][0]
    if cols==2:return [3.6,12.902] if head=='Thuộc tính' else [5.2,11.302]
    if cols==4:return [4.8,3.6,4.0,4.102]
    if cols==5:return [3.7,2.9,3.5,3.5,2.902]
    if head=='Tên biến':return [5.1,3.0,8.402]
    if head=='Thư mục hoặc tệp':return [6.0,5.2,5.302]
    if head=='Giao diện':return [6.7,4.6,5.202]
    if head in ['Kiểu và trường','Kiểu hoặc trường','Trường hoặc nhóm','Trường CSV snapshot']:return [5.8,5.1,5.602]
    if head=='Trường':return [6.0,3.1,7.402]
    if head=='Tên CTest':return [4.4,9.5,2.602]
    if head=='Mã':return [1.3,7.0,8.202]
    return [4.2,5.7,6.602]

def table(d,rows,widths=None,small=False):
    widths=widths or widths_for(rows)
    t=d.add_table(rows=0,cols=len(rows[0]));t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.autofit=False
    for c,w in zip(t.columns,widths):c.width=Cm(w)
    for i,vals in enumerate(rows):
        row=t.add_row();pr=row._tr.get_or_add_trPr();pr.append(OxmlElement('w:cantSplit'))
        if i==0:pr.append(OxmlElement('w:tblHeader'))
        for j,txt in enumerate(vals):
            cell=row.cells[j];cell.width=Cm(widths[j]);cell.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.TOP
            p=cell.paragraphs[0];pf=p.paragraph_format;pf.first_line_indent=Cm(0);pf.space_after=Pt(0);pf.line_spacing=1.05;p.alignment=WD_ALIGN_PARAGRAPH.LEFT
            pf.keep_with_next=i==0;pf.widow_control=True
            glossary=rows[0][0]=='Ký hiệu'
            b.set_run(p.add_run(str(txt)),10.5 if small else 11 if glossary else 11.5,bold=i==0)
            cp=cell._tc.get_or_add_tcPr();mar=OxmlElement('w:tcMar')
            for edge in ['top','bottom','left','right']:
                e=OxmlElement('w:'+edge);e.set(qn('w:w'),'35' if small or glossary else '60');e.set(qn('w:type'),'dxa');mar.append(e)
            cp.append(mar)
            if i==0:
                sh=OxmlElement('w:shd');sh.set(qn('w:fill'),'EEEEEE');cp.append(sh)
    borders=OxmlElement('w:tblBorders')
    for edge in ['top','bottom','left','right','insideH','insideV']:
        e=OxmlElement('w:'+edge);e.set(qn('w:val'),'single');e.set(qn('w:sz'),'4');e.set(qn('w:color'),'BBBBBB');borders.append(e)
    t._tbl.tblPr.append(borders)
    return t

def navigation(d,entries,table_header):
    rows=[[table_header,'Trang']]+[[text,'0'] for text,key in entries]
    t=table(d,rows,[15.202,1.3],True)
    for row,(title,key) in zip(t.rows[1:],entries):
        p=row.cells[0].paragraphs[0];p.clear()
        link=OxmlElement('w:hyperlink');link.set(qn('w:anchor'),key)
        r=OxmlElement('w:r');rp=OxmlElement('w:rPr');sz=OxmlElement('w:sz');sz.set(qn('w:val'),'21');rp.append(sz);r.append(rp)
        txt=OxmlElement('w:t');txt.text=title;r.append(txt);link.append(r);p._p.append(link)
        p=row.cells[1].paragraphs[0];p.clear();field(p,'PAGEREF '+key+' \\h','0',10.5)
    d.add_paragraph().paragraph_format.space_after=Pt(3)

def author(blocks,heads,figs,tabs):
    d=Document(BASE);body=d._element.body
    start=next(i for i,e in enumerate(body) if ''.join(e.xpath('.//w:t/text()'))=='THÔNG TIN TÀI LIỆU VÀ LỜI MỞ ĐẦU')
    for e in list(body)[start:]:
        if e.tag!=qn('w:sectPr'):body.remove(e)
    # Approved cover, styles and first-page footer remain untouched.
    normal=d.styles['Normal'];pf=normal.paragraph_format
    pf.line_spacing=1.15;pf.space_after=Pt(6);pf.space_before=Pt(0);pf.first_line_indent=Cm(.7);pf.widow_control=True
    normal.font.name='Times New Roman';normal.font.size=Pt(13)
    for name,size in [('Heading 1',13),('Heading 2',13),('Heading 3',13)]:
        s=d.styles[name];s.font.name='Times New Roman';s.font.size=Pt(size);s.font.bold=True
        s.paragraph_format.first_line_indent=Cm(0);s.paragraph_format.keep_with_next=True;s.paragraph_format.space_before=Pt(9);s.paragraph_format.space_after=Pt(6)
    d.styles['Caption'].font.name='Times New Roman';d.styles['Caption'].font.size=Pt(12)
    d.core_properties.title='Hệ thống mô phỏng giao thông và điều khiển đèn bằng học tăng cường — Báo cáo mở rộng'
    d.core_properties.subject='Traffic Lab Native, khảo sát ngày 19/12/2026';d.core_properties.author='';d.core_properties.last_modified_by=''
    first=True;active_num=None;bid=50000;in_refs=False
    for kind,data in blocks:
        if kind!='li':active_num=None
        if kind in ['h1','h2','h3']:
            title,key=data;p=d.add_paragraph(style={'h1':'Heading 1','h2':'Heading 2','h3':'Heading 3'}[kind]);b.set_run(p.add_run(title),13,True)
            if kind=='h1':
                p.alignment=WD_ALIGN_PARAGRAPH.CENTER;p.paragraph_format.page_break_before=not first;first=False
                in_refs=title=='TÀI LIỆU THAM KHẢO'
            else:p.alignment=WD_ALIGN_PARAGRAPH.LEFT
            bookmark(p,key,bid);bid+=1
        elif kind in ['p','li']:
            p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.LEFT if in_refs else WD_ALIGN_PARAGRAPH.JUSTIFY
            pf=p.paragraph_format;pf.widow_control=True
            if in_refs:pf.first_line_indent=Cm(0)
            if kind=='li':
                if active_num is None:active_num=b.new_numbering(d)
                num=d.part.numbering_part.element.find(qn('w:num')+'[@'+qn('w:numId')+'="'+str(active_num)+'"]')
                aid=num.find(qn('w:abstractNumId')).get(qn('w:val'))
                ab=d.part.numbering_part.element.find(qn('w:abstractNum')+'[@'+qn('w:abstractNumId')+'="'+aid+'"]')
                lvl=ab.find(qn('w:lvl'))
                if lvl.find(qn('w:suff')) is None:
                    suffix=OxmlElement('w:suff');suffix.set(qn('w:val'),'space');lvl.append(suffix)
                pf.left_indent=Cm(.55);pf.first_line_indent=Cm(-.55);pf.space_after=Pt(5)
                np=OxmlElement('w:numPr');il=OxmlElement('w:ilvl');il.set(qn('w:val'),'0');ni=OxmlElement('w:numId');ni.set(qn('w:val'),str(active_num));np.extend([il,ni]);p._p.get_or_add_pPr().append(np)
            b.set_run(p.add_run(data),13)
        elif kind=='table':
            rows,cap,key=data;p=d.add_paragraph(style='Caption');p.alignment=WD_ALIGN_PARAGRAPH.CENTER;p.paragraph_format.first_line_indent=Cm(0);p.paragraph_format.keep_with_next=True
            b.set_run(p.add_run(cap),12,italic=True);bookmark(p,key,bid);bid+=1
            table(d,rows);blank=d.add_paragraph();blank.paragraph_format.space_after=Pt(1);blank.paragraph_format.line_spacing=1;b.set_run(blank.add_run(''),2)
        elif kind=='figure':
            cap,file,key=data;path=ASSETS/file;im=Image.open(path);width=16.0
            if im.height/im.width>1.4:width=min(width,20/(im.height/im.width))
            p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.CENTER;p.paragraph_format.first_line_indent=Cm(0);p.paragraph_format.keep_with_next=True;p.paragraph_format.space_after=Pt(2)
            p.add_run().add_picture(str(path),width=Cm(width))
            p=d.add_paragraph(style='Caption');p.alignment=WD_ALIGN_PARAGRAPH.CENTER;p.paragraph_format.first_line_indent=Cm(0);p.paragraph_format.keep_with_next=False
            b.set_run(p.add_run(cap),12,italic=True);bookmark(p,key,bid);bid+=1
        elif kind in ['code','formula']:
            for line in data.splitlines():
                p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.LEFT;pf=p.paragraph_format;pf.first_line_indent=Cm(0);pf.left_indent=Cm(.3);pf.space_after=Pt(1);pf.line_spacing=1.05
                run=p.add_run(line);b.set_run(run,10.5 if kind=='code' else 12,bold=kind=='formula')
                if kind=='code':run.font.name='Consolas';run._r.get_or_add_rPr().get_or_add_rFonts().set(qn('w:ascii'),'Consolas');run._r.rPr.rFonts.set(qn('w:hAnsi'),'Consolas')
            d.add_paragraph().paragraph_format.space_after=Pt(2)
        elif kind=='toc':
            entries=[(title,key) for k,title,key in heads if k in ['h1','h2'] and title not in ['MỤC LỤC','DANH MỤC HÌNH VÀ BẢNG']]
            navigation(d,entries,'Nội dung')
        elif kind=='figures':
            p=d.add_paragraph(style='Heading 2');p.add_run('Danh mục hình');navigation(d,figs,'Hình')
        elif kind=='tables':
            p=d.add_paragraph(style='Heading 2');p.add_run('Danh mục bảng');navigation(d,tabs,'Bảng')
    up=d.settings.element.find(qn('w:updateFields'))
    if up is None:up=OxmlElement('w:updateFields');d.settings.element.append(up)
    up.set(qn('w:val'),'true')
    # Drop only assets no longer referenced by the expanded body/approved cover.
    rns='http://schemas.openxmlformats.org/officeDocument/2006/relationships'
    used={v for e in d.part.element.iter() for k,v in e.attrib.items() if k.startswith('{'+rns+'}')}
    for rel in list(d.part.rels.values()):
        if rel.reltype.rsplit('/',1)[-1] in ['image','hyperlink'] and rel.rId not in used:d.part.drop_rel(rel.rId)
    d.save(DOCX)
    (HERE/'navigation.json').write_text(json.dumps({'headings':heads,'figures':figs,'tables':tabs},ensure_ascii=False,indent=2),encoding='utf-8')

def export_pdf():
    iteration=str(time.time_ns())
    target=HERE/'native-pdf'/iteration;target.mkdir(parents=True,exist_ok=True)
    result=subprocess.run([str(SOFFICE),'-env:UserInstallation='+ (HERE/'lo-final-profile'/iteration).as_uri(),'--headless','--convert-to','pdf','--outdir',str(target),str(DOCX)],capture_output=True,text=True,encoding='utf-8',errors='replace',timeout=180)
    (HERE/'native-export.log').write_text(result.stdout+'\n'+result.stderr,encoding='utf-8')
    if result.returncode:raise RuntimeError(result.stdout+result.stderr)
    native=target/(DOCX.stem+'.pdf')
    if not native.exists():raise RuntimeError('Native DOCX export did not produce a PDF')
    (HERE/'native_pdf_path.txt').write_text(str(native),encoding='utf-8')
    # Preserve the exact approved cover in the PDF while all body pages come
    # from the actual DOCX pagination and rendering.
    native_reader=PdfReader(native);approved=PdfReader(BASE_PDF)
    assert 'LỜI MỞ ĐẦU' in native_reader.pages[1].extract_text()
    writer=PdfWriter();writer.add_page(approved.pages[0])
    for page in native_reader.pages[1:]:writer.add_page(page)
    def copy_outline(items,parent=None):
        previous=None
        for item in items:
            if isinstance(item,list):copy_outline(item,previous)
            else:previous=writer.add_outline_item(item.title,native_reader.get_destination_page_number(item),parent=parent)
    copy_outline(native_reader.outline)
    writer.add_metadata({'/Title':'Traffic Lab Native — Báo cáo mở rộng','/Author':''})
    with PDF.open('wb') as f:writer.write(f)
    return native

def render_all():
    p=pdfium.PdfDocument(str(PDF));reader=PdfReader(PDF)
    for i in range(len(p)):p[i].render(scale=1.35).to_pil().save(RENDER/f'page-{i+1:03}.png')
    for start in range(0,len(p),6):
        sheet=Image.new('RGB',(1500,3180),'#dddddd');dr=ImageDraw.Draw(sheet)
        for n in range(start,min(start+6,len(p))):
            im=Image.open(RENDER/f'page-{n+1:03}.png');im.thumbnail((720,1015));x=(n-start)%2*750+(750-im.width)//2;y=(n-start)//2*1060+30
            sheet.paste(im,(x,y));dr.text((x,y-26),f'Trang {n+1}',font=b.font(22),fill='black')
        sheet.save(RENDER/f'contact-{start+1:03}.png')
    texts=[page.extract_text() or '' for page in reader.pages]
    (HERE/'pdf-text.txt').write_text('\n'.join(f'=== PAGE {i+1} ===\n'+t for i,t in enumerate(texts)),encoding='utf-8')
    for phrase in ['native-20261210-v2','UC16','8/8','PHỤ LỤC E','training_reward_profile']:
        if phrase not in '\n'.join(texts) and phrase!='training_reward_profile':raise AssertionError(phrase)
    result={'pages':len(p),'words':sum(len(t.split()) for t in texts),'figures':len(FIGS),'tables':len(TABS),'headings':len(HEADS),'docx_bytes':DOCX.stat().st_size,'pdf_bytes':PDF.stat().st_size,'native_render':True,'cover':'Exact approved KMA PDF cover; approved native DOCX cover elements retained'}
    (HERE/'qa.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False,indent=2))

def source_manifest():
    files=['README.md','AGENTS.md','CmakeLists.txt']
    files.extend(str(p.relative_to(ROOT)) for p in (ROOT/'docs').glob('*.md'))
    files.extend(['src/TrainingData.cpp','src/TrainingRunner.cpp','src/CarFollowing.cpp','src/SimulationResults.cpp','src/ConfigurationBundle.cpp','src/NodeGraph.cpp','src/TrafficFlow.cpp','include/traffic/TrainingData.hpp','include/traffic/NodeGraph.hpp','include/traffic/Simulation.hpp','include/traffic/TrainingEpisodes.hpp','include/traffic/TrainingDataset.hpp','include/traffic/SimulationTesting.hpp','include/traffic/SimulationResults.hpp','include/traffic/PolicyRuntime.hpp','scripts/native_training_20261210.py','scripts/native_runner.py','scripts/camera_observations.py','scripts/classification_notebook.py','scripts/export_notebook_weights.py','scripts/traffic_rl_env.py'])
    manifest={name:hashlib.sha256((ROOT/name).read_bytes()).hexdigest() for name in files}
    (HERE/'source_manifest.json').write_text(json.dumps(manifest,indent=2),encoding='utf-8')

if __name__=='__main__':
    source_manifest();figures();BLOCKS,HEADS,FIGS,TABS=parse()
    (HERE/'content-counts.json').write_text(json.dumps({'body_words':sum(len(str(v).split()) for k,v in BLOCKS),'headings':len(HEADS),'figures':len(FIGS),'tables':len(TABS)},indent=2))
    author(BLOCKS,HEADS,FIGS,TABS);export_pdf();render_all()
