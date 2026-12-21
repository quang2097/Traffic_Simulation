from pathlib import Path
import re, json, math, copy, hashlib, sys
from xml.sax.saxutils import escape
from PIL import Image, ImageDraw, ImageFont
from docx import Document
from docx.shared import Cm, Pt
from docx.enum.text import WD_ALIGN_PARAGRAPH
from docx.enum.table import WD_TABLE_ALIGNMENT, WD_CELL_VERTICAL_ALIGNMENT
from docx.enum.style import WD_STYLE_TYPE
from docx.oxml import OxmlElement
from docx.oxml.ns import qn
from docx.parts.numbering import NumberingPart
from docx.opc.packuri import PackURI
from docx.opc.constants import CONTENT_TYPE as CT, RELATIONSHIP_TYPE as RT
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_CENTER, TA_JUSTIFY, TA_LEFT
from reportlab.platypus import Paragraph, Table, TableStyle, Image as RLImage, Spacer
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.utils import ImageReader
import pypdfium2 as pdfium
from pypdf import PdfReader
from lxml import etree

sys.stdout.reconfigure(encoding='utf-8')
HERE=Path(__file__).resolve().parent
OUT=HERE.parent
REFERENCE=Path(r'D:\whateveraboutit\web_java\code\Bao_cao_KMA.docx')
DOCX=OUT/'Bao_cao_he_thong_mo_phong_giao_thong.docx'
PDF=OUT/'Bao_cao_he_thong_mo_phong_giao_thong.pdf'
FONTS=Path('C:/Windows/Fonts')
for name,file in [('TNR','times.ttf'),('TNR-Bold','timesbd.ttf'),('TNR-Italic','timesi.ttf'),('TNR-BoldItalic','timesbi.ttf')]:
    pdfmetrics.registerFont(TTFont(name,str(FONTS/file)))
pdfmetrics.registerFontFamily('TNR',normal='TNR',bold='TNR-Bold',italic='TNR-Italic',boldItalic='TNR-BoldItalic')

def font(size=32,bold=False):return ImageFont.truetype(str(FONTS/('timesbd.ttf' if bold else 'times.ttf')),size)
def wrap(s,maxw,ft):
    result=[]
    for para in s.split('\n'):
        line=''
        for word in para.split():
            probe=(line+' '+word).strip()
            if ft.getlength(probe)>maxw and line:result.append(line);line=word
            else:line=probe
        result.append(line)
    return result
def figure(name,w,h):
    im=Image.new('RGB',(w,h),'white');return im,ImageDraw.Draw(im)
def center_text(dr,s,box,size=30,bold=False):
    x1,y1,x2,y2=box;ft=font(size,bold);lines=wrap(s,x2-x1-28,ft);lineh=size*1.20
    y=(y1+y2-len(lines)*lineh)/2
    for t in lines:
        dr.text(((x1+x2-ft.getlength(t))/2,y),t,font=ft,fill='#101010');y+=lineh
def box(dr,coords,text,size=30,bold=False,fill='white',ellipse=False):
    if ellipse:dr.ellipse(coords,fill=fill,outline='#202020',width=3)
    else:dr.rounded_rectangle(coords,radius=16,fill=fill,outline='#202020',width=3)
    center_text(dr,text,coords,size,bold)
def arrow(dr,start,end,label=None,size=25):
    dr.line([start,end],fill='#303030',width=3)
    a=math.atan2(end[1]-start[1],end[0]-start[0]);r=14
    pts=[end,(end[0]-r*math.cos(a-.45),end[1]-r*math.sin(a-.45)),(end[0]-r*math.cos(a+.45),end[1]-r*math.sin(a+.45))]
    dr.polygon(pts,fill='#303030')
    if label:
        ft=font(size);x=(start[0]+end[0])/2-ft.getlength(label)/2;y=(start[1]+end[1])/2-size-7
        bb=dr.textbbox((x,y),label,font=ft);dr.rectangle((bb[0]-4,bb[1]-3,bb[2]+4,bb[3]+3),fill='white');dr.text((x,y),label,font=ft,fill='black')
def actor(dr,x,y,label):
    dr.ellipse((x-18,y,x+18,y+36),outline='black',width=3);dr.line((x,y+36,x,y+100),fill='black',width=3)
    dr.line((x-35,y+60,x+35,y+60),fill='black',width=3)
    dr.line((x,y+100,x-30,y+145),fill='black',width=3);dr.line((x,y+100,x+30,y+145),fill='black',width=3)
    center_text(dr,label,(x-120,y+155,x+120,y+245),26)
def save(im,name):im.save(HERE/name)

def diagrams():
    im,d=figure('usecases',1500,850)
    d.rounded_rectangle((310,30,1190,810),radius=12,outline='black',width=3)
    center_text(d,'TRAFFIC LAB',(500,32,1000,95),30,True)
    actor(d,140,170,'Người thiết kế\nvà vận hành');actor(d,1360,395,'Người huấn luyện\nvà đánh giá')
    labels=['UC01  Thiết kế và lưu kịch bản','UC02  Chạy Native và lịch cố định','UC03  Thu thập dữ liệu','UC04  Huấn luyện chính sách','UC05  Nạp mô hình điều khiển','UC06  So sánh và lưu kết quả']
    for i,label in enumerate(labels):
        y=112+i*111;box(d,(430,y,1070,y+76),label,29,ellipse=True)
        if i in [0,1,2,4]:d.line((180,230,430,y+38),fill='#555555',width=2)
        if i in [2,3,4,5]:d.line((1320,455,1070,y+38),fill='#555555',width=2)
    save(im,'usecases.png')

    im,d=figure('activity',1500,1010)
    steps=[(70,40,680,140,'Kiểm tra mạng, camera, timer và runner'),(70,205,680,305,'Thu demonstration / nhập dữ liệu thô hợp lệ'),(70,370,680,470,'Warm start CQL trên dữ liệu hiện hành'),(70,535,680,635,'Native DDQN và replay phân tầng'),(70,700,680,800,'Greedy validation trên seed dành riêng'),(70,865,680,965,'Chọn mô hình tốt nhất → final test → export')]
    for x1,y1,x2,y2,t in steps:box(d,(x1,y1,x2,y2),t,29)
    for i in range(len(steps)-1):arrow(d,(375,steps[i][3]),(375,steps[i+1][1]))
    box(d,(870,45,1440,195),'Các hợp đồng phải khớp:\nschema 9, camera v4, late_green_v1, V3',30,fill='#f3f3f3')
    box(d,(870,315,1440,475),'Lưu training_state.pt\nMô hình mới nhất, optimizer, replay, RNG',30)
    box(d,(870,600,1440,760),'Validation và final test\nkhông đi vào replay',30,fill='#f3f3f3')
    box(d,(870,845,1440,965),'Mô hình triển khai:\nbản tốt nhất theo validation',30)
    arrow(d,(680,585),(870,400),'checkpoint',24)
    arrow(d,(680,750),(870,680))
    arrow(d,(680,915),(870,905))
    save(im,'activity.png')

    im,d=figure('sequence',1600,1050)
    xs=[140,465,790,1115,1450]
    for x,t in zip(xs,['Native / UI','PolicyRuntime','Worker Python','Controller','Đèn tín hiệu']):
        box(d,(x-125,25,x+125,108),t,27,True)
        for y in range(110,1010,22):d.line((x,y,x,y+10),fill='#999999',width=2)
    messages=[(0,1,180,'observation + loại quyết định'),(1,2,275,'yêu cầu suy luận'),(2,1,370,'điểm số / hành động'),(1,3,465,'kiểm tra ngữ cảnh, áp dụng yêu cầu'),(3,4,560,'Tg → vàng → Tr đầy đủ'),(3,0,670,'select_green sau Tr, nếu free / unforced'),(0,1,775,'quan sát mới để chọn xanh'),(1,3,875,'đích xanh hợp lệ'),(3,4,970,'kích hoạt nhóm; đặt mốc xanh')]
    for a,b,y,t in messages:arrow(d,(xs[a],y),(xs[b],y),t,25)
    save(im,'sequence.png')

    im,d=figure('architecture',1500,930)
    boxes=[((60,35,710,155),'Desktop C++\nImGui, Win32, OpenGL'),((850,35,1440,155),'Python notebook mới\nnative_training_20261210.py'),((60,275,710,435),'Lõi Native dùng chung\nSimulation, mạng đường, chuyển động'),((850,275,1440,435),'traffic_training\nMôi trường Native không giao diện'),((60,555,710,715),'Tracker + HoldSignalController\nQuan sát, mask, Tg / vàng / Tr'),((850,555,1440,715),'Dataset + checkpoint + export\nJSONL, CSV, TorchScript, ONNX'),((60,805,710,915),'PolicyRuntime + worker\nSuy luận mô hình đã chọn'),((850,805,1440,915),'Testing + Results\nSo sánh Native và xuất CSV')]
    for coords,t in boxes:box(d,coords,t,31)
    arrow(d,(385,155),(385,275));arrow(d,(1145,155),(1145,275),'điều khiển',24)
    arrow(d,(850,355),(710,355),'dùng chung',24)
    arrow(d,(385,435),(385,555));arrow(d,(1145,435),(1145,555))
    arrow(d,(710,635),(850,635),'ghi dữ liệu',24)
    arrow(d,(850,695),(710,845),'trọng số',24)
    arrow(d,(385,805),(385,715),'hành động',24)
    arrow(d,(710,860),(850,860),'kết quả',24)
    save(im,'architecture.png')

    im,d=figure('domain',1500,860)
    specs=[((45,35,460,175),'RoadNetwork\nNode, Road, Lane'),((550,35,965,175),'LaneConnection\nNguồn → đích, ưu tiên'),((1055,35,1460,175),'Entity / Vehicle\nKiểu xe, tuyến, đích'),((45,350,460,490),'SignalGroup\nNhiều đầu đèn cùng phục vụ'),((550,350,965,490),'SignalRegion / Camera\nsignal_id, group, ROI'),((1055,350,1460,490),'Observation\nLớp, tuổi lớp, trạng thái nhóm'),((45,665,460,805),'Episode / Session\nSeed, metadata, ranh giới'),((550,665,965,805),'Transition\ns, a, mask, reward, duration'),((1055,665,1460,805),'ModelContract\nFeature, camera, controller')]
    for co,t in specs:box(d,co,t,28)
    for a,b,label in [((460,105),(550,105),'có'),((965,105),(1055,105),'định tuyến'),((250,175),(250,350),'gắn đèn'),((460,420),(550,420),'ánh xạ'),((965,420),(1055,420),'đo'),((250,490),(250,665),'ghi theo phiên'),((460,735),(550,735),'chứa'),((1260,490),(960,665),'trước / sau'),((965,735),(1055,735),'diễn giải')]:arrow(d,a,b,label,23)
    save(im,'domain.png')

    im,d=figure('signals',1500,760)
    top=[(35,70,335,205,'Xanh phục vụ\nđủ min-green'),(420,70,720,205,'Tg\nvẫn xanh'),(805,70,1105,205,'Vàng\nđủ thời lượng'),(1170,70,1470,205,'Tr\ntất cả đỏ')]
    for x1,y1,x2,y2,t in top:box(d,(x1,y1,x2,y2),t,31)
    for a,b in [((335,138),(420,138)),((720,138),(805,138)),((1105,138),(1170,138))]:arrow(d,a,b)
    box(d,(820,390,1450,530),'Free order, unforced:\nselect_green bằng hàng chờ mới',30)
    box(d,(70,390,685,530),'Fixed order hoặc forced:\nphục vụ đích đã quy định',30)
    arrow(d,(1320,205),(1125,390),'sau Tr',24)
    arrow(d,(1270,205),(450,390),'nhánh ràng buộc',24)
    box(d,(480,635,1050,745),'Nhóm được chọn thực sự vào xanh',30)
    arrow(d,(1130,530),(950,635));arrow(d,(380,530),(580,635))
    d.line([(480,690),(25,690),(25,235),(185,235)],fill='#555555',width=2);arrow(d,(185,235),(185,205))
    save(im,'signals.png')

    im,d=figure('network',1500,840)
    specs=[((40,35,1460,145),'2C + 5G đầu vào: lớp camera, tuổi lớp, pha, timer và lịch sử xanh'),((40,245,690,385),'Camera encoder dùng chung\none-hot lớp + tuổi lớp log'),((820,245,1460,385),'Trạng thái nhóm\npha, tuổi pha, timer, lịch sử xanh'),((40,485,690,625),'Deep Sets trong từng nhóm\ntrung bình camera + số lượng / tỷ lệ có xe'),((820,485,1460,625),'Group encoder + attention\nngữ cảnh các nhóm cạnh tranh'),((240,725,1260,825),'Dueling heads → mask hợp lệ → G điểm nhóm và Hold')]
    for co,t in specs:box(d,co,t,30)
    arrow(d,(375,145),(375,245));arrow(d,(1140,145),(1140,245));arrow(d,(375,385),(375,485));arrow(d,(1140,385),(1140,485));arrow(d,(690,555),(820,555));arrow(d,(1140,625),(950,725))
    save(im,'network.png')

def parse():
    txt=(HERE/'report.md').read_text(encoding='utf-8')
    txt=re.sub(r'\[(\d+(?:[,\s–-]+\d+)*)\]',lambda m:'['+m.group(1).replace(' ','\u00a0')+']',txt)
    txt=re.sub(r' (?=\[\d+(?:[,\s–-]+\d+)*\])','\u00a0',txt)
    chunks=txt.split(':::page')
    pages=[]
    for ch in chunks:
        lines=ch.strip().splitlines();blocks=[];i=0
        while i<len(lines):
            line=lines[i].strip()
            if not line:i+=1;continue
            if line==':::cover':
                blocks.append(('cover',[x.strip() for x in lines[i+1:] if x.strip()]));break
            if line==':::toc':blocks.append(('toc',None));i+=1;continue
            if line==':::test_summary':
                summary='Ngày 19/12/2026, bảy target kiểm tra được biên dịch lại từ checkout khảo sát, cấu hình Release. CTest chạy tuần tự: tg_training, max_red_training, group_order, camera_observations, late_selection, configuration_bundle và training_data. Kết quả: 7/7 vượt qua, 0 thất bại; tổng thời gian thực do CTest ghi là 1,32 giây. Không chạy SUMO, UI smoke hoặc huấn luyện dài trong đợt kiểm tra này.'
                blocks.append(('p',summary));i+=1;continue
            if line in [':::code',':::formula']:
                kind=line[3:];ls=[];i+=1
                while i<len(lines) and lines[i].strip():ls.append(lines[i]);i+=1
                blocks.append((kind,'\n'.join(ls)));continue
            if line.startswith('|'):
                rows=[]
                while i<len(lines) and lines[i].strip().startswith('|'):
                    rows.append([c.strip() for c in lines[i].strip().strip('|').split('|')]);i+=1
                blocks.append(('table',rows));continue
            if line.startswith('!['):
                m=re.match(r'!\[(.*?)\]\((.*?)\)',line);blocks.append(('figure',(m.group(1),m.group(2))));i+=1;continue
            if line.startswith('# '):blocks.append(('h1',line[2:]));i+=1;continue
            if line.startswith('## '):blocks.append(('h2',line[3:]));i+=1;continue
            if re.match(r'^\d+\. ',line):blocks.append(('li',line));i+=1;continue
            para=[line];i+=1
            while i<len(lines) and lines[i].strip() and not lines[i].startswith(('#','|',':::','![')) and not re.match(r'^\d+\. ',lines[i]):para.append(lines[i].strip());i+=1
            blocks.append(('p',' '.join(para)))
        pages.append(blocks)
    return pages

def make_toc(pages):
    entries=[]
    for number,blocks in enumerate(pages,1):
        for kind,data in blocks:
            if kind=='h1' and number!=3:entries.append((0,data,number))
            elif kind=='h2' and re.match(r'^\d+\.\d+\.',data):entries.append((1,data,number))
    return entries

def set_run(run,size=13,bold=None,italic=None):
    run.font.name='Times New Roman';run.font.size=Pt(size)
    if bold is not None:run.bold=bold
    if italic is not None:run.italic=italic
    for k in ['ascii','hAnsi','eastAsia','cs']:run._r.get_or_add_rPr().get_or_add_rFonts().set(qn('w:'+k),'Times New Roman')

def anchor(page,title):return 'sec_'+str(page)+'_'+hashlib.md5(title.encode('utf-8')).hexdigest()[:10]

def new_numbering(d):
    if not any(rel.reltype==RT.NUMBERING for rel in d.part.rels.values()):
        part=NumberingPart(PackURI('/word/numbering.xml'),CT.WML_NUMBERING,copy.deepcopy(Document().part.numbering_part.element),d.part.package)
        d.part.relate_to(part,RT.NUMBERING)
    root=d.part.numbering_part.element
    aid=max([int(e.get(qn('w:abstractNumId'))) for e in root.findall(qn('w:abstractNum'))]+[-1])+1
    nid=max([int(e.get(qn('w:numId'))) for e in root.findall(qn('w:num'))]+[0])+1
    ab=OxmlElement('w:abstractNum');ab.set(qn('w:abstractNumId'),str(aid))
    lvl=OxmlElement('w:lvl');lvl.set(qn('w:ilvl'),'0')
    for tag,val in [('start','1'),('numFmt','decimal'),('lvlText','%1.'),('lvlJc','left')]:
        el=OxmlElement('w:'+tag);el.set(qn('w:val'),val);lvl.append(el)
    ab.append(lvl);root.append(ab)
    num=OxmlElement('w:num');num.set(qn('w:numId'),str(nid));a=OxmlElement('w:abstractNumId');a.set(qn('w:val'),str(aid));num.append(a);root.append(num)
    return nid

def style_doc(d):
    for sn in ['Normal','Title','Heading 1','Heading 2','Heading 3','Caption','Footer']:
        if sn not in d.styles:d.styles.add_style(sn,WD_STYLE_TYPE.PARAGRAPH)
        s=d.styles[sn];s.font.name='Times New Roman';s.font.size=Pt(13);s.font.color.rgb=None
        rf=s.element.get_or_add_rPr().get_or_add_rFonts()
        for k in ['ascii','hAnsi','eastAsia','cs']:rf.set(qn('w:'+k),'Times New Roman')
        for key in ['asciiTheme','hAnsiTheme','eastAsiaTheme','cstheme']:
            if qn('w:'+key) in rf.attrib:del rf.attrib[qn('w:'+key)]
        pf=s.paragraph_format;pf.line_spacing=1.15;pf.space_before=Pt(0);pf.space_after=Pt(6);pf.first_line_indent=Cm(0)
        pf.widow_control=True
    for sn in ['Heading 1','Heading 2','Heading 3']:
        d.styles[sn].font.bold=True;d.styles[sn].paragraph_format.keep_with_next=True
        d.styles[sn].paragraph_format.space_before=Pt(7)
    d.styles['Heading 1'].paragraph_format.alignment=WD_ALIGN_PARAGRAPH.CENTER
    d.styles['Normal'].paragraph_format.alignment=WD_ALIGN_PARAGRAPH.JUSTIFY
    d.styles['Caption'].font.italic=True;d.styles['Caption'].font.size=Pt(12)
    for sn in ['Title','Heading 1','Heading 2','Heading 3']:
        for pb in d.styles[sn].element.xpath('./w:pPr/w:pBdr'):pb.getparent().remove(pb)
    s=d.sections[0];s.page_width=Cm(21.001);s.page_height=Cm(29.7);s.top_margin=Cm(2);s.bottom_margin=Cm(2);s.left_margin=Cm(2.499);s.right_margin=Cm(2);s.header_distance=Cm(1.27);s.footer_distance=Cm(.801)
    for part in [s.header,s.footer]:
        for p in list(part.paragraphs):
            for node in list(p._p):
                if node.tag!=qn('w:pPr'):p._p.remove(node)
    p=s.footer.paragraphs[0];p.alignment=WD_ALIGN_PARAGRAPH.RIGHT
    f=OxmlElement('w:fldSimple');f.set(qn('w:instr'),'PAGE');p._p.append(f)
    s.different_first_page_header_footer=True
    for part in [s.first_page_header,s.first_page_footer]:
        for p in list(part.paragraphs):p.clear()
    for border in s._sectPr.findall(qn('w:pgBorders')):s._sectPr.remove(border)

def word_table(d,rows,widths=None):
    t=d.add_table(rows=1,cols=len(rows[0]));t.alignment=WD_TABLE_ALIGNMENT.CENTER;t.autofit=False
    width=16.502
    if widths is None:
        if rows[0][0]=='Nhóm kiểm tra':widths=[3.1,6.0,7.402]
        elif rows[0][0]=='Thư mục / tệp':widths=[7.0,9.502]
        elif rows[0][0]=='Trường':widths=[5.6,10.902]
    if widths is None:
        if len(rows[0])==2:widths=[5.0,11.502]
        elif len(rows[0])==3:widths=[3.6,5.0,7.902]
        else:widths=[width/len(rows[0])]*len(rows[0])
    for i,w in enumerate(widths):t.columns[i].width=Cm(w)
    for ri,vals in enumerate(rows):
        cells=t.rows[0].cells if ri==0 else t.add_row().cells
        for ci,text in enumerate(vals):
            c=cells[ci];c.width=Cm(widths[ci]);c.vertical_alignment=WD_CELL_VERTICAL_ALIGNMENT.TOP
            p=c.paragraphs[0];p.alignment=WD_ALIGN_PARAGRAPH.LEFT;p.paragraph_format.line_spacing=1.08;p.paragraph_format.space_after=Pt(1)
            set_run(p.add_run(text),11.5,bold=ri==0)
            cp=c._tc.get_or_add_tcPr();m=OxmlElement('w:tcMar')
            for edge in ['top','left','bottom','right']:
                el=OxmlElement('w:'+edge);el.set(qn('w:w'),'70');el.set(qn('w:type'),'dxa');m.append(el)
            cp.append(m)
            if ri==0:
                sh=OxmlElement('w:shd');sh.set(qn('w:fill'),'EEEEEE');cp.append(sh)
        trp=t.rows[ri]._tr.get_or_add_trPr();cant=OxmlElement('w:cantSplit');trp.append(cant)
        if ri==0:trp.append(OxmlElement('w:tblHeader'))
    tp=t._tbl.tblPr;b=OxmlElement('w:tblBorders')
    for edge in ['top','left','bottom','right','insideH','insideV']:
        e=OxmlElement('w:'+edge);e.set(qn('w:val'),'single');e.set(qn('w:sz'),'4');e.set(qn('w:color'),'A6A6A6');b.append(e)
    tp.append(b)
    p=d.add_paragraph();p.paragraph_format.space_after=Pt(0);p.paragraph_format.line_spacing=1;p.paragraph_format.space_before=Pt(0);set_run(p.add_run(''),2)
    return t

def build_docx(pages,toc):
    d=Document(REFERENCE)
    for el in list(d._element.body):
        if el.tag!=qn('w:sectPr'):d._element.body.remove(el)
    style_doc(d)
    d.core_properties.title='Hệ thống mô phỏng giao thông và điều khiển đèn tín hiệu bằng học tăng cường'
    d.core_properties.subject='Traffic Lab Native — mô tả hệ thống hiện tại ngày 19/12/2026'
    d.core_properties.author='';d.core_properties.last_modified_by='';d.core_properties.comments=''
    for attr in ['keywords','category','identifier','content_status','version']:setattr(d.core_properties,attr,'')
    for pageno,blocks in enumerate(pages,1):
        if pageno>1:d.add_page_break()
        active_num=None
        for kind,data in blocks:
            if kind!='li':active_num=None
            if kind=='cover':
                for ix,text in enumerate(data):
                    p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.CENTER
                    pf=p.paragraph_format;pf.first_line_indent=Cm(0);pf.keep_with_next=True
                    pf.space_before=Pt([45,80,8,27,65,12,12,100][ix]);pf.space_after=Pt(0)
                    set_run(p.add_run(text),[14,20,16,18,14,13,12,14][ix],bold=ix in [0,1,2,3,7])
            elif kind in ['h1','h2']:
                p=d.add_paragraph(style='Heading 1' if kind=='h1' else 'Heading 2');set_run(p.add_run(data),13,True)
                p.paragraph_format.keep_with_next=True
                bm=OxmlElement('w:bookmarkStart');bm.set(qn('w:id'),str(pageno*100+len(d.paragraphs)));bm.set(qn('w:name'),anchor(pageno,data));p._p.insert(0,bm)
                end=OxmlElement('w:bookmarkEnd');end.set(qn('w:id'),bm.get(qn('w:id')));p._p.append(end)
            elif kind=='p' or kind=='li':
                p=d.add_paragraph();p.paragraph_format.first_line_indent=Cm(.7 if kind=='p' else 0)
                if pageno==32:p.alignment=WD_ALIGN_PARAGRAPH.LEFT;p.paragraph_format.first_line_indent=Cm(0)
                if kind=='li':
                    if active_num is None:active_num=new_numbering(d)
                    p.paragraph_format.left_indent=Cm(.5);p.paragraph_format.first_line_indent=Cm(-.5);p.paragraph_format.space_after=Pt(5)
                    np=OxmlElement('w:numPr');il=OxmlElement('w:ilvl');il.set(qn('w:val'),'0');ni=OxmlElement('w:numId');ni.set(qn('w:val'),str(active_num));np.append(il);np.append(ni);p._p.get_or_add_pPr().append(np)
                set_run(p.add_run(re.sub(r'^\d+\. ','',data) if kind=='li' else data))
            elif kind=='table':word_table(d,data)
            elif kind in ['formula','code']:
                for line in data.splitlines():
                    p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.LEFT;p.paragraph_format.left_indent=Cm(.35);p.paragraph_format.space_after=Pt(1);p.paragraph_format.line_spacing=1.05
                    set_run(p.add_run(line),11 if kind=='code' else 12,bold=kind=='formula')
                d.add_paragraph().paragraph_format.space_after=Pt(2)
            elif kind=='figure':
                caption,path=data;im=Image.open(HERE/path);targetw=16.0
                p=d.add_paragraph();p.alignment=WD_ALIGN_PARAGRAPH.CENTER;p.paragraph_format.space_after=Pt(3);p.paragraph_format.keep_with_next=True
                p.add_run().add_picture(str(HERE/path),width=Cm(targetw))
                cp=d.add_paragraph(style='Caption');cp.alignment=WD_ALIGN_PARAGRAPH.CENTER;set_run(cp.add_run(caption),12,italic=True)
            elif kind=='toc':
                rows=[['Nội dung','Trang']]+[[('    ' if level else '')+title,str(n)] for level,title,n in toc]
                t=word_table(d,rows,[15.2,1.302])
                for ri,row in enumerate(t.rows):
                    for c in row.cells:
                        for p in c.paragraphs:
                            p.paragraph_format.space_after=Pt(0);p.paragraph_format.line_spacing=1
                            for r in p.runs:set_run(r,10.3,bold=ri==0 or (ri>0 and toc[ri-1][0]==0))
                    if ri>0:
                        level,title,number=toc[ri-1];key=anchor(number,title)
                        p=row.cells[0].paragraphs[0]
                        for r in list(p.runs):p._p.remove(r._r)
                        link=OxmlElement('w:hyperlink');link.set(qn('w:anchor'),key)
                        run=OxmlElement('w:r');rpr=OxmlElement('w:rPr');rf=OxmlElement('w:rFonts');rf.set(qn('w:ascii'),'Times New Roman');rf.set(qn('w:hAnsi'),'Times New Roman');rpr.append(rf)
                        sz=OxmlElement('w:sz');sz.set(qn('w:val'),'21');rpr.append(sz)
                        if level==0:rpr.append(OxmlElement('w:b'))
                        run.append(rpr);txt=OxmlElement('w:t');txt.text=title;run.append(txt);link.append(run);p._p.append(link)
                        p=row.cells[1].paragraphs[0]
                        for r in list(p.runs):p._p.remove(r._r)
                        field=OxmlElement('w:fldSimple');field.set(qn('w:instr'),'PAGEREF '+key+' \\h')
                        rr=OxmlElement('w:r');rp=OxmlElement('w:rPr');sz=OxmlElement('w:sz');sz.set(qn('w:val'),'21');rp.append(sz);rr.append(rp)
                        tt=OxmlElement('w:t');tt.text=str(number);rr.append(tt);field.append(rr);p._p.append(field)
    settings=d.settings.element
    for el in settings.findall(qn('w:updateFields')):settings.remove(el)
    up=OxmlElement('w:updateFields');up.set(qn('w:val'),'true');settings.append(up)
    # Retain the reference's styles/page geometry, remove obsolete source assets.
    rns='http://schemas.openxmlformats.org/officeDocument/2006/relationships'
    for part in [d.part]+[s.header.part for s in d.sections]+[s.footer.part for s in d.sections]+[s.first_page_header.part for s in d.sections]+[s.first_page_footer.part for s in d.sections]:
        used={v for el in part.element.iter() for k,v in el.attrib.items() if k.startswith('{'+rns+'}')}
        for rel in list(part.rels.values()):
            typ=rel.reltype.rsplit('/',1)[-1]
            if typ in ['image','hyperlink','chart','oleObject','package'] and rel.rId not in used:part.drop_rel(rel.rId)
            if typ in ['comments','commentsExtended','commentsIds','people','footnotes','endnotes','customXml']:part.drop_rel(rel.rId)
    for rel in list(d.part.rels.values()):
        if rel.reltype.endswith('/fontTable'):
            part=rel.target_part;root=etree.fromstring(part.blob)
            for el in list(root.iter()):
                if etree.QName(el).localname.startswith('embed'):el.getparent().remove(el)
            part._blob=etree.tostring(root,xml_declaration=True,encoding='UTF-8',standalone=True)
            for rid in list(part.rels):part.drop_rel(rid)
    for rel in list(d.part.package.rels.values()):
        if rel.reltype.endswith('/thumbnail') or rel.reltype.endswith('/custom-properties'):d.part.package.rels.pop(rel.rId)
    d.save(DOCX)

PAGE_W=21.001*72/2.54;PAGE_H=29.7*72/2.54
LEFT=2.499*72/2.54;RIGHT=2*72/2.54;TOP=2*72/2.54;BOTTOM=2*72/2.54
TEXT_W=PAGE_W-LEFT-RIGHT
ST={
    'p':ParagraphStyle('body',fontName='TNR',fontSize=13,leading=14.95,alignment=TA_JUSTIFY,firstLineIndent=.7*72/2.54,spaceAfter=6),
    'li':ParagraphStyle('list',fontName='TNR',fontSize=13,leading=14.95,leftIndent=10,spaceAfter=5),
    'h1':ParagraphStyle('h1',fontName='TNR-Bold',fontSize=13,leading=15.2,alignment=TA_CENTER,spaceBefore=7,spaceAfter=8),
    'h2':ParagraphStyle('h2',fontName='TNR-Bold',fontSize=13,leading=15.2,spaceBefore=7,spaceAfter=6),
    'cell':ParagraphStyle('cell',fontName='TNR',fontSize=11.5,leading=12.4,alignment=TA_LEFT),
    'headcell':ParagraphStyle('headcell',fontName='TNR-Bold',fontSize=11.5,leading=12.4),
    'caption':ParagraphStyle('caption',fontName='TNR-Italic',fontSize=12,leading=13.8,alignment=TA_CENTER,spaceAfter=8),
    'code':ParagraphStyle('code',fontName='TNR',fontSize=11,leading=12.0,leftIndent=10,spaceAfter=1),
    'formula':ParagraphStyle('formula',fontName='TNR-Bold',fontSize=12,leading=13.2,leftIndent=10,spaceAfter=1)
}

def rl_table(rows,toc=False,toc_entries=None):
    if toc:widths=[15.2*72/2.54,1.302*72/2.54]
    elif rows[0][0]=='Nhóm kiểm tra':widths=[x*72/2.54 for x in [3.1,6.0,7.402]]
    elif rows[0][0]=='Thư mục / tệp':widths=[x*72/2.54 for x in [7.0,9.502]]
    elif rows[0][0]=='Trường':widths=[x*72/2.54 for x in [5.6,10.902]]
    elif len(rows[0])==2:widths=[5*72/2.54,11.502*72/2.54]
    elif len(rows[0])==3:widths=[3.6*72/2.54,5*72/2.54,7.902*72/2.54]
    else:widths=[TEXT_W/len(rows[0])]*len(rows[0])
    data=[]
    for ri,row in enumerate(rows):
        ls=[]
        for ci,txt in enumerate(row):
            s=copy.copy(ST['headcell' if ri==0 else 'cell'])
            if toc:
                s.fontSize=10.3;s.leading=10.5
                if ri>0 and toc_entries[ri-1][0]==0:s.fontName='TNR-Bold'
                if ri>0 and toc_entries[ri-1][0]==1:s.leftIndent=8
            ls.append(Paragraph(escape(txt),s))
        data.append(ls)
    t=Table(data,colWidths=widths,hAlign='LEFT')
    t.setStyle(TableStyle([('GRID',(0,0),(-1,-1),.35,colors.HexColor('#A6A6A6')),('BACKGROUND',(0,0),(-1,0),colors.HexColor('#EEEEEE')),('VALIGN',(0,0),(-1,-1),'TOP'),('LEFTPADDING',(0,0),(-1,-1),3.5),('RIGHTPADDING',(0,0),(-1,-1),3.5),('TOPPADDING',(0,0),(-1,-1),2.3 if not toc else 1.8),('BOTTOMPADDING',(0,0),(-1,-1),2.3 if not toc else 1.8)]))
    return t

def pdf_blocks(pages,toc):
    # The saved DOCX and PDF use the same paragraphs, table grids and original diagrams.
    cv=Canvas(str(PDF),pagesize=(PAGE_W,PAGE_H))
    cv.setTitle('Traffic Lab Native — Báo cáo hệ thống hiện tại');cv.setAuthor('')
    metrics=[]
    for n,blocks in enumerate(pages,1):
        if blocks and blocks[0][0]=='cover':
            cv.setStrokeColor(colors.black);cv.setLineWidth(.7);cv.rect(LEFT-12,TOP-10,TEXT_W+24,PAGE_H-TOP-BOTTOM+20)
            data=blocks[0][1]
            specs=[(730,14,'TNR-Bold'),(625,20,'TNR-Bold'),(580,16,'TNR-Bold'),(510,18,'TNR-Bold'),(405,14,'TNR'),(373,13,'TNR'),(335,12,'TNR-Italic'),(145,14,'TNR-Bold')]
            for text,(y,size,name) in zip(data,specs):
                st=ParagraphStyle('cover',fontName=name,fontSize=size,leading=size*1.2,alignment=TA_CENTER)
                p=Paragraph(escape(text),st);_,h=p.wrap(TEXT_W-15,100);p.drawOn(cv,LEFT+7,y-h)
            metrics.append({'page':n,'used_pt':650,'available_pt':PAGE_H-TOP-BOTTOM});cv.showPage();continue
        flow=[]
        for kind,data in blocks:
            if kind in ['p','li','h1','h2']:
                style=ST[kind]
                if n==32 and kind=='p':style=copy.copy(style);style.alignment=TA_LEFT;style.firstLineIndent=0
                flow.append(Paragraph(escape(data),style))
            elif kind=='table':flow.extend([rl_table(data),Spacer(1,7)])
            elif kind=='figure':
                caption,path=data;im=Image.open(HERE/path);w=16*72/2.54;h=w*im.height/im.width
                flow.extend([RLImage(str(HERE/path),width=w,height=h),Spacer(1,3),Paragraph(escape(caption),ST['caption'])])
            elif kind in ['code','formula']:
                for line in data.splitlines():flow.append(Paragraph(escape(line).replace('  ','&nbsp;&nbsp;'),ST[kind]))
                flow.append(Spacer(1,6))
            elif kind=='toc':flow.append(rl_table([['Nội dung','Trang']]+[[t,str(k)] for _,t,k in toc],True,toc))
        total=0;dims=[]
        for el in flow:
            w,h=el.wrap(TEXT_W,10000)
            before=getattr(el,'getSpaceBefore',lambda:0)();after=getattr(el,'getSpaceAfter',lambda:0)()
            dims.append((el,h,before,after));total+=h+before+after
        available=PAGE_H-TOP-BOTTOM
        metrics.append({'page':n,'used_pt':round(total,1),'available_pt':round(available,1)})
        if total>available:raise ValueError(f'Page {n} overflow: {total:.1f} > {available:.1f}')
        y=PAGE_H-TOP
        for el,h,before,after in dims:
            y-=before+h;el.drawOn(cv,LEFT,y);y-=after
        cv.setFont('TNR',12);cv.drawRightString(PAGE_W-RIGHT,22,str(n))
        cv.showPage()
    cv.save();(HERE/'layout_metrics.json').write_text(json.dumps(metrics,indent=2),encoding='utf-8')

def render():
    rd=PdfReader(PDF);p=pdfium.PdfDocument(str(PDF));dest=HERE/'rendered';dest.mkdir(exist_ok=True)
    for i in range(len(p)):
        p[i].render(scale=1.5).to_pil().save(dest/f'page-{i+1:02}.png')
    # Small contact sheets aid comparison; full page images are retained for inspection.
    for start in range(0,len(p),8):
        sheet=Image.new('RGB',(1200,1700),'#dddddd');dr=ImageDraw.Draw(sheet)
        for j in range(start,min(start+8,len(p))):
            im=Image.open(dest/f'page-{j+1:02}.png');im.thumbnail((570,390))
            x=(j-start)%2*600+(600-im.width)//2;y=(j-start)//2*425+24
            sheet.paste(im,(x,y));dr.text((x,y-22),f'Trang {j+1}',font=font(20),fill='black')
        sheet.save(dest/f'contact-{start+1:02}.png')
    text='\n'.join(pg.extract_text() or '' for pg in rd.pages)
    (HERE/'final_pdf_text.txt').write_text(text,encoding='utf-8')
    assert len(rd.pages)==len(PAGES)
    for phrase in ['native-20261210-v2','adaptiveWaitScaleSeconds','7/7','select_green','PHỤ LỤC D']:
        assert phrase in text,phrase
    assert 'Market Chain' not in text
    result={'pages':len(rd.pages),'docx_bytes':DOCX.stat().st_size,'pdf_bytes':PDF.stat().st_size,'source_sha256':hashlib.sha256(REFERENCE.read_bytes()).hexdigest(),'words':len(text.split()),'review_note':'All PDF pages rendered for visual review; native Word/LibreOffice pagination unavailable on host.'}
    (HERE/'qa.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8');print(json.dumps(result,ensure_ascii=False,indent=2))

if __name__=='__main__':
    diagrams();PAGES=parse();TOC=make_toc(PAGES)
    # The contents page contains major sections and chapter subsections only.
    TOC=[x for x in TOC if x[2]!=4 or x[0]==0]
    print('Pages',len(PAGES),'TOC rows',len(TOC))
    build_docx(PAGES,TOC);pdf_blocks(PAGES,TOC);render()
