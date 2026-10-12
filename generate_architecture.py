"""Render ROS 2 package/node architecture with editable diagrams.net PNG metadata."""
from pathlib import Path
from urllib.parse import quote, unquote
import math
import xml.etree.ElementTree as ET
from PIL import Image, ImageDraw, ImageFont, PngImagePlugin

ROOT=Path(__file__).resolve().parent
W,H,S=2600,2280,2
COLORS={'panel':('#bdccd7','#6d889d'),'package':('#eee4f3','#a580b5'),
        'node':('#dff0da','#89b976'),'interface':('#fff3b9','#cbb252'),
        'existing':('#deedff','#80a9d4'),'hardware':('#fff4e5','#dfa145'),
        'plain':('#ffffff','#536273')}
mx=ET.Element('mxfile',host='app.diagrams.net',version='26.0.0')
diagram=ET.SubElement(mx,'diagram',id='cablebot',name='System Architecture')
model=ET.SubElement(diagram,'mxGraphModel',page='1',pageScale='1',pageWidth=str(W),pageHeight=str(H),grid='1',gridSize='10')
root=ET.SubElement(model,'root')
ET.SubElement(root,'mxCell',id='0')
ET.SubElement(root,'mxCell',id='1',parent='0')
shapes,edges,nodes=[],[],{}

def shape(id,x,y,w,h,label,kind='interface',size=22,ellipse=False,parent='1',top=False,border=True):
    fill,stroke=COLORS[kind]
    style=f'whiteSpace=wrap;html=0;fontFamily=Arial;fontSize={size};fontColor=#344354;fillColor={fill};strokeColor={stroke};strokeWidth=1.5;'
    style+='ellipse;' if ellipse else 'rounded=1;arcSize=8;'
    if top: style+='verticalAlign=top;spacingTop=16;'
    if kind=='panel': style+='align=left;spacingLeft=20;'
    if not border: style+='fillColor=none;strokeColor=none;'
    c=ET.SubElement(root,'mxCell',id=id,value=label,style=style,vertex='1',parent=parent)
    px,py=nodes[parent][:2] if parent in nodes else (0,0)
    ET.SubElement(c,'mxGeometry',x=str(x-px),y=str(y-py),width=str(w),height=str(h),attrib={'as':'geometry'})
    nodes[id]=(x,y,w,h)
    shapes.append((id,x,y,w,h,label,kind,size,ellipse,top,border))

def panel(id,x,y,w,h,title): shape(id,x,y,w,h,title,'panel',25,top=True)
def package(id,x,y,name,node,existing=False,w=270):
    shape(id,x,y,w,275,'PACKAGE\n'+name,'existing' if existing else 'package',21,top=True)
    shape(id+'_node',x+(w-190)/2,y+75,190,190,'NODE\n'+node,'node',22,ellipse=True,parent=id)
    return id+'_node'
def port(id,x,y,w,label): shape(id,x,y,w,85,label,'interface',22)
def anchor(id,side):
    x,y,w,h=nodes[id]
    return {'t':(x+w/2,y),'b':(x+w/2,y+h),'l':(x,y+h/2),'r':(x+w,y+h/2)}[side]
def edge(a,b,sa='r',sb='l',via=(),dashed=False,both=False):
    p=[anchor(a,sa),*via,anchor(b,sb)]
    edges.append((p,dashed,both))
    coords={'t':(.5,0),'b':(.5,1),'l':(0,.5),'r':(1,.5)}
    sx,sy=coords[sa]; tx,ty=coords[sb]
    style=f'edgeStyle=orthogonalEdgeStyle;rounded=0;html=0;strokeColor=#566575;strokeWidth=1.5;endArrow=block;endFill=1;dashed={int(dashed)};exitX={sx};exitY={sy};entryX={tx};entryY={ty};'
    if both: style+='startArrow=block;startFill=1;'
    c=ET.SubElement(root,'mxCell',id=f'edge_{len(edges)}',style=style,edge='1',parent='1',source=a,target=b)
    g=ET.SubElement(c,'mxGeometry',relative='1',attrib={'as':'geometry'})
    if via:
        ar=ET.SubElement(g,'Array',attrib={'as':'points'})
        for x,y in via: ET.SubElement(ar,'mxPoint',x=str(x),y=str(y))

shape('title',25,15,1500,55,'UR5e CABLE MANIPULATION SYSTEM','plain',38,border=False)
shape('subtitle',25,75,1500,45,'ROS 2  |  MoveIt 2  |  YOLOv26  |  USB-C, USB-A and Ethernet','plain',26,border=False)
for i,(kind,label) in enumerate([('package','Package'),('node','Node'),('interface','Topic / service / action'),('existing','Existing package'),('hardware','Hardware')]):
    if kind=='node':
        shape('legend_node',650,135,45,45,'','node',21,ellipse=True)
        shape('legend_node_label',700,135,120,45,'Node','plain',21,border=False)
    else:
        shape('legend_'+kind,35+i*500,135,460,45,label,kind,21)
panel('perception_panel',25,210,1620,715,'PERCEPTION')
panel('frames_panel',1680,210,895,715,'STATIC FRAMES & ROBOT TF')
panel('mission_panel',25,960,2550,440,'INTERFACE, TASK CONTROL & VERIFICATION')
panel('motion_panel',25,1435,2550,695,'MANIPULATION & HARDWARE CONTROL')

shape('webcam',65,405,170,80,'Webcam','hardware')
wc=package('webcam_pkg',285,275,'webcam_pkg','webcam',w=240)
port('webcam_image',565,403,260,'TOPICS\n/webcam/image_raw\n/webcam/camera_info')
pl=package('port_pkg',885,275,'port_perception_pkg','port_locator',w=290)
port('port_pose',1250,403,310,'TOPIC\n/port_pose')
shape('port_desc',865,555,330,48,'PC fixture + female port pose','plain',18,border=False)
edge('webcam',wc,dashed=True)
edge(wc,'webcam_image')
edge('webcam_image',pl)
edge(pl,'port_pose')
shape('depth_cam',65,735,170,80,'RGB-D\ncamera','hardware')
dc=package('depth_pkg',285,605,'depth_camera_pkg','depth_camera',w=240)
port('depth_images',565,728,260,'TOPICS\n/rgb/image + /depth\n/camera_info')
cp=package('cable_pkg',885,605,'cable_perception_pkg','cable_pose\nestimator',w=290)
port('cable_pose',1250,733,310,'TOPIC\n/cable_pose')
shape('cable_desc',860,879,350,30,'YOLOv26 + depth + pose estimation','plain',18,border=False)
edge('depth_cam',dc,dashed=True)
edge(dc,'depth_images')
edge('depth_images',cp)
edge(cp,'cable_pose')

shape('frame_config',1720,275,270,95,'Configuration file\nPC and port transforms\nCamera / tool calibration','hardware',20)
fr=package('frames_pkg',1720,425,'static_frames_pkg','static_frames',w=270)
port('tfstatic',2050,550,260,'TOPIC\n/tf_static')
shape('tf_consumers',2350,480,190,225,'NODES\nport_locator\ncable_pose\nestimator\nmanipulation\ncontroller','node',20)
edge('frame_config',fr,'b','t')
edge(fr,'tfstatic')
edge('tfstatic','tf_consumers')
shape('rsp',1720,785,270,80,'robot_state_publisher','existing',21)
port('tf',2050,783,260,'TOPIC\n/tf')
edge('rsp','tf')
edge('tf','tf_consumers','r','b',via=[(2445,825)])
shape('tf_note',2020,285,510,125,'Fixed PC / port frames: /tf_static\nRobot joints: /tf\nCamera on wrist: calibrated tool-to-camera TF','plain',20,border=False)

ui=package('ui_pkg',65,1030,'ui_pkg','task_ui',w=230)
port('execute_task',350,1158,240,'ACTION\n/execute_task')
mission=package('mission_pkg',650,1030,'mission_pkg','mission\ncontroller',w=290)
port('manipulate',1030,1158,280,'ACTION\n/manipulate_cable')
manip=package('manip_pkg',1400,1030,'manipulation_pkg','manipulation\ncontroller',w=300)
port('verify_service',1790,1158,280,'SERVICE\n/verify_connection')
verify=package('verify_pkg',2160,1030,'verification_pkg','connection\nverifier',w=310)
for a,b in [(ui,'execute_task'),('execute_task',mission),(mission,'manipulate'),('manipulate',manip),(manip,'verify_service'),('verify_service',verify)]: edge(a,b,both=True)
edge('port_pose',manip,'b','t',via=[(1405,570),(1605,570),(1605,1010),(1550,1010)])
edge('cable_pose',manip,'b','t',via=[(1405,890),(1575,890),(1575,1010),(1550,1010)])
port('task_status',360,1300,230,'TOPIC\n/task_status')
edge(mission,'task_status','b','r',via=[(795,1342)])
edge('task_status',ui,'l','b',via=[(180,1342)])
shape('verify_note',2110,1330,410,40,'Visual seating; optional electrical check','plain',18,border=False)

shape('moveit',80,1650,250,100,'MoveIt 2\nmove_group','existing',26)
port('trajectory',420,1658,280,'ACTION\n/follow_joint_trajectory')
arm=package('ur_driver',785,1530,'UR driver + ros2_control','trajectory\ncontroller',existing=True,w=320)
shape('robot',790,2000,310,85,'UR5e arm\nJoint encoders + TCP F/T','hardware',22)
port('arm_feedback',790,1850,310,'TOPICS\n/joint_states\n/tcp_wrench')
edge('moveit','trajectory',both=True)
edge('trajectory',arm,both=True)
edge(arm,'robot','b','t',via=[(1130,1795),(1130,1960),(945,1960)],dashed=True,both=True)
edge(arm,'arm_feedback','b','t')
port('gripper_action',1240,1658,280,'ACTION\n/gripper_command')
grip=package('gripper_pkg',1630,1530,'gripper_control_pkg','gripper\ncontroller',w=310)
shape('gripper_hw',1615,2000,340,85,'Double rack-and-pinion gripper\nMCU + motor driver + motor','hardware',21)
shape('grip_sensor',2040,2000,450,85,'Proposed grasp feedback\nJaw position + current / force sensor','hardware',21)
port('gripper_state',2050,1658,310,'TOPIC\n/gripper_state')
edge('gripper_action',grip,both=True)
edge(grip,'gripper_hw','b','t',dashed=True)
edge('grip_sensor',grip,'t','b',via=[(2265,1950),(1820,1950),(1820,1830),(1785,1830)],dashed=True)
edge(grip,'gripper_state')
edge('gripper_state',verify,'t','b',via=[(2205,1470),(2315,1470)])
edge('arm_feedback',verify,'r','b',via=[(2475,1892),(2475,1450),(2315,1450)])
edge(manip,'moveit','b','t',via=[(1550,1418),(205,1418)])
edge(manip,'gripper_action','b','t',via=[(1550,1490),(1380,1490)])
shape('moveit_note',55,1810,650,110,'Motion planning and collision checking\nApproach, grasp, alignment, insertion / removal\nExecution feedback returns through the action','plain',21,border=False)
shape('joint_tf_note',90,1990,610,85,'/joint_states also feeds robot_state_publisher\nTF topics are shared by perception and MoveIt 2','plain',20,border=False)
shape('sequence',30,2150,2540,55,'TASK SEQUENCE: locate → estimate pose → approach and grasp → align → insert / remove → verify','plain',24,border=False)
shape('retry',30,2205,2540,35,'Verified: complete   |   Failed: retreat, re-estimate pose and retry within a set limit','plain',21,border=False)
shape('foot',30,2245,2540,30,'Solid arrows: ROS 2 interfaces / software calls   •   Dashed arrows: hardware communication   •   Interface and custom package names are proposed','plain',19,border=False)

image=Image.new('RGB',(W*S,H*S),'white')
draw=ImageDraw.Draw(image)
def font(size,bold=False): return ImageFont.truetype('C:/Windows/Fonts/arialbd.ttf' if bold else 'C:/Windows/Fonts/arial.ttf',size*S)
def render_shape(item):
    id,x,y,w,h,label,kind,size,ellipse,top,border=item
    fill,stroke=COLORS[kind]
    rect=(x*S,y*S,(x+w)*S,(y+h)*S)
    if border:
        if ellipse: draw.ellipse(rect,fill=fill,outline=stroke,width=2*S)
        else: draw.rounded_rectangle(rect,radius=14*S,fill=fill,outline=stroke,width=2*S)
    lines=label.split('\n'); gap=size+7
    cy=y+23 if top else y+h/2-(len(lines)-1)*gap/2
    for i,line in enumerate(lines):
        f=font(size,i>0 if ellipse else i==0)
        assert draw.textlength(line,font=f)<(w-12)*S,(id,line)
        draw.text(((x+20 if kind=='panel' else x+w/2)*S,(cy+i*gap)*S),line,font=f,fill='#344354',anchor='lm' if kind=='panel' else 'mm')
for item in shapes:
    if item[6]=='panel' or item[9]: render_shape(item)
def arrow(end,prev):
    a=math.atan2(end[1]-prev[1],end[0]-prev[0])
    tri=[end,(end[0]-12*math.cos(a-.42),end[1]-12*math.sin(a-.42)),(end[0]-12*math.cos(a+.42),end[1]-12*math.sin(a+.42))]
    draw.polygon([(x*S,y*S) for x,y in tri],fill='#566575')
for p,dashed,both in edges:
    for a,b in zip(p,p[1:]):
        length=math.dist(a,b)
        if not length: continue
        if dashed:
            for t in range(0,int(length),15):
                u=min(t+8,length)
                coords=[((a[0]+(b[0]-a[0])*v/length)*S,(a[1]+(b[1]-a[1])*v/length)*S) for v in (t,u)]
                draw.line(coords,fill='#566575',width=2*S)
        else: draw.line([(x*S,y*S) for x,y in (a,b)],fill='#566575',width=2*S)
    arrow(p[-1],p[-2])
    if both: arrow(p[0],p[1])
for item in shapes:
    if item[6]!='panel' and not item[9]: render_shape(item)
xml=ET.tostring(mx,encoding='unicode')
(ROOT/'system_architecture.drawio').write_text(xml,encoding='utf-8')
meta=PngImagePlugin.PngInfo(); meta.add_text('mxfile',quote(xml,safe=''))
image.save(ROOT/'system_architecture.drawio.png',pnginfo=meta)
image.resize((W,H),Image.Resampling.LANCZOS).save(ROOT/'system_architecture_preview.png')
with Image.open(ROOT/'system_architecture.drawio.png') as check:
    embedded=ET.fromstring(unquote(check.info['mxfile']))
    assert embedded.tag=='mxfile'
    assert len(embedded.findall('.//mxCell'))==len(root)
    assert all(c.get('parent')!='1' for c in embedded.findall('.//mxCell') if c.get('id','').endswith('_node') and c.get('id')!='legend_node')
print(f'Validated {W*S} x {H*S} PNG; {len(root)} editable cells; nodes nested inside their packages.')
