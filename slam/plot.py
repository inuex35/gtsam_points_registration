from PIL import Image,ImageDraw,ImageFont
import struct
def read(name):
    return [tuple(map(float,l.split())) for l in open(name+'.xy')]
gt,odom,slam=map(read,['gt','odom','slam'])
im=Image.new('RGB',(1400,1060),'#101c29')
d=ImageDraw.Draw(im)
def text(x,y,s,size,color='#edf3fb'):
    d.text((x,y),s,font=ImageFont.truetype('DejaVuSans.ttf',size),fill=color)
x,y=zip(*gt)
cx,cy=(max(x)+min(x))/2,(max(y)+min(y))/2
scale=min(1360/(max(x)-min(x)+70),880/(max(y)-min(y)+70))
def pix(p):
    return (700+(p[0]-cx)*scale,578-(p[1]-cy)*scale)
with open('map.ply','rb') as f:
    for p in struct.iter_unpack('<fff',f.read().split(b'end_header\n',1)[1]):
        a,b=pix(p)
        if b>115:d.point((a,b),fill='#526979')
for j,(path,c,label) in enumerate([(gt,'#ffffff','KITTI reference'),(odom,'#ff965b','Odometry'),(slam,'#28e0bc','SLAM')]):
    d.line([pix(p) for p in path],fill=c,width=3)
    a=40+260*j
    d.line((a,88,a+30,88),fill=c,width=4)
    text(a+43,75,label,20,c)
text(38,19,'slam   /   KITTI 07',34)
text(1010,31,f'{len(gt):,} LiDAR frames  ·  Top view',21)
d.line((45,1010,45+20*scale,1010),fill='white',width=4)
text(45,978,'20 m',19)
im.save('map.png')
im.resize((700,530)).save('preview.png')
