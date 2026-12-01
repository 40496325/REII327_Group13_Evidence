from PIL import Image, ImageDraw, ImageFont
B="/mnt/user-data/uploads/Design-Material/Increment 4/crane_rig_IDF/main/"
def lines(f,a,b): return open(B+f).read().splitlines()[a-1:b]
import glob
mono=ImageFont.truetype(glob.glob('/usr/share/fonts/**/DejaVuSansMono.ttf',recursive=True)[0],26)
bold=ImageFont.truetype(glob.glob('/usr/share/fonts/**/DejaVuSans-Bold.ttf',recursive=True)[0],28)
panels=[("(a) Lost-link timer — rf_link.c radio_task()", lines("rf_link.c",718,726)),
        ("(b) Table 34 pre-loaded as the ACK payload — rf_link.c", lines("rf_link.c",161,177)),
        ("(c) E-stop input, 20 ms debounce — safety/estop.c", lines("safety/estop.c",20,37)),
        ("(d) Auto sequence state switch — auto_seq.c", lines("auto_seq.c",265,290))]
imgs=[]
for t,l in panels:
    ind=min(len(x)-len(x.lstrip()) for x in l if x.strip())
    l=[x[ind:][:78] for x in l]
    W=1700; H=70+32*len(l)+20
    im=Image.new('RGB',(W,H),'#F4F4F4'); d=ImageDraw.Draw(im)
    d.text((16,14),t,font=bold,fill='#1f4e79')
    for i,x in enumerate(l): d.text((16,62+32*i),x,font=mono,fill='black')
    imgs.append(im)
col1=imgs[:2]; col2=imgs[2:]
h=max(sum(i.height for i in col1),sum(i.height for i in col2))+12
comp=Image.new('RGB',(2*1700+20,h),'white')
for x,col in ((0,col1),(1720,col2)):
    y=0
    for i in col: comp.paste(i,(x,y)); y+=i.height+12
comp.save('fig/fig12_code.png'); print(comp.size)
