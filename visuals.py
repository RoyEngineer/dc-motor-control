"""Render figures and a silent walkthrough from study.m output."""
from PIL import Image, ImageDraw, ImageFont
import csv, subprocess, os

def read(name):
    with open(name+'.csv') as file:
        return list(csv.DictReader(file))
def col(rows,key):
    return [float(x[key]) for x in rows]
def font(n,b=False):
    return ImageFont.truetype(os.getenv('FONT_BOLD' if b else 'FONT_REGULAR', 'arialbd.ttf' if b else 'arial.ttf'),n)
ink='#142f48'
colors=['#1162ad','#bb410c','#008170']
labels=['PID','PSO-PID','MPC']

def plot(s,key,lo,hi,title,unit,start=0,end=600):
    rows=read(s)[start:end]
    im=Image.new('RGB',(1500,700),'white'); d=ImageDraw.Draw(im)
    d.text((30,20),title,font=font(48,True),fill=ink)
    for j,c in enumerate(colors):
        x=833+j*215
        d.line((x,54,x+55,54),c,8)
        d.text((x+64,32),labels[j],font=font(33,True),fill=c)
    for j in range(6):
        y=575-j*88
        d.line((145,y,1460,y),'#d8e0e5',3)
        d.text((130,y),f'{lo+(hi-lo)*j/5:g}',anchor='rm',font=font(36),fill=ink)
    for j in range(7):
        x=145+j*1315/6
        d.text((x,593),f'{(start+(end-start)*j/6)/100:g}',anchor='mt',font=font(36),fill=ink)
    d.text((800,649),'Time (s)',anchor='mt',font=font(37),fill=ink)
    for name,c in list(zip(['PID','PSO','MPC'],colors))[::-1]:
        vals=col(rows,key+name)
        assert min(vals)>=lo and max(vals)<=hi,(min(vals),max(vals))
        d.line([(145+j*1315/len(rows),575-440*(v-lo)/(hi-lo)) for j,v in enumerate(vals)],c,6)
    im.save(unit+'.png')
plot('S02','',0,1.5,'Speed (rad/s)','load')
plot('S04','u',0,20,'Applied voltage (V)','noise',200,260)
plot('S01','',0,1.25,'Speed (rad/s)','step',0,120)
plot('S03','',0,1.25,'Speed (rad/s)','tracking')
plot('S07','',0,1.25,'Speed (rad/s)','limit',0,180)
plot('S10','',0,1.5,'Speed (rad/s)','combined')
scenes=[
('Nominal step','step','A 1 rad/s command with a 24 V supply','PSO-PID enters the 2% band at 0.44 s. PID takes 0.49 s and MPC takes 0.84 s.'),
('Load rejection','load','An opposing torque acts from 2 to 4 s','This is the PSO training case. Removing the load produces a second transient.'),
('Changing target','tracking','The target oscillates at 0.6 Hz','PSO-PID cuts integrated absolute error by 39% relative to PID on this trajectory.'),
('Limited voltage','limit','The supply drops from 24 V to 12 V across tests','The three errors differ by less than 1%. All controllers spend time at the voltage limit.'),
('Sensor noise','noise','A close look at 0.6 s of steady operation','The orange trace moves most. Over 100 runs, median voltage variation nearly doubles vs PID.'),
('Combined stress','combined','Higher resistance and inertia, noise, delay and load','PSO-PID has the lowest error here. Test current limits and hardware before choosing a drive.')]
if __name__=='__main__':
    proc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','10','-i','-','-c:v','libx264','-threads','3','-pix_fmt','yuv420p','-movflags','+faststart','demo.mp4'],stdin=subprocess.PIPE)
    for j,(title,file,sub,cap) in enumerate(scenes):
        frame=Image.new('RGB',(1280,720),ink); d=ImageDraw.Draw(frame)
        d.text((48,20),title,font=font(42,True),fill='white')
        d.text((48,78),sub,font=font(26),fill='#96e3da')
        d.text((1230,34),f'DC MOTOR    /    {j+1:02}    /    06',anchor='rt',font=font(20,True),fill='white')
        frame.paste(Image.open(file+'.png').resize((1080,504)),(100,125))
        d.text((640,670),cap,anchor='mm',font=font(23),fill='white')
        for k in range(200):
            f=frame.copy(); draw=ImageDraw.Draw(f)
            x=int(205+946*min(1,k/155))
            if k<155: draw.rectangle((x,211,1158,541),fill='#eef3f6')
            draw.rectangle((0,714,1280*(j+k/200)/6,720),fill='#68d1bf')
            proc.stdin.write(f.tobytes())
    proc.stdin.close()
    assert proc.wait()==0
