"""Vector figures from the recorded motor traces and an optional silent demo."""
import csv
import os
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont
from reportlab.pdfgen.canvas import Canvas
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont

font = os.getenv('FONT_REGULAR', 'C:/Windows/Fonts/times.ttf')
pdfmetrics.registerFont(TTFont('TimesNR', font))
styles = [('PID', 'PID', '#154884', [4, 1.7]),
          ('PSO', 'PSO-PID', '#a53617', []),
          ('MPC', 'MPC', '#111111', [5, 1.5, 1, 1.5])]
W, H = 252, 139
left, right, bottom, top = 33, 245, 26, 121

def plot(case, name, end, step, ymax, dy, start=0):
    voltage = name == 'noise'
    with open(case+'.csv') as stream:
        rows = [row for row in csv.DictReader(stream) if start <= float(row['t']) <= end]
    c = Canvas(name+'.pdf', pagesize=(W,H), invariant=1)
    c.setTitle('DC motor | '+name)
    c.setFont('TimesNR', 9)
    X = lambda t: left + (right-left)*(t-start)/(end-start)
    Y = lambda v: bottom + (top-bottom)*v/ymax
    c.setLineWidth(.45)
    c.rect(left,bottom,right-left,top-bottom)
    for i in range(round((end-start)/step)+1):
        t = start+i*step
        x = X(t)
        c.line(x,bottom,x,bottom+3)
        c.line(x,top,x,top-3)
        c.drawCentredString(x,15.5, f'{t:.1f}' if step<1 else f'{t:g}')
    for i in range(round(ymax/dy)+1):
        y = Y(i*dy)
        c.line(left,y,left+3,y)
        c.line(right,y,right-3,y)
        c.drawRightString(left-4,y-3,f'{i*dy:g}')
    c.drawCentredString((left+right)/2,3.5,'Time (s)')
    c.saveState()
    c.translate(8,(bottom+top)/2)
    c.rotate(90)
    c.drawCentredString(0,0,'Armature voltage (V)' if voltage else 'Angular speed (rad/s)')
    c.restoreState()
    series = styles.copy()
    if name == 'tracking':
        series.append(('ref','Target','#505050',[1,1.4]))
    widths = [23+pdfmetrics.stringWidth(label,'TimesNR',9) for _,label,_,_ in series]
    legend = (W-sum(widths)-10*(len(series)-1))/2
    for (key,label,color,dash),width in zip(series,widths):
        c.setStrokeColor(color)
        c.setLineWidth(.85)
        c.setDash(dash)
        c.line(legend,130,legend+19,130)
        c.drawString(legend+23,127,label)
        legend += width+10
    c.setLineJoin(1)
    for key,_,color,dash in reversed(series if not voltage else [series[2],series[0],series[1]]):
        c.setStrokeColor(color)
        c.setLineWidth(.75 if not voltage else .64)
        c.setDash(dash)
        path = c.beginPath()
        for i,row in enumerate(rows):
            v = float(row[('u' if voltage else '')+key])
            assert 0 <= v <= ymax
            (path.lineTo if i else path.moveTo)(X(float(row['t'])),Y(v))
        c.drawPath(path)
    c.save()
    subprocess.run(['pdftoppm','-singlefile','-scale-to','1512','-png',name+'.pdf',name],check=True)
    if name not in ('load','noise'):
        Path(name+'.pdf').unlink()

plot('S02','load',6,1,1.5,.3)
plot('S04','noise',2.6,.1,20,5,2)
plot('S01','step',1.2,.2,1.25,.25)
plot('S03','tracking',6,1,1.25,.25)
plot('S07','limit',1.8,.3,1.25,.25)
plot('S10','combined',6,1,1.5,.3)
scenes=[
('Nominal step','step','A 1 rad/s command with a 24 V supply','PSO-PID enters the 2% band at 0.44 s. PID takes 0.49 s and MPC takes 0.84 s.'),
('Load rejection','load','An opposing torque acts from 2 to 4 s','This is the PSO training case. Removing the load produces a second transient.'),
('Changing target','tracking','The target oscillates at 0.6 Hz','PSO-PID cuts integrated absolute error by 39% relative to PID on this trajectory.'),
('Limited voltage','limit','The supply drops from 24 V to 12 V across tests','The three errors differ by less than 1%. All controllers spend time at the voltage limit.'),
('Sensor noise','noise','A close look at 0.6 s of steady operation','Over 100 trials, median voltage variation for PSO-PID is 1.94 times that of PID.'),
('Combined stress','combined','Higher resistance and inertia, noise, delay and load','PSO-PID has the lowest error here. Test current limits and hardware before choosing a drive.')]

if __name__=='__main__' and '--figures-only' not in sys.argv:
    proc=subprocess.Popen(['ffmpeg','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24','-s','1280x720','-r','10','-i','-','-c:v','libx264','-threads','3','-pix_fmt','yuv420p','-movflags','+faststart','demo.mp4'],stdin=subprocess.PIPE)
    for j,(title,file,sub,cap) in enumerate(scenes):
        frame=Image.new('RGB',(1280,720),'white')
        d=ImageDraw.Draw(frame)
        d.text((640,31),f'{j+1}. {title}',anchor='mm',font=ImageFont.truetype(font,38),fill='black')
        d.text((640,74),sub,anchor='mm',font=ImageFont.truetype(font,26),fill='black')
        frame.paste(Image.open(file+'.png').resize((960,530)),(160,105))
        d.text((640,673),cap,anchor='mm',font=ImageFont.truetype(font,25),fill='black')
        for k in range(200):
            f=frame.copy()
            x=160+round((left+(right-left)*k/155)*960/W)
            if k<155:
                draw=ImageDraw.Draw(f)
                draw.rectangle((x,175,1092,534),fill='white')
                draw.line((x,175,x,534),fill='#999999',width=1)
            proc.stdin.write(f.tobytes())
    proc.stdin.close()
    assert proc.wait()==0
