# draws electronics/sim-joystick/WIRING.png (run from check-scripts/)
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch
fig,ax=plt.subplots(figsize=(11.3,6.8)); ax.set_xlim(0,11.3); ax.set_ylim(0,6.8); ax.axis('off')
fig.patch.set_facecolor('white')
ax.text(5.65,6.45,'Sim joystick wiring (RadioLink R8EF)',ha='center',fontsize=17,weight='bold')
ax.add_patch(FancyBboxPatch((0.4,1.2),2.7,4.6,boxstyle='round,pad=0.02,rounding_size=0.1',fc='#e3ecf7',ec='#222',lw=1.5))
ax.add_patch(FancyBboxPatch((8.2,1.2),2.7,4.6,boxstyle='round,pad=0.02,rounding_size=0.1',fc='#222',ec='#222',lw=1.5))
ax.text(1.75,5.4,'R8EF receiver',ha='center',fontsize=14,weight='bold')
ax.text(1.75,5.05,'RED light = PWM mode',ha='center',fontsize=9.5,color='#c0392b',weight='bold')
ax.text(1.75,4.8,'(blue? press ID SET 2x fast)',ha='center',fontsize=8.5)
ax.text(9.55,5.4,'ESP32-S3 board',ha='center',fontsize=14,weight='bold',color='white')
ax.text(9.55,5.05,'"USB" port -> computer',ha='center',fontsize=9.5,color='#7fffd4')
for i,(ch,g) in enumerate([('CH1 (aileron)',4),('CH2 (throttle)',5),('CH3 (elevator)',6),('CH4 (rudder)',7)]):
    y=4.3-i*0.7
    ax.plot([3.1,8.2],[y,y],color='orange',lw=3); ax.text(0.6,y,ch,va='center',fontsize=11.5)
    ax.text(8.4,y,f'GPIO {g}',va='center',fontsize=11.5,color='white')
ax.plot([3.1,8.2],[1.75,1.75],color='red',lw=3); ax.text(0.6,1.75,'+ (any CH)',va='center',fontsize=11.5,color='red'); ax.text(8.4,1.75,'3V3',va='center',fontsize=11.5,color='#ff6b6b')
ax.plot([3.1,8.2],[1.45,1.45],color='black',lw=3); ax.text(0.6,1.45,'- (any CH)',va='center',fontsize=11.5); ax.text(8.4,1.45,'GND',va='center',fontsize=11.5,color='white')
ax.text(5.65,4.75,'straight wires, NO resistors',ha='center',fontsize=11,weight='bold',color='#555')
ax.text(5.65,0.55,'Orange = signal (S pin). Power from 3V3, not 5V (5V pin is dead on USB). Use a data cable.\nSim: axis 1 aileron, axis 2 throttle (inverted), axis 3 elevator, axis 4 rudder. Invert pitch + yaw.',ha='center',fontsize=9.5,linespacing=1.5)
plt.savefig('../electronics/sim-joystick/WIRING.png',dpi=100,facecolor='white')
